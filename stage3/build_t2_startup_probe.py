"""Build an isolated T2 frontend with seed and startup-model switches for paired replay."""

import argparse
import difflib
import json
from pathlib import Path
import shlex
import shutil
import subprocess

from build_t2_reprojection_consistency_probe import (
    FRONTEND, FRONTEND_ARCHIVE, NATIVE_SHA, OVERLAY, archive_member_hash, digest,
    exactly_replace,
)


def patch_header(before, name, absolute):
    if absolute:
        return exactly_replace(
            before, f"{name}(adapter_t& adapter, algorithm_t algorithm)  // NOLINT\n"
            "      : base_t(adapter, algorithm),",
            f"{name}(adapter_t& adapter, algorithm_t algorithm, bool randomSeed = true)  // NOLINT\n"
            "      : base_t(adapter, algorithm, randomSeed),",
        )
    return exactly_replace(
        before, f"{name}(adapter_t& adapter)  // NOLINT\n"
        "      : base_t(adapter),",
        f"{name}(adapter_t& adapter, bool randomSeed = true)  // NOLINT\n"
        "      : base_t(adapter, randomSeed),",
    )


def patch_frontend(before):
    after = exactly_replace(
        before, "  unsigned rotationOnlyUpdateCount = 0;\n",
        """  unsigned rotationOnlyUpdateCount = 0;
  static const bool guard = enabled("STAGE2_VIO_STARTUP_MODEL_GUARD");
  static const bool fixed = enabled("STAGE2_VIO_FIXED_SEED");
  static const bool trace = enabled("STAGE2_VIO_STARTUP_PROBE_TRACE");
  bool haveWinner = false;
  bool winnerRelative = false;
  int winnerInliers = 0;
  okvis::kinematics::Transformation winner;
""",
    )
    # There is another RANSAC function with the same solver call. Scope the replacement.
    prefix, anchor, target = after.partition("int Frontend::runRansac2d2d(")
    if not anchor:
        raise ValueError("missing native 2D/2D RANSAC")
    target = exactly_replace(
        target, "new FrameRotationOnlySacProblem(adapter));", "new FrameRotationOnlySacProblem(adapter, !fixed));",
    )
    target = exactly_replace(
        target, "new FrameRelativePoseSacProblem(adapter, FrameRelativePoseSacProblem::STEWENIUS));",
        "new FrameRelativePoseSacProblem(adapter, FrameRelativePoseSacProblem::STEWENIUS, !fixed));",
    )
    target = exactly_replace(target, "    rotation_only_ransac.computeModel(0);",
                             "    const bool rotationValid = rotation_only_ransac.computeModel(0);")
    target = exactly_replace(target, "    rel_pose_ransac.computeModel(0);",
                             "    const bool relativeValid = rel_pose_ransac.computeModel(0);")
    target = exactly_replace(
        target, "    if (rotation_only_ratio > rel_pose_ratio || rotation_only_ratio > 0.8) {",
        """    const bool preferRotation = rotation_only_ratio > rel_pose_ratio || rotation_only_ratio > 0.8;
    const bool rotationUsable = rotationValid && rotation_only_inliers > 10 &&
        rotation_only_ransac.model_coefficients_.allFinite();
    const bool relativeUsable = relativeValid && rel_pose_inliers > 10 &&
        rel_pose_ransac.model_coefficients_.allFinite();
    const bool chooseRotation = rotationUsable && (preferRotation || !relativeUsable);
    const bool chooseRelative = relativeUsable && !chooseRotation;
    if (trace && initializePose) {
      uint64_t pairHash = 14695981039346656037ull;
      for (size_t k = 0; k < numCorrespondences; ++k) {
        pairHash = (pairHash ^ adapter.getMatchKeypointIdxA(k)) * 1099511628211ull;
        pairHash = (pairHash ^ adapter.getMatchKeypointIdxB(k)) * 1099511628211ull;
      }
      LOG(INFO) << "[T2_STARTUP_MODEL] frame_ns=" << estimator.multiFrame(currentFrameId)->timestamp().toNSec()
                << " reference=" << olderFrameId << " camera=" << im << " pairs=" << numCorrespondences
                << " hash=" << pairHash << " rotation_valid=" << rotationValid << " rotation_inliers=" << rotation_only_inliers
                << " relative_valid=" << relativeValid << " relative_inliers=" << rel_pose_inliers
                << " local_model=" << (chooseRelative ? 2 : chooseRotation ? 1 : 0)
                << " earlier_relative=" << rel_pose_success;
    }
    if (guard && !chooseRotation && !chooseRelative) continue;
    if (guard ? chooseRotation : preferRotation) {""",
    )
    target = exactly_replace(target, "      if (rel_pose_success)\n        LOG(INFO)",
                             "      const bool useRelative = guard ? chooseRelative : rel_pose_success;\n"
                             "      if (useRelative)\n        LOG(INFO)")
    target = exactly_replace(target, "      if (rel_pose_success) {\n        // update pose",
                             "      if (useRelative) {\n        // update pose")
    target = exactly_replace(
        target, "      if (!rel_pose_success && preserveRotationOnlyTranslation) {",
        "      if (!useRelative && (guard || preserveRotationOnlyTranslation)) {",
    )
    target = exactly_replace(
        target, "      estimator.set_T_WS(id0, candidate);\n",
        """      if (guard) {
        // Both camera hypotheses are evaluated from the same incoming body state.
        // A rotation-only camera cannot replace a validated full model from the other camera.
        const int support = useRelative ? rel_pose_inliers : rotation_only_inliers;
        if (candidate.r().allFinite() && candidate.q().coeffs().allFinite() &&
            (!haveWinner || (useRelative && !winnerRelative) ||
             (useRelative == winnerRelative && support > winnerInliers))) {
          winner = candidate;
          haveWinner = true;
          winnerRelative = useRelative;
          winnerInliers = support;
        }
      } else {
        estimator.set_T_WS(id0, candidate);
      }
      if (trace) {
        LOG(INFO) << "[T2_STARTUP_CANDIDATE] frame_ns=" << multiFrame->timestamp().toNSec()
                  << " camera=" << im << " uses_relative=" << useRelative << " delta_m=" << legacy_delta.norm()
                  << " candidate_xyz=" << candidate.r().transpose() << " candidate_q=" << candidate.q().coeffs().transpose();
      }
""",
    )
    target = exactly_replace(
        target, "  if (rel_pose_success || rotation_only_success) {\n",
        """  if (guard) {
    if (initializePose && !isInitialized_ && haveWinner) estimator.set_T_WS(currentFrameId, winner);
    // Only report initialized when we really applied a valid full model.
    if (initializePose && !isInitialized_) rotationOnly = !haveWinner || !winnerRelative;
    else rotationOnly = !rel_pose_success;
    if (trace && initializePose) {
      LOG(INFO) << "[T2_STARTUP_WINNER] frame_ns=" << estimator.multiFrame(currentFrameId)->timestamp().toNSec()
                << " model=" << (haveWinner ? (winnerRelative ? 2 : 1) : 0) << " inliers=" << winnerInliers;
    }
  }
  if (rel_pose_success || rotation_only_success) {
""",
    )
    return exactly_replace(
        prefix + anchor + target,
        "adapter, opengv::sac_problems::absolute_pose::FrameAbsolutePoseSacProblem::Algorithm::GP3P));",
        "adapter, opengv::sac_problems::absolute_pose::FrameAbsolutePoseSacProblem::Algorithm::GP3P,\n"
        "          !(std::getenv(\"STAGE2_VIO_FIXED_SEED\") &&\n"
        "            std::string_view(std::getenv(\"STAGE2_VIO_FIXED_SEED\")) == \"1\")));",
    )


def build(out, evidence):
    base = OVERLAY / "build"
    installed = OVERLAY / "install/lib/okvis_ros/okvis_node"
    inputs = (installed, base / "okvis_node", base / FRONTEND_ARCHIVE)
    before_hashes = {p: digest(p) for p in inputs}
    if any(before_hashes[p] != NATIVE_SHA for p in inputs[:2]):
        raise ValueError("not the frozen T2 baseline")
    if (out == evidence or out in evidence.parents or evidence in out.parents
            or any(p.exists() or p.is_relative_to(OVERLAY) for p in (out, evidence))):
        raise ValueError("use distinct fresh output locations outside the baseline")
    out.mkdir(parents=True)
    evidence.mkdir(parents=True)
    source_root = OVERLAY / "src/okvis_ros" / FRONTEND
    cpp = out / "Frontend.cpp"
    changes = [(source_root / "src/Frontend.cpp", cpp, patch_frontend)]
    headers = [
        ("relative_pose", "FrameRotationOnlySacProblem", False),
        ("relative_pose", "FrameRelativePoseSacProblem", True),
        ("absolute_pose", "FrameAbsolutePoseSacProblem", True),
    ]
    for folder, name, has_algorithm in headers:
        relpath = Path("include/opengv/sac_problems") / folder / (name + ".hpp")
        changes.append((source_root / relpath, out / relpath,
                        lambda s, n=name, b=has_algorithm: patch_header(s, n, b)))
    patches = []
    for src, dst, edit in changes:
        before_hashes[src] = digest(src)
        first = src.read_text()
        next_ = edit(first)
        dst.parent.mkdir(exist_ok=True, parents=True)
        dst.write_text(next_)
        rel = src.relative_to(source_root)
        patches.extend(difflib.unified_diff(first.splitlines(True), next_.splitlines(True),
                                            "a/" + str(rel), "b/" + str(rel)))
    (evidence / "candidate.patch").write_text("".join(patches))
    flags_file = base / FRONTEND / "CMakeFiles/okvis_frontend.dir/flags.make"
    flags = [arg for line in flags_file.read_text().splitlines()
             if line.startswith(("CXX_DEFINES = ", "CXX_INCLUDES = ", "CXX_FLAGS = "))
             for arg in shlex.split(line.split(" = ", 1)[1])]
    link = shlex.split((base / "CMakeFiles/okvis_node.dir/link.txt").read_text())
    archive = out / FRONTEND_ARCHIVE.name
    obj, binary = out / "Frontend.cpp.o", out / "okvis_node"
    link[link.index(str(FRONTEND_ARCHIVE))] = str(archive)
    link[link.index("-o") + 1] = str(binary)
    commands = [[link[0], "-I" + str(out / "include"), *flags, "-c", str(cpp), "-o", str(obj)],
                ["ar", "r", str(archive), str(obj)], ["ranlib", str(archive)], link]
    shutil.copy2(base / FRONTEND_ARCHIVE, archive)
    (evidence / "commands.json").write_text(json.dumps(commands, indent=2) + "\n")
    with (evidence / "build.log").open("x") as log:
        for command in commands:
            subprocess.run(command, cwd=base, stdout=log, stderr=subprocess.STDOUT, check=True)
    names = subprocess.check_output(["ar", "t", str(archive)], text=True).splitlines()
    changed = [m for m in names if archive_member_hash(archive, m) != archive_member_hash(base / FRONTEND_ARCHIVE, m)]
    if changed != [obj.name] or any(digest(p) != h for p, h in before_hashes.items()):
        raise RuntimeError("non-experimental archive or source changed")
    (evidence / "summary.json").write_text(json.dumps(dict(
        passed=True, candidate=str(binary), candidate_sha256=digest(binary),
        baseline_preserved_sha256=NATIVE_SHA, only_replaced_archive_members=changed,
    ), indent=2) + "\n")
    print(binary)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("evidence", type=Path)
    a = p.parse_args()
    build(a.out.resolve(), a.evidence.resolve())
