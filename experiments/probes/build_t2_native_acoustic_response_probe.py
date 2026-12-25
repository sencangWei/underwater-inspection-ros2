"""Isolate visual-gate interference with T2 native acoustic factors."""
import argparse
import difflib
import json
from pathlib import Path
import shlex
import shutil
import subprocess

from build_t2_acoustic_attribution_probe import BASELINE_HASH, CERES, LIBRARY, OVERLAY, digest
from build_t2_reprojection_consistency_probe import FRONTEND_ARCHIVE, archive_member_hash, exactly_replace


def patch_estimator(src):
    src = exactly_replace(
        src, '         << " dx_m=" << m.x << " dy_m=" << m.y << " sigma_m=" << stage2_relative::sigmaMeters;',
        '''         << " dx_m=" << m.x << " dy_m=" << m.y << " sigma_m=" << stage2_relative::sigmaMeters
         << " pre_predicted_x_m=" << m.x + before[0] * stage2_relative::sigmaMeters
         << " pre_predicted_y_m=" << m.y + before[1] * stage2_relative::sigmaMeters;''',
    )
    return exactly_replace(
        src, "  // call solver\n  mapPtr_->solve();",
        """  static const bool gateBadDepth = [] {
    const char* mode = std::getenv("STAGE2_NATIVE_ACOUSTIC_RESPONSE_GATE");
    return mode && mode[0] == '1' && mode[1] == '\\0';
  }();
  // ReprojectionError currently retains the visual cost but zeros all
  // Jacobians when a finite point is less than 0.2m in front of its camera.
  // Test removing these already-invalid observations before linearization.
  // Do not disable the cost only at a trial point, which lets the solver
  // lower the objective simply by moving an observation behind the camera.
  struct InvalidObservation { uint64_t landmark; KeypointIdentifier key; };
  std::vector<InvalidObservation> invalid;
  size_t behind = 0, near = 0, nonfinite = 0;
  for (const auto& lm : landmarksMap_) {
    const auto point = mapPtr_->parameterBlockPtr(lm.first);
    if (!point) continue;
    const Eigen::Vector4d hp = Eigen::Map<const Eigen::Vector4d>(point->parameters());
    for (const auto& obs : lm.second.observations) {
      const auto& kid = obs.first;
      okvis::kinematics::Transformation T_WS, T_SC;
      const auto frame = multiFramePtrMap_.find(kid.frameId);
      if (frame == multiFramePtrMap_.end() ||
          !get_T_WS(kid.frameId, T_WS) ||
          !getCameraSensorStates(kid.frameId, kid.cameraIndex, T_SC)) continue;
      const Eigen::Vector4d hc = (T_WS * T_SC).inverse() * hp;
      if (!hc.allFinite()) ++nonfinite;
      else if (std::abs(hc[3]) <= 1.e-8) continue;
      else if (hc[2] / hc[3] <= 0.) ++behind;
      else if (hc[2] / hc[3] < 0.2) ++near;
      else continue;
      invalid.push_back({lm.first, kid});
    }
  }
  size_t removed = 0;
  if (gateBadDepth) {
    for (const auto& item : invalid) {
      const auto& k = item.key;
      if (!removeObservation(item.landmark, k.frameId, k.cameraIndex, k.keypointIndex)) continue;
      ++removed;
      const auto frame = multiFramePtrMap_.at(k.frameId);
      if (frame->landmarkId(k.cameraIndex, k.keypointIndex) == item.landmark)
        frame->setLandmarkId(k.cameraIndex, k.keypointIndex, 0);
    }
  }
  if (!multiFramePtrMap_.empty())
    LOG(INFO) << "[T2_NATIVE_ACOUSTIC_RESPONSE] frame_ns="
              << multiFramePtrMap_.rbegin()->second->timestamp().toNSec()
              << " visual_behind=" << behind << " visual_near=" << near
              << " visual_nonfinite=" << nonfinite << " removed=" << removed;
  // call solver
  mapPtr_->solve();""",
    )


def build(out, evidence, frontend_manifest):
    baseline = OVERLAY / "build"
    if out == evidence or any(p.exists() or p.is_relative_to(OVERLAY) for p in (out, evidence)):
        raise ValueError("use fresh separate directories outside the active build")
    info = json.loads(frontend_manifest.read_text())
    frontend_binary = Path(info["candidate"])
    frontend = frontend_binary.with_name(FRONTEND_ARCHIVE.name)
    if (info.get("passed") is not True or info["baseline_preserved_sha256"] != BASELINE_HASH
            or digest(frontend_binary) != info["candidate_sha256"]
            or info["only_replaced_archive_members"] != ["Frontend.cpp.o"]):
        raise ValueError("need the verified isolated startup/seed frontend")
    original = OVERLAY / "src/okvis_ros" / CERES / "src"
    base_node = OVERLAY / "install/lib/okvis_ros/okvis_node"
    preserved = {f: digest(f) for f in (base_node, frontend_binary, frontend, baseline / LIBRARY,
                                       original / "Estimator.cpp")}
    if preserved[base_node] != BASELINE_HASH:
        raise ValueError("active native build does not match the frozen capture")
    out.mkdir(parents=True)
    evidence.mkdir(parents=True)
    cpp = out / "Estimator.cpp"
    before = (original / cpp.name).read_text()
    after = patch_estimator(before)
    cpp.write_text(after)
    shutil.copy2(original / "stage2_joint_sonar_range.hpp", out)
    (evidence / "candidate.patch").write_text("".join(difflib.unified_diff(
        before.splitlines(keepends=True), after.splitlines(keepends=True),
        "a/Estimator.cpp", "b/Estimator.cpp")))
    flags_path = baseline / CERES / "CMakeFiles/okvis_ceres.dir/flags.make"
    flags = [arg for line in flags_path.read_text().splitlines()
             if line.startswith(("CXX_DEFINES = ", "CXX_INCLUDES = ", "CXX_FLAGS = "))
             for arg in shlex.split(line.split(" = ", 1)[1])]
    link = shlex.split((baseline / "CMakeFiles/okvis_node.dir/link.txt").read_text())
    archive, obj, binary = out / LIBRARY.name, out / "Estimator.cpp.o", out / "okvis_node"
    link[link.index(str(LIBRARY))] = str(archive)
    link[link.index(str(FRONTEND_ARCHIVE))] = str(frontend)
    link[link.index("-o") + 1] = str(binary)
    commands = [[link[0], *flags, "-c", str(cpp), "-o", str(obj)],
                ["ar", "r", str(archive), str(obj)], ["ranlib", str(archive)], link]
    shutil.copy2(baseline / LIBRARY, archive)
    (evidence / "commands.json").write_text(json.dumps(commands, indent=2) + "\n")
    with (evidence / "build.log").open("x") as log:
        for command in commands:
            subprocess.run(command, cwd=baseline, stdout=log, stderr=subprocess.STDOUT, check=True)
    members = subprocess.check_output(["ar", "t", str(archive)], text=True).splitlines()
    changed = [m for m in members if archive_member_hash(archive, m) != archive_member_hash(baseline / LIBRARY, m)]
    if changed != [obj.name] or any(digest(f) != h for f, h in preserved.items()):
        raise RuntimeError("unexpected source, archive or candidate change")
    (evidence / "summary.json").write_text(json.dumps(dict(
        passed=True, candidate=str(binary), candidate_sha256=digest(binary),
        baseline_preserved_sha256=BASELINE_HASH, inherited_frontend_binary_sha256=digest(frontend_binary),
        only_replaced_ceres_archive_members=changed, diagnostic_visual_depth_threshold_m=0.2,
        diagnostic_environment_key="STAGE2_NATIVE_ACOUSTIC_RESPONSE_GATE",
    ), indent=2) + "\n")
    print(binary)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("evidence", type=Path)
    parser.add_argument("frontend_manifest", type=Path)
    a = parser.parse_args()
    build(a.out.resolve(), a.evidence.resolve(), a.frontend_manifest.resolve())
