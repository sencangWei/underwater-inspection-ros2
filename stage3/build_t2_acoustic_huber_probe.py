"""Build an isolated acoustic-factor Huber probe from the frozen stage 2 estimator."""

import argparse
import difflib
from hashlib import sha256
import json
from pathlib import Path
import shlex
import shutil
import subprocess
import time


ROOT = Path(__file__).resolve().parents[1]
OVERLAY = ROOT / '.local/stage2-svin2-acceptance'
CERES = Path('okvis/okvis_ceres')
LIBRARY = CERES / 'libokvis_ceres.a'
BASELINE_HASH = 'ef877ba7b2326ae3f80c5ffbb55509f3ea8b3a4c67ed5214736715b93b41efa2'
MODE_ENV = 'STAGE2_RELATIVE_XY_HUBER_SIGMA'


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def candidate_source(original):
    original_loss = """  if (enabled && !mapPtr_->addResidualBlock(error,huberLossFunctionPtr_.get(),blocks))
    return reject("add_residual_failed");"""
    own_loss = """  // This optional replay probe leaves baseline/manifest/visual/IMU losses unchanged.
  const char* huberOverride = std::getenv("STAGE2_RELATIVE_XY_HUBER_SIGMA");
  const bool wideHuber = enabled && stage2_relative::streamRequested() &&
                         huberOverride && std::string_view(huberOverride) == "3";
  auto* acousticLoss = huberLossFunctionPtr_.get();
  // The map does not take ownership of loss functions. The probe outlives all factors.
  if (wideHuber) {
    static ::ceres::HuberLoss streamHuber(3.);
    acousticLoss = &streamHuber;
  }
  if (enabled && !mapPtr_->addResidualBlock(error,acousticLoss,blocks))
    return reject("add_residual_failed");"""
    original_detail = '         << " dx_m=" << m.x << " dy_m=" << m.y << " sigma_m=" << stage2_relative::sigmaMeters;'
    own_detail = """         << " dx_m=" << m.x << " dy_m=" << m.y << " sigma_m=" << stage2_relative::sigmaMeters
         << " huber_cutoff_sigma=" << (wideHuber ? 3 : 1)
         << " pre_predicted_x_m=" << m.x+before[0]*stage2_relative::sigmaMeters
         << " pre_predicted_y_m=" << m.y+before[1]*stage2_relative::sigmaMeters;"""
    if original.count(original_loss) != 1 or original.count(original_detail) != 1:
        raise ValueError('frozen streamed relative factor source has changed')
    return original.replace(original_loss, own_loss).replace(original_detail, own_detail)


def build(out, evidence):
    started = time.monotonic()
    original = OVERLAY / 'build'
    original_source = OVERLAY / 'src/okvis_ros' / CERES / 'src'
    basenode = OVERLAY / 'install/lib/okvis_ros/okvis_node'
    if digest(basenode) != BASELINE_HASH or digest(original / 'okvis_node') != BASELINE_HASH:
        raise ValueError('not the frozen installed estimator and its matching build')
    flags_path = original / CERES / 'CMakeFiles/okvis_ceres.dir/flags.make'
    flags = dict(line.split(' = ', 1) for line in flags_path.read_text().splitlines()
                 if line.startswith(('CXX_DEFINES = ', 'CXX_INCLUDES = ', 'CXX_FLAGS = ')))
    if set(flags) != {'CXX_DEFINES', 'CXX_INCLUDES', 'CXX_FLAGS'}:
        raise ValueError('unsupported native build compiler flags')
    link_template_path = original / 'CMakeFiles/okvis_node.dir/link.txt'
    link_template = shlex.split(link_template_path.read_text())
    if str(LIBRARY) not in link_template or '-o' not in link_template:
        raise ValueError('expected statically linked original estimator translation unit')
    baseline_archive = original / LIBRARY
    baseline_archive_hash = digest(baseline_archive)
    baseline_cpp = original_source / 'Estimator.cpp'
    baseline_cpp_hash = digest(baseline_cpp)
    before = baseline_cpp.read_text()
    after = candidate_source(before)
    out.mkdir(parents=True)
    evidence.mkdir(parents=True)
    source = out / 'src'
    source.mkdir()
    (source / 'Estimator.cpp').write_text(after)
    shutil.copy2(original_source / 'stage2_joint_sonar_range.hpp', source)
    (evidence / 'candidate.patch').write_text(''.join(difflib.unified_diff(
        before.splitlines(keepends=True), after.splitlines(keepends=True),
        'a/Estimator.cpp', 'b/Estimator.cpp')))
    obj = out / 'Estimator.cpp.o'
    archive = out / 'libokvis_ceres.a'
    executable = out / 'okvis_node'
    commands = [
        [link_template[0], *(p for group in flags.values() for p in shlex.split(group)),
         '-c', str(source / 'Estimator.cpp'), '-o', str(obj)],
        ['ar', 'r', str(archive), str(obj)],
        ['ranlib', str(archive)],
    ]
    link = [str(archive) if x == str(LIBRARY) else x for x in link_template]
    link[link.index('-o')+1] = str(executable)
    commands.append(link)
    shutil.copy2(baseline_archive, archive)
    manifest = dict(
        baseline_binary_sha256=BASELINE_HASH, baseline_estimator_cpp_sha256=baseline_cpp_hash,
        baseline_archive_sha256=baseline_archive_hash,
        experimental_estimator_cpp_sha256=digest(source / 'Estimator.cpp'),
        build_from=str(original), commands=commands, mode_env=MODE_ENV, supported_mode='3',
        default_cutoff_sigma=1, scope='enabled streamed RelativeHorizontalError only',
    )
    for folder in (out, evidence):
        (folder / 'build.json').write_text(json.dumps(manifest, indent=2)+'\n')
    with (evidence / 'build.log').open('x') as log:
        for command in commands:
            subprocess.run(command, cwd=original, stdout=log, stderr=subprocess.STDOUT, check=True)
    if (digest(basenode) != BASELINE_HASH or digest(baseline_archive) != baseline_archive_hash or
            digest(baseline_cpp) != baseline_cpp_hash):
        raise RuntimeError('frozen estimator baseline changed during isolated build')
    archive_members = lambda lib: subprocess.check_output(['ar','t',str(lib)], text=True).splitlines()
    members = archive_members(archive)
    if members != archive_members(baseline_archive) or members.count(obj.name) != 1:
        raise RuntimeError('isolated archive does not have the original unique estimator member')
    strings = subprocess.check_output(['strings', str(executable)])
    if (not all(b in strings for b in (MODE_ENV.encode(), b'huber_cutoff_sigma=', b'pre_predicted_x_m=',
                                       b'pre_predicted_y_m=')) or
            b'STAGE2_COVARIANCE_JACOBIAN_THREADS' in strings):
        raise RuntimeError('candidate did not link the intended probe only')
    candidate_hash = digest(executable)
    for folder in (out, evidence):
        (folder / 'candidate.sha256').write_text(candidate_hash+'\n')
    (evidence / 'summary.json').write_text(json.dumps(dict(
        passed=True, candidate=str(executable), candidate_sha256=candidate_hash,
        baseline_preserved_sha256=BASELINE_HASH, baseline_source_and_archive_preserved=True,
        only_replaced_archive_member=obj.name, elapsed_s=time.monotonic()-started,
        mode_env=MODE_ENV, default_cutoff_sigma=1, opt_in_cutoff_sigma=3,
        added_log_fields=['huber_cutoff_sigma', 'pre_predicted_x_m', 'pre_predicted_y_m'],
    ), indent=2)+'\n')
    print(executable, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('evidence', type=Path)
    args = parser.parse_args()
    out, evidence = args.out.resolve(), args.evidence.resolve()
    if out == evidence or out.exists() or evidence.exists():
        parser.error('use fresh, distinct build and evidence directories')
    if any(p.is_relative_to(OVERLAY) for p in (out, evidence)):
        parser.error('the active native build is read-only for this experiment')
    build(out, evidence)


if __name__ == '__main__':
    main()
