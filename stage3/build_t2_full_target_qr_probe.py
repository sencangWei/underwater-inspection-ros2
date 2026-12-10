"""Build a disposable, single-object full-state selected QR probe."""

import argparse
import difflib
import json
from pathlib import Path
import shlex
import shutil
import subprocess

from build_t2_acoustic_attribution_probe import BASELINE_HASH, CERES, LIBRARY, OVERLAY, ROOT, digest
from build_t2_reprojection_consistency_probe import archive_member_hash, exactly_replace


MODE_ENV = 'STAGE2_SQRT_FULL_TARGET_QR'
MARKER = 'STAGE2_COVARIANCE_SQRT_FULL_TARGET_QR enabled=1'
HEADER = 'stage2_square_root_covariance.hpp'
PARALLEL_EVAL_ENV = 'STAGE2_FULL_QR_EVAL_THREADS'
PARALLEL_EVAL_MARKER = 'STAGE2_FULL_QR_EVAL_THREADS='
EVAL_TIMING_ENV = 'STAGE2_FULL_QR_EVAL_TIMING'
EVAL_TIMING_MARKER = 'STAGE2_FULL_QR_EVAL_TIMING'
FAST_LANDMARK_LHS_ENV = 'STAGE2_B0_FAST_LANDMARK_LHS'
FAST_LANDMARK_LHS_MARKER = 'STAGE2_B0_FAST_LANDMARK_LHS active=1'
PINNED_REPROJECTION = {
    'ReprojectionErrorBase.hpp': '0e42315d0200f0d4e30b8c542841fd15d8fcc52d499f6ee51914ac9d4fbaf119',
    'ReprojectionError.hpp': '598ede4522de35f61aa7843fc88e8669c837d3d6d46945eca014d5a2ffacfdea',
    'implementation/ReprojectionError.hpp': '9bf1cd140de685f4088cb92303dbbca99fdd551f3d0ec1c846386214683394d3',
}
FROZEN_SOURCES = {
    'Map.cpp': '9c4104d9e7090742db6ba06b3332ee34affca36f5d81bdee9ef705ffc891131c',
    HEADER: '9bf9fae738e62100f0dc72d3a6654bd40c58eb791218c265abe307fe6793448b',
    'stage2_marginal_covariance.hpp': '21df31be16b17d2d581d4003eea60c74e1327128b038e7e95a0cc597284b9d4b',
}


def patch_header(source):
    source = exactly_replace(source, '// A is already feature-projected', f'''inline bool fullTargetQrEnabled() {{
  static const bool enabled = [] {{
    const char* value = std::getenv("{MODE_ENV}");
    const bool on = value && value[0]=='1' && value[1]=='\\0';
    if (on) std::fprintf(stderr,"{MARKER}\\n");
    return on;
  }}();
  return enabled;
}}

// A is already feature-projected''')
    source = exactly_replace(
        source, '''                               bool backward_rank, Eigen::MatrixXd& covariance) {
  using namespace stage2_covariance_detail;
  const int m=a.rows(), n=a.cols();
  if (m<=0 || n<=0 || c.cols()!=n || c.rows()!=6 || !c.allFinite()) {''',
        '''                               bool backward_rank, Eigen::MatrixXd& covariance,
                               int axes_per_block=3) {
  using namespace stage2_covariance_detail;
  const int m=a.rows(), n=a.cols();
  if (m<=0 || n<=0 || c.cols()!=n || (axes_per_block!=3 && axes_per_block!=6) ||
      c.rows()!=2*axes_per_block || !c.allFinite()) {''')
    source = exactly_replace(
        source, '''    const double pose=projection.leftCols(3).stableNorm();
    const double speed=projection.rightCols(3).stableNorm();''',
        '''    const double pose=projection.leftCols(axes_per_block).stableNorm();
    const double speed=projection.rightCols(axes_per_block).stableNorm();''')
    return exactly_replace(
        source, '  Eigen::SparseQR<Eigen::SparseMatrix<double>,Eigen::COLAMDOrdering<int>> qr;\n  // QR merely compresses rows.',
        '''  if (!horizontal_heading_gradient &&
      mode==Stage2VelocityCovarianceMode::velocity_and_gyro_bias && fullTargetQrEnabled()) {
    // Same 6 pose + 6 velocity/gyro-bias tangent functionals as the default
    // SVD. Scale each selected axis back to its native physical units.
    constexpr int axes=6;
    Eigen::MatrixXd target=Eigen::MatrixXd::Zero(2*axes,size);
    for (int i=0; i<axes; ++i) {
      target(i,pose_offset+i)=1./scale[pose_offset+i];
      target(axes+i,speed_offset+i)=1./scale[speed_offset+i];
    }
    Eigen::MatrixXd cov;
    if (!targetQrCovariance(reduced_jac,target,backward_rank,cov,axes)) return false;
    Eigen::Map<Eigen::Matrix<double,6,6,Eigen::RowMajor>> pose_result(p);
    Eigen::Map<Eigen::Matrix<double,9,9,Eigen::RowMajor>> speed_result(v);
    pose_result=cov.topLeftCorner<axes,axes>();
    speed_result.setConstant(std::numeric_limits<double>::quiet_NaN());
    speed_result.topLeftCorner<axes,axes>()=cov.bottomRightCorner<axes,axes>();
    return true;
  }
  Eigen::SparseQR<Eigen::SparseMatrix<double>,Eigen::COLAMDOrdering<int>> qr;
  // QR merely compresses rows.''')


def members(archive):
    rows = subprocess.check_output(['ar','t',str(archive)], text=True).splitlines()
    if len(rows) != len(set(rows)) or 'Map.cpp.o' not in rows:
        raise ValueError('expected unique archive members and exactly one Map.cpp.o')
    return {m: archive_member_hash(archive,m) for m in rows}


def patch_parallel_evaluate(source):
    """Keep the graph, Jacobian point, rank tolerance and QR branch unchanged."""
    source = exactly_replace(source, '#include <array>\n',
                             '#include <array>\n#include <chrono>\n#include <string_view>\n')
    source = exactly_replace(source, '// A is already feature-projected', f'''inline int fullQrEvaluateThreads() {{
  static const int threads = [] {{
    const char* value = std::getenv("{PARALLEL_EVAL_ENV}");
    if (!value) return 1;
    const std::string_view setting(value);
    const int count = setting=="4" ? 4 : setting=="2" ? 2 : 1;
    std::fprintf(stderr,"{PARALLEL_EVAL_MARKER}%d\\n",count);
    return count;
  }}();
  return threads;
}}

inline bool fullQrEvaluateTiming() {{
  static const bool enabled = [] {{
    const char* value = std::getenv("{EVAL_TIMING_ENV}");
    return value && std::string_view(value)=="1";
  }}();
  return enabled;
}}

// A is already feature-projected''')
    source = exactly_replace(source, '''  ::ceres::Problem::EvaluateOptions options;
  options.apply_loss_function = true;
  options.num_threads = 1;''', '''  const bool full_qr = !horizontal_heading_gradient &&
      mode==Stage2VelocityCovarianceMode::velocity_and_gyro_bias && fullTargetQrEnabled();
  const bool timed = full_qr && fullQrEvaluateTiming();
  using Clock = std::chrono::steady_clock;
  const auto prepare_start = timed ? Clock::now() : Clock::time_point{};
  ::ceres::Problem::EvaluateOptions options;
  options.apply_loss_function = true;
  options.num_threads = full_qr ? fullQrEvaluateThreads() : 1;''')
    source = exactly_replace(source, '''  double cost = 0.;
  if (!problem.Evaluate''', '''  double cost = 0.;
  const auto evaluate_start = timed ? Clock::now() : Clock::time_point{};
  if (!problem.Evaluate''')
    source = exactly_replace(source, '''  if (jacobian.num_cols != size + 3 * static_cast<int>(nuisance.size())''',
                             '''  const auto project_start = timed ? Clock::now() : Clock::time_point{};
  if (jacobian.num_cols != size + 3 * static_cast<int>(nuisance.size())''')
    source = exactly_replace(source, '''  if (!horizontal_heading_gradient &&
      mode==Stage2VelocityCovarianceMode::velocity_and_gyro_bias && fullTargetQrEnabled()) {''',
                             '''  if (full_qr) {
    const auto qr_start = timed ? Clock::now() : Clock::time_point{};''')
    return exactly_replace(source,
        '''    if (!targetQrCovariance(reduced_jac,target,backward_rank,cov,axes)) return false;
    Eigen::Map<Eigen::Matrix<double,6,6,Eigen::RowMajor>> pose_result(p);''',
        f'''    const bool valid = targetQrCovariance(reduced_jac,target,backward_rank,cov,axes);
    if (timed) {{
      const auto qr_end = Clock::now();
      const auto ms = [](Clock::duration elapsed) {{
        return std::chrono::duration<double,std::milli>(elapsed).count();
      }};
      std::fprintf(stderr,"{EVAL_TIMING_MARKER} evaluate_threads=%d prepare_ms=%.6f "
                   "evaluate_ms=%.6f project_ms=%.6f qr_ms=%.6f valid=%d\\n",
                   options.num_threads,ms(evaluate_start-prepare_start),ms(project_start-evaluate_start),
                   ms(qr_start-project_start),ms(qr_end-qr_start),int(valid));
    }}
    if (!valid) return false;
    Eigen::Map<Eigen::Matrix<double,6,6,Eigen::RowMajor>> pose_result(p);''')


def patch_landmark_lhs(source):
    """Request only the existing point Jacobian for the existing landmark-quality Hessian."""
    source = exactly_replace(source, '#include <okvis/ceres/Map.hpp>\n',
        '#include <okvis/ceres/Map.hpp>\n#include <cstdio>\n#include <cstdlib>\n'
        '#include <okvis/ceres/ReprojectionErrorBase.hpp>\n')
    return exactly_replace(source, '    double** parametersRaw = new double*[pars.size()];',
        f'''    static const bool fastLandmarkLhs = [] {{
      const char* value = std::getenv("{FAST_LANDMARK_LHS_ENV}");
      return value && value[0] == '1' && value[1] == '\\0';
    }}();
    if (fastLandmarkLhs && H.rows() == 3 && H.cols() == 3 &&
        pars.size() == 3 && pars[1].second->id() == parameterBlockId &&
        pars[1].second->minimalDimension() == 3) {{
      const auto* reprojection = dynamic_cast<const ReprojectionError2dBase*>(res[i].errorInterfacePtr.get());
      if (reprojection) {{
        const double* input[3] = {{pars[0].second->parameters(),
                                   pars[1].second->parameters(),
                                   pars[2].second->parameters()}};
        double weightedResidual[2];
        double pointAmbient[8];
        // Keep the legacy dynamic matrix operand for the identical Eigen accumulation.
        using RowMajorMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
        RowMajorMatrix J(2, 3);
        // The pinned residual evaluates slot 1 only if its ambient slot is non-null.
        // Leave the two pose slots empty so neither pose lift Jacobian is evaluated.
        double* ambient[3] = {{nullptr, pointAmbient, nullptr}};
        double* minimal[3] = {{nullptr, J.data(), nullptr}};
        if (reprojection->EvaluateWithMinimalJacobians(input, weightedResidual, ambient, minimal)) {{
          H += J.transpose() * J;
          static const bool reported = [] {{
            std::fprintf(stderr, "{FAST_LANDMARK_LHS_MARKER}\\n");
            return true;
          }}();
          (void)reported;
          continue;
        }}
      }}
    }}
    double** parametersRaw = new double*[pars.size()];''')


def build(out, evidence, parallel_evaluate=False, landmark_lhs=False):
    if out == evidence or any(p.exists() or p.is_relative_to(OVERLAY) for p in (out,evidence)):
        raise ValueError('use fresh separate directories outside the active native overlay')
    base = OVERLAY/'build'
    original = OVERLAY/'src/okvis_ros'/CERES/'src'
    installed = OVERLAY/'install/lib/okvis_ros/okvis_node'
    flags_file = base/CERES/'CMakeFiles/okvis_ceres.dir/flags.make'
    object_file = flags_file.parent/'src/Map.cpp.o'
    dep_file = object_file.with_suffix('.o.d')
    link_file = base/'CMakeFiles/okvis_node.dir/link.txt'
    baseline = {p:digest(p) for p in (installed,base/'okvis_node',base/LIBRARY,flags_file,object_file,
                                     dep_file,link_file,*(original/k for k in FROZEN_SOURCES))}
    if parallel_evaluate and landmark_lhs:
        raise ValueError('parallel covariance evaluation and landmark LHS are separate probes')
    if landmark_lhs:
        includes = original.parent/'include/okvis/ceres'
        for name, expected in PINNED_REPROJECTION.items():
            path = includes/name
            if digest(path) != expected:
                raise ValueError(f'landmark Jacobian contract changed in {name}')
            baseline[path] = expected
    if (any(baseline[p] != BASELINE_HASH for p in (installed,base/'okvis_node'))
            or any(baseline[original/k] != v for k,v in FROZEN_SOURCES.items())):
        raise ValueError('not the current paired native build and pinned sources')
    before_archive = members(base/LIBRARY)
    if (baseline[object_file] != before_archive['Map.cpp.o']
            or not all(str(original/k) in dep_file.read_text() for k in FROZEN_SOURCES)):
        raise ValueError('current Map object is not the one in the linked archive')
    flags = [arg for line in flags_file.read_text().splitlines()
             if line.startswith(('CXX_DEFINES = ', 'CXX_INCLUDES = ', 'CXX_FLAGS = '))
             for arg in shlex.split(line.split(' = ',1)[1])]
    link = shlex.split(link_file.read_text())
    if link.count(str(LIBRARY)) < 1 or link[link.index('-o')+1] != 'okvis_node':
        raise ValueError('unexpected CMake link layout')

    out.mkdir(parents=True)
    evidence.mkdir(parents=True)
    cpp, archive, candidate, relinked = (out/p for p in ('Map.cpp',LIBRARY.name,'okvis_node','baseline_relink'))
    map_source = (original/cpp.name).read_text()
    map_patched = patch_landmark_lhs(map_source) if landmark_lhs else map_source
    cpp.write_text(map_patched)
    shutil.copy2(original/'stage2_marginal_covariance.hpp',out)
    source = (original/HEADER).read_text()
    patched = patch_header(source)
    if parallel_evaluate:
        patched = patch_parallel_evaluate(patched)
    (out/HEADER).write_text(patched)
    (evidence/'candidate.patch').write_text(''.join(difflib.unified_diff(
        source.splitlines(keepends=True),patched.splitlines(keepends=True),f'a/{HEADER}',f'b/{HEADER}'))
        + ''.join(difflib.unified_diff(map_source.splitlines(keepends=True),
                                       map_patched.splitlines(keepends=True), 'a/Map.cpp', 'b/Map.cpp')))
    obj = out/object_file.name
    original_link = link.copy()
    original_link[link.index('-o')+1] = str(relinked)
    candidate_link = [str(archive) if arg==str(LIBRARY) else arg for arg in link]
    candidate_link[link.index('-o')+1] = str(candidate)
    commands = [original_link, [link[0],*flags,'-c',str(cpp),'-o',str(obj)],
                ['ar','r',str(archive),str(obj)], ['ranlib',str(archive)],candidate_link]
    (evidence/'commands.json').write_text(json.dumps(commands,indent=2)+'\n')
    shutil.copy2(base/LIBRARY,archive)
    with (evidence/'build.log').open('x') as log:
        for idx, cmd in enumerate(commands):
            subprocess.run(cmd,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
            if idx == 0 and digest(relinked) != BASELINE_HASH:
                raise ValueError('current CMake link command does not reproduce the installed binary')
    changed = [k for k,h in members(archive).items() if before_archive.get(k) != h]
    if changed != ['Map.cpp.o'] or any(digest(p)!=h for p,h in baseline.items()):
        raise ValueError('unexpected archive changes or active baseline mutation')
    if digest(candidate) == BASELINE_HASH or MARKER.encode() not in candidate.read_bytes():
        raise ValueError('candidate does not contain the expected active code')
    info = dict(passed=True,candidate=str(candidate),candidate_sha256=digest(candidate),
                baseline_preserved_sha256=BASELINE_HASH,baseline_relink_sha256=digest(relinked),
                only_replaced_archive_members=changed,base_paths={str(p):h for p,h in baseline.items()},
                environment={MODE_ENV:'1','STAGE2_SQUARE_ROOT_COVARIANCE':'1','STAGE2_SQRT_BACKWARD_RANK':'1'},
                note='isolated candidate build only, no sensor or pose replay')
    if parallel_evaluate:
        if PARALLEL_EVAL_MARKER.encode() not in candidate.read_bytes():
            raise ValueError('parallel-evaluate marker is missing from the isolated build')
        info['parallel_evaluate'] = dict(default_threads=1, allowed_thread_counts=[1,2,4],
                                         threads_env=PARALLEL_EVAL_ENV, timing_env=EVAL_TIMING_ENV,
                                         timing_default=False)
    if landmark_lhs:
        if FAST_LANDMARK_LHS_MARKER.encode() not in candidate.read_bytes():
            raise ValueError('landmark LHS marker is missing from the isolated build')
        info['landmark_lhs'] = dict(default=False, enabled_by=f'{FAST_LANDMARK_LHS_ENV}=1',
                                   marker=FAST_LANDMARK_LHS_MARKER,
                                   scope='point-only Jacobian in the landmark quality postpass')
    (evidence/'summary.json').write_text(json.dumps(info,indent=2)+'\n')
    return info


if __name__=='__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('build',type=Path)
    p.add_argument('evidence',type=Path)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--parallel-evaluate', action='store_true',
                   help='build isolated full-state QR Jacobian evaluation thread-count A/B')
    mode.add_argument('--fast-landmark-lhs', action='store_true',
                      help='build isolated point-only landmark-quality Hessian A/B')
    a = p.parse_args()
    print(json.dumps(build(a.build.resolve(),a.evidence.resolve(),a.parallel_evaluate,
                           a.fast_landmark_lhs),indent=2))
