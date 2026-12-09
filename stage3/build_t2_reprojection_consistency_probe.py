"""Relink a frozen stage 2 estimator with an isolated reprojection consistency candidate."""

import argparse
from concurrent.futures import ThreadPoolExecutor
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
NATIVE_SHA = 'ef877ba7b2326ae3f80c5ffbb55509f3ea8b3a4c67ed5214736715b93b41efa2'
FRONTEND = Path('okvis/okvis_frontend')
FRONTEND_ARCHIVE = FRONTEND / 'libokvis_frontend.a'
CERES_HEADERS = Path('okvis/okvis_ceres/include/okvis/ceres')
IMPLEMENTATION = CERES_HEADERS / 'implementation/ReprojectionError.hpp'
FRONTEND_UNITS = ('ProbabilisticStereoTriangulator.cpp', 'VioKeyframeWindowMatchingAlgorithm.cpp')


def digest(data):
    return sha256(data.read_bytes()).hexdigest()


def exactly_replace(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f'original anchor changed: {old[:80]!r}')
    return source.replace(old, new)


def reprojection_candidate(before):
    start = before.index('  // calculate the reprojection error')
    stop = before.index('  // calculate jacobians, if required', start)
    after = before[:start] + r'''  // A trial must use a residual and derivative from the same projection.
  // In-image/masked/behind status differs from mathematical singularity.
  const auto fail = [&] {
    std::fill_n(residuals, 2, 0.);
    constexpr int ambient[3] = {7,4,7}, minimal[3] = {6,3,6};
    for (int i=0;i<3;++i) {
      if (jacobians && jacobians[i]) std::fill_n(jacobians[i],2*ambient[i],0.);
      if (jacobiansMinimal && jacobiansMinimal[i]) std::fill_n(jacobiansMinimal[i],2*minimal[i],0.);
    }
    return false;
  };
  if (!hp_C.allFinite() || std::abs(hp_C[2]) < 1.e-12) return fail();

  // Use a positive homogeneous chart and carry its chain-rule sign back.
  // The PinholeCamera homogeneous overload performs the sign change on
  // coordinates alone, so its returned J would otherwise be wrong for w<0.
  const double sign = hp_C[3] < 0. ? -1. : 1.;
  const Eigen::Vector4d chart = sign * hp_C;
  measurement_t kp = measurement_t::Constant(std::numeric_limits<double>::quiet_NaN());
  Eigen::Matrix<double, 2, 4> Jh_weighted;
  using Status = decltype(cameraGeometry_->projectHomogeneous(chart, &kp));
  if (jacobians != nullptr) {
    Eigen::Matrix<double, 2, 4> Jh = Eigen::Matrix<double, 2, 4>::Zero();
    const auto status = cameraGeometry_->projectHomogeneous(chart, &kp, &Jh);
    if (status == Status::Invalid || !kp.allFinite() || !Jh.allFinite()) return fail();
    Jh_weighted = sign * squareRootInformation_ * Jh;
    if (!Jh_weighted.allFinite()) return fail();
  } else {
    const auto status = cameraGeometry_->projectHomogeneous(chart, &kp);
    if (status == Status::Invalid || !kp.allFinite()) return fail();
  }
  const measurement_t weighted_error = squareRootInformation_ * (measurement_ - kp);
  if (!weighted_error.allFinite()) return fail();
  residuals[0] = weighted_error[0];
  residuals[1] = weighted_error[1];

''' + before[stop:]
    after = exactly_replace(after, '#include <memory>', '#include <algorithm>\n#include <limits>\n#include <memory>')
    if after.count('      if (!valid) ') != 3:
        raise ValueError('unexpected original depth validity Jacobian gates')
    for text in ('J0_minimal', 'J1', 'J2_minimal'):
        after = exactly_replace(after, f'      if (!valid) {text}.setZero();\n', '')
    return after


def triangulator_candidate(source):
    calls = (
        'reprojectionErrorA.EvaluateWithMinimalJacobians(parametersA, residualA.data(), jacobiansA, jacobiansA_min)',
        'reprojectionErrorB.EvaluateWithMinimalJacobians(parametersB, residualB.data(), jacobiansB, jacobiansB_min)',
    )
    for call, expected in zip(calls, (1,2)):
        if source.count(f'  {call};') != expected:
            raise ValueError('triangulator evaluation call count changed')
        source = source.replace(f'  {call};', f'''  if (!{call}) {{
    outCanBeInitialized = false;
    return;
  }}''')
    return source


REGRESSION = r'''#include <cmath>
#include <iostream>
#include <memory>
#include <okvis/cameras/EquidistantDistortion.hpp>
#include <okvis/cameras/PinholeCamera.hpp>
#include <okvis/ceres/ReprojectionError.hpp>

using Camera = okvis::cameras::PinholeCamera<okvis::cameras::EquidistantDistortion>;

int main() {
  auto camera = std::make_shared<Camera>(640,480,350.,350.,320.,240.,
      okvis::cameras::EquidistantDistortion(-0.02,0.01,0.,0.));
  okvis::ceres::ReprojectionError<Camera> factor(camera,0,Eigen::Vector2d(301.,211.),
                                                Eigen::Matrix2d::Identity());
  double pose[7]={0,0,0,0,0,0,1}, extr[7]={0,0,0,0,0,0,1};
  int errors=0;
  auto check=[&](const char* name, double x, double y, double z, double w,
                 bool valid, bool expectedOffImage=false) {
    double hp[4]={x,y,z,w};
    const double* parameters[3]={pose,hp,extr};
    double residual[2]{}, plus[2]{}, minus[2]{}, ambient[14]{}, minimal[12]{};
    double* jac[3]={ambient,nullptr,nullptr}, *minjac[3]={minimal,nullptr,nullptr};
    auto camera_status=camera->projectHomogeneous(Eigen::Vector4d(x,y,z,w),&projected);
    const bool ok=factor.EvaluateWithMinimalJacobians(parameters,residual,jac,minjac);
    bool pass=ok==valid;
    if (expectedOffImage) pass=pass && camera_status==okvis::cameras::CameraBase::ProjectionStatus::OutsideImage;
    constexpr double h=1.e-7;
    double fd=0.;
    if (ok && valid) {
      pose[0]=h;
      pass=factor.Evaluate(parameters,plus,nullptr) && pass;
      pose[0]=-h;
      pass=factor.Evaluate(parameters,minus,nullptr) && pass;
      pose[0]=0.;
      fd=(plus[0]-minus[0])/(2*h);
      pass=pass && std::isfinite(fd) && std::abs(fd-minimal[0]) < 2.e-5*std::max(1.,std::abs(fd));
    }
    if (!valid && !ok) pass=pass && residual[0]==0. && residual[1]==0. && ambient[0]==0. && minimal[0]==0.;
    std::cout << name << " " << (pass?"PASS":"FAIL") << " evaluate_ok=" << ok
              << " jacobian=" << minimal[0] << " finite_difference=" << fd << '\n';
    errors+=!pass;
  };
  check("ordinary",.05,.02,1.,1.,true);
  check("near_10cm",.02,.01,.10,1.,true);
  check("negative_homogeneous_chart",-.05,-.02,-1.,-1.,true);
  check("outside_image",5.,.02,1.,1.,true,true);
  check("singularity",.02,.01,0.,1.,false);
  return errors ? 1 : 0;
}
'''.replace('    auto camera_status=', '    Eigen::Vector2d projected;\n    auto camera_status=')


def obj_symbols(archive):
    return subprocess.check_output(['nm','-C','-A','--defined-only',str(archive)],text=True)


def archive_member_hash(path, member):
    return sha256(subprocess.check_output(['ar','p',str(path),member])).hexdigest()


def build(out,evidence):
    begin=time.monotonic()
    original=OVERLAY/'build'
    original_root=OVERLAY/'src/okvis_ros'
    installed=OVERLAY/'install/lib/okvis_ros/okvis_node'
    baseline_archive=original/FRONTEND_ARCHIVE
    baseline_paths=(installed, original/'okvis_node', baseline_archive,
                    original_root/IMPLEMENTATION, *(original_root/FRONTEND/'src'/m for m in FRONTEND_UNITS))
    baseline_hashes={str(p):digest(p) for p in baseline_paths}
    if baseline_hashes[str(installed)] != NATIVE_SHA or baseline_hashes[str(original/'okvis_node')] != NATIVE_SHA:
        raise ValueError('not the frozen baseline')
    flags_source=original/FRONTEND/'CMakeFiles/okvis_frontend.dir/flags.make'
    flags=dict(line.split(' = ',1) for line in flags_source.read_text().splitlines()
               if line.startswith(('CXX_DEFINES = ', 'CXX_INCLUDES = ', 'CXX_FLAGS = ')))
    if set(flags) != {'CXX_DEFINES','CXX_INCLUDES','CXX_FLAGS'}:
        raise ValueError('unsupported native frontend compiler flags')
    comparator='>::EvaluateWithMinimalJacobians('
    objects=set()
    for line in obj_symbols(baseline_archive).splitlines():
        if 'ReprojectionError<' in line and comparator in line:
            objects.add(line.split(':')[1])
    for other in original.glob('okvis/*/*.a'):
        if other!=baseline_archive and any('ReprojectionError<' in line and comparator in line
                                           for line in obj_symbols(other).splitlines()):
            raise ValueError(f'additional native reprojection instance in {other}')
    if objects != {s+'.o' for s in FRONTEND_UNITS}:
        raise ValueError(f'unexpected reprojection instantiation set: {objects}')
    link_template=shlex.split((original/'CMakeFiles/okvis_node.dir/link.txt').read_text())
    if str(FRONTEND_ARCHIVE) not in link_template or '-o' not in link_template:
        raise ValueError('original frontend archive missing from link command')

    out.mkdir(parents=True)
    evidence.mkdir(parents=True)
    inc=out/'include'
    header=inc/'okvis/ceres/implementation/ReprojectionError.hpp'
    header.parent.mkdir(parents=True)
    shutil.copy2(original_root/CERES_HEADERS/'ReprojectionError.hpp',inc/'okvis/ceres')
    before=(original_root/IMPLEMENTATION).read_text()
    after=reprojection_candidate(before)
    header.write_text(after)
    src=out/'src'
    src.mkdir()
    filename=FRONTEND_UNITS[0]
    tri_before=(original_root/FRONTEND/'src'/filename).read_text()
    tri_after=triangulator_candidate(tri_before)
    (src/filename).write_text(tri_after)
    shutil.copy2(original_root/FRONTEND/'src'/FRONTEND_UNITS[1],src)
    (evidence/'candidate.patch').write_text(''.join(
        ''.join(difflib.unified_diff(a.splitlines(keepends=True),b.splitlines(keepends=True),
                                    'a/'+str(p),'b/'+str(p)))
        for a,b,p in ((before,after,IMPLEMENTATION),(tri_before,tri_after,FRONTEND/'src'/filename))))
    test_source=evidence/'regression.cpp'
    test_source.write_text(REGRESSION)
    tools_flags=[p for group in flags.values() for p in shlex.split(group)]
    archive=out/'libokvis_frontend.a'
    executable=out/'okvis_node'
    cc=link_template[0]
    jobs={}
    for name in FRONTEND_UNITS:
        jobs[name]=[cc,'-I'+str(inc),*tools_flags,'-c',str(src/name),'-o',str(out/(name+'.o'))]
    link=[str(archive) if x==str(FRONTEND_ARCHIVE) else x for x in link_template]
    link[link.index('-o')+1]=str(executable)
    archive_ops=[['ar','r',str(archive),*(str(out/(m+'.o')) for m in FRONTEND_UNITS)],
                 ['ranlib',str(archive)],link]
    dependency_names=('libceres.a','libspqr','libcholmod','libglog','libgflags','libopenblas',
                      'libmetis','libamd','libcamd','libcolamd','libccolamd','libsuitesparseconfig',
                      'libtbb','liblapack','libblas')
    libraries=[x for x in link_template if any('/'+name in x for name in dependency_names)]
    regression_flags=[f for f in tools_flags if f not in ('-O3','-DNDEBUG')]
    regression_libs=[str(original/'okvis/okvis_ceres/libokvis_ceres.a'),
                     str(original/'okvis/okvis_kinematics/libokvis_kinematics.a'),
                     str(original/'okvis/okvis_cv/libokvis_cv.a'),*libraries,'-lopencv_core','-pthread']
    for mode in ('baseline','candidate'):
        jobs[f'regression-{mode}']=[cc,*(['-I'+str(inc)] if mode=='candidate' else []),
                                    *regression_flags,'-O1',str(test_source),*regression_libs,
                                    '-o',str(out/f'regression-{mode}')]
    metadata=dict(baseline_binary_sha256=NATIVE_SHA, baseline_hashes=baseline_hashes,
                  commands=jobs, archive_operations=archive_ops, changed_objects=sorted(objects))
    (evidence/'build.json').write_text(json.dumps(metadata,indent=2)+'\n')

    def compile_one(item):
        name,command=item
        with (evidence/(name+'.build.log')).open('x') as log:
            subprocess.run(command,cwd=original,stdout=log,stderr=subprocess.STDOUT,check=True)
    with ThreadPoolExecutor(max_workers=2) as pool:
        list(pool.map(compile_one,jobs.items()))
    shutil.copy2(baseline_archive,archive)
    with (evidence/'link.log').open('x') as log:
        for command in archive_ops:
            subprocess.run(command,cwd=original,stdout=log,stderr=subprocess.STDOUT,check=True)
    for mode,expected in (('baseline',1),('candidate',0)):
        binary=out/f'regression-{mode}'
        result=subprocess.run([str(binary)],text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        (evidence/f'regression-{mode}.log').write_text(result.stdout)
        if result.returncode!=expected:
            raise RuntimeError(f'{mode} FD regression expected {expected} but returned {result.returncode}')
    members=subprocess.check_output(['ar','t',str(archive)],text=True).splitlines()
    changed={m for m in members if archive_member_hash(archive,m)!=archive_member_hash(baseline_archive,m)}
    if changed!=objects or any(digest(Path(p))!=d for p,d in baseline_hashes.items()):
        raise RuntimeError('unexpected changes outside the isolated frontend candidate members')
    candidate_hash=digest(executable)
    (out/'candidate.sha256').write_text(candidate_hash+'\n')
    (evidence/'candidate.sha256').write_text(candidate_hash+'\n')
    (evidence/'summary.json').write_text(json.dumps(dict(
        passed=True,candidate=str(executable),candidate_sha256=candidate_hash,baseline_preserved_sha256=NATIVE_SHA,
        baseline_source_and_archive_preserved=True,only_replaced_archive_members=sorted(changed),
        regression_baseline_expected_failure=True,regression_candidate_passed=True,elapsed_s=time.monotonic()-begin,
    ),indent=2)+'\n')
    print(executable,flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    parser.add_argument('evidence',type=Path)
    args=parser.parse_args()
    out,evidence=args.out.resolve(),args.evidence.resolve()
    if out==evidence or out.exists() or evidence.exists() or any(p.is_relative_to(OVERLAY) for p in (out,evidence)):
        parser.error('use fresh distinct build/evidence directories outside the active overlay')
    build(out,evidence)


if __name__=='__main__':
    main()
