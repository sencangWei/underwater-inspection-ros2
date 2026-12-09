"""Instrument one copied backend TU, linking the already verified reprojection archive."""
import argparse
import difflib
import hashlib
import json
from pathlib import Path
import shlex
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
OVERLAY = ROOT / '.local/stage2-svin2-acceptance'
MP = Path('okvis/okvis_multisensor_processing')
MP_LIB = MP/'libokvis_multisensor_processing.a'
F_LIB = Path('okvis/okvis_frontend/libokvis_frontend.a')
NATIVE_SHA = 'ef877ba7b2326ae3f80c5ffbb55509f3ea8b3a4c67ed5214736715b93b41efa2'
CANDIDATE_SHA = '3fb27dddf07c08d0a8d583b96c29795b6caf249f047c3aabadeca56b0ed234a1'
UNIT = 'ThreadedKFVio.cpp'


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def instrument(source):
    def rep(old,new):
        nonlocal source
        if source.count(old)!=1:
            raise ValueError(f'expected one anchor {old[:75]!r}')
        source=source.replace(old,new)
    rep('namespace {\n', r'''namespace {
using Stage2LatencyClock=std::chrono::steady_clock;
bool t2LatencyTrace() {
  const char* v=std::getenv("STAGE2_T2_LATENCY_TRACE");
  return v && v[0]=='1' && v[1]=='\0';
}
bool t2LatencySkipCovariance() {
  const char* v=std::getenv("STAGE2_T2_LATENCY_SKIP_COVARIANCE");
  return v && v[0]=='1' && v[1]=='\0';
}
double t2LatencyElapsed(Stage2LatencyClock::time_point t) {
  return std::chrono::duration<double,std::milli>(Stage2LatencyClock::now()-t).count();
}
''')
    rep('''    frontend_.detectAndDescribe(frame->sensorId, multiFrame, T_WC, nullptr);
    detectTimer.stop();''','''    const auto detectStarted=Stage2LatencyClock::now();
    frontend_.detectAndDescribe(frame->sensorId, multiFrame, T_WC, nullptr);
    const double detectMs=t2LatencyElapsed(detectStarted);
    detectTimer.stop();
    if (t2LatencyTrace()) LOG(INFO) << "[T2_LATENCY_DETECT] frame_ns=" << multiFrame->timestamp().toNSec()
                                    << " camera=" << cameraIndex << " detect_ms=" << detectMs;''')
    rep('''      frontend_.dataAssociationAndInitialization(estimator_, T_WS, parameters_, map_, frame, &asKeyframe);
      matchingTimer.stop();''','''      const auto matchStarted=Stage2LatencyClock::now();
      frontend_.dataAssociationAndInitialization(estimator_, T_WS, parameters_, map_, frame, &asKeyframe);
      const double matchMs=t2LatencyElapsed(matchStarted);
      matchingTimer.stop();''')
    rep('''      optimizationDone_ = false;
    }  // unlock estimator_mutex_''','''      optimizationDone_ = false;
      if (t2LatencyTrace()) LOG(INFO) << "[T2_LATENCY_MATCH] frame_ns=" << frame->timestamp().toNSec()
                                      << " match_ms=" << matchMs;
    }  // unlock estimator_mutex_''')
    rep('''    OptimizationResults result;
    {
      std::lock_guard<std::mutex> l(estimator_mutex_);
      optimizationTimer.start();''','''    OptimizationResults result;
    double solveMs=0., marginalMs=0.;
    const auto backendStarted=Stage2LatencyClock::now();
    {
      std::lock_guard<std::mutex> l(estimator_mutex_);
      optimizationTimer.start();''')
    rep('''      estimator_.optimize(parameters_.optimization.max_iterations, 2, false);
      for (const auto& post : relativePost) post();''','''      const auto solveStarted=Stage2LatencyClock::now();
      estimator_.optimize(parameters_.optimization.max_iterations, 2, false);
      solveMs=t2LatencyElapsed(solveStarted);
      for (const auto& post : relativePost) post();''')
    rep('''      estimator_.applyMarginalizationStrategy(
          parameters_.optimization.numKeyframes, parameters_.optimization.numImuFrames, result.transferredLandmarks);
      marginalizationTimer.stop();''','''      const auto marginalStarted=Stage2LatencyClock::now();
      estimator_.applyMarginalizationStrategy(
          parameters_.optimization.numKeyframes, parameters_.optimization.numImuFrames, result.transferredLandmarks);
      marginalMs=t2LatencyElapsed(marginalStarted);
      marginalizationTimer.stop();''')
    rep('''      if (stage2Quality_ && !parameters_.publishing.publishImuPropagatedState) {''','''      // This diagnostic omits compute only. Keep source-stamped callbacks and
      // emit the default invalid quality, never a reusable/stale covariance.
      if (stage2Quality_ && !parameters_.publishing.publishImuPropagatedState &&
          !t2LatencySkipCovariance()) {''')
    rep('''    optimizationResults_.Push(result);

    // adding further elements''','''    if (t2LatencyTrace()) LOG(INFO) << "[T2_LATENCY_BACKEND] frame_ns=" << frame_pairs->timestamp().toNSec()
                                    << " solve_ms=" << solveMs << " marginal_ms=" << marginalMs
                                    << " covariance_ms=" << result.stage2CovMs
                                    << " covariance_skipped=" << t2LatencySkipCovariance()
                                    << " backend_ms=" << t2LatencyElapsed(backendStarted);
    optimizationResults_.Push(result);

    // adding further elements''')
    return source


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('candidate_manifest',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('evidence',type=Path)
    args=p.parse_args()
    out,evidence=args.out.resolve(),args.evidence.resolve()
    if out.exists() or evidence.exists() or out==evidence or any(i.is_relative_to(OVERLAY) for i in (out,evidence)):
        p.error('use fresh isolated output paths')
    base=OVERLAY/'build'
    original=OVERLAY/'src/okvis_ros'/MP/'src'/UNIT
    installed=OVERLAY/'install/lib/okvis_ros/okvis_node'
    candidate=Path(json.loads(args.candidate_manifest.read_text())['candidate'])
    frontend=candidate.parent/F_LIB.name
    bases=[installed,base/'okvis_node',base/MP_LIB,original,frontend,candidate]
    hashes={str(f):digest(f) for f in bases}
    if digest(installed)!=NATIVE_SHA or digest(base/'okvis_node')!=NATIVE_SHA or digest(candidate)!=CANDIDATE_SHA:
        raise ValueError('not exact frozen baseline and reprojection candidate')
    out.mkdir(parents=True)
    evidence.mkdir(parents=True)
    cpp=out/UNIT
    before=original.read_text()
    after=instrument(before)
    cpp.write_text(after)
    (evidence/'candidate.patch').write_text(''.join(difflib.unified_diff(before.splitlines(keepends=True),
                            after.splitlines(keepends=True),'a/'+UNIT,'b/'+UNIT)))
    archive=out/MP_LIB.name
    obj=out/(UNIT+'.o')
    binary=out/'okvis_node'
    raw=(base/MP/'CMakeFiles/okvis_multisensor_processing.dir/flags.make').read_text().splitlines()
    flags=[arg for row in raw if row.startswith(('CXX_DEFINES = ','CXX_INCLUDES = ','CXX_FLAGS = '))
           for arg in shlex.split(row.split(' = ',1)[1])]
    link=shlex.split((base/'CMakeFiles/okvis_node.dir/link.txt').read_text())
    for a in (F_LIB,MP_LIB):
        if str(a) not in link:
            raise ValueError(f'missing original link archive: {a}')
    link=[str(archive) if a==str(MP_LIB) else str(frontend) if a==str(F_LIB) else a for a in link]
    link[link.index('-o')+1]=str(binary)
    commands=[[link[0],*flags,'-c',str(cpp),'-o',str(obj)], ['ar','r',str(archive),str(obj)],
              ['ranlib',str(archive)],link]
    shutil.copy2(base/MP_LIB,archive)
    (evidence/'build.json').write_text(json.dumps(dict(commands=commands, hashes=hashes),indent=2)+'\n')
    with (evidence/'build.log').open('x') as log:
        for cmd in commands: subprocess.run(cmd,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
    if any(digest(Path(path))!=h for path,h in hashes.items()):
        raise RuntimeError('immutable inputs changed')
    strings=subprocess.check_output(['strings',str(binary)])
    if not all(mark in strings for mark in (b'T2_LATENCY_DETECT',b'T2_LATENCY_BACKEND',b'STAGE2_T2_LATENCY_SKIP_COVARIANCE')):
        raise RuntimeError('instrumentation markers missing')
    (evidence/'summary.json').write_text(json.dumps(dict(passed=True,candidate=str(binary),
        candidate_sha256=digest(binary),baseline_preserved_sha256=NATIVE_SHA,reprojection_parent_sha256=CANDIDATE_SHA,
        change='copied backend TU instrumentation; optional covariance computation omitted offline only'),indent=2)+'\n')
    print(binary,flush=True)


if __name__=='__main__':
    main()
