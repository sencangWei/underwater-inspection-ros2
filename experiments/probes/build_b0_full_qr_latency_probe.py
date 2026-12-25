"""Link read-only steady timing for the verified full-state QR estimator."""

import argparse
import difflib
import json
from pathlib import Path
import shlex
import shutil
import subprocess

from build_t2_acoustic_attribution_probe import LIBRARY as CERES_LIB
from build_t2_latency_probe import F_LIB, MP, MP_LIB, NATIVE_SHA, OVERLAY, UNIT, digest
from build_t2_reprojection_consistency_probe import archive_member_hash, exactly_replace


FULL_QR_SHA = '401a87cadadf82b3320e45469aa708fcfb1c188c7ed02d89507785aacac7959d'
FULL_QR_ARCHIVE_SHA = '66172733b8f4178e00db552e9ae1bea62f1fd98a86ad40c4b46d08cfce74e2bc'
SOURCE_SHA = '054599a8c8c7c5cb091b8953d2fdb36f3d220fa75ffdf158b582fb0e5d19a4f6'
MODE = 'STAGE2_B0_PIPE_LATENCY_TRACE'
STAGES = ('INGEST', 'PAIR', 'DETECT', 'MATCH', 'BACKEND', 'PUBLISH')


def instrument(source):
    def rep(old, new):
        nonlocal source
        source = exactly_replace(source, old, new)

    rep('#include <algorithm>\n', '#include <algorithm>\n#include <chrono>\n#include <cstdint>\n')
    rep('namespace okvis {\n', r'''namespace okvis {
namespace {
std::int64_t b0LatencyNs() {
  static const bool enabled = [] {
    const char* value = std::getenv("STAGE2_B0_PIPE_LATENCY_TRACE");
    return value && std::string_view(value) == "1";
  }();
  if (!enabled) return 0;
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}
''')
    rep('''  if (blocking_) {
    return cameraMeasurementsReceived_[cameraIndex]->PushBlockingIfFull(task, 1);
  } else {
    const bool droppedOldest =
        cameraMeasurementsReceived_[cameraIndex]->PushNonBlockingDroppingIfFull(task, max_camera_input_queue_size);
    if (droppedOldest) {''','''  const auto eyeEnqueueNs = b0LatencyNs();
  const auto traceEyeEnqueue = [&](bool inputLoss) {
    if (eyeEnqueueNs) LOG(INFO) << "[B0_PIPE_LATENCY_INGEST] frame_ns=" << stamp.toNSec()
                                << " camera=" << cameraIndex << " enqueue_steady_ns=" << eyeEnqueueNs
                                << " finished_steady_ns=" << b0LatencyNs() << " input_loss=" << inputLoss;
  };
  if (blocking_) {
    const bool pushed = cameraMeasurementsReceived_[cameraIndex]->PushBlockingIfFull(task, 1);
    traceEyeEnqueue(!pushed);
    return pushed;
  } else {
    const bool droppedOldest =
        cameraMeasurementsReceived_[cameraIndex]->PushNonBlockingDroppingIfFull(task, max_camera_input_queue_size);
    traceEyeEnqueue(droppedOldest);
    if (droppedOldest) {''')
    rep('''  bool inputLoss = false;
  // Keep the input callback non-blocking under load.''','''  const auto enqueueNs = b0LatencyNs();
  bool inputLoss = false;
  // Keep the input callback non-blocking under load.''')
    rep('''  return !inputLoss;
}''','''  if (enqueueNs) LOG(INFO) << "[B0_PIPE_LATENCY_PAIR] frame_ns=" << stamp.toNSec()
                           << " enqueue_steady_ns=" << enqueueNs
                           << " finished_steady_ns=" << b0LatencyNs()
                           << " input_loss=" << inputLoss;
  return !inputLoss;
}''')
    rep('''    frame = task.measurement;
    beforeDetectTimer.start();''','''    const auto dequeuedNs = b0LatencyNs();
    frame = task.measurement;
    beforeDetectTimer.start();''')
    rep('''    OKVIS_ASSERT_TRUE_DBG(
        Exception, imuDataBeginTime < imuDataEndTime, "imu data end time is smaller than begin time.");

    // wait until all relevant imu messages have arrived and check for termination request
    if (imuFrameSynchronizer_''','''    const auto beforeImuNs = b0LatencyNs();
    OKVIS_ASSERT_TRUE_DBG(
        Exception, imuDataBeginTime < imuDataEndTime, "imu data end time is smaller than begin time.");

    // wait until all relevant imu messages have arrived and check for termination request
    if (imuFrameSynchronizer_''')
    rep('''    OKVIS_ASSERT_TRUE_DBG(Exception,
                          imuDataEndTime < imuMeasurements_.back().timeStamp,
                          "Waiting for up to date imu data seems to have failed!");

    okvis::ImuMeasurementDeque imuData = getImuMeasurments(imuDataBeginTime, imuDataEndTime);

    // if imu_data is empty, either end_time > begin_time or
    // no measurements in timeframe, should not happen, as we waited for measurements''','''    const auto afterImuNs = b0LatencyNs();
    OKVIS_ASSERT_TRUE_DBG(Exception,
                          imuDataEndTime < imuMeasurements_.back().timeStamp,
                          "Waiting for up to date imu data seems to have failed!");

    okvis::ImuMeasurementDeque imuData = getImuMeasurments(imuDataBeginTime, imuDataEndTime);

    // if imu_data is empty, either end_time > begin_time or
    // no measurements in timeframe, should not happen, as we waited for measurements''')
    rep('''    frontend_.detectAndDescribe(frame->sensorId, multiFrame, T_WC, nullptr);
    detectTimer.stop();''','''    const auto detectStartNs = b0LatencyNs();
    frontend_.detectAndDescribe(frame->sensorId, multiFrame, T_WC, nullptr);
    const auto detectEndNs = b0LatencyNs();
    detectTimer.stop();''')
    rep('''    afterDetectTimer.stop();
    if (push) {''','''    afterDetectTimer.stop();
    const auto detectionReadyNs = b0LatencyNs();
    if (dequeuedNs) LOG(INFO) << "[B0_PIPE_LATENCY_DETECT] frame_ns=" << multiFrame->timestamp().toNSec()
                             << " camera=" << cameraIndex << " ready_for_match=" << push
                             << " dequeued_steady_ns=" << dequeuedNs
                             << " imu_wait_ns=" << afterImuNs - beforeImuNs
                             << " detect_ns=" << detectEndNs - detectStartNs
                             << " ready_steady_ns=" << detectionReadyNs;
    if (push) {''')
    rep('''    if (keypointMeasurements_.PopBlocking(&frame) == false) return;

    const auto mode''','''    if (keypointMeasurements_.PopBlocking(&frame) == false) return;
    const auto matchDequeuedNs = b0LatencyNs();
    std::int64_t matchStartNs = 0, associationStartNs = 0, associationEndNs = 0;

    const auto mode''')
    rep('''      waitForOptimizationTimer.stop();
      addStateTimer.start();''','''      waitForOptimizationTimer.stop();
      matchStartNs = b0LatencyNs();
      addStateTimer.start();''')
    rep('''      frontend_.dataAssociationAndInitialization(estimator_, T_WS, parameters_, map_, frame, &asKeyframe);
      matchingTimer.stop();''','''      associationStartNs = b0LatencyNs();
      frontend_.dataAssociationAndInitialization(estimator_, T_WS, parameters_, map_, frame, &asKeyframe);
      associationEndNs = b0LatencyNs();
      matchingTimer.stop();''')
    rep('''    // use queue size 1 to propagate a congestion to the _matchedFrames queue''','''    if (matchDequeuedNs) LOG(INFO) << "[B0_PIPE_LATENCY_MATCH] frame_ns=" << frame->timestamp().toNSec()
                                  << " dequeued_steady_ns=" << matchDequeuedNs
                                  << " prior_wait_and_prep_ns=" << matchStartNs - matchDequeuedNs
                                  << " state_insertion_ns=" << associationStartNs - matchStartNs
                                  << " association_ns=" << associationEndNs - associationStartNs
                                  << " ready_steady_ns=" << b0LatencyNs();
    // use queue size 1 to propagate a congestion to the _matchedFrames queue''')
    rep('''    if (matchedFrames_.PopBlocking(&frame_pairs) == false) return;
    OptimizationResults result;''','''    if (matchedFrames_.PopBlocking(&frame_pairs) == false) return;
    const auto backendDequeuedNs = b0LatencyNs();
    std::int64_t solveNs = 0, marginalNs = 0, keyframeNs = 0;
    OptimizationResults result;''')
    rep('''      estimator_.optimize(parameters_.optimization.max_iterations, 2, false);
      for (const auto& post : relativePost) post();''','''      const auto solveStartNs = b0LatencyNs();
      estimator_.optimize(parameters_.optimization.max_iterations, 2, false);
      solveNs = b0LatencyNs() - solveStartNs;
      for (const auto& post : relativePost) post();''')
    rep('''      marginalizationTimer.start();
      estimator_.applyMarginalizationStrategy(
          parameters_.optimization.numKeyframes, parameters_.optimization.numImuFrames, result.transferredLandmarks);
      marginalizationTimer.stop();''','''      marginalizationTimer.start();
      const auto marginalStartNs = b0LatencyNs();
      estimator_.applyMarginalizationStrategy(
          parameters_.optimization.numKeyframes, parameters_.optimization.numImuFrames, result.transferredLandmarks);
      marginalNs = b0LatencyNs() - marginalStartNs;
      marginalizationTimer.stop();''')
    rep('''        if (estimator_.isKeyframe(frame_pairs->id())) {
          // publish keyframe image, pose, and points''','''        const auto keyframeStartNs = b0LatencyNs();
        if (estimator_.isKeyframe(frame_pairs->id())) {
          // publish keyframe image, pose, and points''')
    rep('''        //*********** End Added by Sharmin *******//''','''        keyframeNs = b0LatencyNs() - keyframeStartNs;
        //*********** End Added by Sharmin *******//''')
    rep('''    optimizationResults_.Push(result);

    // adding further elements to visualization data''','''    const auto backendReadyNs = b0LatencyNs();
    optimizationResults_.Push(result);
    if (backendDequeuedNs) LOG(INFO) << "[B0_PIPE_LATENCY_BACKEND] frame_ns=" << frame_pairs->timestamp().toNSec()
                                    << " dequeued_steady_ns=" << backendDequeuedNs
                                    << " solve_ns=" << solveNs << " marginal_ns=" << marginalNs
                                    << " keyframe_export_ns=" << keyframeNs
                                    << " covariance_ms=" << result.stage2CovMs
                                    << " ready_steady_ns=" << backendReadyNs;

    // adding further elements to visualization data''')
    rep('''    if (optimizationResults_.PopBlocking(&result) == false) return;

    // call all user callbacks''','''    if (optimizationResults_.PopBlocking(&result) == false) return;
    const auto publishDequeuedNs = b0LatencyNs();

    // call all user callbacks''')
    rep('''    if (fullStateCallbackWithExtrinsics_ && !result.onlyPublishLandmarks)
      fullStateCallbackWithExtrinsics_(''','''    if (publishDequeuedNs && !result.onlyPublishLandmarks)
      LOG(INFO) << "[B0_PIPE_LATENCY_PUBLISH] frame_ns=" << result.stamp.toNSec()
                << " dequeued_steady_ns=" << publishDequeuedNs << " full_state_callback="
                << static_cast<bool>(fullStateCallback_) << " finished_steady_ns=" << b0LatencyNs();

    if (fullStateCallbackWithExtrinsics_ && !result.onlyPublishLandmarks)
      fullStateCallbackWithExtrinsics_(''')
    return source


def member_hashes(path):
    members = subprocess.check_output(['ar','t',str(path)],text=True).splitlines()
    if len(members)!=len(set(members)):
        raise ValueError(f'duplicate member in {path}')
    return {m:archive_member_hash(path,m) for m in members}


def build(qr_manifest, out, evidence):
    if (out == evidence or out.is_relative_to(evidence) or evidence.is_relative_to(out) or
            any(p.exists() or p.is_relative_to(OVERLAY) for p in (out,evidence))):
        raise ValueError('use fresh separate paths outside the active native overlay')
    base = OVERLAY/'build'
    original = OVERLAY/'src/okvis_ros'/MP/'src'/UNIT
    installed = OVERLAY/'install/lib/okvis_ros/okvis_node'
    info = json.loads(qr_manifest.read_text())
    qr_binary = Path(info['candidate']).resolve()
    qr_archive = qr_binary.parent/CERES_LIB.name
    flags_file = base/MP/'CMakeFiles/okvis_multisensor_processing.dir/flags.make'
    link_file = base/'CMakeFiles/okvis_node.dir/link.txt'
    protected = {p:digest(p) for p in (installed,base/'okvis_node',base/MP_LIB,base/CERES_LIB,base/F_LIB,
                                       original,qr_manifest,qr_binary,qr_archive,flags_file,link_file)}
    if (protected[installed]!=NATIVE_SHA or protected[base/'okvis_node']!=NATIVE_SHA or
            protected[original]!=SOURCE_SHA or protected[qr_binary]!=FULL_QR_SHA or
            protected[qr_archive]!=FULL_QR_ARCHIVE_SHA or not info.get('passed') or
            info.get('baseline_preserved_sha256')!=NATIVE_SHA or info.get('candidate_sha256')!=FULL_QR_SHA):
        raise ValueError('frozen native and verified full-state QR provenance mismatch')
    ceres,qr_ceres = (member_hashes(p) for p in (base/CERES_LIB,qr_archive))
    if ceres.keys()!=qr_ceres.keys() or {m for m in ceres if ceres[m]!=qr_ceres[m]}!={'Map.cpp.o'}:
        raise ValueError('unexpected change in QR Ceres archive')
    before_archive = member_hashes(base/MP_LIB)
    flags = [arg for line in flags_file.read_text().splitlines()
             if line.startswith(('CXX_DEFINES = ', 'CXX_INCLUDES = ', 'CXX_FLAGS = '))
             for arg in shlex.split(line.split(' = ',1)[1])]
    link = shlex.split(link_file.read_text())
    if not all(str(p) in link for p in (MP_LIB,CERES_LIB,F_LIB)) or link[link.index('-o')+1]!='okvis_node':
        raise ValueError('unexpected native CMake link layout')
    original_source = original.read_text()
    patched_source = instrument(original_source)
    out.mkdir(parents=True)
    evidence.mkdir(parents=True)
    cpp,obj,archive,binary,relinked = (out/p for p in (UNIT,UNIT+'.o',MP_LIB.name,'okvis_node','qr_relink'))
    cpp.write_text(patched_source)
    (evidence/'candidate.patch').write_text(''.join(difflib.unified_diff(
        original_source.splitlines(keepends=True),patched_source.splitlines(keepends=True),
        f'a/{UNIT}',f'b/{UNIT}')))
    qr_link = [str(qr_archive) if arg==str(CERES_LIB) else arg for arg in link]
    qr_link[link.index('-o')+1] = str(relinked)
    candidate_link = [str(archive) if arg==str(MP_LIB) else arg for arg in qr_link]
    candidate_link[link.index('-o')+1] = str(binary)
    commands = [qr_link,[link[0],*flags,'-c',str(cpp),'-o',str(obj)],
                ['ar','r',str(archive),str(obj)],['ranlib',str(archive)],candidate_link]
    shutil.copy2(base/MP_LIB,archive)
    (evidence/'commands.json').write_text(json.dumps(commands,indent=2)+'\n')
    with (evidence/'build.log').open('x') as log:
        for i,cmd in enumerate(commands):
            subprocess.run(cmd,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
            if i==0 and digest(relinked)!=FULL_QR_SHA:
                raise ValueError('current link inputs do not reproduce the verified QR executable')
    after_archive = member_hashes(archive)
    if (before_archive.keys()!=after_archive.keys() or
            {m for m in before_archive if before_archive[m]!=after_archive[m]}!={UNIT+'.o'} or
            any(digest(p)!=h for p,h in protected.items())):
        raise ValueError('unexpected archive change or inputs were modified')
    strings = binary.read_bytes()
    if not all(tag in strings for tag in (MODE.encode(),*(f'B0_PIPE_LATENCY_{s}'.encode() for s in STAGES))):
        raise ValueError('native timing markers missing')
    result = dict(passed=True,candidate=str(binary),candidate_sha256=digest(binary),
                  baseline_preserved_sha256=NATIVE_SHA,full_qr_parent_sha256=FULL_QR_SHA,
                  full_qr_relink_sha256=digest(relinked),only_replaced_archive_members=['Map.cpp.o',UNIT+'.o'],
                  base_paths={str(p):h for p,h in protected.items()},
                  environment={**info['environment'],MODE:'1'},
                  note='isolated estimator timing only; no replay or latency conclusion')
    (evidence/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('qr_manifest',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('evidence',type=Path)
    args = parser.parse_args()
    print(json.dumps(build(args.qr_manifest.resolve(),args.out.resolve(),args.evidence.resolve()),indent=2))
