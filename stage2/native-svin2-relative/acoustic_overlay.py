"""Opt-in source-clock state scheduling. The native optimizer remains the state owner."""

from pathlib import Path
import shutil


def apply_acoustic_native(put, loop, ros_node, subscriber, include_dir):
    header = "AcousticNativeMode.hpp"
    shutil.copyfile(Path(__file__).with_name(header), include_dir / header)
    for source in (loop, ros_node, subscriber):
        source.write_text(f"#include <okvis/ceres/{header}>\n" + source.read_text())

    put(ros_node, '    stage2RelativeStreaming = okvis::stage2_relative::streamRequested();',
        '''    stage2RelativeStreaming = okvis::stage2_relative::streamRequested();
    if (okvis::stage2_relative::acousticNativeRequested()) {
      if (!dynamicLive || !stage2RelativeStreaming || !parameters.sensorList.isDepthUsed ||
          parameters.sensorList.isSonarUsed || parameters.publishing.publishImuPropagatedState ||
          parameters.optimization.numImuFrames < okvis::stage2_relative::acousticMinimumWindowStates) {
        LOG(ERROR) << "Acoustic native replay requires a live seed, relative ROS stream, pressure,"
                   << " no raw visual sonar association, optimized-state output, and at least "
                   << okvis::stage2_relative::acousticMinimumWindowStates << " retained IMU states";
        return 1;
      }
      // The file reader can retain the known rig layout. The backend and publisher
      // receive no configured camera state, and Subscriber skips all images.
      parameters.nCameraSystem = okvis::cameras::NCameraSystem();
      parameters.visualization.displayImages = false;
      parameters.visualization.publishDebugImages = false;
      LOG(INFO) << "[STAGE2_ACOUSTIC_NATIVE] state_source=imu state_period_ns="
                << okvis::stage2_relative::acousticStateStepNs
                << " retained_imu_states=" << parameters.optimization.numImuFrames
                << " camera_subscriptions=0 camera_state_blocks=0 diagnostic_only=1";
    }''')

    put(subscriber, '  if (synchronizedCompressedImages) {',
        '''  if (okvis::stage2_relative::acousticNativeRequested()) {
    // Deliberately create neither raw nor compressed camera subscriptions.
  } else if (synchronizedCompressedImages) {''')

    put(loop, '  assert(parameters_.nCameraSystem.numCameras() > 0);',
        '''  assert(parameters_.nCameraSystem.numCameras() > 0 || stage2_relative::acousticNativeRequested());''')
    put(loop, '  assert(cameraIndex < numCameras_);',
        '''  if (stage2_relative::acousticNativeRequested()) return false;
  assert(cameraIndex < numCameras_);''')
    put(loop, '  OKVIS_ASSERT_TRUE(Exception, images.size() == numCameras_,',
        '''  if (stage2_relative::acousticNativeRequested()) return false;
  OKVIS_ASSERT_TRUE(Exception, images.size() == numCameras_,''')

    put(loop, '  TimerSwitchable processImuTimer("0 processImuMeasurements", true);',
        '''  TimerSwitchable processImuTimer("0 processImuMeasurements", true);
  const bool acousticNative = stage2_relative::acousticNativeRequested();
  std::uint64_t lastAcousticTickNs = 0;''')
    put(loop, '    imuFrameSynchronizer_.gotImuData(data.timeStamp);',
        '''    imuFrameSynchronizer_.gotImuData(data.timeStamp);

    if (acousticNative) {
      const auto tick = data.timeStamp.toNSec();
      if (!lastAcousticTickNs || tick - lastAcousticTickNs >= stage2_relative::acousticStateStepNs) {
        lastAcousticTickNs = tick;
        // MultiFrame is the existing timestamp/ID handle for a state. Its camera
        // system is empty. No images, camera blocks, or keypoints are created.
        auto stateTick = std::make_shared<okvis::MultiFrame>(
            parameters_.nCameraSystem, data.timeStamp, okvis::IdProvider::instance().newId());
        // Never block this IMU thread on a consumer that needs future IMU data.
        if (keypointMeasurements_.PushNonBlockingDroppingIfFull(stateTick, 4))
          LOG(WARNING) << "[STAGE2_ACOUSTIC_TICK_DROP] source_ns=" << tick;
      }
    }''')

    put(loop, '  std::optional<double> liveDepthReference;',
        '''  std::optional<double> liveDepthReference;
  const bool acousticNative = stage2_relative::acousticNativeRequested();''')
    put(loop, '    // Depth data\n    okvis::DepthMeasurementDeque depthData;',
        '''    // Never preintegrate across an unsupported IMU gap in a camera-free state interval.
    if (acousticNative && dynamicStarted) {
      const auto start = lastAddedStateTimestamp_;
      const auto finish = frame->timestamp();
      bool gap = imuData.front().timeStamp > start || imuData.back().timeStamp < finish;
      for (auto it = std::next(imuData.begin()); !gap && it != imuData.end(); ++it) {
        const auto before = std::prev(it)->timeStamp;
        if (it->timeStamp > start && before < finish &&
            (it->timeStamp - before).toNSec() > stage2_relative::acousticImuMaxGapNs) gap = true;
      }
      if (gap) {
        if (lastStartupWait != "acoustic_imu_gap") {
          LOG(WARNING) << "[STAGE2_ACOUSTIC_IMU_GAP] state_ns=" << finish.toNSec()
                       << " previous_state_ns=" << start.toNSec();
          lastStartupWait = "acoustic_imu_gap";
        }
        continue;
      }
    }

    // Depth data
    okvis::DepthMeasurementDeque depthData;''')
    put(loop, '      frontend_.dataAssociationAndInitialization(estimator_, T_WS, parameters_, map_, frame, &asKeyframe);',
        '''      if (!acousticNative)
        frontend_.dataAssociationAndInitialization(estimator_, T_WS, parameters_, map_, frame, &asKeyframe);''')
    put(loop, '      if (traceVioStateEnabled()) {\n        const auto traceStart = okvis::Time::now();\n        traceVioState("associated",',
        '''      if (!acousticNative && traceVioStateEnabled()) {
        const auto traceStart = okvis::Time::now();
        traceVioState("associated",''')

    put(loop, '  const stage2_relative::Replay relativeReplay;',
        '''  const stage2_relative::Replay relativeReplay;
  const bool acousticNative = stage2_relative::acousticNativeRequested();
  std::uint64_t acousticLastAppliedSourceNs = 0;''')
    put(loop, '          if (post) relativePost.push_back(std::move(post));',
        '''          if (post) {
            if (acousticNative && relativeReplay.enabled) acousticLastAppliedSourceNs = m.movingNs;
            relativePost.push_back(std::move(post));
          }''')
    put(loop, '        lastOptimizedStateTimestamp_ = frame_pairs->timestamp();',
        '''        lastOptimizedStateTimestamp_ = frame_pairs->timestamp();
        if (acousticNative) {
          const auto age = acousticLastAppliedSourceNs
              ? currentSourceNs-acousticLastAppliedSourceNs : 0;
          const char* horizontal = !acousticLastAppliedSourceNs ? "inertial_until_acoustic"
              : (age <= stage2_relative::acousticCorrectionFreshNs ? "acoustic_recent" : "inertial_degraded");
          LOG(INFO) << "[STAGE2_ACOUSTIC_STATE] phase=optimized source=imu"
                    << " frame_ns=" << currentSourceNs
                    << " camera_frames=" << frame_pairs->numFrames()
                    << " acoustic_moving_ns=" << acousticLastAppliedSourceNs
                    << " acoustic_age_ns=" << age << " horizontal=" << horizontal;
        }''')
