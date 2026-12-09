"""Materialize a reproducible isolated overlay, leaving original SVIn source/build untouched."""

import argparse
import hashlib
import json
from pathlib import Path
import shutil

from acoustic_overlay import apply_acoustic_native
from acoustic_tilt_overlay import apply_acoustic_tilt_retention


HERE = Path(__file__).resolve().parent


def put(path, token, new):
    contents=path.read_text()
    if contents.count(token)!=1:
        raise ValueError(f'expected one known insertion point in {path}: {token[:72]}')
    path.write_text(contents.replace(token,new,1))


def dynamic_first_state_priors(method):
    put(method, '    if (multiFrame->numKeypoints() > 10) {\n      LOG(INFO) << "Initialized!! As enough keypoints are found";',
        '''    if (dynamic || multiFrame->numKeypoints() > 10) {
      LOG(INFO) << (dynamic ? "Initialized from qualified external replay seed"
                            : "Initialized!! As enough keypoints are found");''')
    put(method, '    information(5, 5) = 1.0e8;\n    information(0, 0) = 1.0e8;',
        '''    information(5, 5) = 1.0e8;
    if (stage2_relative::dynamicReplaySeed()) {
      // The ordinary visual startup expects to observe tilt after admission.
      // The seeded replay can have no keypoints on its first frame; use a soft
      // 5-degree tilt prior from the external seed to constrain that first solve.
      constexpr double tiltSigma = 0.08726646259971647;
      information(3, 3) = information(4, 4) = 1.0 / (tiltSigma * tiltSigma);
    }
    information(0, 0) = 1.0e8;''')


def prepare(base, destination, deps, stream=False, dynamic_replay=False, dynamic_live=False, acoustic_native=False,
            acoustic_tilt_retention=False):
    if acoustic_tilt_retention and not acoustic_native:
        raise ValueError('acoustic tilt retention requires the acoustic native replay build')
    if acoustic_native and not dynamic_live:
        raise ValueError('acoustic native replay requires the isolated live seed build')
    if dynamic_live and not dynamic_replay:
        raise ValueError('live startup overlay requires the isolated seed build')
    if dynamic_replay and not stream:
        raise ValueError('dynamic replay overlay needs isolated stream build')
    destination.mkdir(parents=True,exist_ok=False)
    source=destination/'src'
    shutil.copytree(base,source,ignore=shutil.ignore_patterns('.git'))
    okvis=source/'okvis_ros/okvis'
    ceres=okvis/'okvis_ceres'
    processing=okvis/'okvis_multisensor_processing'
    files=(ceres/'include/okvis/Estimator.hpp',ceres/'src/Estimator.cpp',
           processing/'src/ThreadedKFVio.cpp',okvis/'CMakeLists.txt')
    vio_header = processing/'include/okvis/ThreadedKFVio.hpp'
    ros_node = source/'okvis_ros/src/okvis_node.cpp'
    subscriber = source/'okvis_ros/src/Subscriber.cpp'
    provenance_files = files + ((vio_header, ros_node) if stream else ()) + ((subscriber,) if acoustic_native else ())
    originals={str(path.relative_to(source)):hashlib.sha256(path.read_bytes()).hexdigest() for path in provenance_files}
    for name in ('RelativeHorizontalError.hpp','RelativeReplayConfig.hpp'):
        shutil.copyfile(HERE/name,ceres/'include/okvis/ceres'/name)
    decl,method,loop,cmake=files
    put(decl,'#include <okvis/ceres/ReprojectionError.hpp>',
        '#include <okvis/ceres/ReprojectionError.hpp>\n#include <okvis/ceres/RelativeReplayConfig.hpp>')
    put(decl,'  int addSonar(const SonarParameters& sonarParameters);',
        '''  int addSonar(const SonarParameters& sonarParameters);
  std::function<void()> stage2RelativeHorizontal(const stage2_relative::Measurement& measurement,
                                                 std::uint64_t frameNs, bool enabled);''')
    put(method,'#include <iterator>', '#include <iterator>\n#include <iomanip>\n#include <sstream>\n'
        '#include <okvis/ceres/RelativeHorizontalError.hpp>')
    insert='// Constructor if a ceres map is already available.'
    put(method,insert,(HERE/'estimator_method.inc').read_text()+'\n'+insert)
    insert='  TimerSwitchable optimizationTimer("3.1 optimization", true);'
    put(loop,insert,'''  const stage2_relative::Replay relativeReplay;
  std::size_t nextRelativeMeasurement = 0;
'''+insert)
    insert='      estimator_.optimize(parameters_.optimization.max_iterations, 2, false);'
    stream_drain = '''      if (relativeReplay.streaming) {
        for (const auto& pending : stage2RelativeStream_.drainReady(currentSourceNs)) {
          const auto& m = pending.measurement;
          const bool stale = pending.expiredAt(currentSourceNs);
          LOG(INFO) << "[STAGE2_RELATIVE_XY_STREAM_DRAIN] status=" << (stale ? "stale_in_queue" : "ready")
                    << " received_ns=" << pending.receivedNs << " ready_ns=" << pending.readyNs()
                    << " reference_ns=" << m.referenceNs << " moving_ns=" << m.movingNs
                    << " available_ns=" << m.availableNs << " frame_ns=" << currentSourceNs;
          if (stale) continue;
          auto post = estimator_.stage2RelativeHorizontal(m,currentSourceNs,relativeReplay.enabled);
          if (post) relativePost.push_back(std::move(post));
        }
      }
''' if stream else ''
    put(loop,insert,'''      std::vector<std::function<void()>> relativePost;
      const std::uint64_t currentSourceNs = frame_pairs->timestamp().toNSec();
      while (nextRelativeMeasurement < relativeReplay.measurements.size() &&
             relativeReplay.measurements[nextRelativeMeasurement].availableNs <= currentSourceNs) {
        const auto& measurement = relativeReplay.measurements[nextRelativeMeasurement++];
        auto post = estimator_.stage2RelativeHorizontal(measurement,currentSourceNs,relativeReplay.enabled);
        if (post) relativePost.push_back(std::move(post));
      }
'''+stream_drain+insert+'''
      for (const auto& post : relativePost) post();''')
    if stream:
        shutil.copyfile(HERE/'RelativeStreamIngress.hpp',ceres/'include/okvis/ceres/RelativeStreamIngress.hpp')
        put(vio_header,'class ThreadedKFVio : public VioInterface {\n public:',
            '''class ThreadedKFVio : public VioInterface {
 public:
  const char* addStage2RelativeStream(const std::string& line, std::uint64_t receiptNs,
                                     stage2_relative::Measurement& parsed) {
    return stage2RelativeStream_.push(line, receiptNs, parsed);
  }
''')
        put(vio_header,'#include <okvis/VioVisualizer.hpp>',
            '#include <okvis/VioVisualizer.hpp>\n#include <okvis/ceres/RelativeStreamIngress.hpp>')
        put(vio_header,'  std::mutex estimator_mutex_;',
            '  stage2_relative::StreamIngress stage2RelativeStream_;\n  std::mutex estimator_mutex_;')
        put(ros_node,'#include <std_srvs/srv/trigger.hpp>',
            '#include <std_srvs/srv/trigger.hpp>\n#include <std_msgs/msg/string.hpp>')
        put(ros_node,'  okvis::ThreadedKFVio okvis_estimator(parameters);',
            '''  bool stage2RelativeStreaming = false;
  try {
    stage2RelativeStreaming = okvis::stage2_relative::streamRequested();
    if (stage2RelativeStreaming) {
      const okvis::stage2_relative::Replay inputConfig;
      bool useSimTime = false;
      if (!node->get_parameter("use_sim_time", useSimTime) || !useSimTime) {
        LOG(ERROR) << "Stage 2 relative stream requires the replay source clock (use_sim_time)";
        return 1;
      }
    }
  } catch (const std::runtime_error& error) {
    LOG(ERROR) << error.what();
    return 1;
  }

  okvis::ThreadedKFVio okvis_estimator(parameters);
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr stage2RelativeSub;
  if (stage2RelativeStreaming) {
    stage2RelativeSub = node->create_subscription<std_msgs::msg::String>(
        "/stage2_acoustic/relative_xy", rclcpp::QoS(32).reliable().durability_volatile(),
        [&okvis_estimator, clock = node->get_clock()](std_msgs::msg::String::ConstSharedPtr msg) {
          const auto now = clock->ros_time_is_active() ? clock->now().nanoseconds() : 0;
          const auto receipt = now > 0 ? static_cast<std::uint64_t>(now) : std::uint64_t(0);
          okvis::stage2_relative::Measurement parsed{};
          const char* status = okvis_estimator.addStage2RelativeStream(msg->data, receipt, parsed);
          LOG(INFO) << "[STAGE2_RELATIVE_XY_STREAM_RX] status=" << status
                    << " received_ns=" << receipt << " reference_ns=" << parsed.referenceNs
                    << " moving_ns=" << parsed.movingNs << " available_ns=" << parsed.availableNs
                    << " source_first_ns=" << parsed.supportFirstNs << " source_last_ns=" << parsed.supportLastNs;
        });
    LOG(INFO) << "[STAGE2_RELATIVE_XY_STREAM_SUB] topic=/stage2_acoustic/relative_xy qos=reliable_volatile_32";
  }''')

    if dynamic_replay:
        name = 'DynamicReplaySeed.hpp'
        shutil.copyfile(HERE/name, ceres/'include/okvis/ceres'/name)
        for path in (method, loop, ros_node):
            path.write_text(f'#include <okvis/ceres/{name}>\n'+path.read_text())
        put(method, '    bool success0 = initPoseFromImu(imuMeasurements, T_WS);',
            '''    const auto& dynamic = stage2_relative::dynamicReplaySeed();
    if (dynamic && multiFrame->timestamp().toNSec() != dynamic->frameNs) return false;
    if (dynamic) T_WS = okvis::kinematics::Transformation(
        Eigen::Vector3d::Zero(), dynamic->worldFromBody());
    const bool success0 = dynamic || initPoseFromImu(imuMeasurements, T_WS);''')
        put(method, '    speedAndBias.setZero();\n    speedAndBias.segment<3>(6) = imuParametersVec_.at(0).a0;',
            '''    speedAndBias.setZero();
    if (dynamic) speedAndBias.head<3>() = dynamic->worldFromBody() * dynamic->velocityBody;
    speedAndBias.segment<3>(6) = imuParametersVec_.at(0).a0;''')
        dynamic_first_state_priors(method)
        put(loop, '  std::string_view lastStartupWait;',
            '''  std::string_view lastStartupWait;
  const auto& dynamic = stage2_relative::dynamicReplaySeed();
  bool dynamicStarted = false;''')
        put(loop, '    if (mode == startup::Mode::unconfirmed) {',
            '''    if (dynamic && !dynamicStarted && frame->timestamp().toNSec() != dynamic->frameNs) {
      if (frame->timestamp().toNSec() > dynamic->frameNs && lastStartupWait.empty()) {
        lastStartupWait = "dynamic_seed_frame_missed";
        LOG(WARNING) << "[STAGE2_STARTUP] not_ready reason=" << lastStartupWait;
      }
      continue;
    }
    if (!dynamic && mode == startup::Mode::unconfirmed) {''')
        put(loop, '        if (firstSupportedState) {\n          LOG(INFO)',
            '''        if (dynamic && !dynamicStarted) {
          dynamicStarted = true;
          LOG(INFO) << "[STAGE2_STARTUP] initialized_from_dynamic_replay"
                    << " reference_ns=" << dynamic->referenceNs
                    << " available_ns=" << dynamic->availableNs
                    << " frame_ns=" << frameTimestamp.toNSec()
                    << " seed_body_mps=" << dynamic->velocityBody.transpose();
        }
        if (firstSupportedState) {
          LOG(INFO)''')
        put(ros_node, '    stage2RelativeStreaming = okvis::stage2_relative::streamRequested();',
            '''    if (okvis::stage2_relative::dynamicReplaySeed()) {
      bool useSimTime = false;
      if (!node->get_parameter("use_sim_time", useSimTime) || !useSimTime) {
        LOG(ERROR) << "Stage 2 dynamic seed is an offline replay input";
        return 1;
      }
    }
    stage2RelativeStreaming = okvis::stage2_relative::streamRequested();''')

    if dynamic_live:
        name = 'DynamicLiveSeed.hpp'
        shutil.copyfile(HERE/name, ceres/'include/okvis/ceres'/name)
        put(decl, '#include <okvis/ceres/RelativeReplayConfig.hpp>',
            '#include <okvis/ceres/RelativeReplayConfig.hpp>\n#include <okvis/ceres/DynamicLiveSeed.hpp>')
        put(decl, '  int addSonar(const SonarParameters& sonarParameters);',
            '''  int addSonar(const SonarParameters& sonarParameters);
  // Set only under the state consumer's estimator mutex, before its first state.
  void stage2SetLiveSeed(const stage2_relative::DynamicReplaySeed& seed) { stage2LiveSeed_ = seed; }
 private:
  std::optional<stage2_relative::DynamicReplaySeed> stage2LiveSeed_;
 public:''')
        put(method, 'const auto& dynamic = stage2_relative::dynamicReplaySeed();',
            'const auto& dynamic = stage2LiveSeed_ ? stage2LiveSeed_ : stage2_relative::dynamicReplaySeed();')
        put(method, 'if (stage2_relative::dynamicReplaySeed()) {',
            'if (stage2LiveSeed_ || stage2_relative::dynamicReplaySeed()) {')
        put(vio_header, '  stage2_relative::StreamIngress stage2RelativeStream_;',
            '''  stage2_relative::DynamicLiveMailbox stage2LiveMailbox_;
  stage2_relative::StreamIngress stage2RelativeStream_;''')
        put(vio_header, '  const char* addStage2RelativeStream',
            '''  const char* addStage2LiveSeed(const std::string& wire, std::uint64_t receipt,
                                stage2_relative::DynamicReplaySeed& parsed) {
    return stage2LiveMailbox_.push(wire, receipt, parsed);
  }
  const char* addStage2RelativeStream''')
        put(loop, '  bool dynamicStarted = false;',
            '''  bool dynamicStarted = false;
  const bool liveStart = stage2_relative::dynamicLiveRequested();
  std::optional<double> liveDepthReference;''')
        put(loop, '    if (!dynamic && mode == startup::Mode::unconfirmed) {',
            '''    const auto live = liveStart && !dynamicStarted
        ? stage2LiveMailbox_.ready(frame->timestamp().toNSec()) : std::nullopt;
    if (liveStart && !dynamicStarted && !live) {
      if (lastStartupWait.empty()) {
        lastStartupWait = "dynamic_live_waiting_for_seed";
        LOG(WARNING) << "[STAGE2_STARTUP] not_ready reason=" << lastStartupWait;
      }
      continue;
    }
    if (!dynamic && !liveStart && mode == startup::Mode::unconfirmed) {''')
        put(loop, '      if (estimator_.addStates(frame, imuData, asKeyframe, sonarData, depthData,',
            '''      std::optional<double> proposedDepthReference;
      if (live && parameters_.sensorList.isDepthUsed) {
        // The moving trajectory starts at this camera frame, not at the
        // recorder's first pressure sample. Use only a causal fresh sample.
        // This fixture publishes at 10 Hz with 10 ms source-clock ticks.
        if (depthData.empty() || (frameTimestamp - depthData.back().timeStamp).toSec() > 0.12) {
          LOG(WARNING) << "[STAGE2_STARTUP] not_ready reason=dynamic_live_pressure_reference";
          addStateTimer.stop();
          continue;
        }
        const auto last = depthData.back();
        depthData.assign(1, last);
        proposedDepthReference = last.measurement.depth;
      }
      if (live) {
        auto seed = live->seed;
        okvis::Time anchor;
        anchor.fromNSec(seed.referenceNs);
        if (imuData.front().timeStamp > anchor || imuData.back().timeStamp < frameTimestamp) {
          LOG(WARNING) << "[STAGE2_STARTUP] not_ready reason=dynamic_live_imu_bracket";
          addStateTimer.stop();
          continue;
        }
        bool hasGap = false;
        for (auto it = std::next(imuData.begin()); it != imuData.end(); ++it) {
          const auto previous = std::prev(it)->timeStamp;
          if (it->timeStamp >= anchor && previous <= frameTimestamp &&
              (it->timeStamp - previous).toSec() > 0.06) {
            hasGap = true;
            break;
          }
        }
        okvis::kinematics::Transformation pose(Eigen::Vector3d::Zero(), seed.worldFromBody());
        okvis::SpeedAndBias speeds = okvis::SpeedAndBias::Zero();
        speeds.head<3>() = pose.C() * seed.velocityBody;
        speeds.tail<3>() = imu_params_.a0;
        // The mailbox enforces frame >= receipt >= evidence, except for a
        // bounded /clock lag, in which case frame >= publication as well.
        if (hasGap || (frameTimestamp > anchor &&
            ceres::ImuError::propagation(imuData, imu_params_, pose, speeds, anchor, frameTimestamp) <= 0)) {
          LOG(WARNING) << "[STAGE2_STARTUP] not_ready reason=dynamic_live_imu_propagation";
          addStateTimer.stop();
          continue;
        }
        seed.frameNs = frameTimestamp.toNSec();
        seed.velocityBody = pose.C().transpose() * speeds.head<3>();
        seed.gravityBody = pose.C().transpose() * Eigen::Vector3d(0., 0., -imu_params_.g);
        estimator_.stage2SetLiveSeed(seed);
      }
      if (estimator_.addStates(frame, imuData, asKeyframe, sonarData, depthData,''')
        put(loop, '                               depthData.empty() ? 0.0 : firstDepth_)) {',
            '''                               depthData.empty() ? 0.0 : proposedDepthReference.value_or(
                                   liveDepthReference.value_or(firstDepth_)))) {
        if (proposedDepthReference) {
          liveDepthReference = proposedDepthReference;
          LOG(INFO) << "[STAGE2_DYNAMIC_DEPTH_REFERENCE] frame_ns=" << frameTimestamp.toNSec()
                    << " pressure_ns=" << depthData.back().timeStamp.toNSec()
                    << " depth_m=" << *liveDepthReference;
        }''')
        put(loop, '        if (dynamic && !dynamicStarted) {',
            '''        if (live && !dynamicStarted) {
          dynamicStarted = true;
          LOG(INFO) << "[STAGE2_STARTUP] initialized_from_dynamic_live"
                    << " reference_ns=" << live->seed.referenceNs
                    << " available_ns=" << live->seed.availableNs
                    << " publish_ns=" << live->seed.frameNs
                    << " receipt_ns=" << live->receiptNs
                    << " frame_ns=" << frameTimestamp.toNSec();
        }
        if (dynamic && !dynamicStarted) {''')
        put(ros_node, '  bool stage2RelativeStreaming = false;',
            '  bool stage2RelativeStreaming = false;\n  bool dynamicLive = false;')
        put(ros_node, '    if (okvis::stage2_relative::dynamicReplaySeed()) {',
            '''    dynamicLive = okvis::stage2_relative::dynamicLiveRequested();
    if (dynamicLive || okvis::stage2_relative::dynamicReplaySeed()) {''')
        put(ros_node, '  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr stage2RelativeSub;',
            '''  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr dynamicSub;
  if (dynamicLive) {
    dynamicSub = node->create_subscription<std_msgs::msg::String>(
        "/stage2_startup/dynamic_seed", rclcpp::QoS(4).reliable().durability_volatile(),
        [&okvis_estimator, clock = node->get_clock()](std_msgs::msg::String::ConstSharedPtr msg) {
          const auto now = clock->ros_time_is_active() ? clock->now().nanoseconds() : 0;
          okvis::stage2_relative::DynamicReplaySeed parsed{};
          const auto receipt = now > 0 ? static_cast<std::uint64_t>(now) : std::uint64_t(0);
          const auto status = okvis_estimator.addStage2LiveSeed(msg->data, receipt, parsed);
          LOG(INFO) << "[STAGE2_DYNAMIC_LIVE_RX] status=" << status
                    << " reference_ns=" << parsed.referenceNs << " receipt_ns=" << receipt;
        });
  }
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr stage2RelativeSub;''')

    if acoustic_native:
        apply_acoustic_native(put, loop, ros_node, subscriber, ceres/'include/okvis/ceres')
    if acoustic_tilt_retention:
        apply_acoustic_tilt_retention(put, method, ros_node, ceres/'include/okvis/ceres')

    # Reuse exactly the same immutable third-party static libraries; do not rebuild or write them.
    # Otherwise the upstream configure would download and recompile Ceres/OpenGV.
    text=cmake.read_text()
    marker='if (${USE_SYSTEM_CERES})'
    stop=text.index('if (${BUILD_TESTS})',text.index(marker))
    text=text[:text.index(marker)]+'''# Stage 2 comparison: exact vendored dependencies from the proven Humble build.
include_directories(BEFORE "${STAGE2_REUSED_NATIVE_DEPS}/include")
add_library(ceres UNKNOWN IMPORTED)
set_property(TARGET ceres PROPERTY IMPORTED_LOCATION "${STAGE2_REUSED_NATIVE_DEPS}/lib/libceres.a")
set(CERES_LIBRARIES ceres ${SUITESPARSE_LIBRARIES} ${CXSPARSE_LIBRARIES} ${Eigen_LIBS} ${GLOG_LIBRARY} ${METIS_LIBRARY})
add_library(opengv STATIC IMPORTED)
set(OpenGV_LIBRARIES opengv)
set_property(TARGET opengv PROPERTY IMPORTED_LOCATION "${STAGE2_REUSED_NATIVE_DEPS}/lib/libopengv.a")

'''+text[stop:]
    cmake.write_text(text)
    # Upstream lists the standalone application in its export even when BUILD_APPS is off.
    put(cmake,'export(TARGETS\n        okvis_app_synchronous',
        'if(TARGET okvis_app_synchronous)\n'
        '  set(STAGE2_OPTIONAL_APP okvis_app_synchronous)\n'
        'endif()\n'
        'export(TARGETS\n        ${STAGE2_OPTIONAL_APP}')
    put(source/'okvis_ros/CMakeLists.txt','add_subdirectory(okvis)',
        'include_directories(BEFORE "${STAGE2_REUSED_NATIVE_DEPS}/include")\nadd_subdirectory(okvis)')
    libraries={name:hashlib.sha256((deps/'lib'/name).read_bytes()).hexdigest() for name in ('libceres.a','libopengv.a')}
    with (destination/'source-provenance.json').open('x') as handle:
        json.dump(dict(original_files_sha256=originals,reused_static_libraries_sha256=libraries,
                       relative_input_protocol='ros_stream_and_tsv' if stream else 'tsv',
                       dynamic_replay=dynamic_replay,dynamic_live=dynamic_live,
                       acoustic_native=acoustic_native,
                       **(dict(acoustic_tilt_retention=True,
                               overlay_estimator_sha256=hashlib.sha256(method.read_bytes()).hexdigest())
                          if acoustic_tilt_retention else {}),
                       overlay_threaded_kfvio_sha256=hashlib.sha256(loop.read_bytes()).hexdigest()),handle,indent=2)
        handle.write('\n')


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('base',type=Path)
    cli.add_argument('destination',type=Path)
    cli.add_argument('reused_deps',type=Path)
    cli.add_argument('--stream',action='store_true')
    cli.add_argument('--dynamic-replay',action='store_true')
    cli.add_argument('--dynamic-live',action='store_true')
    cli.add_argument('--acoustic-native',action='store_true')
    cli.add_argument('--acoustic-tilt-retention',action='store_true')
    args=cli.parse_args()
    prepare(args.base,args.destination,args.reused_deps,args.stream,args.dynamic_replay,args.dynamic_live,
            args.acoustic_native,args.acoustic_tilt_retention)
