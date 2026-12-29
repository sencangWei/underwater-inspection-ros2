#!/usr/bin/env python3
"""Build an isolated SVIn2 binary with Echo/Omniscan3D native sonar factors.

The binary is built from the verified acceptance source tree plus the
optimized build objects. Rebuild Map and its consumers with a shared
residual index layout, leaving the acceptance tree unchanged.
"""

import hashlib
import json
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE.parent))
import sonar_hardware
from live_opti_acoustic_cloud import fan_directions


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def geometry_header():
    layout = sonar_hardware.layout_for('echo_omniscan3d')
    arrays = []
    specs = [layout.fls, *layout.omniscan]
    names = ['echo', 'omni_port', 'omni_stbd']
    flip = sonar_hardware.FLIP.as_matrix()
    for name, spec in zip(names, specs):
        local = fan_directions(spec.beams, spec.horizontal_fov)
        # Stage3 body frame is FRD (FLIP of Stonefish FLU), matching sonar_mount().
        rot = flip @ Rotation.from_euler('xyz', spec.rpy).as_matrix()
        body = local @ rot.T
        arm = sonar_hardware.FLIP.apply(np.asarray(spec.xyz, dtype=float))
        arrays.append(f'inline constexpr double {name}_arm[3] = {{{arm[0]}, {arm[1]}, {arm[2]}}};')
        rows = ',\n  '.join(
            '{' + ', '.join(f'{float(v):.12g}' for v in row) + '}' for row in body)
        arrays.append(f'inline constexpr double {name}_dirs[{spec.beams}][3] = {{\n  {rows}\n}};')
    return '#pragma once\nnamespace b0sonar {\n' + '\n'.join(arrays) + '\n}  // namespace b0sonar\n'


def flags(path):
    opts = {}
    for line in Path(path).read_text().splitlines():
        if line.startswith('CXX_') and ' = ' in line:
            key, value = line.split(' = ', 1)
            opts[key] = shlex.split(value)
    return opts


def prepare_map_header(ceres, out):
    # Some acceptance trees have the fast index in Map.hpp only. Preserve
    # the implementation in Map.cpp, including its residual iteration order.
    header = Path('okvis/ceres/Map.hpp')
    text = (ceres / 'include' / header).read_text()
    source = (ceres / 'src/Map.cpp').read_text()
    legacy = 'std::unordered_multimap<uint64_t, ResidualBlockSpec>'
    indexed = 'std::unordered_map<uint64_t, std::unordered_map<::ceres::ResidualBlockId, ResidualBlockSpec> >'
    if 'id2ResidualBlock_Multimap_.equal_range(' in source:
        text = text.replace(indexed + ' Id2ResidualBlock_Multimap;',
                            legacy + ' Id2ResidualBlock_Multimap;')
    local = out / 'include' / header
    local.parent.mkdir(parents=True, exist_ok=True)
    local.write_text(text)
    return local


def compile_cpp(cpp, obj, flags_path, out, defs=()):
    opts = flags(flags_path)
    extra = [out / 'include', ROOT / '.local/sched-deps/root/usr/include',
             ROOT / '.local/stage3-humble/root/usr/include',
             ROOT / '.local/stage3-humble/root/usr/include/pcl-1.12',
             ROOT / 'install/include/b0_msgs']
    ros_inc = ROOT / '.local/stage3-humble/root/opt/ros/humble/include'
    if ros_inc.is_dir():
        for d in sorted(ros_inc.iterdir()):
            if d.is_dir() and (d / d.name).is_dir():
                extra.append(d)
    extra_flags = []
    for d in extra:
        extra_flags.extend(['-I', str(d)])
    cmd = ['/usr/bin/c++', *opts['CXX_DEFINES'], *defs, *extra_flags, *opts['CXX_INCLUDES'],
           *opts['CXX_FLAGS'], '-iquote', str(out), '-iquote', str(HERE),
           '-iquote', str(ROOT / '.local/stage2-svin2-acceptance/src/okvis_ros/okvis/okvis_ceres/src'),
           '-c', str(cpp), '-o', str(obj)]
    subprocess.run(cmd, check=True)


def patch_subscriber(source):
    sub = source.read_text()
    destructor = 'Subscriber::~Subscriber() { imgTransport_.release(); }'
    assert sub.count(destructor) == 1
    sub = sub.replace(destructor, '''namespace {
rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr b0_echo_sub;
rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr b0_omni_port_sub;
rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr b0_omni_stbd_sub;
rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr b0_echo_sonar_sub;
rclcpp::Subscription<b0_msgs::msg::SonarScan>::SharedPtr b0_echo_scan_sub;
}
Subscriber::~Subscriber() {
  b0_echo_sub.reset();
  b0_omni_port_sub.reset();
  b0_omni_stbd_sub.reset();
  b0_echo_sonar_sub.reset();
  b0_echo_scan_sub.reset();
  imgTransport_.release();
}''')
    marker = '  if (!node_->has_parameter("synchronized_compressed_images")) {'
    assert sub.count(marker) == 1
    insert = '''  // B0 native Echo + Omniscan3D sonar factors (opt-in via B0_NATIVE_SONAR=1).
  // With B0_SVIN2_ECHO_SCAN=1 the Echo input is the canonical b0_msgs/SonarScan
  // topic instead of raw Stonefish Echo images; Omniscan remains raw for now.
  const bool b0_echo_scan_mode = b0sonar::echo_scan_enabled();
  if (b0sonar::enabled()) {
    if (!b0_echo_scan_mode) {
      b0_echo_sub = node_->create_subscription<sensor_msgs::msg::Image>(
          "/bluerov2/optical_acoustic_fls/image", rclcpp::SensorDataQoS(), b0sonar::receive_echo);
    }
    b0_omni_port_sub = node_->create_subscription<sensor_msgs::msg::Image>(
        "/bluerov2/omniscan3d/port/image", rclcpp::SensorDataQoS(), b0sonar::receive_omni_port);
    b0_omni_stbd_sub = node_->create_subscription<sensor_msgs::msg::Image>(
        "/bluerov2/omniscan3d/stbd/image", rclcpp::SensorDataQoS(), b0sonar::receive_omni_stbd);
  }
  // Restored legacy SVIn2 sonar-measurement factor path (opt-in via B0_SVIN2_ECHO_SONAR=1):
  // Echo beams are associated with initialized visual landmarks in SonarError.
  if (b0sonar::echo_sonar_enabled() && !b0_echo_scan_mode) {
    b0_echo_sonar_sub = node_->create_subscription<sensor_msgs::msg::Image>(
        "/bluerov2/optical_acoustic_fls/image", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Image::ConstSharedPtr msg) {
          b0sonar::feed_echo_sonar(msg, [this](double sec, uint32_t nsec, double range, double heading) {
            vioInterface_->addSonarMeasurement(okvis::Time(sec, nsec), range, heading);
          });
        });
  }
  if (b0_echo_scan_mode && (b0sonar::enabled() || b0sonar::echo_sonar_enabled())) {
    b0_echo_scan_sub = node_->create_subscription<b0_msgs::msg::SonarScan>(
        "/b0/sensors/sonar/echo/scan", rclcpp::QoS(10),
        [this](const b0_msgs::msg::SonarScan::ConstSharedPtr msg) {
          if (b0sonar::echo_sonar_enabled()) {
            b0sonar::feed_echo_sonar_scan(*msg, [this](double sec, uint32_t nsec, double range, double heading) {
              vioInterface_->addSonarMeasurement(okvis::Time(sec, nsec), range, heading);
            });
          }
          if (b0sonar::enabled()) {
            b0sonar::push_echo_scan(*msg);
          }
        });
  }
'''
    guarded = sub.replace('  if (vioParameters_.sensorList.isSonarUsed) {',
                          '  if (!b0sonar::echo_sonar_enabled() && vioParameters_.sensorList.isSonarUsed) {')
    assert guarded != sub
    return ('#include <b0_msgs/msg/sonar_scan.hpp>\n#include <sensor_msgs/msg/image.hpp>\n'
            '#include "sonar_queue.hpp"\n#include "sonar_echo_measure.hpp"\n'
            + guarded.replace(marker, insert + marker))


def patch_depth_gauge(est):
    # Once a pressure factor enters the prior, z is observable. Carry that
    # fact on the replacement gauge across gaps in pressure measurements.
    old = '''      if (std::dynamic_pointer_cast<ceres::PoseError>(
              residuals[r].errorInterfacePtr)) {  // re-fix legacy gauge, not the fixture'''
    new = '''      if (auto gauge = std::dynamic_pointer_cast<ceres::PoseError>(residuals[r].errorInterfacePtr)) {
        // Never turn a depth estimate into another independent depth observation.
        depthReferenced = gauge->information()(2, 2) == 0.0 ||
            std::any_of(residuals.begin(), residuals.end(), [](const auto& residual) {
              return dynamic_cast<const ceres::DepthError*>(residual.errorInterfacePtr.get()) != nullptr;
            });'''
    for before, after in [
            ('  bool reDoFixation = false;', '  bool reDoFixation = false;\n  bool depthReferenced = false;'),
            (old, new),
            ('    information(2, 2) = 1.0e14;', '    if (!depthReferenced) information(2, 2) = 1.0e14;')]:
        if est.count(before) != 1:
            raise ValueError('unexpected SVIn2 pose gauge source')
        est = est.replace(before, after)
    return est


def patch_estimator(source):
    est = patch_depth_gauge(source.read_text())
    factor_line = '    trace(factor ? "factor" : "add_failed");'
    assert est.count(factor_line) == 1
    est = est.replace(factor_line, factor_line + '''
    if (factor) {
      static long b0_echo_sonar_factors = 0;
      ++b0_echo_sonar_factors;
      if (std::getenv("B0_SVIN2_ECHO_SONAR") &&
          (b0_echo_sonar_factors == 1 || b0_echo_sonar_factors % 100 == 0)) {
        LOG(INFO) << "[STAGE2_SONAR_FACTOR] count=" << b0_echo_sonar_factors;
      }
    }''')
    marker = '  static const bool traceSonar = [] {'
    assert est.count(marker) == 1
    insert = '''  if (b0sonar::enabled()) {
    static b0sonar::SonarMap b0_sonar_map;
    b0_sonar_map.process(poseParameterBlock, mapPtr_.get(), multiFrame->timestamp().toNSec());
  }
'''
    est = est.replace(marker, insert + marker)
    speed_block = '''    if (fixturePinned && havePreviousState) {
      const auto zeroVelocity = std::make_shared<bench_fixture::VelocityError>();
      if (!mapPtr_->addResidualBlock(zeroVelocity, nullptr, speedAndBiasParameterBlock)) return false;
    }'''
    assert est.count(speed_block) == 1
    zupt_block = speed_block + '''
    if (!fixturePinned && havePreviousState && b0sonar::zuptEnabled()) {
      auto prevIt = statesMap_.rbegin();
      ++prevIt;
      if (prevIt != statesMap_.rend()) {
        const auto& prevState = prevIt->second;
        auto prevPoseBlock = std::static_pointer_cast<ceres::PoseParameterBlock>(
            mapPtr_->parameterBlockPtr(prevState.id));
        if (prevPoseBlock) {
          const auto prevPose = prevPoseBlock->estimate();
          if (b0sonar::stationaryWindow(imuMeasurements, prevState.timestamp,
                multiFrame->timestamp(), prevPose, T_WS, imuParametersVec_.at(0).g)) {
            auto zeroVelocity = std::make_shared<b0sonar::ZeroVelocityError>(b0sonar::zuptSigma());
            if (mapPtr_->addResidualBlock(zeroVelocity, nullptr, speedAndBiasParameterBlock)) {
              static long b0_zupt_factors = 0;
              ++b0_zupt_factors;
              if (b0_zupt_factors == 1 || b0_zupt_factors % 100 == 0) {
                LOG(INFO) << "[B0_ZUPT] frame_ns=" << multiFrame->timestamp().toNSec()
                          << " count=" << b0_zupt_factors
                          << " sigma_mps=" << b0sonar::zuptSigma();
              }
            }
          }
        }
      }
    }'''
    est = est.replace(speed_block, zupt_block, 1)
    return '#include "sonar_map.hpp"\n#include "zupt_factor.hpp"\n' + est


def patch_threaded(source):
    text = source.read_text()
    replacements = [
        ('}  // namespace\n#endif\n\n#ifdef USE_MOCK\n', '''}  // namespace
#endif

namespace {
std::mutex g_stage2_cov_mutex;
ThreadedKFVio::Stage2PoseCov g_stage2_pose_cov = ThreadedKFVio::Stage2PoseCov::Zero();
ThreadedKFVio::Stage2SpeedCov g_stage2_speed_cov = ThreadedKFVio::Stage2SpeedCov::Zero();
bool g_stage2_cov_valid = false;
double g_stage2_cov_ms = 0.;
}  // namespace

#ifdef USE_MOCK
'''),
        ('''      result.onlyPublishLandmarks = false;
      optimizationResults_.PushNonBlockingDroppingIfFull(result, 1);''', '''      result.onlyPublishLandmarks = false;
      {
        std::lock_guard<std::mutex> covLock(g_stage2_cov_mutex);
        result.stage2PoseCov = g_stage2_pose_cov;
        result.stage2SpeedCov = g_stage2_speed_cov;
        result.stage2CovValid = g_stage2_cov_valid;
        result.stage2CovMs = g_stage2_cov_ms;
      }
      optimizationResults_.PushNonBlockingDroppingIfFull(result, 1);'''),
        ('      if (stage2Quality_ && !parameters_.publishing.publishImuPropagatedState) {',
         '      if (stage2Quality_) {'),
        ('''        lastOptimizedStateTimestamp_ = frame_pairs->timestamp();

#ifndef USE_MOCK''', '''        lastOptimizedStateTimestamp_ = frame_pairs->timestamp();
        {
          std::lock_guard<std::mutex> covLock(g_stage2_cov_mutex);
          g_stage2_pose_cov = result.stage2PoseCov;
          g_stage2_speed_cov = result.stage2SpeedCov;
          g_stage2_cov_valid = result.stage2CovValid;
          g_stage2_cov_ms = result.stage2CovMs;
        }

#ifndef USE_MOCK'''),
    ]
    for old, new in replacements:
        assert text.count(old) == 1, old[:80]
        text = text.replace(old, new)
    return text


def patch_okvis_node(source):
    text = source.read_text()
    old = '''        parameters.publishing.velocitiesFrame != okvis::FrameName::Wc ||
        parameters.publishing.publishImuPropagatedState) {
      LOG(ERROR) << "Stage 2 marginal ABI requires fixed-frame world velocity, colocated IMU, optimized states";'''
    new = '''        parameters.publishing.velocitiesFrame != okvis::FrameName::Wc) {
      LOG(ERROR) << "Stage 2 marginal ABI requires fixed-frame world velocity and colocated IMU";'''
    assert text.count(old) == 1
    return text.replace(old, new)


def build():
    out = ROOT / '.local/okvis-echo-omni'
    out.mkdir(parents=True, exist_ok=True)
    accept = ROOT / '.local/stage2-svin2-acceptance'
    obuild = ROOT / '.local/okvis-optimized/build'
    if not (obuild / 'CMakeFiles/okvis_node.dir/link.txt').is_file():
        raise SystemExit('missing optimized SVIn2 build tree')
    ceres = accept / 'src/okvis_ros/okvis/okvis_ceres'
    map_header = prepare_map_header(ceres, out)
    (out / 'sonar_geometry.hpp').write_text(geometry_header())

    cpp = out / 'Subscriber.cpp'
    cpp.write_text(patch_subscriber(accept / 'src/okvis_ros/src/Subscriber.cpp'))
    compile_cpp(cpp, out / 'Subscriber.cpp.o',
                obuild / 'CMakeFiles/okvis_ros_lib.dir/flags.make', out, defs=('-DB0SONAR_ROS',))
    shutil.copyfile(obuild / 'libokvis_ros_lib.a', out / 'libokvis_ros_lib.a')
    subprocess.run(['ar', 'rs', str(out / 'libokvis_ros_lib.a'), str(out / 'Subscriber.cpp.o')], check=True)

    cpp = out / 'Estimator.cpp'
    cpp.write_text(patch_estimator(accept / 'src/okvis_ros/okvis/okvis_ceres/src/Estimator.cpp'))
    subprocess.run(['patch', '--batch', '-o', str(out / 'stage2_square_root_covariance.hpp'),
                    str(accept / 'src/okvis_ros/okvis/okvis_ceres/src/stage2_square_root_covariance.hpp')],
                   input=(ROOT / 'patches/okvis_dense_marginal_qr.patch').read_bytes(), check=True)
    ceres_flags = obuild / 'okvis/okvis_ceres/CMakeFiles/okvis_ceres.dir/flags.make'
    compile_cpp(ceres / 'src/Map.cpp', out / 'Map.cpp.o', ceres_flags, out)
    compile_cpp(cpp, out / 'Estimator.cpp.o', ceres_flags, out)
    shutil.copyfile(obuild / 'okvis/okvis_ceres/libokvis_ceres.a', out / 'libokvis_ceres.a')
    subprocess.run(['ar', 'rs', str(out / 'libokvis_ceres.a'),
                    str(out / 'Map.cpp.o'), str(out / 'Estimator.cpp.o')], check=True)

    cpp = out / 'ThreadedKFVio.cpp'
    cpp.write_text(patch_threaded(
        accept / 'src/okvis_ros/okvis/okvis_multisensor_processing/src/ThreadedKFVio.cpp'))
    compile_cpp(cpp, out / 'ThreadedKFVio.cpp.o',
                obuild / 'okvis/okvis_multisensor_processing/CMakeFiles/okvis_multisensor_processing.dir/flags.make', out)
    shutil.copyfile(obuild / 'okvis/okvis_multisensor_processing/libokvis_multisensor_processing.a',
                    out / 'libokvis_multisensor_processing.a')
    subprocess.run(['ar', 'rs', str(out / 'libokvis_multisensor_processing.a'),
                    str(out / 'ThreadedKFVio.cpp.o')], check=True)

    cpp = out / 'okvis_node.cpp'
    cpp.write_text(patch_okvis_node(accept / 'src/okvis_ros/src/okvis_node.cpp'))
    compile_cpp(cpp, out / 'okvis_node.cpp.o',
                obuild / 'CMakeFiles/okvis_node.dir/flags.make', out)

    link = (obuild / 'CMakeFiles/okvis_node.dir/link.txt').read_text().split()
    target = out / 'okvis_node'
    roots = [ROOT / '.local/stage3-humble/root', ROOT / '.local/sched-deps/root']

    def remap(token):
        if not token.startswith('/') or Path(token).exists():
            return token
        for root in roots:
            cand = root / token.lstrip('/')
            if cand.exists():
                return str(cand)
        path = Path(token)
        if path.name.endswith('.so'):
            stem = path.name[:-3]
            versions = sorted(p for p in path.parent.glob(stem + '.so.*')
                              if p.is_file() and not p.is_symlink())
            if versions:
                return str(versions[-1])
        return token

    mapped = []
    for token in link:
        if token == 'libokvis_ros_lib.a':
            mapped.append(str(out / 'libokvis_ros_lib.a'))
        elif token.endswith('okvis/okvis_ceres/libokvis_ceres.a'):
            mapped.append(str(out / 'libokvis_ceres.a'))
        elif token.endswith('libokvis_multisensor_processing.a'):
            mapped.append(str(out / 'libokvis_multisensor_processing.a'))
        elif token.endswith('okvis_node.cpp.o'):
            mapped.append(str(out / 'okvis_node.cpp.o'))
        elif token == 'okvis_node':
            mapped.append(str(target))
        else:
            mapped.append(remap(token))
    libdirs = ['-L', str(ROOT / '.local/stage3-humble/root/usr/lib/x86_64-linux-gnu'),
               '-L', str(ROOT / '.local/sched-deps/root/usr/lib/x86_64-linux-gnu'),
               '-L', str(ROOT / 'install/lib')]
    mapped = [mapped[0], *libdirs, *mapped[1:]]
    b0_msgs_libs = [
        ROOT / 'install/lib' / f'libb0_msgs__rosidl_{suffix}.so'
        for suffix in (
            'generator_c',
            'typesupport_fastrtps_c',
            'typesupport_introspection_c',
            'typesupport_c',
            'typesupport_fastrtps_cpp',
            'typesupport_introspection_cpp',
            'typesupport_cpp',
        )
    ]
    mapped += [str(p) for p in b0_msgs_libs]
    mapped += ['-Wl,-rpath,' + str(ROOT / '.local/stage2-svin2-acceptance/build'),
               '-Wl,-rpath,' + str(ROOT / '.local/stage3-humble/root/usr/lib/x86_64-linux-gnu'),
               '-Wl,-rpath,' + str(ROOT / 'install/lib')]
    subprocess.run(mapped, cwd=obuild, check=True)
    meta = dict(binary=str(target), sha256=sha(target),
                subscriber_sha256=sha(out / 'Subscriber.cpp'),
                map_header_sha256=sha(map_header),
                map_source_sha256=sha(ceres / 'src/Map.cpp'),
                estimator_sha256=sha(out / 'Estimator.cpp'),
                threaded_kfvio_sha256=sha(out / 'ThreadedKFVio.cpp'),
                okvis_node_sha256=sha(out / 'okvis_node.cpp'),
                geometry_sha256=sha(out / 'sonar_geometry.hpp'),
                base='acceptance source + optimized build objects + IMU propagation covariance snapshot')
    (out / 'build.json').write_text(json.dumps(meta, indent=2) + '\n')
    print(json.dumps(meta, indent=2))


if __name__ == '__main__':
    build()
