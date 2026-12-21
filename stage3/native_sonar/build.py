#!/usr/bin/env python3
"""Build an isolated SVIn2 binary with Echo/Omniscan3D native sonar factors.

The binary is built from the verified acceptance source tree plus the
optimized build objects, replacing only Subscriber.cpp.o (new sonar image
subscriptions) and Estimator.cpp.o (native sonar map-plane factors).  The
original source/build tree is not modified.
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


def compile_cpp(cpp, obj, flags_path, out, defs=()):
    opts = flags(flags_path)
    extra = [ROOT / '.local/sched-deps/root/usr/include',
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


def patch_estimator(source):
    est = source.read_text()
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
    return '#include "sonar_map.hpp"\n' + est.replace(marker, insert + marker)


def build():
    out = ROOT / '.local/okvis-echo-omni'
    out.mkdir(parents=True, exist_ok=True)
    accept = ROOT / '.local/stage2-svin2-acceptance'
    obuild = ROOT / '.local/okvis-optimized/build'
    if not (obuild / 'CMakeFiles/okvis_node.dir/link.txt').is_file():
        raise SystemExit('missing optimized SVIn2 build tree')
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
    compile_cpp(cpp, out / 'Estimator.cpp.o',
                obuild / 'okvis/okvis_ceres/CMakeFiles/okvis_ceres.dir/flags.make', out)
    shutil.copyfile(obuild / 'okvis/okvis_ceres/libokvis_ceres.a', out / 'libokvis_ceres.a')
    subprocess.run(['ar', 'rs', str(out / 'libokvis_ceres.a'), str(out / 'Estimator.cpp.o')], check=True)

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
                estimator_sha256=sha(out / 'Estimator.cpp'),
                geometry_sha256=sha(out / 'sonar_geometry.hpp'),
                base='acceptance source + optimized build objects')
    (out / 'build.json').write_text(json.dumps(meta, indent=2) + '\n')
    print(json.dumps(meta, indent=2))


if __name__ == '__main__':
    build()
