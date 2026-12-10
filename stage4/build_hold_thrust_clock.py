"""Relink the frozen Stonefish bridge with source-clock ThrusterState stamps."""

import argparse
import json
from pathlib import Path
import shlex
import subprocess

from build_hold_paced_sim import BASE, BUILD, digest


LIBRARY = 'libstonefish_ros2_interface.so'
TARGET = 'CMakeFiles/stonefish_ros2_interface.dir'
RELATIVE = 'src/stonefish_ros2/ROS2SimulationManager.cpp'
SOURCE = BASE / 'bridge-source' / RELATIVE
BASELINE = BASE / 'bridge-install/lib' / LIBRARY
MARKER = 'STAGE4_THRUSTER_STAMP=physics_sample_tick'


def patch_manager(text):
    anchor = ('            stonefish_ros2::msg::ThrusterState msg;\n'
              '            msg.header.stamp = nh_->get_clock()->now();')
    if text.count(anchor) != 1 or MARKER in text:
        raise ValueError('frozen ThrusterState publication site changed')
    revised = '''            stonefish_ros2::msg::ThrusterState msg;
            if(Stage2SampleClockEnabled())
            {
                // Actuator thrust was used for the step just completed. Scalar
                // samples acquired at the end of that step took their stamps
                // before SimulationManager incremented the physics time.
                const auto sampleNs = Stage2TickNanoseconds(GetSimulationTime(true) - timeStep);
                if(sampleNs <= 0)
                    continue;
                msg.header.stamp = rclcpp::Time(sampleNs, RCL_ROS_TIME);
                RCLCPP_INFO_ONCE(nh_->get_logger(), "STAGE4_THRUSTER_STAMP=physics_sample_tick");
            }
            else
                msg.header.stamp = nh_->get_clock()->now();'''
    return text.replace(anchor, revised)


def build(out):
    source = patch_manager(SOURCE.read_text())
    flags = {}
    for line in (BUILD / TARGET / 'flags.make').read_text().splitlines():
        if line.startswith('CXX_') and ' = ' in line:
            key, value = line.split(' = ', 1)
            flags[key] = shlex.split(value)
    link = shlex.split((BUILD / TARGET / 'link.txt').read_text())
    old_object = f'{TARGET}/{RELATIVE}.o'
    if link.count(old_object) != 1 or link[link.index('-o') + 1] != LIBRARY:
        raise ValueError('frozen bridge link boundary changed')
    out.mkdir()
    revised = out / SOURCE.name
    compiled = out / (SOURCE.stem + '.o')
    library = out / LIBRARY
    revised.write_text(source)
    link[link.index(old_object)] = str(compiled)
    link[link.index('-o') + 1] = str(library)
    compile_args = ['/usr/bin/c++', *flags['CXX_DEFINES'], *flags['CXX_INCLUDES'],
                    *flags['CXX_FLAGS'], '-c', str(revised), '-o', str(compiled)]
    with (out / 'build.log').open('x') as log:
        for command in (compile_args, link):
            log.write(shlex.join(command) + '\n')
            log.flush()
            subprocess.run(command, cwd=BUILD, stdout=log, stderr=subprocess.STDOUT, check=True)
    result = dict(library=str(library), library_sha256=digest(library),
                  baseline_library_sha256=digest(BASELINE), baseline_source_sha256=digest(SOURCE),
                  probe_source_sha256=digest(revised), runtime_marker=MARKER,
                  scope='ThrusterState source stamp only, no change to force or dynamics')
    (out / 'build_provenance.json').write_text(json.dumps(result, indent=2) + '\n')


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--out', type=Path, required=True)
    build(cli.parse_args().out.resolve())
