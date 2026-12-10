"""Build an isolated wall-pace probe from the locked Stonefish 1.6 bridge."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import shlex
import subprocess

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / '.local/stage2-sample-clock'
BUILD = BASE / 'bridge-build/stonefish_ros2'
SOURCE = BASE / 'bridge-source/src/stonefish_simulator.cpp'
TARGET = 'CMakeFiles/stonefish_simulator.dir'
PACE_MARKER = 'STAGE4_SIM_WALL_PACE='
PATCH = '''        if (const char* raw = std::getenv("STAGE4_SIM_WALL_PACE"))
        {
            char* end = nullptr;
            const double pace = std::strtod(raw, &end);
            if (end == raw || *end != '\\0' || !(pace >= 0.5 && pace < 1.0))
                throw std::invalid_argument("expected Stage 4 time diagnostic pace in [0.5, 1)");
            app_->GetSimulationManager()->SetRealtimeFactor(pace);
            RCLCPP_INFO(get_logger(), "STAGE4_SIM_WALL_PACE=%.3f", pace);
        }
'''


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True, type=Path, help='new isolated build directory')
    args = parser.parse_args()
    out = args.out.resolve()
    source = SOURCE.read_text()
    marker = '        app_->Startup();'
    if source.count(marker) != 1 or PACE_MARKER in source:
        parser.error('locked simulator constructor boundary changed')
    output_source = out / 'stonefish_simulator.cpp'
    obj = out / 'stonefish_simulator.o'
    binary = out / 'stonefish_simulator'
    flags = {}
    for line in (BUILD / TARGET / 'flags.make').read_text().splitlines():
        if ' = ' in line and line.startswith('CXX_'):
            k, v = line.split(' = ', 1)
            flags[k] = shlex.split(v)
    link = shlex.split((BUILD / TARGET / 'link.txt').read_text())
    old_object = f'{TARGET}/src/stonefish_simulator.cpp.o'
    if link.count(old_object) != 1 or link[link.index('-o')+1] != 'stonefish_simulator':
        parser.error('locked simulator link boundary changed')
    link[link.index(old_object)] = str(obj)
    link[link.index('-o')+1] = str(binary)
    out.mkdir()
    output_source.write_text(source.replace(marker, PATCH+marker))
    compile_args = ['/usr/bin/c++', *flags['CXX_DEFINES'], *flags['CXX_INCLUDES'],
                    *flags['CXX_FLAGS'], '-c', str(output_source), '-o', str(obj)]
    with (out / 'build.log').open('x') as log:
        for cmd in (compile_args,link):
            log.write(shlex.join(cmd)+'\n')
            log.flush()
            subprocess.run(cmd,cwd=BUILD,stdout=log,stderr=subprocess.STDOUT,check=True)
    data = dict(binary=str(binary), binary_sha256=digest(binary),
                baseline_sha256=digest(BASE/'bridge-install/lib/stonefish_ros2/stonefish_simulator'),
                baseline_source_sha256=digest(SOURCE), probe_source_sha256=digest(output_source),
                scope='SetRealtimeFactor before startup only; not a realtime performance run')
    (out / 'build_provenance.json').write_text(json.dumps(data,indent=2)+'\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
