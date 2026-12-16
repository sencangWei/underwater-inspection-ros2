"""Build an isolated Stonefish ROS bridge probe for faster stereo fence polling."""

import argparse
import json
from pathlib import Path
import shlex
import subprocess

from build_hold_paced_sim import PATCH, PACE_MARKER, BASE, BUILD, SOURCE, TARGET, digest


POLL_VARIABLE = 'STAGE4_STEREO_POLL_HZ'
RENDER_RATE_VARIABLE = 'STAGE4_RENDER_TICK_HZ'
HEADERS = '''#include <chrono>
#include <cstddef>
#include <stdexcept>
#include <SDL2/SDL_video.h>
#include <Stonefish/graphics/OpenGLContent.h>
#include <Stonefish/graphics/OpenGLPipeline.h>
#include <Stonefish/graphics/OpenGLRealCamera.h>
'''
RENDER_TIMER = '''        auto renderPeriod = 16667us;
        if (const char* raw = std::getenv("STAGE4_RENDER_TICK_HZ"))
        {
            char* end = nullptr;
            const long rate = std::strtol(raw, &end, 10);
            if (end == raw || *end != '\\0' || rate < 40 || rate > 60)
                throw std::invalid_argument("expected STAGE4_RENDER_TICK_HZ in [40, 60]");
            renderPeriod = std::chrono::microseconds((1000000L + rate / 2) / rate);
            RCLCPP_INFO(get_logger(), "STAGE4_RENDER_TICK_HZ=%ld", rate);
        }
        tickTimer_ = this->create_wall_timer(renderPeriod, std::bind(&sf::ROS2GraphicalSimulationApp::Tick, app_.get()));
'''
TIMER_SETUP = '''        if (const char* raw = std::getenv("STAGE4_STEREO_POLL_HZ"))
        {
            char* end = nullptr;
            const long rate = std::strtol(raw, &end, 10);
            if (end == raw || *end != '\\0' || rate < 60 || rate > 480)
                throw std::invalid_argument("expected STAGE4_STEREO_POLL_HZ in [60, 480]");
            const SDL_GLContext context = SDL_GL_GetCurrentContext();
            if (context == nullptr)
                throw std::runtime_error("stereo polling requires the existing render context");
            // The existing single-threaded executor runs both wall timers on
            // the GL owner thread. This only visits already submitted stereo PBOs.
            stereoPollTimer_ = this->create_wall_timer(
                std::chrono::nanoseconds(1000000000L / rate), [this, context] {
                    if (SDL_GL_GetCurrentContext() != context)
                        return;
                    auto* content = app_->GetGlPipeline()->GetContent();
                    for (std::size_t i = 0; i < content->GetViewsCount(); ++i)
                    {
                        auto* view = content->GetView(i);
                        if (view->GetType() != sf::ViewType::CAMERA)
                            continue;
                        auto* camera = static_cast<sf::OpenGLRealCamera*>(view);
                        if (!camera->GetStereoGroup().empty() && camera->HasAsyncReadbackPending())
                            camera->PollAsyncReadback();
                    }
                });
            RCLCPP_INFO(get_logger(), "STAGE4_STEREO_POLL_HZ=%ld", rate);
        }
'''


def patch_source(source, *, paced=False):
    if paced:
        marker = '        app_->Startup();'
        if source.count(marker) != 1 or PACE_MARKER in source:
            raise ValueError('locked simulator constructor boundary changed')
        source = source.replace(marker, PATCH + marker)
    original_timer = (
        '        tickTimer_ = this->create_wall_timer(16667us, '
        'std::bind(&sf::ROS2GraphicalSimulationApp::Tick, app_.get()));\n'
    )
    anchors = {
        '#include <string_view>\n': '#include <string_view>\n' + HEADERS,
        original_timer: RENDER_TIMER + TIMER_SETUP,
        '        tickTimer_.reset();': '        stereoPollTimer_.reset();\n        tickTimer_.reset();',
        '    rclcpp::TimerBase::SharedPtr tickTimer_;':
            '    rclcpp::TimerBase::SharedPtr tickTimer_;\n    rclcpp::TimerBase::SharedPtr stereoPollTimer_;',
    }
    if (POLL_VARIABLE in source or RENDER_RATE_VARIABLE in source
            or any(source.count(anchor) != 1 for anchor in anchors)):
        raise ValueError('locked simulator boundary changed')
    for old, new in anchors.items():
        source = source.replace(old, new)
    return source


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True, type=Path, help='new isolated build directory')
    parser.add_argument('--paced', action='store_true', help='enable simulation pace diagnostics')
    args = parser.parse_args()
    out = args.out.resolve()
    try:
        source = patch_source(SOURCE.read_text(), paced=args.paced)
    except ValueError as error:
        parser.error(str(error))
    output_source = out / 'stonefish_simulator.cpp'
    obj = out / 'stonefish_simulator.o'
    binary = out / 'stonefish_simulator'
    flags = {}
    for line in (BUILD / TARGET / 'flags.make').read_text().splitlines():
        if ' = ' in line and line.startswith('CXX_'):
            key, value = line.split(' = ', 1)
            flags[key] = shlex.split(value)
    link = shlex.split((BUILD / TARGET / 'link.txt').read_text())
    old_object = f'{TARGET}/src/stonefish_simulator.cpp.o'
    if link.count(old_object) != 1 or link[link.index('-o') + 1] != 'stonefish_simulator':
        parser.error('locked simulator link boundary changed')
    link[link.index(old_object)] = str(obj)
    link[link.index('-o') + 1] = str(binary)
    out.mkdir()
    output_source.write_text(source)
    compile_args = ['/usr/bin/c++', *flags['CXX_DEFINES'], *flags['CXX_INCLUDES'],
                    *flags['CXX_FLAGS'], '-c', str(output_source), '-o', str(obj)]
    with (out / 'build.log').open('x') as log:
        for command in (compile_args, link):
            log.write(shlex.join(command) + '\n')
            log.flush()
            subprocess.run(command, cwd=BUILD, stdout=log, stderr=subprocess.STDOUT, check=True)
    baseline = BASE / 'bridge-install/lib/stonefish_ros2/stonefish_simulator'
    data = dict(binary=str(binary), binary_sha256=digest(binary),
                baseline_sha256=digest(baseline),
                baseline_source_sha256=digest(SOURCE), probe_source_sha256=digest(output_source),
                scope=('optional extra polls and render callback cadence; fixed physics pace and sensor request rates'),
                runtime_env=POLL_VARIABLE, suggested_poll_hz=240,
                render_rate_env=RENDER_RATE_VARIABLE, default_render_period_us=16667)
    if args.paced:
        data.update(pace_env='STAGE4_SIM_WALL_PACE',
                    scope='optional stereo polling, render cadence and simulation wall pace')
    (out / 'build_provenance.json').write_text(json.dumps(data, indent=2) + '\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
