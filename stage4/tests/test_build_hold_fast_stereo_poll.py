from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from build_hold_fast_stereo_poll import patch_source


FROZEN_SPAN = '''#include <string_view>
        tickTimer_ = this->create_wall_timer(16667us, std::bind(&sf::ROS2GraphicalSimulationApp::Tick, app_.get()));
        tickTimer_.reset();
    rclcpp::TimerBase::SharedPtr tickTimer_;
'''


def test_patch_only_adds_opt_in_poll_and_preserves_render_timer():
    candidate = patch_source(FROZEN_SPAN)
    assert 'auto renderPeriod = 16667us;' in candidate
    assert candidate.count('std::bind(&sf::ROS2GraphicalSimulationApp::Tick, app_.get())') == 1
    assert 'create_wall_timer(renderPeriod' in candidate
    assert candidate.count('camera->PollAsyncReadback();') == 1
    assert 'camera->HasAsyncReadbackPending()' in candidate
    assert 'SDL_GL_GetCurrentContext() != context' in candidate
    assert 'if (const char* raw = std::getenv("STAGE4_STEREO_POLL_HZ"))' in candidate
    assert candidate.index('stereoPollTimer_.reset()') < candidate.index('tickTimer_.reset()')


def test_render_rate_is_opt_in_and_changes_only_the_full_render_callback():
    candidate = patch_source(FROZEN_SPAN)
    assert 'if (const char* raw = std::getenv("STAGE4_RENDER_TICK_HZ"))' in candidate
    assert 'rate < 40 || rate > 60' in candidate
    assert 'STAGE4_RENDER_TICK_HZ=%ld' in candidate
    assert 'std::chrono::nanoseconds(1000000000L / rate)' in candidate  # independent poll timer
    assert 'SetRealtimeFactor' not in candidate


@pytest.mark.parametrize('source', [
    FROZEN_SPAN.replace('tickTimer_.reset();', 'something_else();'),
    FROZEN_SPAN + FROZEN_SPAN,
    patch_source(FROZEN_SPAN),
])
def test_refuses_to_apply_on_build_boundary_drift(source):
    with pytest.raises(ValueError, match='locked simulator boundary changed'):
        patch_source(source)


def test_paced_poll_is_opt_in_and_set_before_startup():
    source = FROZEN_SPAN + '        app_->Startup();\n'
    assert 'SetRealtimeFactor' not in patch_source(source)
    result = patch_source(source, paced=True)
    assert result.count('SetRealtimeFactor(pace)') == 1
    assert result.index('SetRealtimeFactor') < result.index('app_->Startup()')
    assert 'STAGE4_SIM_WALL_PACE=%.3f' in result
    assert 'camera->PollAsyncReadback();' in result
    with pytest.raises(ValueError, match='constructor boundary'):
        patch_source(FROZEN_SPAN, paced=True)
