from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from build_hold_offscreen_loading import MARKER, TEARDOWN_MARKER, patch_offscreen_teardown, patch_source


SOURCE = '''#include <cstdlib>
    SDL_Init(SDL_INIT_VIDEO | SDL_INIT_EVENTS | SDL_INIT_JOYSTICK);
    SDL_GL_SetAttribute(SDL_GL_SHARE_WITH_CURRENT_CONTEXT, 1);
    glLoadingContext_ = SDL_GL_CreateContext(window_);
    if(glLoadingContext_ == nullptr)
        cCritical("SDL2: %s", SDL_GetError());

    glMainContext_ = SDL_GL_CreateContext(window_);
    //Create loading thread
    GraphicalSimulationThreadData* data = new GraphicalSimulationThreadData{*this};
    loadingThread_ = SDL_CreateThread(GraphicalSimulationApp::RenderLoadingScreen, "loadingThread", data);
    int status = 0;
    SDL_WaitThread(loadingThread_, &status);
    SDL_GL_MakeCurrent(window_, glMainContext_);
    if(glLoadingContext_ != nullptr)
        SDL_GL_DeleteContext(glLoadingContext_);
'''


def test_patch_skips_only_second_offscreen_context_and_thread():
    revised = patch_source(SOURCE)
    assert 'std::getenv("SDL_VIDEODRIVER")' in revised
    assert 'SDL_INIT_VIDEO | SDL_INIT_EVENTS | (requestedOffscreen ? 0u : SDL_INIT_JOYSTICK)' in revised
    assert 'if(requestedOffscreen && !offscreen)' in revised
    assert 'SDL_GetCurrentVideoDriver()' in revised
    assert 'std::strcmp(videoDriver, "offscreen") == 0' in revised
    assert 'offscreen ? 0 : 1' in revised
    assert 'if(!offscreen)\n    {\n        glLoadingContext_' in revised
    assert 'if(!offscreen)\n    {\n        GraphicalSimulationThreadData* data' in revised
    assert 'if(loadingThread_ != nullptr)\n    {\n        int status' in revised
    assert revised.count(MARKER) == 1
    assert revised.count('glMainContext_ = SDL_GL_CreateContext(window_);') == 1
    assert revised.endswith('    if(glLoadingContext_ != nullptr)\n        SDL_GL_DeleteContext(glLoadingContext_);\n')


@pytest.mark.parametrize('source', ['', SOURCE * 2, patch_source(SOURCE)])
def test_patch_rejects_unexpected_native_boundary(source):
    with pytest.raises(ValueError, match='source boundary changed'):
        patch_source(source)


def test_teardown_releases_manager_before_pipeline_and_context():
    original = (SOURCE + '    \n    SDL_GL_DeleteContext(glMainContext_);')
    revised = patch_offscreen_teardown(patch_source(original))
    release = [revised.index(token) for token in
               ('SDL_GL_MakeCurrent(window_, glMainContext_) == 0', 'GetSimulationManager()->DestroyScenario()',
                'gui_.reset()', 'glPipeline_.reset()', 'console_ = std::make_unique<Console>()',
                'OpenGLPrinter::Destroy()', TEARDOWN_MARKER,
                'SDL_GL_DeleteContext(glMainContext_)')]
    assert release == sorted(release)
    assert 'std::strcmp(currentDriver, "offscreen") == 0' in revised
