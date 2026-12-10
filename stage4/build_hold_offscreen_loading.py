"""Relink the frozen core without the decorative SDL offscreen loading thread."""

import argparse
import json
from pathlib import Path
import shlex
import subprocess

from build_hold_stereo_timing_core import BASE, BASELINE, BUILD, TARGET, digest, replace_one


SOURCE = BASE / 'core-source/Library/src/core/GraphicalSimulationApp.cpp'
MARKER = 'STAGE4_OFFSCREEN_LOADING_THREAD=disabled'
TEARDOWN_MARKER = 'STAGE4_OFFSCREEN_TEARDOWN=gl_resources_released'


def patch_source(text):
    text = replace_one(text, '#include <cstdlib>', '#include <cstdlib>\n#include <cstring>')
    text = replace_one(text, '    SDL_Init(SDL_INIT_VIDEO | SDL_INIT_EVENTS | SDL_INIT_JOYSTICK);',
                       '''    const char* requestedDriver = std::getenv("SDL_VIDEODRIVER");
    const bool requestedOffscreen = requestedDriver != nullptr && std::strcmp(requestedDriver, "offscreen") == 0;
    // The isolated headless SDL may be compiled without joystick support.
    // Requesting that subsystem can undo successful video initialization.
    const Uint32 flags = SDL_INIT_VIDEO | SDL_INIT_EVENTS | (requestedOffscreen ? 0u : SDL_INIT_JOYSTICK);
    if(SDL_Init(flags) < 0 && requestedOffscreen)
        cCritical("SDL2 offscreen video initialization failed: %s", SDL_GetError());
    const char* videoDriver = SDL_GetCurrentVideoDriver();
    const bool offscreen = videoDriver != nullptr && std::strcmp(videoDriver, "offscreen") == 0;
    if(requestedOffscreen && !offscreen)
        cCritical("SDL2 offscreen video was requested but initialized backend is %s",
                  videoDriver != nullptr ? videoDriver : "none");''')
    text = replace_one(text, '    SDL_GL_SetAttribute(SDL_GL_SHARE_WITH_CURRENT_CONTEXT, 1);',
                       '    SDL_GL_SetAttribute(SDL_GL_SHARE_WITH_CURRENT_CONTEXT, offscreen ? 0 : 1);')
    text = replace_one(text, '''    glLoadingContext_ = SDL_GL_CreateContext(window_);
    if(glLoadingContext_ == nullptr)
        cCritical("SDL2: %s", SDL_GetError());''',
                       '''    // Offscreen EGL does not display the loading screen. Avoid a second
    // context competing with the scene loader on the same EGL surface.
    if(!offscreen)
    {
        glLoadingContext_ = SDL_GL_CreateContext(window_);
        if(glLoadingContext_ == nullptr)
            cCritical("SDL2: %s", SDL_GetError());
    }''')
    text = replace_one(text, '''    //Create loading thread
    GraphicalSimulationThreadData* data = new GraphicalSimulationThreadData{*this};
    loadingThread_ = SDL_CreateThread(GraphicalSimulationApp::RenderLoadingScreen, "loadingThread", data);''',
                       '''    //Create loading thread on displayed backends only.
    if(!offscreen)
    {
        GraphicalSimulationThreadData* data = new GraphicalSimulationThreadData{*this};
        loadingThread_ = SDL_CreateThread(GraphicalSimulationApp::RenderLoadingScreen, "loadingThread", data);
    }
    else
    {
        std::fprintf(stderr, "STAGE4_OFFSCREEN_LOADING_THREAD=disabled\\n");
        std::fflush(stderr);
    }''')
    return replace_one(text, '''    int status = 0;
    SDL_WaitThread(loadingThread_, &status);
    SDL_GL_MakeCurrent(window_, glMainContext_);''',
                       '''    if(loadingThread_ != nullptr)
    {
        int status = 0;
        SDL_WaitThread(loadingThread_, &status);
        loadingThread_ = nullptr;
    }
    SDL_GL_MakeCurrent(window_, glMainContext_);''')


def patch_offscreen_teardown(text):
    old = ('    if(glLoadingContext_ != nullptr)\n'
           '        SDL_GL_DeleteContext(glLoadingContext_);\n    \n'
           '    SDL_GL_DeleteContext(glMainContext_);')
    return replace_one(text, old, '''    const char* currentDriver = SDL_GetCurrentVideoDriver();
    if(currentDriver != nullptr && std::strcmp(currentDriver, "offscreen") == 0
       && glMainContext_ != nullptr && SDL_GL_MakeCurrent(window_, glMainContext_) == 0)
    {
        // The manager destroys sensor graphics and uses the pipeline content.
        // Destroy it first, then the GUI and pipeline, while EGL is still current.
        GetSimulationManager()->DestroyScenario();
        gui_.reset();
        glPipeline_.reset();
        // Shutdown diagnostics can still log, but must not own GL resources.
        console_ = std::make_unique<Console>();
        OpenGLPrinter::Destroy();
        std::fprintf(stderr, "STAGE4_OFFSCREEN_TEARDOWN=gl_resources_released\\n");
        std::fflush(stderr);
    }
    if(glLoadingContext_ != nullptr)
        SDL_GL_DeleteContext(glLoadingContext_);

    SDL_GL_DeleteContext(glMainContext_);''')


def build(out, *, orderly_teardown=False):
    source = patch_source(SOURCE.read_text())
    if orderly_teardown:
        source = patch_offscreen_teardown(source)
    flags = {}
    for line in (BUILD / TARGET / 'flags.make').read_text().splitlines():
        if line.startswith('CXX_') and ' = ' in line:
            key, value = line.split(' = ', 1)
            flags[key] = shlex.split(value)
    link = shlex.split((BUILD / TARGET / 'link.txt').read_text())
    old_object = f'{TARGET}/Library/src/core/{SOURCE.name}.o'
    if link.count(old_object) != 1 or link[link.index('-o') + 1] != BASELINE.name:
        raise ValueError('locked core link boundary changed')
    out.mkdir()
    revised, obj, library = out / SOURCE.name, out / (SOURCE.name + '.o'), out / BASELINE.name
    revised.write_text(source)
    link[link.index('-o') + 1] = str(library)
    link[link.index(old_object)] = str(obj)
    compile_cmd = ['/usr/bin/c++', *flags['CXX_DEFINES'], *flags['CXX_INCLUDES'], *flags['CXX_FLAGS'],
                   '-c', str(revised), '-o', str(obj)]
    with (out / 'build.log').open('x') as log:
        for cmd in (compile_cmd, link):
            log.write(shlex.join(cmd) + '\n')
            log.flush()
            subprocess.run(cmd, cwd=BUILD, stdout=log, stderr=subprocess.STDOUT, check=True)
    proof = dict(library=str(library), library_sha256=digest(library), baseline_sha256=digest(BASELINE),
                 only_replaced_sources={SOURCE.name: dict(baseline_sha256=digest(SOURCE),
                                                         probe_sha256=digest(revised))},
                 runtime_marker=MARKER, scope='omit decorative loading surface contention only on SDL offscreen')
    if orderly_teardown:
        proof.update(teardown_marker=TEARDOWN_MARKER,
                     scope=proof['scope']+' and release graphics before deleting the EGL context')
    (out / 'build_provenance.json').write_text(json.dumps(proof, indent=2) + '\n')


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--out', required=True, type=Path)
    cli.add_argument('--orderly-teardown', action='store_true')
    args = cli.parse_args()
    build(args.out.resolve(), orderly_teardown=args.orderly_teardown)
