"""Relink the frozen core with exact-stamp stereo timing and render probes."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import shlex
import subprocess

BASE = Path(__file__).resolve().parents[1] / '.local/stage2-sample-clock'
BUILD = BASE / 'core-build'
CPP = BASE / 'core-source/Library/src/graphics'
TARGET = 'CMakeFiles/Stonefish.dir'
BASELINE = BASE / 'core-install/lib/libStonefish.so'

TRACE_HELPER = r'''
bool StereoStageTraceEnabled()
{
    static const char* value = std::getenv("STAGE4_STEREO_TIMELINE");
    return value && std::strcmp(value, "1") == 0;
}

void TraceStereoStage(const char* phase, uint64_t snapshot, int64_t stamp, const void* eye)
{
    const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    std::fprintf(stderr,
        "STAGE4_STEREO_GPU phase=%s snapshot=%llu stamp_ns=%lld wall_mono_ns=%lld eye=%p\n",
        phase, static_cast<unsigned long long>(snapshot), static_cast<long long>(stamp),
        static_cast<long long>(now), eye);
}
'''


def replace_one(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f'locked core source boundary changed: {old[:85]}')
    return source.replace(old, new)


def trace_pipeline(source):
    source = replace_one(source, '#include <cstring>', '#include <cstring>\n#include <cstdio>')
    source = replace_one(source, 'namespace\n{\n', 'namespace\n{\n'+TRACE_HELPER)
    marker = '        for(unsigned int i = firstSelected; i < updateCount; ++i)'
    source = replace_one(source, marker, '''        static const bool stereoFirst = [] {
            const char* value = std::getenv("STAGE4_STEREO_FIRST");
            const bool enabled = value && std::strcmp(value, "1") == 0;
            if(enabled)
                std::fprintf(stderr, "STAGE4_STEREO_FIRST=1\\n");
            return enabled;
        }();
        // Co-scheduled eyes share the same drawing snapshot. Only their
        // order in this GPU submission changes, not the selected views.
        if(stereoFirst && updateCount > firstSelected + 1
           && asMSIS(viewsQueue_[firstSelected]) && asStereo(viewsQueue_[firstSelected + 1]))
        {
            std::rotate(viewsQueue_.begin() + firstSelected, viewsQueue_.begin() + firstSelected + 1,
                        viewsQueue_.begin() + updateCount);
        }
'''+marker)
    source = gate_pipeline_spectrum(source)
    marker = '        switch(view->GetType())\n        {'
    return replace_one(source, marker, '''        if(StereoStageTraceEnabled() && view->GetType() == ViewType::CAMERA)
        {
            auto* eye = static_cast<OpenGLRealCamera*>(view);
            if(!eye->GetStereoGroup().empty())
                TraceStereoStage("draw_begin", drawingSnapshotId_, drawingStampNs_, eye);
        }

'''+marker)


def trace_camera(source):
    source = replace_one(source, '#include <cstdio>', '#include <cstdio>\n#include <chrono>')
    source = replace_one(source, 'namespace\n{\n', 'namespace\n{\n'+TRACE_HELPER)
    marker = '        if(UseNativeCameraReadback())\n        {'
    source = replace_one(source, marker, '''        if(StereoStageTraceEnabled() && !stereoGroup_.empty())
            TraceStereoStage("readback_begin", GetCaptureSnapshotId(), GetCaptureStampNs(), this);
'''+marker)
    marker = '        newData_ = true;\n        if(EnableAsyncStereo()'
    source = replace_one(source, marker, '''        newData_ = true;
        if(StereoStageTraceEnabled() && !stereoGroup_.empty())
            TraceStereoStage("readback_submit", GetCaptureSnapshotId(), GetCaptureStampNs(), this);
        if(EnableAsyncStereo()''')
    marker = '    ReadBack();\n    glDeleteSync(readbackFence_);'
    return replace_one(source, marker, '''    if(StereoStageTraceEnabled())
        TraceStereoStage("fence_ready", GetCaptureSnapshotId(), GetCaptureStampNs(), this);
    ReadBack();
    if(StereoStageTraceEnabled())
        TraceStereoStage("readback_done", GetCaptureSnapshotId(), GetCaptureStampNs(), this);
    glDeleteSync(readbackFence_);''')


def gate_pipeline_spectrum(source):
    source = replace_one(source, 'namespace sf\n{\n',
                         'namespace sf\n{\nvoid SetStage4SpectrumNeeded(bool needed);\n')
    lo = source.index('    //Choose rendering mode')
    hi = source.index('    //Update the queue of views needing update',lo)
    original = source[lo:hi]
    region = original[original.index('    OpenGLState::EnableDepthTest()'):].rstrip()
    setup = r'''    Ocean* ocean = sim->GetOcean();
    const unsigned int renderMode = ocean != nullptr
        && rSettings_.ocean > RenderQuality::DISABLED && ocean->IsRenderable() ? 1 : 0;
    Atmosphere* atm = sim->GetAtmosphere();
    static const bool spectrumOnDraw = [] {
        const char* value = std::getenv("STAGE4_OCEAN_SPECTRUM_ON_DRAW");
        const bool enabled = value && std::strcmp(value, "1") == 0;
        if(enabled)
            std::fprintf(stderr, "STAGE4_OCEAN_SPECTRUM_ON_DRAW=1\n");
        return enabled;
    }();
    static const bool spectrumOpticalOnly = [] {
        const char* value = std::getenv("STAGE4_OCEAN_SPECTRUM_OPTICAL_ONLY");
        const bool enabled = value && std::strcmp(value, "1") == 0;
        if(enabled)
            std::fprintf(stderr, "STAGE4_OCEAN_SPECTRUM_OPTICAL_ONLY=1\n");
        return enabled;
    }();
    const bool skipUnusedSpectrum = ocean != nullptr && !ocean->HasWaves()
        && (spectrumOnDraw || spectrumOpticalOnly);
    const auto setupScene = [&](bool spectrumNeeded) {
        if(ocean != nullptr)
        {
            SetStage4SpectrumNeeded(spectrumNeeded);
            ocean->GetOpenGlOcean()->Simulate(dt);
        }
'''
    wrapped = (setup
               + ''.join(('    '+line if line.strip() else line)+'\n' for line in region.splitlines())
               + '    };\n    if(!skipUnusedSpectrum)\n        setupScene(true);\n\n')
    source = source[:lo]+wrapped+source[hi:]
    marker = '    // A rate-limited spectator'
    return replace_one(source, marker, '''    if(skipUnusedSpectrum)
    {
        const bool needSpectrum = spectrumOpticalOnly
            ? std::any_of(viewsQueue_.begin(), viewsQueue_.begin() + updateCount,
                [&](unsigned int index) { return content_->GetView(index)->GetType() != ViewType::SONAR; })
            : updateCount != 0;
        setupScene(needSpectrum);
    }

'''+marker)


def gate_ocean(source):
    source = replace_one(source, 'namespace sf\n{\n', '''namespace sf
{
namespace
{
thread_local bool stage4SpectrumNeeded = true;
}

void SetStage4SpectrumNeeded(bool needed)
{
    stage4SpectrumNeeded = needed;
}
''')
    lo = source.index('    OpenGLState::DisableDepthTest();',source.index('void OpenGLOcean::Simulate(GLfloat dt)'))
    hi = source.index('    //Update currents uniform buffer',lo)
    old = source[lo:hi].rstrip()
    # Keep phase advancing each tick. Current uploads and particle integration
    # stay outside the optional transform skip with their original cadence.
    if old.count('    params_.t += dt;') != 1:
        raise ValueError('locked wave phase update changed')
    replacement = ('    if(stage4SpectrumNeeded)\n    {\n'
                   + ''.join(('    '+line if line.strip() else line)+'\n' for line in old.splitlines())
                   + '    }\n    else\n        params_.t += dt;\n\n')
    return source[:lo]+replacement+source[hi:]


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--offscreen-loading', action='store_true',
                        help='also preserve the verified no-desktop EGL loading path')
    args = parser.parse_args()
    out = args.out.resolve()
    output = out/'libStonefish.so'
    objects = {'OpenGLPipeline.cpp': trace_pipeline, 'OpenGLRealCamera.cpp': trace_camera,
               'OpenGLOcean.cpp': gate_ocean}
    inputs = {CPP/name: edit for name,edit in objects.items()}
    proof_extra = {}
    if args.offscreen_loading:
        from build_hold_offscreen_loading import SOURCE, MARKER, patch_source
        inputs[SOURCE] = patch_source
        proof_extra.update(runtime_marker=MARKER, scope='stereo tracing with isolated SDL offscreen loading')
    sources = {path: edit(path.read_text()) for path,edit in inputs.items()}
    flags = {}
    for line in (BUILD/TARGET/'flags.make').read_text().splitlines():
        if ' = ' in line and line.startswith('CXX_'):
            k,v = line.split(' = ',1)
            flags[k]=shlex.split(v)
    link = shlex.split((BUILD/TARGET/'link.txt').read_text())
    if link[link.index('-o')+1] != 'libStonefish.so':
        parser.error('locked core link boundary changed')
    out.mkdir()
    link[link.index('-o')+1] = str(output)
    cmds = []
    for path,source in sources.items():
        name = path.name
        relative = path.relative_to(BASE/'core-source')
        old = f'{TARGET}/{relative}.o'
        if link.count(old) != 1:
            parser.error(f'locked object link boundary changed: {old}')
        (out/name).write_text(source)
        obj = out/f'{name}.o'
        link[link.index(old)] = str(obj)
        cmds.append(['/usr/bin/c++',*flags['CXX_DEFINES'],*flags['CXX_INCLUDES'],
                     *flags['CXX_FLAGS'],'-c',str(out/name),'-o',str(obj)])
    cmds.append(link)
    with (out/'build.log').open('x') as log:
        for cmd in cmds:
            log.write(shlex.join(cmd)+'\n')
            log.flush()
            subprocess.run(cmd,cwd=BUILD,stdout=log,stderr=subprocess.STDOUT,check=True)
    proof = dict(library=str(output),library_sha256=digest(output),baseline_sha256=digest(BASELINE),
                 only_replaced_sources={p.name:{'baseline_sha256':digest(p),'probe_sha256':digest(out/p.name)}
                                        for p in sources}, **proof_extra)
    (out/'build_provenance.json').write_text(json.dumps(proof,indent=2)+'\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
