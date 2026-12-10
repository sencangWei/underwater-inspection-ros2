import sys
from pathlib import Path

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from build_hold_stereo_timing_core import gate_ocean, gate_pipeline_spectrum, replace_one


def test_fails_when_locked_source_changes():
    with pytest.raises(ValueError,match='source boundary changed'):
        replace_one('one one','one','two')


def test_wave_phase_particles_and_currents_keep_their_cadence():
    before = '''namespace sf
{
void OpenGLOcean::Simulate(GLfloat dt)
{
    OpenGLState::DisableDepthTest();
    renderSpectrum();
    params_.t += dt;
    //Update currents uniform buffer
    uploadCurrents();
    particle.Update(dt);
}
}
'''
    text = gate_ocean(before)
    assert text.count('params_.t += dt;') == 2
    assert text.count('renderSpectrum();') == 1
    assert 'else\n        params_.t += dt;\n\n    //Update currents' in text
    assert '    uploadCurrents();\n    particle.Update(dt);' in text


def test_empty_or_sonar_only_skip_is_limited_to_flat_ocean():
    before = '''namespace sf
{
    //Choose rendering mode
    Ocean* ocean = sim->GetOcean();
    OpenGLState::EnableDepthTest();
    setupLights();
    //Update the queue of views needing update
    auto updateCount = computeViews();
    // A rate-limited spectator
}
'''
    text = gate_pipeline_spectrum(before)
    assert 'ocean != nullptr && !ocean->HasWaves()' in text
    assert 'if(!skipUnusedSpectrum)\n        setupScene(true)' in text
    assert text.index('computeViews();') < text.index('if(skipUnusedSpectrum)')
    assert 'GetType() != ViewType::SONAR' in text
