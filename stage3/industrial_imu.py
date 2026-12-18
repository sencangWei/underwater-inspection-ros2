"""Industrial-grade simulated IMU profile for B0 live runs.

This is a simulation profile, not a hardware calibration.  It replaces the
legacy generic white-noise Stonefish IMU with an ADIS16495-class reference:
100 Hz, low gyro/accelerometer noise density and tight initial bias priors.
"""

import json
import math
import re
from xml.etree import ElementTree as ET


PROFILE = dict(
    name='industrial_adis16495_class',
    description='ADIS16495-class industrial IMU simulation profile (not hardware calibration)',
    rate_hz=100,
    physics_hz=100,
    # Continuous noise densities: 0.0022 deg/s/sqrt(Hz) and ~4 ug/sqrt(Hz).
    sigma_g_c=0.0022 * math.pi / 180.0,
    sigma_a_c=4.0e-5,
    # Initial bias priors and slow bias random walk, matching an industrial IMU.
    sigma_bg=2.0e-4,
    sigma_ba=2.0e-3,
    sigma_gw_c=4.0e-7,
    sigma_aw_c=4.0e-6,
    tau_s=3600.0,
    angle_std_rad=2.0e-4,
)


def _replace_once(text, key, value):
    pattern = rf'(?m)^  {key}: .*$'
    if len(re.findall(pattern, text)) != 1:
        raise ValueError(f'unexpected SVIn2 IMU parameter count for {key}')
    return re.sub(pattern, f'  {key}: {value}', text)


def configure(conf):
    """Rewrite a freshly generated B0 snapshot to the industrial IMU profile."""
    scene = conf/'robot.scn'
    tree = ET.parse(scene)
    imus = tree.findall(".//sensor[@type='imu']")
    if len(imus) != 1:
        raise ValueError('expected exactly one simulated IMU sensor')
    imu = imus[0]
    noise = imu.find('noise')
    if noise is None:
        raise ValueError('expected IMU noise element')
    profile = PROFILE
    rate = profile['rate_hz']
    gyro_sample = profile['sigma_g_c'] * math.sqrt(rate)
    accel_sample = profile['sigma_a_c'] * math.sqrt(rate)
    angle_sample = profile['angle_std_rad']
    imu.set('rate', str(float(rate)))
    noise.set('angle', ' '.join([f'{angle_sample:.12g}'] * 3))
    noise.set('angular_velocity', ' '.join([f'{gyro_sample:.12g}'] * 3))
    noise.set('linear_acceleration', ' '.join([f'{accel_sample:.12g}'] * 3))
    tree.write(scene, encoding='utf-8', xml_declaration=True)

    app = conf/'svin2-application.yaml'
    data = app.read_text()
    if not data.startswith('%YAML:1.0\n'):
        raise ValueError('unexpected SVIn2 YAML header')
    data = re.sub(r'^# Intended per-sample Stonefish IMU .*$',
                  '# Industrial simulated IMU (ADIS16495-class); white noise density = stddev / sqrt(rate); not hardware calibration.',
                  data, flags=re.MULTILINE)
    for key, value in (
            ('imu_rate', rate),
            ('sigma_g_c', f'{profile["sigma_g_c"]:.15g}'),
            ('sigma_a_c', f'{profile["sigma_a_c"]:.15g}'),
            ('sigma_bg', f'{profile["sigma_bg"]:.15g}'),
            ('sigma_ba', f'{profile["sigma_ba"]:.15g}'),
            ('sigma_gw_c', f'{profile["sigma_gw_c"]:.15g}'),
            ('sigma_aw_c', f'{profile["sigma_aw_c"]:.15g}'),
            ('tau', f'{float(profile["tau_s"]):.1f}')):
        data = _replace_once(data, key, value)
    app.write_text(data)

    profile_path = conf/'sensor-profile.json'
    manifest = json.loads(profile_path.read_text())
    manifest.update(
        imu_profile=profile['name'],
        imu_model=profile['description'],
        imu_hz=rate,
        physics_hz=profile['physics_hz'],
        imu_noise=dict(noise.attrib),
        imu_params=dict(sigma_g_c=profile['sigma_g_c'], sigma_a_c=profile['sigma_a_c'],
                        sigma_bg=profile['sigma_bg'], sigma_ba=profile['sigma_ba'],
                        sigma_gw_c=profile['sigma_gw_c'], sigma_aw_c=profile['sigma_aw_c'],
                        tau=profile['tau_s']),
    )
    profile_path.write_text(json.dumps(manifest, indent=2) + '\n')
