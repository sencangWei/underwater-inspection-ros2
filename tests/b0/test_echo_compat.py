import numpy as np
import pytest

from b0.adapters.sim_stonefish import decode_echo_image, echo_profile
from b0.localization.compat import to_legacy_echo_measurements


def _image_with_peak(profile, beam, range_m, strength=80):
    bin_m = (profile.range_max_m - profile.range_min_m) / profile.bins
    row = int(round(profile.bins - 0.5 - (range_m - profile.range_min_m) / bin_m))
    row = min(max(row, 0), profile.bins - 1)
    image = np.zeros((profile.bins, profile.beams), dtype=np.uint8)
    image[row, beam] = strength
    return image


def test_legacy_echo_measurements_follow_stride_and_gates():
    profile = echo_profile()
    image = np.zeros((profile.bins, profile.beams), dtype=np.uint8)
    for beam, range_m, strength in ((0, 5.0, 80), (8, 15.0, 80), (16, 2.0, 10), (24, 3.0, 80)):
        image[:] = image | _image_with_peak(profile, beam, range_m, strength)
    scan = decode_echo_image(image, stamp_ns=123, profile=profile)
    measurements = to_legacy_echo_measurements(scan)
    assert [m.beam_index for m in measurements] == [0, 24]
    assert measurements[0].range_m == pytest.approx(5.0, abs=0.07)
    assert measurements[0].heading_rad == pytest.approx(float(scan.azimuth_rad[0]))
    with pytest.raises(ValueError):
        to_legacy_echo_measurements(scan, stride=0)
