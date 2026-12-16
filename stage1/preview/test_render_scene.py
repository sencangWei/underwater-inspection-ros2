import json
from pathlib import Path
from xml.etree import ElementTree as ET

import cv2
import numpy as np
import pytest

from render_scene import make_display_scene


def assert_grounding(out):
    summary = json.loads((out / "terrain_summary.json").read_text())
    anchors = summary["anchors"]
    assert len(anchors) == 9
    assert summary["pipe_min_sampled_clearance_m"] == 0.24
    assert summary["vertical_exaggeration"] == 1
    for anchor in anchors.values():
        assert anchor["base_depth_m"] - anchor["footprint_depth_m"][1] == pytest.approx(0.095)
    return summary


def test_synthetic_is_repeatable_and_broadens_showcase(tmp_path):
    for name in ("one", "two"):
        make_display_scene(tmp_path / name)
    summary = assert_grounding(tmp_path / "one")
    assert summary["provenance"]["terrain_kind"] == "synthetic"
    assert summary["extent_north_east_m"] == [60.2, 42.0]
    assert summary["station_peak_to_peak_relief_m"] > 3
    for filename in ("seabed_u16.png", "seabed_substrate.png", "terrain_summary.json"):
        assert (tmp_path / "one" / filename).read_bytes() == (tmp_path / "two" / filename).read_bytes()
    with pytest.raises(FileExistsError):
        make_display_scene(tmp_path / "one")


def test_supplied_crop_preserves_orientation_vertical_datum_and_scale(tmp_path):
    # Asymmetric synthetic fixture verifies import math, not provenance of any real dataset.
    east, north = np.mgrid[-12:13, -15:16]
    depth = 10 + east * 0.036 - north * 0.022 + 0.17 * np.sin(north / 4 + east / 3)
    crop = tmp_path / "fixture.npz"
    np.savez(crop, depth_ned_m=depth, spacing_m=1, provenance_json=json.dumps({
        "source_url": "https://example.invalid/test-fixture", "vertical_datum": "test",
        "center_lat_lon_deg": [42.07, -70.38],
    }))
    out = tmp_path / "rendered"
    world = make_display_scene(out, crop)
    summary = assert_grounding(out)
    assert summary["provenance"]["vertical_datum"] == "test"
    root = ET.parse(world)
    assert root.find("environment/ned").attrib == {"latitude": "42.07000000", "longitude": "-70.38000000"}
    terrain = root.find("static[@name='seafloor']")
    relief = float(terrain.find("dimensions").get("height"))
    deepest = float(terrain.find("world_transform").get("xyz").split()[2])
    pixels = cv2.imread(str(out / "seabed_u16.png"), cv2.IMREAD_UNCHANGED)
    assert pixels.dtype == np.uint16
    rendered_depth = deepest - pixels[::-1] * (relief / 65535)
    assert np.max(np.abs(depth - rendered_depth)) <= relief / 65535


def test_display_relief_is_local_and_structures_reseat(tmp_path):
    crop = Path(__file__).with_name("data") / "coconut_island_025m.npz"
    original_bytes = crop.read_bytes()
    with np.load(crop, allow_pickle=False) as src:
        source = src["depth_ned_m"]
    out = tmp_path / "relief"
    world = make_display_scene(out, crop, artificial_relief=True)
    summary = assert_grounding(out)
    adjustment = summary["artificial_station_relief"]
    assert 1.4 < adjustment["max_raise_m"] < 1.8
    assert 0.5 < adjustment["max_deepen_m"] < 0.8
    assert adjustment["station_12_by_6_m_relief_after_m"] > 2.0
    assert adjustment["station_12_by_6_m_relief_after_m"] > 3 * adjustment["station_12_by_6_m_relief_before_m"]
    assert adjustment["modified_grid_points"] < 0.08 * source.size
    assert "artificial" in summary["provenance"]["terrain_kind"]
    assert crop.read_bytes() == original_bytes

    terrain = ET.parse(world).find("static[@name='seafloor']")
    relief = float(terrain.find("dimensions").get("height"))
    deepest = float(terrain.find("world_transform").get("xyz").split()[2])
    pixels = cv2.imread(str(out / "seabed_u16.png"), cv2.IMREAD_UNCHANGED)
    rendered = deepest - pixels[::-1] * (relief / 65535)
    # North/south and east/west edges remain the same within heightmap encoding error.
    np.testing.assert_allclose(rendered[[0, -1]], source[[0, -1]], rtol=0, atol=relief / 65535)
    np.testing.assert_allclose(rendered[:, [0, -1]], source[:, [0, -1]], rtol=0, atol=relief / 65535)


def test_habitat_is_opt_in_and_protects_station_and_grid_edges(tmp_path):
    crop = Path(__file__).with_name("data") / "coconut_island_025m.npz"
    with pytest.raises(ValueError, match="artificial station-relief"):
        make_display_scene(tmp_path / "invalid", crop, peripheral_habitat=True)
    central, habitat, repeated = [tmp_path / name for name in ("central", "habitat", "repeated")]
    base_world = make_display_scene(central, crop, artificial_relief=True)
    for out in (habitat, repeated):
        make_display_scene(out, crop, artificial_relief=True, peripheral_habitat=True)

    def decoded(out, world_path):
        t = ET.parse(world_path).find("static[@name='seafloor']")
        relief = float(t.find("dimensions").get("height"))
        high = float(t.find("world_transform").get("xyz").split()[-1])
        pixels = cv2.imread(str(out / "seabed_u16.png"), cv2.IMREAD_UNCHANGED)
        return high - pixels[::-1] * (relief / 65535), relief / 65535

    base, enc0 = decoded(central, base_world)
    updated, enc1 = decoded(habitat, habitat / "world.scn")
    y, x = np.indices(base.shape)
    protected = (abs(y - (base.shape[0] - 1) / 2) <= 36) & (abs(x - (base.shape[1] - 1) / 2) <= 36)
    protected[[0, -1], :] = protected[:, [0, -1]] = True
    delta = updated - base
    assert np.max(abs(delta[protected])) <= enc0 + enc1
    assert delta.min() < -1.0 and delta.max() > 0.7

    baseline = assert_grounding(central)
    enlarged = assert_grounding(habitat)
    assert "artificial_habitat" not in baseline
    assert enlarged["artificial_station_relief"] == baseline["artificial_station_relief"]
    for name, anchor in baseline["anchors"].items():
        for metric, value in anchor.items():
            assert enlarged["anchors"][name][metric] == pytest.approx(value, abs=0.00015)
    scenery = enlarged["artificial_habitat"]
    assert len(scenery["mesh_triangles"]) == 4
    assert sum(scenery["mesh_triangles"].values()) <= 16_000
    assert {p[0] for p in scenery["placements"]} == {"rock", "fan", "branching"}
    assert all(max(abs(n), abs(e)) > 9.9 and base_z - ground > 0.07
               for _, n, e, base_z, ground in scenery["placements"])

    for model, triangle_count in scenery["mesh_triangles"].items():
        node = ET.parse(habitat / "world.scn").find(f"static[@name='{model}']/physical/mesh")
        asset = Path(node.get("filename"))
        assert node.get("convex") == "false" and asset.parent == habitat
        assert asset.read_bytes() == (repeated / asset.name).read_bytes()
        lines = asset.read_text().splitlines()
        vertices = np.array([line.split()[1:] for line in lines if line.startswith("v ")], dtype=float)
        face_refs = np.array([[ref.split("//") for ref in line.split()[1:]]
                              for line in lines if line.startswith("f ")], dtype=int)
        triangles = face_refs[:, :, 0]
        normals = np.array([line.split()[1:] for line in lines if line.startswith("vn ")], dtype=float)
        assert len(triangles) == triangle_count and 1 <= triangles.min() <= triangles.max() <= len(vertices)
        a, b, c = (vertices[triangles[:, i] - 1] for i in range(3))
        cross = np.cross(b - a, c - a)
        lengths = np.linalg.norm(cross, axis=1)
        assert np.all(lengths > 1e-8)
        assert len(normals) == triangle_count
        np.testing.assert_array_equal(face_refs[:, :, 1], np.repeat(np.arange(1, triangle_count + 1)[:, None], 3, axis=1))
        np.testing.assert_allclose(normals, cross / lengths[:, None], atol=0.002, rtol=0)
        assert np.all(np.isfinite(vertices))
