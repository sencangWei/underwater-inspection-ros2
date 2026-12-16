#!/usr/bin/env python3
"""Build a clean-water, display-only variant of the Stage 1 B0 scene."""

import argparse
import hashlib
import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import cv2
import numpy as np

from periphery import add_habitat, sculpt_periphery

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from render_case import load_case, render_case


SPACING = 0.35  # m per height-map vertex
X = (np.arange(173) - 86) * SPACING  # north, metres
Y = (np.arange(121) - 60) * SPACING  # east, metres


def terrain():
    """Return synthetic NED depth and relative rock/coarse-sand exposure grids."""
    x, y = np.meshgrid(X, Y)
    # Broad shoreward shelf and irregular break. The station is on the shelf.
    shelf = 5.7 + 0.028 * x - 0.023 * y + 0.18 * np.sin(x / 5.5 + y / 9)
    shelf += 0.45 * np.tanh((0.47 * x - 0.78 * y - 0.8 + np.sin(x / 5.5)) / 2.1)

    # A shallow, sinuous scour east of the station, fading into undisturbed sand.
    thalweg = 7.2 + 0.12 * x + 1.4 * np.sin(x / 5.6)
    scour = np.exp(-0.5 * ((y - thalweg) / 1.65) ** 2 - ((x - 1) / 20) ** 4)

    # Exposed rock shelves flanking the sand, with irregular joints and ledges.
    rock = np.zeros_like(x)
    for cx, cy, length, width, angle, phase in (
        (-5.0, -6.6, 5.5, 2.1, -0.35, 0.3),
        (6.9, 5.8, 3.2, 1.4, 0.48, 1.6),
        (11.0, -4.3, 4.8, 1.8, 0.72, 2.4),
        (-11.8, 8.0, 3.7, 1.4, -0.36, 3.0),
    ):
        dx, dy = x - cx, y - cy
        u = dx * np.cos(angle) + dy * np.sin(angle)
        v = -dx * np.sin(angle) + dy * np.cos(angle)
        envelope = np.exp(-((u / length) ** 4 + ((v + 0.34 * np.sin(u + phase)) / width) ** 2))
        ledges = 0.72 + 0.16 * np.sin(4.0 * v + phase) + 0.12 * np.sin(1.6 * u + 2.6 * v)
        rock = np.maximum(rock, envelope * ledges)

    # Nonuniform decimetre-scale ripples within the scour and on nearby sand.
    sand_patch = np.exp(-0.5 * ((x + 6) / 6) ** 2 - 0.5 * ((y - 1.5) / 4) ** 2)
    phase = 2 * np.pi * (0.20 * x + 0.61 * y + 0.18 * np.sin(x / 2.1))
    ripple = 0.11 * np.maximum(scour, sand_patch) * (1 - rock) * np.sin(phase)
    depth = shelf + 1.08 * scour - 1.46 * rock + ripple
    return depth, rock, scour


def station_relief(depth, spacing):
    """Make localized, display-only changes in NED, leaving the surrounding survey intact."""
    north = (np.arange(depth.shape[1]) - (depth.shape[1] - 1) / 2) * spacing
    east = (np.arange(depth.shape[0]) - (depth.shape[0] - 1) / 2) * spacing
    x, y = np.meshgrid(north, east)

    def lobe(u, v):
        return np.maximum(1.0 - u**2 - v**2, 0.0)**2

    # These masks taper to zero and have zero slope at the edge of each feature.
    ridge = lobe((x + 1.7) / 5.7, (y - 6.2 - 0.35 * np.sin((x + 1.7) / 2)) / 2.2)
    knoll = lobe((x - 2.8) / 3.6, (y + 1.65 + 0.18 * (x - 2.8)) / 2.4)
    swale = lobe((x - 3.35) / 5.5, (y - 1.85 + 0.24 * (x - 3.35) + 0.26 * np.sin(x / 2.1)) / 1.35)
    rock = np.maximum(ridge, knoll)
    delta = 0.68 * swale - 1.38 * ridge - 1.55 * knoll + 0.08 * rock * np.sin(2.4 * x + 1.7 * y)
    amended = depth + delta
    if amended.min() <= 0:
        raise ValueError("artificial relief would emerge above the vertical datum")
    station = np.ix_(abs(east) <= 3, abs(north) <= 6)
    metric = {
        "features": ["ridge", "rocky knoll", "shallow swale"],
        "max_raise_m": round(float(-delta.min()), 3),
        "max_deepen_m": round(float(delta.max()), 3),
        "modified_grid_points": int(np.count_nonzero(delta)),
        "station_12_by_6_m_relief_before_m": round(float(np.ptp(depth[station])), 3),
        "station_12_by_6_m_relief_after_m": round(float(np.ptp(amended[station])), 3),
    }
    return amended, rock, swale, metric


def nadir_depth(depth, spacing, x, y):
    """Interpolate the same diagonal split as the rendered terrain triangles."""
    col = np.asarray(x) / spacing + (depth.shape[1] - 1) / 2
    row = np.asarray(y) / spacing + (depth.shape[0] - 1) / 2
    ci, ri = col.astype(int), row.astype(int)
    u, v = col - ci, row - ri
    sw, se = depth[ri, ci], depth[ri, ci + 1]
    nw, ne = depth[ri + 1, ci], depth[ri + 1, ci + 1]
    return np.where(u + v <= 1, sw + u * (se - sw) + v * (nw - sw),
                    ne + (1 - v) * (se - ne) + (1 - u) * (nw - ne))


def footprint_vertices(depth, spacing, x, y, span_x, span_y):
    """Conservative extrema from vertices of all cells overlapped by a footprint."""
    cx = x / spacing + (depth.shape[1] - 1) / 2
    cy = y / spacing + (depth.shape[0] - 1) / 2
    hx, hy = span_x / (2 * spacing), span_y / (2 * spacing)
    x0, x1 = int(np.floor(cx - hx)), int(np.ceil(cx + hx))
    y0, y1 = int(np.floor(cy - hy)), int(np.ceil(cy + hy))
    return depth[y0:y1 + 1, x0:x1 + 1]


def read_bathymetry(path):
    """Read an already projected, underwater raster crop without scaling its relief."""
    with np.load(path, allow_pickle=False) as crop:
        depth = np.asarray(crop["depth_ned_m"], dtype=np.float64)
        spacing = float(crop["spacing_m"].item())
        provenance = json.loads(crop["provenance_json"].item())
    if (depth.ndim != 2 or min(depth.shape) < 3 or not np.isfinite(depth).all()
            or depth.min() <= 0 or np.ptp(depth) <= 0):
        raise ValueError("bathymetry must be a finite, fully submerged 2-D raster with relief")
    if (not np.isfinite(spacing) or spacing <= 0 or (depth.shape[1] - 1) * spacing < 28
            or (depth.shape[0] - 1) * spacing < 22):
        raise ValueError("bathymetry must cover at least 28 m north by 22 m east")
    if (not isinstance(provenance, dict) or not str(provenance.get("source_url", "")).startswith("https://")
            or not provenance.get("vertical_datum")):
        raise ValueError("bathymetry provenance requires the HTTPS source_url and vertical_datum")
    center = provenance.get("center_lat_lon_deg")
    if not isinstance(center, list) or len(center) != 2:
        raise ValueError("bathymetry provenance requires center_lat_lon_deg=[lat, lon]")
    lat, lon = map(float, center)
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise ValueError("bathymetry center requires both valid latitude and longitude")
    provenance["crop_sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
    return depth, spacing, provenance


def values(numbers):
    return " ".join(f"{value:.6f}" for value in numbers)


def make_display_scene(output, bathymetry=None, *, artificial_relief=False, peripheral_habitat=False):
    if artificial_relief and bathymetry is None:
        raise ValueError("artificial relief requires a source bathymetry crop")
    if peripheral_habitat and not artificial_relief:
        raise ValueError("peripheral habitat requires the artificial station-relief display variant")
    adjustment = None
    if bathymetry is None:
        depth, rock, scour = terrain()
        spacing = SPACING
        provenance = {
            "terrain_kind": "synthetic",
            "qualitative_references": [
                "https://pubs.usgs.gov/publication/70118036",
                "https://pubs.usgs.gov/ds/781/OffshoreTomalesPoint/metadata/Geology_OffshoreTomalesPoint_metadata.html",
            ],
            "vertical_datum": "synthetic still-water plane",
        }
        spawn = None
    else:
        depth, spacing, provenance = read_bathymetry(bathymetry)
        provenance["terrain_kind"] = "public bathymetry raster crop"
        # A display texture never implies a substrate classification from elevation alone.
        rock = scour = np.zeros_like(depth)
        if artificial_relief:
            depth, rock, scour, adjustment = station_relief(depth, spacing)
            provenance["terrain_kind"] = "public bathymetry with artificial station relief"
        if peripheral_habitat:
            depth, ledges, gullies, peripheral_relief = sculpt_periphery(depth, spacing)
            rock, scour = np.maximum(rock, ledges), np.maximum(scour, gullies)
            provenance["terrain_kind"] = "public bathymetry with artificial station and peripheral relief"
        spawn = (-5.0, 0.0, max(0.6, float(nadir_depth(depth, spacing, -5.0, 0.0)) - 2.4))
    config = load_case("B0", spawn=spawn)
    config["case"] = "PREVIEW_SYNTHETIC" if bathymetry is None else "PREVIEW_BATHYMETRY"
    config["label"] = "展示专用场景（非验收工况）"
    if artificial_relief:
        config.update(case="PREVIEW_BATHYMETRY_SCULPTED", label="实测底模与局部人工起伏（非验收工况）")
    if peripheral_habitat:
        config.update(case="PREVIEW_BATHYMETRY_HABITAT", label="实测底模与人工礁脊、珊瑚展示（非验收工况）")
    world = render_case(config, output)
    output = world.parent
    tree = ET.parse(world)
    root = tree.getroot()
    if bathymetry is not None:
        lat, lon = map(float, provenance["center_lat_lon_deg"])
        root.find("environment/ned").attrib.update(latitude=f"{lat:.8f}", longitude=f"{lon:.8f}")

    baseline = cv2.imread(str(output / "seabed_u16.png"), cv2.IMREAD_UNCHANGED)
    shallow, deep = float(depth.min()), float(depth.max())
    relief = deep - shallow
    # Terrain.cpp uses (1 - pixel/65535) * height, then subtracts maxHeight in world Z.
    # The graphical loader enables STB's vertical flip, shared by texture and terrain loads.
    pixels = np.rint((deep - depth) * 65535 / relief).astype(np.uint16)
    gray_path = output / "seabed_u16.png"
    if not cv2.imwrite(str(gray_path), pixels[::-1]):
        raise OSError(f"Cannot write {gray_path}")
    # Match the preview render and structure anchors to the quantized heightfield.
    depth = deep - pixels.astype(float) * relief / 65535
    nx = (np.arange(depth.shape[1]) - (depth.shape[1] - 1) / 2) * spacing
    ey = (np.arange(depth.shape[0]) - (depth.shape[0] - 1) / 2) * spacing

    # A material-colour cue, separate from physics. BGR arrays match OpenCV's writer.
    sand_bgr = np.array([130.0, 171.0, 190.0])
    stone_bgr = np.array([91.0, 97.0, 104.0])
    exposure = np.clip((rock - 0.19) * 2.0, 0, 0.9)[..., None]
    color = (sand_bgr - 21 * scour[..., None]) * (1 - exposure) + stone_bgr * exposure
    texture = cv2.resize(color, None, fx=4, fy=4, interpolation=cv2.INTER_LINEAR)
    grain = np.random.default_rng(1729).normal(0, 4.5, texture.shape[:2])
    color_path = output / "seabed_substrate.png"
    if not cv2.imwrite(str(color_path), np.clip(texture[::-1] + grain[..., None], 0, 255).astype(np.uint8)):
        raise OSError(f"Cannot write {color_path}")

    ET.SubElement(root.find("looks"), "look", name="demo_substrate", gray="1.0",
                  roughness="0.90", texture=str(color_path))
    floor = root.find("static[@name='seafloor']")
    floor.find("dimensions").attrib.update(scalex=str(spacing), scaley=str(spacing), height=f"{relief:.9f}")
    floor.find("world_transform").set("xyz", f"0 0 {deep:.9f}")
    floor.find("look").attrib.update(name="demo_substrate", uv_scale="1.0")
    root.find("environment/ocean/particles").set("enabled", "false")
    root.find("environment/atmosphere/sun").set("elevation", "40.0")
    root.remove(root.find("animated[@name='moving_obstacle']"))

    anchors = {}

    def pose(node):
        return [float(a) for a in node.find("world_transform").get("xyz").split()]

    def place(node, xyz):
        node.find("world_transform").set("xyz", values(xyz))

    def seat(node, x, y, span_x, span_y, top=None, height=None):
        base = footprint_vertices(depth, spacing, x, y, span_x, span_y)
        # Extra embed covers both the visual and Bullet collision triangle subdivisions.
        bottom = float(np.max(base)) + 0.095
        if height is None:
            height = bottom - top
        if height <= 0:
            raise ValueError(f"Nonpositive height for {node.get('name')}")
        place(node, (x, y, bottom - height / 2))
        anchors[node.get("name")] = {
            "footprint_depth_m": [round(float(np.min(base)), 4), round(float(np.max(base)), 4)],
            "top_depth_m": round(bottom - height, 4), "base_depth_m": round(bottom, 4),
        }
        return height

    def box_support(name, x, y, span_x, span_y, top):
        node = ET.Element("static", name=name, type="box")
        dim = ET.SubElement(node, "dimensions")
        ET.SubElement(node, "material", name="Concrete")
        ET.SubElement(node, "look", name="gray")
        ET.SubElement(node, "world_transform", rpy="0 0 0")
        height = seat(node, x, y, span_x, span_y, top=top)
        dim.set("xyz", values((span_x, span_y, height)))
        root.insert(list(root).index(root.find("contact")), node)

    for name in ("pillar_main", "pillar_side"):
        pillar = root.find(f"static[@name='{name}']")
        x, y, _ = pose(pillar)
        dim = pillar.find("dimensions")
        seat(pillar, x, y, 2 * float(dim.get("radius")), 2 * float(dim.get("radius")),
             height=float(dim.get("height")))

    crate = root.find("static[@name='storage_crate']")
    crate.find("dimensions").set("xyz", "1.1 1.1 1.3")
    x, y, _ = pose(crate)
    seat(crate, x, y, 1.1, 1.1, height=1.3)

    pad = root.find("static[@name='home_pad']")
    x, y, _ = pose(pad)
    top = float(np.min(footprint_vertices(depth, spacing, x, y, 1.5, 1.5))) - 0.10
    pad.find("dimensions").set("xyz", values((1.5, 1.5, seat(pad, x, y, 1.5, 1.5, top=top))))

    pipe = root.find("static[@name='pipeline']")
    x, y, _ = pose(pipe)
    dim = pipe.find("dimensions")
    radius, length = float(dim.get("radius")), float(dim.get("height"))
    pipe_floor = footprint_vertices(depth, spacing, x, y, length, 2 * radius)
    pipe_z = float(np.min(pipe_floor)) - radius - 0.24
    place(pipe, (x, y, pipe_z))
    for index, dx in enumerate((-4.5, -0.7, 3.8), 1):
        box_support(f"demo_pipe_support_{index}", x + dx, y, 0.46, 0.72, pipe_z + radius - 0.035)

    panel_floor = footprint_vertices(depth, spacing, 5.65, 0.0, 0.35, 1.4)
    panel_z = 3.25 if bathymetry is None else max(0.7, float(np.min(panel_floor)) - 2.35)
    for name in ("panel_frame", "inspection_panel", "valve"):
        panel = root.find(f"static[@name='{name}']")
        x, y, _ = pose(panel)
        place(panel, (x, y, panel_z))
    for index, y in enumerate((-0.55, 0.55), 1):
        box_support(f"demo_panel_support_{index}", 5.65, y, 0.24, 0.24, panel_z + 0.35)

    if peripheral_habitat:
        habitat = add_habitat(root, output, depth, spacing, footprint_vertices)

    tree.write(world, encoding="utf-8", xml_declaration=True)
    station = depth[np.ix_(abs(ey) <= 10, abs(nx) <= 12)]
    summary = {
        "scope": "display only, not a Stage 1 acceptance run",
        "provenance": provenance,
        "extent_north_east_m": [round(nx[-1] - nx[0], 3), round(ey[-1] - ey[0], 3)],
        "sample_spacing_m": spacing,
        "depth_below_vertical_datum_m": [round(shallow, 3), round(deep, 3)],
        "vertical_exaggeration": 1,
        "peak_to_peak_relief_m": round(relief, 3),
        "baseline_peak_to_peak_relief_m": round(float(np.ptp(baseline)) * 1.2 / 65535, 3),
        "station_peak_to_peak_relief_m": round(float(np.ptp(station)), 3),
        "suggested_overview_center_ned_m": [0, 0, round(float(np.median(station)) - 0.5, 3)],
        "pipe_min_sampled_clearance_m": round(float(np.min(pipe_floor)) - pipe_z - radius, 3),
        "anchors": anchors,
    }
    if adjustment is not None:
        summary["artificial_station_relief"] = adjustment
    if peripheral_habitat:
        summary["artificial_peripheral_relief"] = peripheral_relief
        summary["artificial_habitat"] = habitat
    (output / "terrain_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return world


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="new directory for the generated preview")
    parser.add_argument("--bathymetry", type=Path, help="optional public bathymetry crop (.npz)")
    parser.add_argument("--artificial-relief", action="store_true",
                        help="add simulated ridges and a swale around the station, leaving the source intact")
    parser.add_argument("--peripheral-habitat", action="store_true",
                        help="add authored peripheral ridges, gullies, rocks and coral habitat scenery")
    args = parser.parse_args()
    if args.artificial_relief and args.bathymetry is None:
        parser.error("--artificial-relief requires --bathymetry")
    if args.peripheral_habitat and not args.artificial_relief:
        parser.error("--peripheral-habitat requires --artificial-relief")
    print(make_display_scene(args.output, args.bathymetry, artificial_relief=args.artificial_relief,
                             peripheral_habitat=args.peripheral_habitat))
