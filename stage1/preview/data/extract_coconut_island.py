#!/usr/bin/env python3
"""Extract the selected 60 x 42 m native 0.25 m USGS Coconut Island multibeam demo crop.

Source https://doi.org/10.5066/P9KACPGU — public-domain U.S. Government data.
Credit Stalk, Wei, Marcuson, Hatcher and Kranenburg (USGS, 2024); survey 2023-05-07.
Usage: python3 extract_coconut_island.py CoconutIsland_2023_MBES_xyz.zip coconut_island.npz
"""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile

import numpy as np


SOURCE_URL = "https://coastal.er.usgs.gov/data-release/doi-P9KACPGU/data/CoconutIsland_2023_MBES_xyz.zip"
SHA256 = "abad26c3e181771facd3c4c645dd0f651d30ef2bfb7f6eeb1d0d26e0ba898104"
MEMBER = "2023-310_CoconutIsland_0.25m_NAD83_UTM4N_G12B.xyz"
CENTER_E, CENTER_N = 624912.86866, 2370467.48287
SPACING_M = 0.25
E_COUNT, N_COUNT = 241, 169
E_START = CENTER_E - SPACING_M * (E_COUNT // 2)
N_START = CENTER_N - SPACING_M * (N_COUNT // 2)


def extract(archive, output):
    digest = hashlib.sha256()
    with archive.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    if digest.hexdigest() != SHA256:
        raise ValueError("Source archive SHA-256 differs from the verified USGS release")
    with zipfile.ZipFile(archive) as source, source.open(MEMBER) as xyz:
        expected = b"NAD83_UTM4N_X,NAD83_UTM4N_Y,NAVD88_GEOID12B_Z,TPU_WGS84"
        if xyz.readline().strip() != expected:
            raise ValueError("Unexpected coordinate fields")
        points = np.loadtxt(xyz, delimiter=",")
    east = (points[:, 0] - E_START) / SPACING_M
    north = (points[:, 1] - N_START) / SPACING_M
    inside = ((east >= -0.5) & (east < E_COUNT - 0.5)
              & (north >= -0.5) & (north < N_COUNT - 0.5))
    e, n = np.rint(east[inside]).astype(int), np.rint(north[inside]).astype(int)
    if (max(np.abs(east[inside] - e).max(), np.abs(north[inside] - n).max())
            * SPACING_M > 0.001
            or np.unique(np.ravel_multi_index((e, n), (E_COUNT, N_COUNT))).size != E_COUNT * N_COUNT
            or len(e) != E_COUNT * N_COUNT):
        raise ValueError("Crop contains a duplicate, missing, or misaligned cell")
    depth = np.empty((E_COUNT, N_COUNT), dtype=np.float32)
    depth[e, n] = -points[inside, 2]
    if not np.isfinite(depth).all() or (depth <= 0).any():
        raise ValueError("Crop contains missing or non-submerged data")
    details = {
        "dataset": "CoconutIsland_2023_MBES",
        "doi": "10.5066/P9KACPGU",
        "source_url": SOURCE_URL,
        "metadata_url": "https://cmgds.marine.usgs.gov/catalog/spcmsc/CoconutIsland_2023_MBES_metadata.html",
        "source_archive_sha256": SHA256,
        "source_member": MEMBER,
        "originator": "Stalk, Wei, Marcuson, Hatcher, and Kranenburg; USGS SPCMSC",
        "license": "Public domain U.S. Government data; retain metadata and cite USGS",
        "survey_date": "2023-05-07",
        "publication_date": "2024-01-05",
        "method": "Norbit Winghead MBES; official CUBE surface grid nodes",
        "crs": "NAD83(2011) / UTM zone 4N (EPSG:6333)",
        "vertical_datum": "NAVD88 GEOID12B orthometric source elevations; simulated seabed relative to source zero, not tide-corrected water depth",
        "units": "m",
        "center_utm_east_north_m": [CENTER_E, CENTER_N],
        "center_lat_lon_deg": [21.43225161, -157.79465306],
        "extent_utm_minmax_east_north_m": [[E_START, N_START], [E_START + 60, N_START + 42]],
        "approx_southwest_northeast_lat_lon_deg": [[21.4320640, -157.79494405], [21.43243922, -157.79436206]],
        "array_convention": "depth_ned_m[grid east, grid north]; positive down, center defines local scene origin",
        "depth_min_max_m": [round(float(depth.min()), 5), round(float(depth.max()), 5)],
        "native_uncertainty_max_m": round(float(points[inside, 3].max()), 3),
        "processing": "Crop contiguous native grid; round coordinates to 0.25 m node indices (<1 mm); negate Z; no interpolation or vertical exaggeration",
    }
    with output.open("xb") as handle:
        np.savez_compressed(handle, depth_ned_m=depth, spacing_m=SPACING_M,
                            provenance_json=json.dumps(details, ensure_ascii=False, sort_keys=True))
    return details


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    print(json.dumps(extract(args.archive, args.output), indent=2, ensure_ascii=False))
