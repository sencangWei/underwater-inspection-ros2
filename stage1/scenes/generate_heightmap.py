#!/usr/bin/env python3
"""Generate the fixed, single-channel 16-bit near-shore terrain asset."""
from pathlib import Path

import cv2
import numpy as np


def build():
    """121 x 73 vertices, 0.25 m between them, covering 30 m x 18 m."""
    x, y = np.meshgrid(np.linspace(-15, 15, 121), np.linspace(-9, 9, 73))
    depth_variation = (
        0.42
        + 0.12 * np.sin(x / 3.4) * np.cos(y / 2.5)
        + 0.11 * np.sin((x + y) / 1.8)
        + 0.08 * np.cos(y / 1.1)
        + 0.13 * (x / 15)
        + 0.16 * np.exp(-((x + 5.5) ** 2 / 12 + (y - 4.3) ** 2 / 4))
    )
    return np.rint(65535 * np.clip(depth_variation, 0, 1)).astype(np.uint16)


if __name__ == "__main__":
    dest = Path(__file__).with_name("seabed_u16.png")
    pixels = build()
    if not cv2.imwrite(str(dest), pixels):
        raise SystemExit(f"Could not write {dest}")
    restored = cv2.imread(str(dest), cv2.IMREAD_UNCHANGED)
    if restored is None or restored.dtype != np.uint16 or not np.array_equal(restored, pixels):
        raise SystemExit(f"Asset was not preserved as lossless 16-bit grayscale: {dest}")
