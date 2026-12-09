"""Exercise the active SVIn2 outlier-removal loop with sparse match indices."""

import os
from pathlib import Path
import subprocess

import pytest


REPO = Path(__file__).resolve().parents[2]
FRONTEND = REPO / (
    ".local/stage2-svin2-main/src/SVIn/okvis_ros/okvis/"
    "okvis_frontend/src/Frontend.cpp"
)


def test_remove_outlier_uses_camera_b_keypoint(tmp_path):
    source = Path(os.environ.get("SVIN2_RANSAC_SOURCE", FRONTEND))
    if not source.is_file():
        pytest.skip("SVIn2 source checkout is not installed")

    # Compile the actual loop, with a matcher table whose correspondence index
    # intentionally differs from the keypoint index in the current camera.
    relative = source.read_text().split("int Frontend::runRansac2d2d(", 1)[1]
    cleanup = relative.split("// otherwise: kick out outliers!", 1)[1]
    loop = cleanup[cleanup.index("for (size_t k"):cleanup.index("// initialize pose")]
    fixture = tmp_path / "regression.cpp"
    fixture.write_text(r"""
#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <tuple>

using std::size_t;
using std::uint64_t;

struct Frame {
  std::array<uint64_t, 10> ids{{10, 11, 12, 13, 14, 15, 16, 17, 18, 19}};
  uint64_t landmarkId(size_t camera, size_t point) const {
    assert(camera == 1);
    return ids.at(point);
  }
  void setLandmarkId(size_t camera, size_t point, uint64_t id) {
    assert(camera == 1);
    ids.at(point) = id;
  }
};

struct Adapter {
  const std::array<size_t, 3> points{{7, 2, 9}};
  size_t getMatchKeypointIdxB(size_t match) const { return points.at(match); }
};

struct Estimator {
  unsigned calls = 0;
  std::tuple<uint64_t, uint64_t, size_t, size_t> observation{};
  bool isLandmarkAdded(uint64_t id) const { return id != 0; }
  void removeObservation(uint64_t landmark, uint64_t frame, size_t camera, size_t point) {
    observation = {landmark, frame, camera, point};
    ++calls;
  }
};

void exercise(bool removeOutliers) {
  const Adapter adapter;
  const size_t numCorrespondences = adapter.points.size();
  const std::array<bool, 3> inliers{{true, false, true}};
  const size_t im = 1;
  const uint64_t currentFrameId = 42;
  Frame frame;
  auto* multiFrame = &frame;
  Estimator estimator;
""" + loop + r"""
  const std::array<uint64_t, 10> expected{{10, 11, 0, 13, 14, 15, 16, 17, 18, 19}};
  assert(frame.ids == expected);
  if (removeOutliers) {
    assert(estimator.calls == 1);
    const decltype(estimator.observation) expectedObservation{12, 42, 1, 2};
    assert(estimator.observation == expectedObservation);
  } else {
    assert(estimator.calls == 0);
  }
}

int main() {
  exercise(true);
  exercise(false);
}
""")
    binary = tmp_path / "regression"
    subprocess.run(
        ["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", str(fixture), "-o", str(binary)],
        check=True,
    )
    subprocess.run([str(binary)], cwd=tmp_path, check=True)
