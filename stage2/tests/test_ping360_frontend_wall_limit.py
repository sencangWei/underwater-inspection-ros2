from pathlib import Path
import sys

import pytest

pytest.importorskip("rclpy")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from run_ping360_frontend import replay_wall_limit


@pytest.mark.parametrize("wall_seconds, expected", [(20, 60), (65.24, 80.24), (180, 195)])
def test_replay_limit_covers_recorded_wall_time(tmp_path, wall_seconds, expected):
    (tmp_path/"metadata.yaml").write_text(
        f"rosbag2_bagfile_information:\n  duration:\n    nanoseconds: {round(wall_seconds*1e9)}\n")
    assert replay_wall_limit(tmp_path) == pytest.approx(expected)


def test_replay_limit_rejects_unbounded_or_empty_duration(tmp_path):
    for duration in (0, -1, 180_000_000_001):
        (tmp_path/"metadata.yaml").write_text(
            f"rosbag2_bagfile_information:\n  duration:\n    nanoseconds: {duration}\n")
        with pytest.raises(ValueError, match="sealed recording"):
            replay_wall_limit(tmp_path)
