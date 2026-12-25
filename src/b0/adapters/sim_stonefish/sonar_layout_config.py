"""Load simulated sonar layout profiles from ``configs/sensors/<profile>.yaml``.

A layout profile lists the Stonefish FLS sensors to install into ``robot.scn``:
beams, bins, FOV, range, rate, mount pose and noise.  Changing a mount pose,
FOV, range or rate is a YAML edit only; no Python code changes.

The loader validates the YAML and returns dictionaries keyed by ``FlsSpec``
field names, so the legacy ``stage3/sonar_hardware.py`` builds its dataclasses
without owning any sensor constants.
"""

from __future__ import annotations

from math import isfinite, radians
from pathlib import Path

import yaml


REPO_ROOT = Path(__file__).resolve().parents[4]
CONFIG_DIR = REPO_ROOT / "configs" / "sensors"

# Body gauge shared by stage3 odometry and SonarScan (x forward, y left, z up).
BODY_FRAME_ID = "b0_base_link_flu"

_FLS_NAME = "optical_acoustic_fls"

_POSITIVE_FLOATS = (
    "horizontal_fov_deg",
    "vertical_fov_deg",
    "range_min_m",
    "range_max_m",
    "rate_hz",
)
_OPTIONAL_POSITIVE_FLOATS = (
    "hardware_range_max_m",
    "hardware_vertical_fov_deg",
    "hardware_rate_hz",
)
_NOISE_DEFAULTS = {
    "gain": 1.1,
    "noise_multiplicative": 0.01,
    "noise_additive": 0.005,
    "neighbor_bins": 3,
}


def _require(mapping: dict, key: str, where: str):
    if key not in mapping or mapping[key] is None:
        raise ValueError(f"{where}: missing required field {key!r}")
    return mapping[key]


def _text(value, name: str, where: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{where}: {name} must be a non-empty string")
    return value.strip()


def _float(value, name: str, where: str, *, positive: bool = False,
           non_negative: bool = False) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{where}: {name} must be a number")
    try:
        out = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{where}: {name} must be a number") from None
    if not isfinite(out):
        raise ValueError(f"{where}: {name} must be finite")
    if positive and out <= 0.0:
        raise ValueError(f"{where}: {name} must be positive")
    if non_negative and out < 0.0:
        raise ValueError(f"{where}: {name} must be non-negative")
    return out


def _int(value, name: str, where: str, *, positive: bool = True) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{where}: {name} must be an integer")
    if positive and value <= 0:
        raise ValueError(f"{where}: {name} must be positive")
    return value


def _tuple3(value, name: str, where: str) -> tuple[float, float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{where}: {name} must contain three numbers")
    return tuple(_float(v, name, where) for v in value)  # type: ignore[return-value]


def _parse_sensor(raw, where: str, *, rate_hz: float | None = None) -> dict:
    if not isinstance(raw, dict):
        raise ValueError(f"{where}: sensor entry must be a mapping")
    spec = {
        "name": _text(_require(raw, "name", where), "name", where),
        "sensor_id": _text(_require(raw, "sensor_id", where), "sensor_id", where),
        "topic": _text(_require(raw, "topic", where), "topic", where),
        "scan_topic": _text(_require(raw, "scan_topic", where), "scan_topic", where),
        "role": _text(_require(raw, "role", where), "role", where),
        "beams": _int(_require(raw, "beams", where), "beams", where),
        "bins": _int(_require(raw, "bins", where), "bins", where),
    }
    if not spec["scan_topic"].startswith("/"):
        raise ValueError(f"{where}: scan_topic must be an absolute ROS topic")
    for key in _POSITIVE_FLOATS:
        spec[key] = _float(_require(raw, key, where), key, where, positive=True)
    if spec["range_max_m"] <= spec["range_min_m"]:
        raise ValueError(f"{where}: range_max_m must exceed range_min_m")
    if rate_hz is not None:
        spec["rate_hz"] = _float(rate_hz, "rate_hz", where, positive=True)
    if spec["rate_hz"] < 0.1:
        raise ValueError(f"{where}: rate_hz must be at least 0.1")
    spec["xyz"] = _tuple3(_require(raw, "xyz_base_frd_m", where), "xyz_base_frd_m", where)
    rpy_deg = _tuple3(_require(raw, "rpy_base_frd_deg", where), "rpy_base_frd_deg", where)
    spec["rpy"] = tuple(radians(v) for v in rpy_deg)
    for key, default in _NOISE_DEFAULTS.items():
        value = raw.get(key, default)
        if key == "neighbor_bins":
            spec[key] = _int(value, key, where)
        else:
            spec[key] = _float(value, key, where,
                               positive=key == "gain",
                               non_negative=key != "gain")
    for key in _OPTIONAL_POSITIVE_FLOATS:
        value = raw.get(key)
        spec[key] = (None if value is None
                     else _float(value, key, where, positive=True))
    spec["horizontal_fov"] = spec.pop("horizontal_fov_deg")
    spec["vertical_fov"] = spec.pop("vertical_fov_deg")
    spec["range_min"] = spec.pop("range_min_m")
    spec["range_max"] = spec.pop("range_max_m")
    return spec


def profile_names(config_dir: Path | None = None) -> tuple[str, ...]:
    """Return the sorted layout profile names available in ``configs/sensors``."""
    directory = CONFIG_DIR if config_dir is None else Path(config_dir)
    names = sorted(p.stem for p in directory.glob("*.yaml") if p.is_file())
    if not names:
        raise ValueError(f"no sonar layout profiles found in {directory}")
    return tuple(names)


def load_profile(profile: str, *, rate_hz: float | None = None,
                 config_dir: Path | None = None) -> dict:
    """Load one layout profile and return its metadata and sensors.

    Keys: ``profile``, ``allow_any_rate``, ``capabilities`` and ``sensors``.
    ``sensors`` is ordered with the forward FLS first; each entry is a dict of
    ``FlsSpec`` field names.  ``rate_hz`` overrides the forward FLS rate only
    (profiles with ``allow_any_rate: true`` accept diagnostic snapshot rates).
    """
    directory = CONFIG_DIR if config_dir is None else Path(config_dir)
    path = directory / f"{profile}.yaml"
    if not path.is_file():
        available = ", ".join(profile_names(directory)) if directory.is_dir() else "none"
        raise ValueError(f"unknown sonar profile: {profile} (available: {available})")
    doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(doc, dict):
        raise ValueError(f"{path}: top level must be a mapping")
    declared = doc.get("profile")
    if declared != profile:
        raise ValueError(f"{path}: profile field {declared!r} does not match file name")
    allow_any_rate = doc.get("allow_any_rate", False)
    if not isinstance(allow_any_rate, bool):
        raise ValueError(f"{path}: allow_any_rate must be a boolean")
    capabilities = doc.get("capabilities", {})
    if not isinstance(capabilities, dict) or any(
            not isinstance(key, str) or not isinstance(value, bool)
            for key, value in capabilities.items()):
        raise ValueError(f"{path}: capabilities must map names to booleans")
    raw_sensors = doc.get("sensors")
    if not isinstance(raw_sensors, list) or not raw_sensors:
        raise ValueError(f"{path}: sensors must be a non-empty list")
    sensors = []
    seen_names = set()
    seen_ids = set()
    seen_topics = set()
    for index, raw in enumerate(raw_sensors):
        override = rate_hz if index == 0 else None
        spec = _parse_sensor(raw, f"{path}:sensors[{index}]", rate_hz=override)
        if spec["name"] in seen_names:
            raise ValueError(f"{path}: duplicate sensor name {spec['name']!r}")
        if spec["sensor_id"] in seen_ids:
            raise ValueError(f"{path}: duplicate sensor_id {spec['sensor_id']!r}")
        if spec["scan_topic"] in seen_topics:
            raise ValueError(f"{path}: duplicate scan_topic {spec['scan_topic']!r}")
        seen_names.add(spec["name"])
        seen_ids.add(spec["sensor_id"])
        seen_topics.add(spec["scan_topic"])
        sensors.append(spec)
    if sensors[0]["name"] != _FLS_NAME:
        raise ValueError(f"{path}: first sensor must be {_FLS_NAME!r}")
    return {"profile": profile, "allow_any_rate": allow_any_rate,
            "capabilities": capabilities, "sensors": sensors}


def scan_topic_for(sensor_id: str, *, profile: str | None = None) -> str:
    """Return the canonical SonarScan topic for ``sensor_id`` from the YAML profiles."""
    for name in ([profile] if profile else profile_names()):
        for spec in load_profile(name)["sensors"]:
            if spec["sensor_id"] == sensor_id:
                return spec["scan_topic"]
    raise ValueError(f"no sonar profile defines sensor_id {sensor_id!r}")


def sensor_profile(sensor_id: str, *, profile: str | None = None):
    """Build the canonical ``SensorProfile`` for ``sensor_id`` from YAML.

    Directions and mount use the body FLU gauge shared by stage3 odometry and
    ``SonarScan`` (x forward, y left, z up): the YAML FRD mount is mapped
    through ``diag(1, -1, -1)`` and its rotation is converted to the
    equivalent euler angles in that gauge.
    """
    import numpy as np
    from scipy.spatial.transform import Rotation

    from b0.contracts import SensorProfile

    flip = np.diag([1.0, -1.0, -1.0])
    for name in ([profile] if profile else profile_names()):
        for spec in load_profile(name)["sensors"]:
            if spec["sensor_id"] != sensor_id:
                continue
            mount_flu = flip @ np.asarray(spec["xyz"], dtype=float)
            rotation_flu = Rotation.from_matrix(
                flip @ Rotation.from_euler("xyz", spec["rpy"]).as_matrix())
            rpy = tuple(0.0 if abs(float(v)) < 1e-12 else float(v)
                        for v in rotation_flu.as_euler("xyz"))
            vertical_hw_deg = spec["hardware_vertical_fov_deg"]
            return SensorProfile(
                sensor_id=sensor_id,
                sensor_type="sonar",
                topic=spec["topic"],
                frame_id=BODY_FRAME_ID,
                source_frame_id="bluerov2/" + spec["name"],
                beams=spec["beams"],
                bins=spec["bins"],
                rate_hz=spec["rate_hz"],
                horizontal_fov_rad=radians(spec["horizontal_fov"]),
                vertical_fov_rad=radians(spec["vertical_fov"]),
                range_min_m=spec["range_min"],
                range_max_m=spec["range_max"],
                mount_xyz_m=tuple(float(v) for v in mount_flu),
                mount_rpy_rad=rpy,
                hardware_vertical_fov_rad=(None if vertical_hw_deg is None
                                           else radians(vertical_hw_deg)),
                hardware_rate_hz=spec["hardware_rate_hz"],
            )
    raise ValueError(f"no sonar profile defines sensor_id {sensor_id!r}")


__all__ = ["BODY_FRAME_ID", "CONFIG_DIR", "load_profile", "profile_names",
           "REPO_ROOT", "scan_topic_for", "sensor_profile"]
