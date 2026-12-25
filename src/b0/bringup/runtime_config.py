"""Bringup profiles: choose runtime mode, sensor layout and estimator binaries.

``configs/bringup/sim_b0.yaml`` describes the Stonefish simulation bringup;
``real_b0.yaml`` is the planned real-vehicle profile.  Switching runtime or
estimator binaries belongs here, not in runner conditionals or core code.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml

from b0.adapters.sim_stonefish.sonar_layout_config import profile_names

REPO_ROOT = Path(__file__).resolve().parents[3]
BRINGUP_DIR = REPO_ROOT / "configs" / "bringup"

_MODES = ("simulation", "real")
_STATUSES = ("active", "planned", "deprecated")


def bringup_names(config_dir: Path | None = None) -> tuple[str, ...]:
    """Return the sorted bringup profile names in ``configs/bringup``."""
    directory = BRINGUP_DIR if config_dir is None else Path(config_dir)
    names = sorted(p.stem for p in directory.glob("*.yaml") if p.is_file())
    if not names:
        raise ValueError(f"no bringup profiles found in {directory}")
    return tuple(names)


@dataclass(frozen=True)
class BringupConfig:
    name: str
    mode: str
    source: str
    default_sonar_profile: str
    estimators: dict[str, Path]
    status: str = "active"
    description: str = ""

    @property
    def runnable(self) -> bool:
        """True when the current runner can actually bring this profile up."""
        return self.status == "active" and self.source == "stonefish"

    def estimator(self, key: str, *, required: bool = False) -> Path | None:
        """Return the configured native estimator binary path, if usable."""
        path = self.estimators.get(key)
        if path is None:
            if required:
                raise ValueError(f"bringup {self.name}: estimator {key!r} is not configured")
            return None
        if not path.is_file():
            if required:
                raise ValueError(f"bringup {self.name}: estimator {key!r} not found: {path}")
            return None
        return path

    def require_runnable(self) -> None:
        if not self.runnable:
            raise NotImplementedError(
                f"bringup {self.name}: mode {self.mode!r} / source {self.source!r} "
                "is not available in this runner yet")


def _text(doc: dict, key: str, where: str) -> str:
    value = doc.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{where}: {key} must be a non-empty string")
    return value.strip()


def load_bringup(spec: str | Path = "sim_b0", *, config_dir: Path | None = None,
                 repo_root: Path | None = None) -> BringupConfig:
    """Load a bringup profile by name (in ``configs/bringup``) or YAML path."""
    directory = BRINGUP_DIR if config_dir is None else Path(config_dir)
    root = REPO_ROOT if repo_root is None else Path(repo_root)
    raw = Path(spec)
    if raw.is_file():
        path = raw
    else:
        stem = raw.stem if raw.suffix in (".yaml", ".yml") else str(raw)
        path = directory / f"{stem}.yaml"
    if not path.is_file():
        available = ", ".join(bringup_names(directory)) if directory.is_dir() else "none"
        raise FileNotFoundError(f"unknown bringup profile {spec!r} (available: {available})")
    doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(doc, dict):
        raise ValueError(f"{path}: top level must be a mapping")
    name = _text(doc, "name", str(path))
    if name != path.stem:
        raise ValueError(f"{path}: name {name!r} does not match file name")
    mode = _text(doc, "mode", str(path))
    if mode not in _MODES:
        raise ValueError(f"{path}: mode must be one of {_MODES}")
    source = _text(doc, "source", str(path))
    status = doc.get("status", "active")
    if status not in _STATUSES:
        raise ValueError(f"{path}: status must be one of {_STATUSES}")
    default_profile = _text(doc, "default_sonar_profile", str(path))
    if default_profile not in profile_names():
        raise ValueError(
            f"{path}: unknown default_sonar_profile {default_profile!r} "
            f"(available: {', '.join(profile_names())})")
    raw_estimators = doc.get("estimators", {})
    if not isinstance(raw_estimators, dict):
        raise ValueError(f"{path}: estimators must be a mapping")
    estimators: dict[str, Path] = {}
    for key, value in raw_estimators.items():
        if not isinstance(key, str) or not key:
            raise ValueError(f"{path}: estimator keys must be non-empty strings")
        if value is None:
            continue
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"{path}: estimator {key!r} must be a path string or null")
        candidate = Path(value)
        estimators[key] = candidate if candidate.is_absolute() else root / candidate
    description = doc.get("description", "")
    if not isinstance(description, str):
        raise ValueError(f"{path}: description must be a string")
    return BringupConfig(name=name, mode=mode, source=source,
                         default_sonar_profile=default_profile,
                         estimators=estimators, status=status,
                         description=description)


__all__ = ["BRINGUP_DIR", "BringupConfig", "REPO_ROOT", "bringup_names", "load_bringup"]
