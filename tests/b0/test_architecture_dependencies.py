"""Dependency-direction guard: core layers stay free of adapters, legacy code and ROS."""

import ast
from pathlib import Path

SRC = Path(__file__).resolve().parents[2] / "src" / "b0"
CORE_LAYERS = ("contracts", "localization", "mapping", "navigation", "control")
FORBIDDEN_PREFIXES = (
    "b0.adapters",
    "b0.bringup",
    "stage1",
    "stage2",
    "stage3",
    "stage4",
    "sonar_hardware",
    "fls_profile",
    "rclpy",
    "sensor_msgs",
    "nav_msgs",
    "tf2_ros",
)


def imported_modules(path):
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                yield alias.name
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            yield node.module


def test_core_layers_do_not_import_adapters_legacy_code_or_ros():
    offenders = []
    for layer in CORE_LAYERS:
        layer_dir = SRC / layer
        assert layer_dir.is_dir(), layer
        for path in sorted(layer_dir.rglob("*.py")):
            if "__pycache__" in path.parts:
                continue
            for module in imported_modules(path):
                parts = module.split(".")
                if (any(module == prefix or module.startswith(prefix + ".")
                        for prefix in FORBIDDEN_PREFIXES)
                        or "adapters" in parts or "bringup" in parts):
                    offenders.append(f"{path.relative_to(SRC)}: {module}")
    assert offenders == []
