"""Stable contracts shared by B0 core layers and adapters.

Bump ``CONTRACTS_VERSION`` on breaking changes to ``SonarScan``,
``SensorProfile`` or the sonar factor contracts, and run the core tests.
"""

from .observations import SonarScan
from .sensor_profile import SensorProfile
from .sonar_factor import EchoRangeConfig, SonarRangeResidual

CONTRACTS_VERSION = "1.0"

__all__ = [
    "CONTRACTS_VERSION",
    "EchoRangeConfig",
    "SensorProfile",
    "SonarRangeResidual",
    "SonarScan",
]
