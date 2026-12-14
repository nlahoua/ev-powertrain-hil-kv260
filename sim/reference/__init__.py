# SPDX-License-Identifier: MIT
"""Ocean Drive E float64 physics reference simulation package (Parameter Set P1)."""

from __future__ import annotations

from .config_loader import (
    DEFAULT_CONFIG_PATH,
    canonical_config_json,
    compute_config_sha256,
    export_c_header,
    generate_c_header,
    load_config,
    load_config_with_hash,
    validate_config,
)
from .ipmsm_plant import (
    BatteryModel,
    EnergyBalance,
    FaultConfig,
    IPMSMPlant,
    ReferenceFOCController,
    SaturationLUT,
    SensorReadings,
    ThermalNetwork4Node,
    TwoLevelInverter,
    VehicleModel,
    compute_p1_analytical_envelope,
    ipmsm_torque,
    mtpa_currents_for_is,
    mtpa_currents_for_torque,
    optimal_dq_currents,
    svpwm_duties,
)

__all__ = [
    "BatteryModel",
    "DEFAULT_CONFIG_PATH",
    "EnergyBalance",
    "FaultConfig",
    "IPMSMPlant",
    "ReferenceFOCController",
    "SaturationLUT",
    "SensorReadings",
    "ThermalNetwork4Node",
    "TwoLevelInverter",
    "VehicleModel",
    "canonical_config_json",
    "compute_config_sha256",
    "compute_p1_analytical_envelope",
    "export_c_header",
    "generate_c_header",
    "ipmsm_torque",
    "load_config",
    "load_config_with_hash",
    "mtpa_currents_for_is",
    "mtpa_currents_for_torque",
    "optimal_dq_currents",
    "svpwm_duties",
    "validate_config",
]
