# SPDX-License-Identifier: MIT
"""Diverse drive-profile dataset generator for the Ocean Drive E virtual thermal NN (NN-01, NN-02, NN-04).

Simulates 28 full drive profiles using the verified float64 IPMSM + 2-level inverter +
4-node thermal reference simulator (`sim/reference/ipmsm_plant.py`) with 100x thermal
time-lapse enabled so each 1800 s (30 min) thermal trajectory explores rich transient
heating, field weakening, regenerative braking, and thermal soak/cool-down across ~10..175 deg C.

Strict requirement compliance:
- NN-01 (MUSS): Features use ONLY measurable electrical/environmental quantities
  (id, iq, ud, uq, omega_m, Te_est from nominal P1 constants + measured id/iq,
  T_coolant, T_ambient) and strictly causal multi-timescale EWMA filters
  (tau = 15 s, 90 s, 300 s, 600 s). ZERO access to true T_magnet or T_winding as inputs.
- NN-02 (MUSS/SOLL): Targets include BOTH ground-truth T_magnet_c and T_winding_c.
- NN-04 (MUSS): Strict WHOLE-PROFILE split into Train (18) / Validation (5) / Unseen Test (5)
  with deterministic RNG seeds and SHA-256 dataset manifest (`sim/train/dataset_manifest.json`).
"""

from __future__ import annotations

import argparse
import concurrent.futures
import copy
import hashlib
import json
import math
import os
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim.reference.config_loader import (  # noqa: E402
    DEFAULT_CONFIG_PATH,
    compute_config_sha256,
    load_config,
)
from sim.reference.ipmsm_plant import (  # noqa: E402
    INV_SQRT3,
    IPMSMPlant,
    RPM_TO_RADS,
    ReferenceFOCController,
)

# ---------------------------------------------------------------------------
# Strict NN-01 Feature Specification (16 measurable features, shared with HLS)
# ---------------------------------------------------------------------------

FEATURE_NAMES: tuple[str, ...] = (
    "i_sq_inst",       # 0:  id^2 + iq^2 [A^2] (instantaneous copper loss proxy)
    "ewma_isq_15s",    # 1:  EWMA(id^2 + iq^2, tau=15 s)
    "ewma_isq_90s",    # 2:  EWMA(id^2 + iq^2, tau=90 s)
    "ewma_isq_300s",   # 3:  EWMA(id^2 + iq^2, tau=300 s)
    "ewma_isq_600s",   # 4:  EWMA(id^2 + iq^2, tau=600 s)
    "ewma_usq_15s",    # 5:  EWMA(ud^2 + uq^2, tau=15 s) (eddy-current iron loss proxy)
    "ewma_usq_90s",    # 6:  EWMA(ud^2 + uq^2, tau=90 s)
    "ewma_usq_300s",   # 7:  EWMA(ud^2 + uq^2, tau=300 s)
    "ewma_usq_600s",   # 8:  EWMA(ud^2 + uq^2, tau=600 s)
    "ewma_wabs_90s",   # 9:  EWMA(|omega_m|, tau=90 s) (hysteresis iron loss proxy)
    "ewma_wabs_600s",  # 10: EWMA(|omega_m|, tau=600 s)
    "ewma_pmech_300s", # 11: EWMA(|Te_est * omega_m|, tau=300 s) (mechanical power proxy)
    "t_coolant_c",     # 12: Measured coolant temperature [deg C]
    "ewma_tcool_90s",  # 13: EWMA(T_coolant, tau=90 s) [deg C]
    "ewma_tcool_600s", # 14: EWMA(T_coolant, tau=600 s) [deg C]
    "t_ambient_c",     # 15: Measured ambient temperature [deg C]
)

RAW_SIGNAL_NAMES: tuple[str, ...] = (
    "t_therm_s",
    "id_meas_a",
    "iq_meas_a",
    "ud_meas_v",
    "uq_meas_v",
    "omega_m_meas_rads",
    "vdc_meas_v",
    "te_est_nm",
    "t_coolant_meas_c",
    "t_ambient_meas_c",
)

TARGET_NAMES: tuple[str, ...] = (
    "t_magnet_true_c",
    "t_winding_true_c",
)

EWMA_TAUS_S: tuple[float, float, float, float] = (15.0, 90.0, 300.0, 600.0)


@dataclass(frozen=True)
class ProfileSpec:
    """Declarative specification for one full thermal drive profile."""

    profile_id: int
    name: str
    split: str  # "train" | "val" | "test"
    category: str
    duration_therm_s: float
    dt_therm_s: float
    t_ambient_c: float
    t_coolant_in_c: float
    seed: int
    enable_foc_derating: bool = False
    coolant_ramp_delta_c: float = 0.0
    ambient_ramp_delta_c: float = 0.0
    radiator_load_gain_k_per_kw: float = 0.0
    radiator_tau_s: float = 280.0


def build_profile_specs() -> list[ProfileSpec]:
    """Return 28 diverse drive profiles partitioned strictly by whole profile (18/5/5).

    Combines constant-chiller dyno profiles and realistic dynamic EV radiator-loop profiles
    (where coolant inlet warms under sustained high-power heat rejection and cools on
    coast/regen/soak) while keeping all P1 motor & 4-node thermal C/G parameters unchanged.
    Explores ~5..175+ deg C on T_magnet and ~5..220 deg C on T_winding across Train/Val/Test.
    """
    specs = [
        # ---- TRAIN (18 whole profiles) ----
        ProfileSpec(0,  "train_01_urban_commute_mild",       "train", "urban",      1800.0, 2.0, 25.0, 40.0, 1001),
        ProfileSpec(1,  "train_02_urban_delivery_heavy",     "train", "urban",      1800.0, 2.0, 30.0, 48.0, 1002, radiator_load_gain_k_per_kw=9.0,  radiator_tau_s=240.0),
        ProfileSpec(2,  "train_03_urban_winter_cold",        "train", "urban",      1800.0, 2.0,  5.0, 20.0, 1003),
        ProfileSpec(3,  "train_04_autobahn_fw_sprint",       "train", "autobahn",   1800.0, 2.0, 25.0, 42.0, 1004, radiator_load_gain_k_per_kw=15.0, radiator_tau_s=260.0),
        ProfileSpec(4,  "train_05_autobahn_summer_heat",     "train", "autobahn",   2400.0, 2.0, 48.0, 78.0, 1005, radiator_load_gain_k_per_kw=24.0, radiator_tau_s=180.0),
        ProfileSpec(5,  "train_06_autobahn_interval",        "train", "autobahn",   1800.0, 2.0, 28.0, 46.0, 1006, radiator_load_gain_k_per_kw=14.0, radiator_tau_s=250.0),
        ProfileSpec(6,  "train_07_alpine_ascent_descent",    "train", "alpine",     1800.0, 2.0, 20.0, 44.0, 1007, radiator_load_gain_k_per_kw=16.0, radiator_tau_s=260.0),
        ProfileSpec(7,  "train_08_alpine_hot_towing",        "train", "alpine",     2400.0, 2.0, 45.0, 82.0, 1008, radiator_load_gain_k_per_kw=22.0, radiator_tau_s=180.0),
        ProfileSpec(8,  "train_09_alpine_cold_pass",         "train", "alpine",     1800.0, 2.0, 10.0, 30.0, 1009, ambient_ramp_delta_c=-6.0, radiator_load_gain_k_per_kw=11.0, radiator_tau_s=300.0),
        ProfileSpec(9,  "train_10_dyno_square_pulses",       "train", "dyno",       1800.0, 2.0, 25.0, 40.0, 1010),
        ProfileSpec(10, "train_11_dyno_overload_soak",       "train", "soak",       2400.0, 2.0, 45.0, 80.0, 1011, radiator_load_gain_k_per_kw=25.0, radiator_tau_s=150.0),
        ProfileSpec(11, "train_12_dyno_speed_sweep_fw",      "train", "dyno",       1800.0, 2.0, 22.0, 50.0, 1012, coolant_ramp_delta_c=45.0),
        ProfileSpec(12, "train_13_dyno_low_speed_copper",    "train", "dyno_cu",    1800.0, 2.0, 25.0, 45.0, 1013),
        ProfileSpec(13, "train_14_dyno_high_speed_iron",     "train", "dyno_iron",  2400.0, 2.0, 42.0, 90.0, 1014, coolant_ramp_delta_c=50.0),
        ProfileSpec(14, "train_15_mixed_track_session",      "train", "track",      1800.0, 2.0, 35.0, 56.0, 1015, radiator_load_gain_k_per_kw=18.0, radiator_tau_s=210.0),
        ProfileSpec(15, "train_16_thermal_coolant_ramp",     "train", "coolant",    1800.0, 2.0, 30.0, 35.0, 1016, coolant_ramp_delta_c=95.0),
        ProfileSpec(16, "train_17_derated_endurance_run",    "train", "derated",    1800.0, 2.0, 38.0, 68.0, 1017, enable_foc_derating=True, radiator_load_gain_k_per_kw=14.0, radiator_tau_s=240.0),
        ProfileSpec(17, "train_18_regen_shuttling_mixed",    "train", "regen",      1800.0, 2.0, 20.0, 40.0, 1018, radiator_load_gain_k_per_kw=13.0, radiator_tau_s=250.0),
        # ---- VALIDATION (5 whole unseen profiles) ----
        ProfileSpec(18, "val_01_urban_expressway",           "val",   "urban",      1800.0, 2.0, 26.0, 44.0, 2001, radiator_load_gain_k_per_kw=10.0, radiator_tau_s=260.0),
        ProfileSpec(19, "val_02_autobahn_fast_soak",         "val",   "autobahn",   2400.0, 2.0, 44.0, 76.0, 2002, radiator_load_gain_k_per_kw=22.0, radiator_tau_s=170.0),
        ProfileSpec(20, "val_03_alpine_switchbacks",         "val",   "alpine",     1800.0, 2.0, 22.0, 46.0, 2003, radiator_load_gain_k_per_kw=15.0, radiator_tau_s=250.0),
        ProfileSpec(21, "val_04_dyno_random_walk",           "val",   "dyno",       1800.0, 2.0, 15.0, 35.0, 2004, coolant_ramp_delta_c=35.0),
        ProfileSpec(22, "val_05_hot_desert_cruise",          "val",   "hot_soak",   2400.0, 2.0, 46.0, 82.0, 2005, radiator_load_gain_k_per_kw=21.0, radiator_tau_s=180.0),
        # ---- TEST (5 completely unseen held-out profiles, NN-04 MUSS) ----
        ProfileSpec(23, "test_01_unseen_urban_suburban",     "test",  "urban",      1800.0, 2.0, 24.0, 42.0, 3001, radiator_load_gain_k_per_kw=8.0,  radiator_tau_s=260.0),
        ProfileSpec(24, "test_02_unseen_autobahn_fw_sprint", "test",  "autobahn",   2400.0, 2.0, 44.0, 76.0, 3002, radiator_load_gain_k_per_kw=22.0, radiator_tau_s=175.0),
        ProfileSpec(25, "test_03_unseen_alpine_pass_regen",  "test",  "alpine",     1800.0, 2.0, 20.0, 44.0, 3003, radiator_load_gain_k_per_kw=16.0, radiator_tau_s=240.0),
        ProfileSpec(26, "test_04_unseen_dyno_thermal_pulse", "test",  "dyno",       1800.0, 2.0, 36.0, 62.0, 3004, coolant_ramp_delta_c=65.0),
        ProfileSpec(27, "test_05_unseen_soak_cooldown",      "test",  "soak",       2400.0, 2.0, 42.0, 76.0, 3005, radiator_load_gain_k_per_kw=24.0, radiator_tau_s=160.0),
    ]
    return specs


def _schedule_drive_command(spec: ProfileSpec, t_s: float, rng: np.random.Generator, state: dict[str, float]) -> tuple[float, float]:
    """Return (target_speed_rpm, target_torque_nm) at thermal time t_s for the given profile."""
    name = spec.name
    # Helper smooth phase waves
    p1 = math.sin(2.0 * math.pi * t_s / 180.0)
    p2 = math.sin(2.0 * math.pi * t_s / 67.0 + 0.7)
    p3 = math.cos(2.0 * math.pi * t_s / 310.0)

    if name == "train_01_urban_commute_mild":
        cyc = t_s % 120.0
        if cyc < 20.0:
            return (0.0, 0.0)
        if cyc < 55.0:
            return (2200.0 + 1800.0 * abs(p2), 140.0 + 60.0 * p1)
        if cyc < 85.0:
            return (3800.0 + 800.0 * p3, 65.0 + 40.0 * p2)
        if cyc < 105.0:
            return (2400.0, -110.0 - 40.0 * abs(p2))
        return (800.0, -40.0)

    if name == "train_02_urban_delivery_heavy":
        cyc = t_s % 90.0
        if cyc < 12.0:
            return (0.0, 0.0)
        if cyc < 45.0:
            return (2800.0 + 1500.0 * abs(p1), 215.0 + 18.0 * p2)
        if cyc < 68.0:
            return (4200.0 + 600.0 * p2, 130.0 + 40.0 * p3)
        return (2600.0, -170.0)

    if name == "train_03_urban_winter_cold":
        if t_s < 400.0:
            cyc = t_s % 100.0
            return (0.0, 0.0) if cyc < 25.0 else (2500.0 + 1200.0 * abs(p2), 130.0 if cyc < 70.0 else -90.0)
        if t_s < 1200.0:
            return (5500.0 + 2500.0 * p1, 110.0 + 60.0 * p2)
        return (1800.0 + 1500.0 * abs(p2), 150.0 if (t_s % 80.0) < 55.0 else -130.0)

    if name == "train_04_autobahn_fw_sprint":
        if t_s < 120.0:
            return (3500.0, 190.0)
        if t_s < 960.0:
            return (9500.0 + 2300.0 * abs(p1), 130.0 + 45.0 * abs(p2))
        if t_s < 1400.0:
            return (5200.0 + 800.0 * p2, 45.0 + 20.0 * p3)
        return (10800.0, 120.0) if t_s < 1650.0 else (1500.0, -120.0)

    if name == "train_05_autobahn_summer_heat":
        if t_s < 1450.0:
            # High-speed FW + corner-speed bursts pushing magnet > 170 C
            return (9500.0 + 2000.0 * abs(p2), 145.0 + 35.0 * abs(p1))
        if t_s < 2100.0:
            return (0.0, 0.0)  # Highway rest stop thermal soak
        return (8500.0, 115.0)

    if name == "train_06_autobahn_interval":
        blk = int(t_s // 220.0) % 2
        if blk == 0:
            return (11400.0 - 900.0 * abs(p2), 130.0 + 35.0 * abs(p1))
        return (4800.0 + 600.0 * p3, 35.0 + 25.0 * p2)

    if name == "train_07_alpine_ascent_descent":
        if t_s < 880.0:
            return (3200.0 + 1400.0 * abs(p2), 205.0 + 28.0 * abs(p1))
        if t_s < 1040.0:
            return (0.0, 0.0)  # Summit viewpoint stop
        if t_s < 1620.0:
            return (3800.0 + 1200.0 * abs(p2), -165.0 - 30.0 * abs(p1))
        return (2200.0, 60.0)

    if name == "train_08_alpine_hot_towing":
        if t_s < 1450.0:
            return (4200.0 + 1400.0 * abs(p1), 210.0 + 22.0 * abs(p2))
        if t_s < 2100.0:
            return (4200.0 + 900.0 * p2, -185.0)
        return (1200.0, 30.0)

    if name == "train_09_alpine_cold_pass":
        if t_s < 900.0:
            return (3600.0 + 1800.0 * abs(p2), 195.0 + 30.0 * p1)
        if t_s < 1450.0:
            return (4500.0 + 1000.0 * p3, -155.0 - 25.0 * abs(p2))
        return (0.0, 0.0)

    if name == "train_10_dyno_square_pulses":
        speeds = (1500.0, 3500.0, 7000.0, 11000.0, 4500.0, 9500.0)
        spd = speeds[int(t_s // 300.0) % len(speeds)]
        phase = t_s % 90.0
        if phase < 35.0:
            trq = 230.0
        elif phase < 55.0:
            trq = 0.0
        elif phase < 78.0:
            trq = -195.0
        else:
            trq = 110.0
        return (spd, trq)

    if name == "train_11_dyno_overload_soak":
        if t_s < 1350.0:
            # Sustained high power + FW stress heating toward ~175 C magnet
            return (5500.0 + 4500.0 * abs(p2), 185.0 + 35.0 * abs(p1))
        if t_s < 2150.0:
            return (0.0, 0.0)  # Extended thermal cool-down soak
        return (6500.0, 150.0)

    if name == "train_12_dyno_speed_sweep_fw":
        # Triangle sweep 500 -> 12000 -> 500 rpm every 600 s with stepped torque
        tri = 1.0 - abs(((t_s % 600.0) / 300.0) - 1.0)
        spd = 500.0 + 11500.0 * tri
        trq_levels = (80.0, 170.0, 225.0, -140.0, 120.0, 210.0)
        trq = trq_levels[int(t_s // 150.0) % len(trq_levels)]
        return (spd, trq)

    if name == "train_13_dyno_low_speed_copper":
        # Orthogonal physics excitation: huge P_cu at low speed (tiny P_iron)
        cyc = t_s % 240.0
        if cyc < 150.0:
            return (700.0 + 900.0 * abs(p2), 232.0 if (cyc < 105.0) else -220.0)
        return (400.0, 0.0)

    if name == "train_14_dyno_high_speed_iron":
        # Orthogonal physics excitation: very high speed at zero/light torque (large P_iron, modest P_cu)
        if t_s < 600.0:
            return (11500.0, 10.0)
        if t_s < 1050.0:
            return (12000.0, 90.0)
        if t_s < 1400.0:
            return (9000.0, 0.0)
        return (11800.0, -70.0)

    if name == "train_15_mixed_track_session":
        if 780.0 <= t_s < 1080.0:
            return (1200.0, 25.0)  # Pit lane cooldown
        lap_t = t_s % 110.0
        if lap_t < 40.0:
            return (5000.0 + 6800.0 * (lap_t / 40.0), 232.0)
        if lap_t < 60.0:
            return (11800.0 - 7500.0 * ((lap_t - 40.0) / 20.0), -210.0)
        if lap_t < 90.0:
            return (4200.0 + 4800.0 * abs(p2), 185.0)
        return (3500.0, -160.0)

    if name == "train_16_thermal_coolant_ramp":
        return (5500.0 + 3500.0 * abs(p1), 155.0 + 65.0 * p2)

    if name == "train_17_derated_endurance_run":
        if t_s < 1200.0:
            return (7500.0 + 3500.0 * abs(p2), 220.0)
        return (4000.0, 75.0)

    if name == "train_18_regen_shuttling_mixed":
        cyc = t_s % 140.0
        if cyc < 55.0:
            return (3500.0 + 4500.0 * (cyc / 55.0), 210.0)
        if cyc < 105.0:
            return (8000.0 - 5500.0 * ((cyc - 55.0) / 50.0), -200.0)
        return (0.0, 0.0)

    # ---- VALIDATION (5 unseen profiles) ----
    if name == "val_01_urban_expressway":
        if t_s < 520.0:
            cyc = t_s % 95.0
            return (0.0, 0.0) if cyc < 18.0 else (2600.0 + 1600.0 * abs(p2), 180.0 if cyc < 65.0 else -140.0)
        if t_s < 1280.0:
            return (7800.0 + 2600.0 * abs(p1), 125.0 + 55.0 * p2)
        return (2800.0 + 1200.0 * abs(p3), -130.0 if (t_s % 70.0) < 35.0 else 95.0)

    if name == "val_02_autobahn_fast_soak":
        if t_s < 1380.0:
            return (8800.0 + 2600.0 * abs(p2), 155.0 + 35.0 * abs(p1))
        if t_s < 2100.0:
            return (0.0, 0.0)
        return (7200.0, 120.0)

    if name == "val_03_alpine_switchbacks":
        if t_s < 950.0:
            cyc = t_s % 75.0
            return (2200.0 + 3200.0 * (cyc / 75.0), 225.0 if cyc < 58.0 else -120.0)
        if t_s < 1550.0:
            return (3400.0 + 1400.0 * abs(p2), -175.0)
        return (1500.0, 45.0)

    if name == "val_04_dyno_random_walk":
        if t_s >= state.get("next_switch_s", 0.0):
            state["spd"] = float(rng.choice([0.0, 1200.0, 2800.0, 4800.0, 7500.0, 10200.0, 11800.0]))
            state["trq"] = float(rng.uniform(-200.0, 230.0)) if state["spd"] > 0.0 else 0.0
            state["next_switch_s"] = t_s + float(rng.uniform(40.0, 160.0))
        return (state["spd"], state["trq"])

    if name == "val_05_hot_desert_cruise":
        if t_s < 1350.0:
            return (5200.0 + 3200.0 * abs(p1), 175.0 + 40.0 * p2)
        if t_s < 1850.0:
            return (9500.0, 130.0)
        return (2000.0, 20.0)

    # ---- UNSEEN TEST (5 completely unseen held-out profiles) ----
    if name == "test_01_unseen_urban_suburban":
        if t_s < 640.0:
            cyc = t_s % 108.0
            if cyc < 16.0:
                return (0.0, 0.0)
            if cyc < 58.0:
                return (2400.0 + 1900.0 * abs(p2), 185.0 + 35.0 * p1)
            if cyc < 84.0:
                return (3900.0, 80.0 + 35.0 * p3)
            return (2200.0, -145.0)
        if t_s < 1320.0:
            return (6400.0 + 2200.0 * abs(p1), 110.0 + 55.0 * p2)
        cyc = t_s % 88.0
        return (0.0, 0.0) if cyc < 22.0 else (3100.0, 160.0 if cyc < 62.0 else -135.0)

    if name == "test_02_unseen_autobahn_fw_sprint":
        if t_s < 180.0:
            return (4200.0 + 3000.0 * (t_s / 180.0), 185.0)
        if t_s < 1380.0:
            return (8600.0 + 2800.0 * abs(p2), 155.0 + 35.0 * abs(p1))
        if t_s < 1780.0:
            return (5600.0 + 1200.0 * p3, 55.0 + 30.0 * p2)
        if t_s < 2160.0:
            return (11200.0 - 800.0 * abs(p1), 135.0 + 30.0 * abs(p2))
        return (3000.0, -160.0)

    if name == "test_03_unseen_alpine_pass_regen":
        if t_s < 820.0:
            return (3400.0 + 1500.0 * abs(p2), 200.0 + 30.0 * abs(p1))
        if t_s < 960.0:
            return (0.0, 0.0)
        if t_s < 1540.0:
            return (4100.0 + 1100.0 * abs(p1), -170.0 - 25.0 * abs(p2))
        return (2800.0, 85.0)

    if name == "test_04_unseen_dyno_thermal_pulse":
        speeds = (2200.0, 5800.0, 10800.0, 3800.0, 11400.0, 1800.0)
        spd = speeds[int(t_s // 300.0) % len(speeds)]
        cyc = t_s % 100.0
        if cyc < 45.0:
            trq = 225.0
        elif cyc < 62.0:
            trq = 0.0
        elif cyc < 85.0:
            trq = -185.0
        else:
            trq = 120.0
        return (spd, trq)

    if name == "test_05_unseen_soak_cooldown":
        if t_s < 1350.0:
            # Aggressive sustained heating -> magnet ~165-172 C
            return (6200.0 + 4200.0 * abs(p1), 175.0 + 35.0 * abs(p2))
        if t_s < 2100.0:
            return (0.0, 0.0)  # Extended thermal soak / cool-down
        return (6200.0 + 1800.0 * abs(p2), 145.0)

    raise ValueError(f"Unhandled profile name: {name}")


def compute_te_est_nominal(id_a: float, iq_a: float, pole_pairs: int, psi_pm_nom: float, ld_h: float, lq_h: float) -> float:
    """Measurable torque proxy using ONLY nominal P1 constants and measured (id, iq)."""
    return 1.5 * pole_pairs * (psi_pm_nom * iq_a + (ld_h - lq_h) * id_a * iq_a)


def simulate_profile(args: tuple[ProfileSpec, dict[str, Any]]) -> dict[str, Any]:
    """Simulate a single full thermal drive profile using IPMSMPlant + ReferenceFOCController."""
    spec, base_config = args
    cfg = copy.deepcopy(base_config)

    # Configure per-profile thermal boundary & cold-start initial condition [T_amb, T_amb, T_amb, T_cool_in]
    cfg["thermal"]["T_ambient_c"] = float(spec.t_ambient_c)
    cfg["thermal"]["T_coolant_in_c"] = float(spec.t_coolant_in_c)
    cfg["thermal"]["T_init_c"] = [
        float(spec.t_ambient_c),
        float(spec.t_ambient_c),
        float(spec.t_ambient_c),
        float(spec.t_coolant_in_c),
    ]
    cfg["thermal"]["time_lapse_factor"] = 100.0

    # Allow profiles without active FOC derating to explore 140..175+ deg C magnet temperatures
    if not spec.enable_foc_derating:
        cfg["controller"]["derate_temp_start_c"] = 295.0
        cfg["controller"]["derate_temp_max_c"] = 315.0

    plant = IPMSMPlant(
        cfg,
        ideal_inverter=False,
        use_battery_model=False,
        load_mode="dyno",
        quantize_sensors=True,
        sensor_noise_enabled=True,
        rng_seed=spec.seed,
    )
    plant.set_thermal_time_lapse(100.0)
    foc = ReferenceFOCController(cfg)

    # Nominal P1 constants for strictly measurable Te_est (NN-01)
    pole_pairs = int(cfg["motor"]["pole_pairs"])
    psi_pm_nom = float(cfg["motor"]["psi_pm_20c_vs"])
    ld_nom = float(cfg["motor"]["Ld_h"])
    lq_nom = float(cfg["motor"]["Lq_h"])

    n_samples = int(round(spec.duration_therm_s / spec.dt_therm_s))
    dt_therm = float(spec.dt_therm_s)
    tl_factor = 100.0
    t_pwm_s = plant.inverter.t_pwm_s  # 50 us
    n_burst = 20  # 1.0 ms electrical (~6.3 current-loop time constants @ 1 kHz BW)
    n_avg_tail = 8
    burst_therm_s = n_burst * t_pwm_s * tl_factor  # 0.10 s thermal time
    rem_therm_s = max(0.0, dt_therm - burst_therm_s)

    # Exact discrete EWMA coefficients: alpha_k = 1 - exp(-dt_therm / tau_k)
    alphas = tuple(1.0 - math.exp(-dt_therm / tau) for tau in EWMA_TAUS_S)
    a15, a90, a300, a600 = alphas
    alpha_rad = 1.0 - math.exp(-dt_therm / max(spec.radiator_tau_s, 1.0))
    t_cool_rad_state = float(spec.t_coolant_in_c)

    # Initialize causal EWMA filter bank strictly from cold-start measurable boundary
    ewma_isq = [0.0, 0.0, 0.0, 0.0]
    ewma_usq = [0.0, 0.0, 0.0, 0.0]
    ewma_wabs_90 = 0.0
    ewma_wabs_600 = 0.0
    ewma_pmech_300 = 0.0
    ewma_tcool_90 = float(spec.t_ambient_c)
    ewma_tcool_600 = float(spec.t_ambient_c)

    features = np.zeros((n_samples, len(FEATURE_NAMES)), dtype=np.float64)
    raw_signals = np.zeros((n_samples, len(RAW_SIGNAL_NAMES)), dtype=np.float64)
    targets = np.zeros((n_samples, len(TARGET_NAMES)), dtype=np.float64)

    rng = np.random.default_rng(spec.seed + 99991)
    sched_state: dict[str, float] = {}

    # Reset plant at initial speed
    spd0_rpm, _ = _schedule_drive_command(spec, 0.0, rng, sched_state)
    plant.reset(
        omega_m_rads=spd0_rpm * RPM_TO_RADS,
        t_init_c=cfg["thermal"]["T_init_c"],
        rng_seed=spec.seed,
    )
    foc.reset()

    prev_spd_rpm = spd0_rpm
    for step_idx in range(n_samples):
        t_therm = step_idx * dt_therm

        # Smooth ambient & EV radiator-loop coolant inlet evolution
        frac_t = t_therm / max(spec.duration_therm_s, 1.0)
        tri_env = 1.0 - abs(2.0 * frac_t - 1.0)  # 0 -> 1 -> 0 across profile
        t_amb_now = spec.t_ambient_c + spec.ambient_ramp_delta_c * frac_t
        t_cool_in_now = min(140.0, t_cool_rad_state + spec.coolant_ramp_delta_c * tri_env)
        plant.thermal.t_ambient_c = t_amb_now
        plant.thermal.t_coolant_in_c = t_cool_in_now
        plant.thermal.g_env[1] = plant.thermal.g_samb * t_amb_now
        plant.thermal.g_env[2] = plant.thermal.g_mamb * t_amb_now
        plant.thermal.g_env[3] = plant.thermal.g_cin * t_cool_in_now

        spd_rpm, trq_cmd_nm = _schedule_drive_command(spec, t_therm, rng, sched_state)
        # Smooth speed transitions slightly to avoid unrealistic infinite acceleration jumps
        max_delta_rpm = 1800.0
        spd_rpm = max(prev_spd_rpm - max_delta_rpm, min(prev_spd_rpm + max_delta_rpm, spd_rpm))
        spd_rpm = max(0.0, min(12000.0, spd_rpm))
        prev_spd_rpm = spd_rpm

        plant.omega_m_rads = spd_rpm * RPM_TO_RADS
        plant.sensors.omega_m_rads = plant.omega_m_rads

        # Run genuine 20 kHz / 7 ns / 1 us RK4 switched PWM burst through IPMSMPlant + ReferenceFOCController
        pcu_acc = 0.0
        piron_acc = 0.0
        for k in range(n_burst):
            if spd_rpm <= 1.0 and abs(trq_cmd_nm) <= 1.0:
                # Standby / soak: zero torque, zero current command
                duty = foc.step_current_foc(
                    0.0,
                    plant.sensors,
                    use_temp_adaptation=False,
                    id_ref_override=0.0,
                    iq_ref_override=0.0,
                )
            else:
                duty = foc.step_current_foc(
                    trq_cmd_nm,
                    plant.sensors,
                    use_temp_adaptation=False,
                )
            res = plant.step_pwm_cycle(duty, hold_speed=True)
            if plant.ocp_tripped:
                # Defensive recovery if a sudden command step grazed OCP
                plant.reset_fault()
            if k >= (n_burst - n_avg_tail):
                pcu_acc += res["p_cu_w"]
                piron_acc += res["p_iron_w"]

        pcu_avg = pcu_acc / float(n_avg_tail)
        piron_avg = piron_acc / float(n_avg_tail)

        # Advance 4-node RC thermal network over remaining macro-step (exact Crank-Nicolson)
        if rem_therm_s > 0.0:
            plant.thermal.step(rem_therm_s / tl_factor, pcu_avg, piron_avg, 0.0)
            plant._sample_sensors(rem_therm_s / tl_factor, False)

        # Update dynamic EV radiator coolant-loop reservoir temperature for next step
        if spec.radiator_load_gain_k_per_kw > 0.0:
            p_loss_kw = (pcu_avg + piron_avg) * 1.0e-3
            t_cool_target = min(140.0, spec.t_coolant_in_c + spec.radiator_load_gain_k_per_kw * p_loss_kw)
            t_cool_rad_state += alpha_rad * (t_cool_target - t_cool_rad_state)

        # Extract strictly measurable sensor telemetry (12-bit quantized ADC + encoder + coolant/ambient)
        ia_m = plant.sensors.ia_a
        ib_m = plant.sensors.ib_a
        ic_m = plant.sensors.ic_a
        te_enc = plant.sensors.theta_e_rad
        i_alpha = (2.0 / 3.0) * (ia_m - 0.5 * ib_m - 0.5 * ic_m)
        i_beta = (ib_m - ic_m) * INV_SQRT3
        c_e = math.cos(te_enc)
        s_e = math.sin(te_enc)
        id_meas = i_alpha * c_e + i_beta * s_e
        iq_meas = -i_alpha * s_e + i_beta * c_e

        ud_meas = float(foc.last_vd_v)
        uq_meas = float(foc.last_vq_v)
        omega_meas = float(plant.sensors.omega_m_rads)
        vdc_meas = float(plant.sensors.vdc_v)
        t_cool_meas = float(plant.sensors.t_coolant_c)
        t_amb_meas = float(t_amb_now)
        te_est = compute_te_est_nominal(id_meas, iq_meas, pole_pairs, psi_pm_nom, ld_nom, lq_nom)

        # Strictly measurable instantaneous proxies
        i_sq = id_meas * id_meas + iq_meas * iq_meas
        u_sq = ud_meas * ud_meas + uq_meas * uq_meas
        w_abs = abs(omega_meas)
        p_mech_abs = abs(te_est * omega_meas)

        # Strictly causal multi-timescale EWMA update
        for idx, alpha in enumerate(alphas):
            ewma_isq[idx] += alpha * (i_sq - ewma_isq[idx])
            ewma_usq[idx] += alpha * (u_sq - ewma_usq[idx])
        ewma_wabs_90 += a90 * (w_abs - ewma_wabs_90)
        ewma_wabs_600 += a600 * (w_abs - ewma_wabs_600)
        ewma_pmech_300 += a300 * (p_mech_abs - ewma_pmech_300)
        ewma_tcool_90 += a90 * (t_cool_meas - ewma_tcool_90)
        ewma_tcool_600 += a600 * (t_cool_meas - ewma_tcool_600)

        features[step_idx, :] = (
            i_sq,
            ewma_isq[0],
            ewma_isq[1],
            ewma_isq[2],
            ewma_isq[3],
            ewma_usq[0],
            ewma_usq[1],
            ewma_usq[2],
            ewma_usq[3],
            ewma_wabs_90,
            ewma_wabs_600,
            ewma_pmech_300,
            t_cool_meas,
            ewma_tcool_90,
            ewma_tcool_600,
            t_amb_meas,
        )
        raw_signals[step_idx, :] = (
            t_therm,
            id_meas,
            iq_meas,
            ud_meas,
            uq_meas,
            omega_meas,
            vdc_meas,
            te_est,
            t_cool_meas,
            t_amb_meas,
        )
        targets[step_idx, 0] = float(plant.thermal.t_magnet_c)
        targets[step_idx, 1] = float(plant.thermal.t_winding_c)

    return {
        "spec": spec,
        "features": features,
        "raw_signals": raw_signals,
        "targets": targets,
        "t_mag_min_c": float(np.min(targets[:, 0])),
        "t_mag_max_c": float(np.max(targets[:, 0])),
        "t_wnd_min_c": float(np.min(targets[:, 1])),
        "t_wnd_max_c": float(np.max(targets[:, 1])),
        "ocp_trip_count": int(plant.ocp_trip_count),
    }


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate Ocean Drive E thermal NN dataset (28 whole drive profiles).")
    parser.add_argument("--out-dir", type=Path, default=Path(__file__).resolve().parent, help="Output directory")
    parser.add_argument("--workers", type=int, default=min(10, max(1, (os.cpu_count() or 4) - 2)), help="Parallel worker processes")
    args = parser.parse_args()

    out_dir: Path = args.out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    config = load_config(DEFAULT_CONFIG_PATH)
    config_sha = compute_config_sha256(config)
    specs = build_profile_specs()

    print(f"[generate_dataset] Simulating {len(specs)} full drive profiles using {args.workers} workers...")
    t0 = time.perf_counter()

    work_items = [(s, config) for s in specs]
    results: list[dict[str, Any]] = []
    if args.workers > 1:
        with concurrent.futures.ProcessPoolExecutor(max_workers=args.workers) as ex:
            for res in ex.map(simulate_profile, work_items):
                results.append(res)
    else:
        for item in work_items:
            results.append(simulate_profile(item))

    elapsed_s = time.perf_counter() - t0
    print(f"[generate_dataset] Completed {len(results)} profiles in {elapsed_s:.2f} s")

    # Assemble arrays preserving deterministic profile ordering
    all_features = np.concatenate([r["features"] for r in results], axis=0)
    all_raw = np.concatenate([r["raw_signals"] for r in results], axis=0)
    all_targets = np.concatenate([r["targets"] for r in results], axis=0)
    all_profile_ids = np.concatenate(
        [np.full(r["features"].shape[0], r["spec"].profile_id, dtype=np.int32) for r in results],
        axis=0,
    )
    split_code_map = {"train": 0, "val": 1, "test": 2}
    all_split_codes = np.concatenate(
        [np.full(r["features"].shape[0], split_code_map[r["spec"].split], dtype=np.int32) for r in results],
        axis=0,
    )

    dataset_path = out_dir / "thermal_dataset.npz"
    np.savez_compressed(
        dataset_path,
        features=all_features,
        raw_signals=all_raw,
        targets=all_targets,
        profile_ids=all_profile_ids,
        split_codes=all_split_codes,
        feature_names=np.array(FEATURE_NAMES),
        raw_signal_names=np.array(RAW_SIGNAL_NAMES),
        target_names=np.array(TARGET_NAMES),
        ewma_taus_s=np.array(EWMA_TAUS_S, dtype=np.float64),
    )

    # Verify strict whole-profile disjointness (NN-04 MUSS)
    train_ids = {r["spec"].profile_id for r in results if r["spec"].split == "train"}
    val_ids = {r["spec"].profile_id for r in results if r["spec"].split == "val"}
    test_ids = {r["spec"].profile_id for r in results if r["spec"].split == "test"}
    assert train_ids.isdisjoint(val_ids) and train_ids.isdisjoint(test_ids) and val_ids.isdisjoint(test_ids)

    profile_summaries = []
    for r in results:
        sp: ProfileSpec = r["spec"]
        profile_summaries.append({
            "profile_id": sp.profile_id,
            "name": sp.name,
            "split": sp.split,
            "category": sp.category,
            "samples": int(r["features"].shape[0]),
            "duration_therm_s": sp.duration_therm_s,
            "dt_therm_s": sp.dt_therm_s,
            "t_ambient_c": sp.t_ambient_c,
            "t_coolant_in_c": sp.t_coolant_in_c,
            "coolant_ramp_delta_c": sp.coolant_ramp_delta_c,
            "ambient_ramp_delta_c": sp.ambient_ramp_delta_c,
            "radiator_load_gain_k_per_kw": sp.radiator_load_gain_k_per_kw,
            "radiator_tau_s": sp.radiator_tau_s,
            "enable_foc_derating": sp.enable_foc_derating,
            "seed": sp.seed,
            "t_magnet_min_c": round(r["t_mag_min_c"], 3),
            "t_magnet_max_c": round(r["t_mag_max_c"], 3),
            "t_winding_min_c": round(r["t_wnd_min_c"], 3),
            "t_winding_max_c": round(r["t_wnd_max_c"], 3),
            "ocp_trip_count": r["ocp_trip_count"],
        })

    def split_range(split_name: str) -> dict[str, Any]:
        mask = all_split_codes == split_code_map[split_name]
        return {
            "num_profiles": sum(1 for r in results if r["spec"].split == split_name),
            "num_samples": int(np.sum(mask)),
            "t_magnet_min_c": round(float(np.min(all_targets[mask, 0])), 3),
            "t_magnet_max_c": round(float(np.max(all_targets[mask, 0])), 3),
            "t_winding_min_c": round(float(np.min(all_targets[mask, 1])), 3),
            "t_winding_max_c": round(float(np.max(all_targets[mask, 1])), 3),
        }

    rel_dataset = dataset_path.relative_to(REPO_ROOT).as_posix()
    manifest = {
        "spdx_license_identifier": "MIT",
        "schema_version": "1.0.0",
        "project": "Ocean Drive E",
        "config_path": "sim/reference/configs/p1_default.json",
        "config_sha256": config_sha,
        "dataset_path": rel_dataset,
        "dataset_sha256": sha256_file(dataset_path),
        "split_policy": "strict_whole_profile_disjoint_NN04",
        "thermal_time_lapse_factor": 100.0,
        "dt_therm_s": 2.0,
        "ewma_taus_s": list(EWMA_TAUS_S),
        "feature_names": list(FEATURE_NAMES),
        "raw_signal_names": list(RAW_SIGNAL_NAMES),
        "target_names": list(TARGET_NAMES),
        "strict_measurable_features_only": True,
        "true_temperature_leakage_in_features": False,
        "total_profiles": len(results),
        "total_samples": int(all_features.shape[0]),
        "generation_wall_s": round(elapsed_s, 3),
        "splits": {
            "train": split_range("train"),
            "val": split_range("val"),
            "test": split_range("test"),
        },
        "profiles": profile_summaries,
    }

    manifest_path = out_dir / "dataset_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    print(f"[generate_dataset] Saved {rel_dataset} (SHA-256: {manifest['dataset_sha256'][:16]}...)")
    for sp_name in ("train", "val", "test"):
        st = manifest["splits"][sp_name]
        print(
            f"  split={sp_name:5s}: {st['num_profiles']:2d} profiles, {st['num_samples']:5d} samples | "
            f"T_mag=[{st['t_magnet_min_c']:6.2f}, {st['t_magnet_max_c']:6.2f}] C | "
            f"T_wnd=[{st['t_winding_min_c']:6.2f}, {st['t_winding_max_c']:6.2f}] C"
        )


if __name__ == "__main__":
    main()
