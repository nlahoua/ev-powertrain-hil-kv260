# SPDX-License-Identifier: MIT
"""High-precision float64 IPMSM electric-drive plant and reference FOC simulator (SIM-01..SIM-13).

Implements Ocean Drive E Parameter Set P1 reference physics:
- Exact 2-level 3-phase inverter with 7 ns PL clock edge quantization (142.857143 MHz),
  20 kHz center-aligned triangular PWM carrier, dead-time blanking, current-sign-dependent
  diode/IGBT pole voltages, forward drops & conduction resistances, switching losses,
  step-averaged over each <= 1 us fixed model step.
- IPMSM electrical & mechanical ODEs (RK4) in amplitude-invariant dq coordinates with
  Ld != Lq saliency, optional 2D saturation LUT, Rs(T_winding), psi_PM(T_magnet), and
  Steinmetz iron loss coupled into shaft drag for exact energy conservation.
- Continuous First-Law energy balance tracker (SIM-10, VAL-02).
- 4-node RC thermal network (winding, stator, magnet, coolant) with configurable
  thermal time-lapse scaling 1..100x (SIM-06, SIM-07).
- 12-bit midpoint-sampled current ADC, toggleable 12-bit encoder, 12-bit DC-link ADC,
  and first-order filtered temperature sensors (SIM-05).
- Instantaneous overcurrent protection latch (> 400 A -> all gates OFF until reset_fault(), SIM-13).
- Fault injection: open-switch phase bitmask, sensor offset/gain error, DC-link sag (SIM-09).
- Battery OCV(SOC) - I_dc * R_int model (SIM-12) and longitudinal vehicle load model (SIM-08).
- Reference float64 FOC controller with MTPA, voltage-ellipse field weakening/MTPV,
  thermal derating (CTL-04), and SVPWM modulation.
"""

from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
from scipy.linalg import expm

from .config_loader import DEFAULT_CONFIG_PATH, compute_config_sha256, load_config

SQRT3 = math.sqrt(3.0)
INV_SQRT3 = 1.0 / SQRT3
HALF_SQRT3 = 0.5 * SQRT3
TWO_PI = 2.0 * math.pi
RPM_TO_RADS = TWO_PI / 60.0
RADS_TO_RPM = 60.0 / TWO_PI


# ---------------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------------


@dataclass
class FaultConfig:
    """Runtime fault injection parameters (SIM-09)."""

    # Bits 0..2: Phase A/B/C upper switch open-circuit fault
    # Bits 3..5: Phase A/B/C lower switch open-circuit fault (optional)
    open_switch_phase_bitmask: int = 0
    sensor_offset_a: tuple[float, float, float] = (0.0, 0.0, 0.0)
    sensor_gain_err: tuple[float, float, float] = (0.0, 0.0, 0.0)
    vdc_sag_v: float = 0.0


@dataclass
class SensorReadings:
    """Quantized & noisy sensor telemetry output (SIM-05)."""

    ia_a: float = 0.0
    ib_a: float = 0.0
    ic_a: float = 0.0
    theta_m_rad: float = 0.0
    theta_e_rad: float = 0.0
    omega_m_rads: float = 0.0
    vdc_v: float = 400.0
    t_winding_c: float = 25.0
    t_stator_c: float = 25.0
    t_magnet_c: float = 25.0
    t_coolant_c: float = 40.0
    midpoint_sampled: bool = False


@dataclass
class EnergyBalance:
    """Continuous First-Law energy balance tracker (SIM-10, VAL-02).

    Tracks cumulative energies (J) and last-step average powers (W):
        P_dc = P_inv + P_cu + P_iron + P_fric + P_shaft + dE_mag/dt + dE_kin/dt
    where P_mech = P_shaft + dE_kin/dt is total net mechanical power delivered to load + rotor inertia.
    """

    # Last step average powers (W)
    p_dc_w: float = 0.0
    p_mech_w: float = 0.0
    p_shaft_w: float = 0.0
    p_cu_w: float = 0.0
    p_inv_w: float = 0.0
    p_iron_w: float = 0.0
    p_fric_w: float = 0.0
    de_mag_dt_w: float = 0.0
    de_kin_dt_w: float = 0.0

    # Cumulative energies (J)
    e_dc_j: float = 0.0
    e_shaft_j: float = 0.0
    e_cu_j: float = 0.0
    e_inv_j: float = 0.0
    e_iron_j: float = 0.0
    e_fric_j: float = 0.0
    e_mag_start_j: float = 0.0
    e_mag_end_j: float = 0.0
    e_kin_start_j: float = 0.0
    e_kin_end_j: float = 0.0
    duration_s: float = 0.0

    def reset(self, e_mag_j: float, e_kin_j: float) -> None:
        self.p_dc_w = 0.0
        self.p_mech_w = 0.0
        self.p_shaft_w = 0.0
        self.p_cu_w = 0.0
        self.p_inv_w = 0.0
        self.p_iron_w = 0.0
        self.p_fric_w = 0.0
        self.de_mag_dt_w = 0.0
        self.de_kin_dt_w = 0.0
        self.e_dc_j = 0.0
        self.e_shaft_j = 0.0
        self.e_cu_j = 0.0
        self.e_inv_j = 0.0
        self.e_iron_j = 0.0
        self.e_fric_j = 0.0
        self.e_mag_start_j = float(e_mag_j)
        self.e_mag_end_j = float(e_mag_j)
        self.e_kin_start_j = float(e_kin_j)
        self.e_kin_end_j = float(e_kin_j)
        self.duration_s = 0.0

    @property
    def delta_e_mag_j(self) -> float:
        return self.e_mag_end_j - self.e_mag_start_j

    @property
    def delta_e_kin_j(self) -> float:
        return self.e_kin_end_j - self.e_kin_start_j

    @property
    def e_mech_j(self) -> float:
        return self.e_shaft_j + self.delta_e_kin_j

    @property
    def balance_residual_j(self) -> float:
        accounted = (
            self.e_inv_j
            + self.e_cu_j
            + self.e_iron_j
            + self.e_fric_j
            + self.e_shaft_j
            + self.delta_e_mag_j
            + self.delta_e_kin_j
        )
        return self.e_dc_j - accounted

    @property
    def balance_error_pct(self) -> float:
        denom = max(abs(self.e_dc_j), abs(self.e_mech_j), 1.0)
        return 100.0 * abs(self.balance_residual_j) / denom

    @property
    def step_balance_error_pct(self) -> float:
        accounted = (
            self.p_inv_w
            + self.p_cu_w
            + self.p_iron_w
            + self.p_fric_w
            + self.p_shaft_w
            + self.de_mag_dt_w
            + self.de_kin_dt_w
        )
        denom = max(abs(self.p_dc_w), abs(self.p_mech_w), 1.0)
        return 100.0 * abs(self.p_dc_w - accounted) / denom

    def summary(self) -> dict[str, float]:
        dur = max(self.duration_s, 1e-12)
        return {
            "duration_s": self.duration_s,
            "p_dc_avg_w": self.e_dc_j / dur,
            "p_mech_avg_w": self.e_mech_j / dur,
            "p_shaft_avg_w": self.e_shaft_j / dur,
            "p_cu_avg_w": self.e_cu_j / dur,
            "p_inv_avg_w": self.e_inv_j / dur,
            "p_iron_avg_w": self.e_iron_j / dur,
            "p_fric_avg_w": self.e_fric_j / dur,
            "de_mag_dt_avg_w": self.delta_e_mag_j / dur,
            "de_kin_dt_avg_w": self.delta_e_kin_j / dur,
            "e_dc_j": self.e_dc_j,
            "e_mech_j": self.e_mech_j,
            "e_cu_j": self.e_cu_j,
            "e_inv_j": self.e_inv_j,
            "e_iron_j": self.e_iron_j,
            "e_fric_j": self.e_fric_j,
            "delta_e_mag_j": self.delta_e_mag_j,
            "delta_e_kin_j": self.delta_e_kin_j,
            "balance_residual_j": self.balance_residual_j,
            "balance_error_pct": self.balance_error_pct,
        }


# ---------------------------------------------------------------------------
# Sub-models: Saturation LUT, Thermal Network, Battery, Vehicle, Inverter
# ---------------------------------------------------------------------------


class SaturationLUT:
    """Optional 2D bilinear saturation table for Ld(|id|, |iq|) and Lq(|id|, |iq|)."""

    def __init__(self, lut_cfg: Mapping[str, Any]) -> None:
        self.id_axis = np.asarray(lut_cfg["id_abs_a"], dtype=np.float64)
        self.iq_axis = np.asarray(lut_cfg["iq_abs_a"], dtype=np.float64)
        self.ld_grid = np.asarray(lut_cfg["Ld_h_grid"], dtype=np.float64)
        self.lq_grid = np.asarray(lut_cfg["Lq_h_grid"], dtype=np.float64)

    @staticmethod
    def _interp2d(axis_x: np.ndarray, axis_y: np.ndarray, grid: np.ndarray, x: float, y: float) -> float:
        xc = float(min(max(x, axis_x[0]), axis_x[-1]))
        yc = float(min(max(y, axis_y[0]), axis_y[-1]))
        ix = int(np.searchsorted(axis_x, xc, side="right")) - 1
        iy = int(np.searchsorted(axis_y, yc, side="right")) - 1
        ix = max(0, min(ix, len(axis_x) - 2))
        iy = max(0, min(iy, len(axis_y) - 2))
        tx = (xc - axis_x[ix]) / (axis_x[ix + 1] - axis_x[ix])
        ty = (yc - axis_y[iy]) / (axis_y[iy + 1] - axis_y[iy])
        g00 = grid[ix, iy]
        g10 = grid[ix + 1, iy]
        g01 = grid[ix, iy + 1]
        g11 = grid[ix + 1, iy + 1]
        return float(
            (1.0 - tx) * (1.0 - ty) * g00
            + tx * (1.0 - ty) * g10
            + (1.0 - tx) * ty * g01
            + tx * ty * g11
        )

    def apparent_inductances(self, id_a: float, iq_a: float) -> tuple[float, float]:
        aid = abs(id_a)
        aiq = abs(iq_a)
        ld = self._interp2d(self.id_axis, self.iq_axis, self.ld_grid, aid, aiq)
        lq = self._interp2d(self.id_axis, self.iq_axis, self.lq_grid, aid, aiq)
        return ld, lq

    def differential_inductance_matrix(self, id_a: float, iq_a: float) -> tuple[float, float, float, float]:
        """Return (Ldd, Ldq, Lqd, Lqq) = Jacobian d(psi_d, psi_q)/d(id, iq)."""
        eps = 1.0e-2
        ld_p, lq_p = self.apparent_inductances(id_a + eps, iq_a)
        ld_m, lq_m = self.apparent_inductances(id_a - eps, iq_a)
        dpsi_d_did = ((id_a + eps) * ld_p - (id_a - eps) * ld_m) / (2.0 * eps)
        dpsi_q_did = (iq_a * lq_p - iq_a * lq_m) / (2.0 * eps)

        ld_p, lq_p = self.apparent_inductances(id_a, iq_a + eps)
        ld_m, lq_m = self.apparent_inductances(id_a, iq_a - eps)
        dpsi_d_diq = (id_a * ld_p - id_a * ld_m) / (2.0 * eps)
        dpsi_q_diq = ((iq_a + eps) * lq_p - (iq_a - eps) * lq_m) / (2.0 * eps)
        return dpsi_d_did, dpsi_d_diq, dpsi_q_did, dpsi_q_diq


class ThermalNetwork4Node:
    """4-node RC lumped thermal network: [winding, stator, magnet, coolant] (SIM-06, SIM-07)."""

    NODE_NAMES = ("winding", "stator", "magnet", "coolant")

    def __init__(self, th_cfg: Mapping[str, Any], t_init_override: Sequence[float] | None = None) -> None:
        self.t_ambient_c = float(th_cfg["T_ambient_c"])
        self.t_coolant_in_c = float(th_cfg["T_coolant_in_c"])

        c_map = th_cfg["C_j_per_k"]
        self.c_w = float(c_map["winding"])
        self.c_s = float(c_map["stator"])
        self.c_m = float(c_map["magnet"])
        self.c_c = float(c_map["coolant"])

        g_map = th_cfg["G_w_per_k"]
        self.g_ws = float(g_map["winding_stator"])
        self.g_wc = float(g_map["winding_coolant"])
        self.g_sc = float(g_map["stator_coolant"])
        self.g_sm = float(g_map["stator_magnet"])
        self.g_samb = float(g_map["stator_ambient"])
        self.g_mamb = float(g_map["magnet_ambient"])
        self.g_cin = float(g_map["coolant_inlet"])

        split = th_cfg.get("iron_loss_split", {"stator": 0.85, "magnet": 0.15})
        self.iron_stator_frac = float(split["stator"])
        self.iron_magnet_frac = float(split["magnet"])

        self.time_lapse_min = float(th_cfg.get("time_lapse_min", 1.0))
        self.time_lapse_max = float(th_cfg.get("time_lapse_max", 100.0))
        self.time_lapse_factor = float(th_cfg.get("time_lapse_factor", 1.0))

        t_init = t_init_override if t_init_override is not None else th_cfg.get("T_init_c", [25.0, 25.0, 25.0, 40.0])
        self.t_winding_c = float(t_init[0])
        self.t_stator_c = float(t_init[1])
        self.t_magnet_c = float(t_init[2])
        self.t_coolant_c = float(t_init[3])

        # Prebuild linear system matrices C * dT/dt = -G * T + g_env + P
        self.C_mat = np.diag([self.c_w, self.c_s, self.c_m, self.c_c])
        self.G_mat = np.array(
            [
                [self.g_ws + self.g_wc, -self.g_ws, 0.0, -self.g_wc],
                [-self.g_ws, self.g_ws + self.g_sc + self.g_sm + self.g_samb, -self.g_sm, -self.g_sc],
                [0.0, -self.g_sm, self.g_sm + self.g_mamb, 0.0],
                [-self.g_wc, -self.g_sc, 0.0, self.g_wc + self.g_sc + self.g_cin],
            ],
            dtype=np.float64,
        )
        self.g_env = np.array(
            [
                0.0,
                self.g_samb * self.t_ambient_c,
                self.g_mamb * self.t_ambient_c,
                self.g_cin * self.t_coolant_in_c,
            ],
            dtype=np.float64,
        )

    def set_time_lapse(self, factor: float) -> None:
        f = float(factor)
        if not (self.time_lapse_min <= f <= self.time_lapse_max):
            raise ValueError(
                f"thermal time_lapse_factor={f} outside [{self.time_lapse_min}, {self.time_lapse_max}]"
            )
        self.time_lapse_factor = f

    @property
    def temps_c(self) -> tuple[float, float, float, float]:
        return (self.t_winding_c, self.t_stator_c, self.t_magnet_c, self.t_coolant_c)

    def set_temps(self, temps_c: Sequence[float]) -> None:
        self.t_winding_c = float(temps_c[0])
        self.t_stator_c = float(temps_c[1])
        self.t_magnet_c = float(temps_c[2])
        self.t_coolant_c = float(temps_c[3])

    def step(self, dt_s: float, p_cu_w: float, p_iron_w: float, p_inv_w: float = 0.0) -> None:
        """Advance thermal state by dt_s * time_lapse_factor.

        Uses fast explicit scalar Euler for microsecond steps (dt_eff <= 0.05 s) and
        unconditionally stable Crank-Nicolson (trapezoidal) for larger standalone steps.
        """
        dt_eff = dt_s * self.time_lapse_factor
        p_w = p_cu_w
        p_s = p_iron_w * self.iron_stator_frac
        p_m = p_iron_w * self.iron_magnet_frac
        p_c = 0.0  # Inverter has dedicated coldplate upstream of coolant inlet

        if dt_eff <= 0.05:
            tw = self.t_winding_c
            ts = self.t_stator_c
            tm = self.t_magnet_c
            tc = self.t_coolant_c

            q_w = p_w + self.g_ws * (ts - tw) + self.g_wc * (tc - tw)
            q_s = (
                p_s
                + self.g_ws * (tw - ts)
                + self.g_sc * (tc - ts)
                + self.g_sm * (tm - ts)
                + self.g_samb * (self.t_ambient_c - ts)
            )
            q_m = p_m + self.g_sm * (ts - tm) + self.g_mamb * (self.t_ambient_c - tm)
            q_c = p_c + self.g_wc * (tw - tc) + self.g_sc * (ts - tc) + self.g_cin * (self.t_coolant_in_c - tc)

            self.t_winding_c = tw + (dt_eff / self.c_w) * q_w
            self.t_stator_c = ts + (dt_eff / self.c_s) * q_s
            self.t_magnet_c = tm + (dt_eff / self.c_m) * q_m
            self.t_coolant_c = tc + (dt_eff / self.c_c) * q_c
        else:
            # Implicit trapezoidal rule for arbitrarily large standalone dt
            t_vec = np.array([self.t_winding_c, self.t_stator_c, self.t_magnet_c, self.t_coolant_c], dtype=np.float64)
            rhs_const = self.g_env + np.array([p_w, p_s, p_m, p_c], dtype=np.float64)
            lhs = self.C_mat + 0.5 * dt_eff * self.G_mat
            rhs = (self.C_mat - 0.5 * dt_eff * self.G_mat) @ t_vec + dt_eff * rhs_const
            t_next = np.linalg.solve(lhs, rhs)
            self.t_winding_c, self.t_stator_c, self.t_magnet_c, self.t_coolant_c = (
                float(t_next[0]),
                float(t_next[1]),
                float(t_next[2]),
                float(t_next[3]),
            )

    def compute_time_constants_s(self) -> np.ndarray:
        """Return sorted eigenmode time constants (s) of the 4-node network at 1x speed."""
        a_mat = -np.linalg.solve(self.C_mat, self.G_mat)
        eigvals = np.linalg.eigvals(a_mat)
        return np.sort(-1.0 / np.real(eigvals))

    def compute_magnet_step_tau_s(self) -> float:
        """Compute exact 63.212% step-response time constant of the magnet node (s) at 1x speed."""
        a_mat = -np.linalg.solve(self.C_mat, self.G_mat)
        t_ss = np.linalg.solve(self.G_mat, np.array([0.0, 0.0, 100.0, 0.0], dtype=np.float64))
        target = (1.0 - math.exp(-1.0)) * float(t_ss[2])
        lo, hi = 0.0, 3000.0
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            tm = float(((np.eye(4) - expm(a_mat * mid)) @ t_ss)[2])
            if tm < target:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)


class BatteryModel:
    """Series-resistance + OCV(SOC) traction battery model (SIM-12)."""

    def __init__(self, batt_cfg: Mapping[str, Any]) -> None:
        self.soc_init = float(batt_cfg["soc_init"])
        self.soc = self.soc_init
        self.capacity_ah = float(batt_cfg["capacity_ah"])
        self.r_int_ohm = float(batt_cfg["r_int_ohm"])
        self.soc_lut = np.asarray(batt_cfg["ocv_soc_lut"]["soc"], dtype=np.float64)
        self.ocv_lut = np.asarray(batt_cfg["ocv_soc_lut"]["ocv_v"], dtype=np.float64)

    def reset(self, soc: float | None = None) -> None:
        self.soc = self.soc_init if soc is None else float(min(max(soc, 0.0), 1.0))

    def ocv(self, soc: float | None = None) -> float:
        s = self.soc if soc is None else float(soc)
        return float(np.interp(s, self.soc_lut, self.ocv_lut))

    def terminal_voltage(self, i_dc_a: float, vdc_sag_v: float = 0.0, vdc_min_v: float = 150.0) -> float:
        return max(vdc_min_v, self.ocv() - i_dc_a * self.r_int_ohm - vdc_sag_v)

    def step(self, dt_s: float, i_dc_a: float) -> None:
        dsoc = -(i_dc_a * dt_s) / (3600.0 * self.capacity_ah)
        self.soc = min(max(self.soc + dsoc, 0.0), 1.0)


class VehicleModel:
    """Longitudinal EV road-load and reflected inertia model (SIM-08)."""

    def __init__(self, veh_cfg: Mapping[str, Any]) -> None:
        self.mass_kg = float(veh_cfg["mass_kg"])
        self.cd_a_m2 = float(veh_cfg["cd_a_m2"])
        self.c_rr = float(veh_cfg["c_rr"])
        self.wheel_radius_m = float(veh_cfg["wheel_radius_m"])
        self.gear_ratio = float(veh_cfg["gear_ratio"])
        self.drivetrain_eff = float(veh_cfg["drivetrain_eff"])
        self.air_density_kgm3 = float(veh_cfg.get("air_density_kgm3", 1.225))
        self.gravity_ms2 = float(veh_cfg.get("gravity_ms2", 9.81))

    def motor_speed_to_vehicle_mps(self, omega_m_rads: float) -> float:
        return (omega_m_rads / self.gear_ratio) * self.wheel_radius_m

    def reflected_inertia_kgm2(self) -> float:
        ratio = self.wheel_radius_m / self.gear_ratio
        return self.mass_kg * ratio * ratio

    def load_torque_nm(self, omega_m_rads: float, road_grade_rad: float = 0.0) -> float:
        v = self.motor_speed_to_vehicle_mps(omega_m_rads)
        f_aero = 0.5 * self.air_density_kgm3 * self.cd_a_m2 * v * abs(v)
        f_rr = self.c_rr * self.mass_kg * self.gravity_ms2 * math.cos(road_grade_rad) * math.tanh(v / 0.1)
        f_grade = self.mass_kg * self.gravity_ms2 * math.sin(road_grade_rad)
        f_total = f_aero + f_rr + f_grade
        t_wheel = f_total * self.wheel_radius_m
        if f_total * omega_m_rads >= 0.0:
            return t_wheel / (self.gear_ratio * self.drivetrain_eff)
        return (t_wheel * self.drivetrain_eff) / self.gear_ratio


def _overlap(a0: float, a1: float, b0: float, b1: float) -> float:
    lo = a0 if a0 > b0 else b0
    hi = a1 if a1 < b1 else b1
    return hi - lo if hi > lo else 0.0


class TwoLevelInverter:
    """Exact 2-level 3-phase inverter with 7 ns PL clock edge grid & center-aligned PWM."""

    def __init__(self, inv_cfg: Mapping[str, Any], ideal_inverter: bool = False) -> None:
        self.vdc_nom_v = float(inv_cfg["vdc_nom_v"])
        self.vdc_min_v = float(inv_cfg.get("vdc_min_v", 150.0))
        self.f_pwm_hz = float(inv_cfg["f_pwm_hz"])
        self.t_pwm_s = 1.0 / self.f_pwm_hz
        self.f_pl_clk_hz = float(inv_cfg.get("f_pl_clk_hz", 142857143.0))
        self.t_clk_s = 1.0 / self.f_pl_clk_hz
        self.t_dead_s = float(inv_cfg["t_dead_s"])
        self.t_dead_min_s = float(inv_cfg.get("t_dead_min_s", 0.1e-6))
        self.t_dead_max_s = float(inv_cfg.get("t_dead_max_s", 2.0e-6))
        self.v_ce_sat_v = float(inv_cfg["v_ce_sat_v"])
        self.r_ce_ohm = float(inv_cfg["r_ce_ohm"])
        self.v_diode_v = float(inv_cfg["v_diode_v"])
        self.r_diode_ohm = float(inv_cfg["r_diode_ohm"])
        self.e_sw_on_j = float(inv_cfg.get("e_sw_on_j", 0.0015))
        self.e_sw_off_j = float(inv_cfg.get("e_sw_off_j", 0.0010))
        self.sw_v_ref_v = float(inv_cfg.get("sw_v_ref_v", 400.0))
        self.sw_i_ref_a = float(inv_cfg.get("sw_i_ref_a", 300.0))
        self.i_ocp_trip_a = float(inv_cfg["i_ocp_trip_a"])
        self.ideal_inverter = bool(ideal_inverter)

    def phase_edge_schedule(self, duty: float) -> tuple[float, float, float, float, float, float, float]:
        """Compute quantized high-side and low-side ON intervals in [0, T_pwm] for one phase.

        Returns tuple:
            (h0, h1, l0a, l1a, l0b, l1b, sw_events_time_on_off_flag)
        where:
            High-side ON interval is [h0, h1)
            Low-side ON intervals are [l0a, l1a) U [l0b, l1b)
            t_on_edge, t_off_edge are embedded via h0/h1 for switching event counting.
        """
        t_pwm = self.t_pwm_s
        if duty <= 0.0:
            return (0.0, 0.0, 0.0, t_pwm, 0.0, 0.0, 0.0)
        if duty >= 1.0:
            return (0.0, t_pwm, 0.0, 0.0, 0.0, 0.0, 0.0)

        half_t = 0.5 * t_pwm
        tau_on_id = half_t * (1.0 - duty)
        tau_off_id = half_t * (1.0 + duty)

        if self.ideal_inverter:
            tau_on = tau_on_id
            tau_off = tau_off_id
            t_d = 0.0
        else:
            t_clk = self.t_clk_s
            tau_on = round(tau_on_id / t_clk) * t_clk
            tau_off = round(tau_off_id / t_clk) * t_clk
            t_d = round(self.t_dead_s / t_clk) * t_clk
            if tau_on < 0.0:
                tau_on = 0.0
            if tau_off > t_pwm:
                tau_off = t_pwm

        # High-side ON interval: rising edge delayed by dead-time t_d
        h0 = tau_on + t_d
        h1 = tau_off
        if h0 >= h1:
            h0, h1 = 0.0, 0.0

        # Low-side ON interval(s): turns OFF at tau_on, turns ON at (tau_off + t_d) mod T_pwm
        low_dur = t_pwm - (tau_off - tau_on)
        if low_dur <= t_d:
            l0a, l1a, l0b, l1b = 0.0, 0.0, 0.0, 0.0
        else:
            t_l_on = tau_off + t_d
            if t_l_on < t_pwm:
                l0a, l1a = 0.0, tau_on
                l0b, l1b = t_l_on, t_pwm
            else:
                l0a, l1a = t_l_on - t_pwm, tau_on
                l0b, l1b = 0.0, 0.0

        has_sw = 1.0 if (h1 > h0 and (l1a > l0a or l1b > l0b)) else 0.0
        return (h0, h1, l0a, l1a, l0b, l1b, has_sw)

    def step_fractions_from_schedule(
        self,
        sched: tuple[float, float, float, float, float, float, float],
        tau0: float,
        tau1: float,
        ocp_tripped: bool,
    ) -> tuple[float, float, float, int, int]:
        """Compute exact (f_H, f_L, f_D, n_sw_on, n_sw_off) averaged over [tau0, tau1] within [0, T_pwm]."""
        if ocp_tripped:
            return (0.0, 0.0, 1.0, 0, 0)

        h0, h1, l0a, l1a, l0b, l1b, has_sw = sched
        dt = tau1 - tau0
        inv_dt = 1.0 / dt

        ov_h = _overlap(h0, h1, tau0, tau1) if h1 > h0 else 0.0
        ov_l = (_overlap(l0a, l1a, tau0, tau1) if l1a > l0a else 0.0) + (
            _overlap(l0b, l1b, tau0, tau1) if l1b > l0b else 0.0
        )

        f_h = ov_h * inv_dt
        f_l = ov_l * inv_dt
        f_d = 1.0 - f_h - f_l
        if f_d < 0.0:
            f_d = 0.0

        n_on = 0
        n_off = 0
        if has_sw > 0.5 and not self.ideal_inverter:
            # Count hard turn-on/turn-off IGBT transitions inside [tau0, tau1)
            if tau0 <= h0 < tau1:
                n_on += 1
            if tau0 <= h1 < tau1:
                n_off += 1
        return (f_h, f_l, f_d, n_on, n_off)

    def evaluate_leg(
        self,
        i_phase: float,
        f_h: float,
        f_l: float,
        f_d: float,
        n_on: int,
        n_off: int,
        vdc: float,
        dt_s: float,
        open_upper: bool = False,
        open_lower: bool = False,
    ) -> tuple[float, float, float, float]:
        """Return (v_pole, i_dc_cond, p_cond, p_sw) for one inverter leg.

        Guarantees exact identity:
            vdc * i_dc_cond - v_pole * i_phase == p_cond
        to machine precision for every sign of i_phase and every fault state.
        """
        if self.ideal_inverter and not open_upper and not open_lower:
            # Ideal lossless inverter: v_pole = f_H * Vdc (for zero dead-time, f_D=0)
            if f_d > 1e-9:
                # OCP tripped even in ideal mode: freewheel through ideal lossless diodes
                if i_phase >= 0.0:
                    return (0.0, 0.0, 0.0, 0.0)
                return (vdc, i_phase, 0.0, 0.0)
            return (f_h * vdc, f_h * i_phase, 0.0, 0.0)

        v_ce = 0.0 if self.ideal_inverter else self.v_ce_sat_v
        r_ce = 0.0 if self.ideal_inverter else self.r_ce_ohm
        v_d = 0.0 if self.ideal_inverter else self.v_diode_v
        r_d = 0.0 if self.ideal_inverter else self.r_diode_ohm

        # Apply open-switch fault: an open upper IGBT blocks positive conduction during HIGH;
        # an open lower IGBT blocks negative conduction during LOW.
        eff_fh = f_h
        eff_fl = f_l
        eff_fd = f_d
        if open_upper and i_phase >= 0.0:
            eff_fd += eff_fh
            eff_fh = 0.0
        if open_lower and i_phase < 0.0:
            eff_fd += eff_fl
            eff_fl = 0.0

        if i_phase >= 0.0:
            # HIGH -> upper IGBT (S_H); LOW or DEAD -> lower diode (D_L)
            v_h = vdc - v_ce - r_ce * i_phase
            v_ld = -(v_d + r_d * i_phase)
            f_ld = eff_fl + eff_fd
            v_pole = eff_fh * v_h + f_ld * v_ld
            i_dc_cond = eff_fh * i_phase
            p_cond = (eff_fh * (v_ce + r_ce * i_phase) + f_ld * (v_d + r_d * i_phase)) * i_phase
        else:
            # HIGH or DEAD -> upper diode (D_H); LOW -> lower IGBT (S_L)
            abs_i = -i_phase
            v_hd = vdc + v_d + r_d * abs_i
            v_l = v_ce + r_ce * abs_i
            f_hd = eff_fh + eff_fd
            v_pole = f_hd * v_hd + eff_fl * v_l
            i_dc_cond = f_hd * i_phase
            p_cond = (f_hd * (v_d + r_d * abs_i) + eff_fl * (v_ce + r_ce * abs_i)) * abs_i

        # Switching loss (drawn from DC link during transitions)
        p_sw = 0.0
        if (n_on or n_off) and not self.ideal_inverter:
            scale = (vdc / self.sw_v_ref_v) * (abs(i_phase) / self.sw_i_ref_a)
            e_sw = (n_on * self.e_sw_on_j + n_off * self.e_sw_off_j) * scale
            p_sw = e_sw / dt_s

        return (v_pole, i_dc_cond, p_cond, p_sw)


# ---------------------------------------------------------------------------
# Analytical IPMSM & MTPA / Field-Weakening / MTPV Helpers
# ---------------------------------------------------------------------------


def mtpa_currents_for_is(i_s: float, psi_pm: float, ld: float, lq: float) -> tuple[float, float]:
    """Return exact analytical MTPA (id, iq) for stator current amplitude |i_s| >= 0 (positive torque)."""
    i_mag = abs(i_s)
    if i_mag <= 1e-12:
        return (0.0, 0.0)
    delta_l = ld - lq
    if abs(delta_l) <= 1e-12:
        return (0.0, i_mag)
    # For IPMSM with Ld < Lq (delta_l < 0), id < 0 produces positive reluctance torque
    id_val = (-psi_pm + math.sqrt(psi_pm * psi_pm + 8.0 * delta_l * delta_l * i_mag * i_mag)) / (4.0 * delta_l)
    id_val = max(-i_mag, min(i_mag, id_val))
    iq_val = math.sqrt(max(0.0, i_mag * i_mag - id_val * id_val))
    return (id_val, iq_val)


def ipmsm_torque(id_a: float, iq_a: float, psi_pm: float, ld: float, lq: float, pole_pairs: int) -> float:
    """Electromagnetic torque Te = 1.5 * p * (psi_pm * iq + (Ld - Lq) * id * iq)."""
    return 1.5 * pole_pairs * (psi_pm * iq_a + (ld - lq) * id_a * iq_a)


def mtpa_currents_for_torque(
    t_ref: float,
    psi_pm: float,
    ld: float,
    lq: float,
    pole_pairs: int,
    i_max: float,
) -> tuple[float, float]:
    """Invert MTPA torque curve T(Is) -> (id, iq) clamped to |Is| <= i_max."""
    if abs(t_ref) <= 1e-12 or i_max <= 1e-12:
        return (0.0, 0.0)
    sign = 1.0 if t_ref >= 0.0 else -1.0
    t_abs = abs(t_ref)

    id_max, iq_max = mtpa_currents_for_is(i_max, psi_pm, ld, lq)
    t_max = ipmsm_torque(id_max, iq_max, psi_pm, ld, lq, pole_pairs)
    if t_abs >= t_max:
        return (id_max, sign * iq_max)

    lo, hi = 0.0, i_max
    for _ in range(32):
        mid = 0.5 * (lo + hi)
        id_m, iq_m = mtpa_currents_for_is(mid, psi_pm, ld, lq)
        if ipmsm_torque(id_m, iq_m, psi_pm, ld, lq, pole_pairs) < t_abs:
            lo = mid
        else:
            hi = mid
    id_f, iq_f = mtpa_currents_for_is(0.5 * (lo + hi), psi_pm, ld, lq)
    return (id_f, sign * iq_f)


def _steady_voltage_sq(
    id_a: float,
    iq_a: float,
    omega_e: float,
    rs: float,
    ld: float,
    lq: float,
    psi_pm: float,
) -> float:
    vd = rs * id_a - omega_e * lq * iq_a
    vq = rs * iq_a + omega_e * (ld * id_a + psi_pm)
    return vd * vd + vq * vq


def _iq_voltage_limit(
    id_a: float,
    sign_iq: float,
    omega_e: float,
    v_lim: float,
    rs: float,
    ld: float,
    lq: float,
    psi_pm: float,
) -> float | None:
    """Solve |v_s(id, iq)|^2 = v_lim^2 for iq with chosen sign_iq (+1 or -1).

    Returns max feasible |iq| >= 0 along the requested torque sign, or None if id lies outside the ellipse.
    """
    psi_d = ld * id_a + psi_pm
    a = rs * rs + (omega_e * lq) ** 2
    b = 2.0 * rs * omega_e * (psi_d - lq * id_a)
    c = (rs * id_a) ** 2 + (omega_e * psi_d) ** 2 - v_lim * v_lim
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        return None
    sqrt_d = math.sqrt(disc)
    r1 = (-b - sqrt_d) / (2.0 * a)
    r2 = (-b + sqrt_d) / (2.0 * a)
    if sign_iq >= 0.0:
        if r2 < 0.0:
            return None
        return r2
    else:
        if r1 > 0.0:
            return None
        return -r1


def optimal_dq_currents(
    t_ref: float,
    omega_e: float,
    vdc: float,
    rs: float,
    ld: float,
    lq: float,
    psi_pm: float,
    pole_pairs: int,
    i_max: float,
    v_util: float = 0.96,
) -> tuple[float, float, bool]:
    """Compute optimal (id_ref, iq_ref, in_field_weakening) satisfying current circle + voltage ellipse.

    Handles MTPA, field weakening along the voltage ellipse, and high-speed MTPV automatically.
    """
    v_lim = v_util * vdc * INV_SQRT3
    if i_max <= 1e-9 or v_lim <= 1e-6:
        return (0.0, 0.0, False)

    # 1. Start with MTPA candidate
    id_mtpa, iq_mtpa = mtpa_currents_for_torque(t_ref, psi_pm, ld, lq, pole_pairs, i_max)
    if _steady_voltage_sq(id_mtpa, iq_mtpa, omega_e, rs, ld, lq, psi_pm) <= v_lim * v_lim:
        return (id_mtpa, iq_mtpa, False)

    # 2. Field weakening active: voltage ellipse constrains operation
    sign_iq = 1.0 if t_ref >= 0.0 else -1.0
    t_abs = abs(t_ref)

    # Zero-torque high-speed back-EMF suppression (above no-load corner speed)
    if t_abs <= 1e-9:
        # Need |v(id, 0)| <= v_lim -> solve for least-negative id
        # (rs^2 + (we*Ld)^2)*id^2 + 2*we^2*Ld*psi_pm*id + (we*psi_pm)^2 - v_lim^2 = 0
        a = rs * rs + (omega_e * ld) ** 2
        b = 2.0 * (omega_e * omega_e) * ld * psi_pm
        c = (omega_e * psi_pm) ** 2 - v_lim * v_lim
        disc = max(0.0, b * b - 4.0 * a * c)
        id_zero = (-b + math.sqrt(disc)) / (2.0 * a)
        id_zero = max(-i_max, min(0.0, id_zero))
        return (id_zero, 0.0, True)

    # Find feasible id range inside both current circle [-i_max, 0] and voltage ellipse
    # Center of voltage ellipse on d-axis is near id_ch = -psi_pm / ld
    id_lo = -i_max
    id_hi = id_mtpa  # We know id_mtpa violates voltage limit, so feasible id is < id_mtpa

    def max_feasible_iq_and_t(id_val: float) -> tuple[float, float]:
        iq_v = _iq_voltage_limit(id_val, sign_iq, omega_e, v_lim, rs, ld, lq, psi_pm)
        if iq_v is None:
            return (-1.0, -1.0)
        iq_c = math.sqrt(max(0.0, i_max * i_max - id_val * id_val))
        iq_lim = min(iq_v, iq_c)
        te = abs(ipmsm_torque(id_val, sign_iq * iq_lim, psi_pm, ld, lq, pole_pairs))
        return (iq_lim, te)

    # Coarse scan (48 points) to locate global maximum feasible torque (handles FW + MTPV seamlessly)
    n_grid = 48
    best_id = -min(i_max, psi_pm / ld)
    best_iq = 0.0
    best_t = -1.0
    first_feas_id = None

    step_id = (id_hi - id_lo) / n_grid
    for k in range(n_grid + 1):
        cand_id = id_lo + k * step_id
        iq_lim, te = max_feasible_iq_and_t(cand_id)
        if te >= 0.0:
            if first_feas_id is None:
                first_feas_id = cand_id
            if te > best_t:
                best_t = te
                best_id = cand_id
                best_iq = iq_lim

    # Refine peak torque point with golden-section search in [best_id - step_id, best_id + step_id]
    a_g = max(id_lo, best_id - step_id)
    b_g = min(id_hi, best_id + step_id)
    phi = 0.5 * (math.sqrt(5.0) - 1.0)
    for _ in range(20):
        c_g = b_g - phi * (b_g - a_g)
        d_g = a_g + phi * (b_g - a_g)
        _, tc = max_feasible_iq_and_t(c_g)
        _, td = max_feasible_iq_and_t(d_g)
        if tc > td:
            b_g = d_g
        else:
            a_g = c_g
    peak_id = 0.5 * (a_g + b_g)
    peak_iq, peak_t = max_feasible_iq_and_t(peak_id)
    if peak_t < best_t:
        peak_id, peak_iq, peak_t = best_id, best_iq, best_t

    if peak_t <= 0.0:
        # Extreme over-speed / collapsed DC link: clamp to characteristic current
        return (-min(i_max, psi_pm / ld), 0.0, True)

    if t_abs >= peak_t:
        return (peak_id, sign_iq * peak_iq, True)

    # Requested torque is below max feasible FW torque: find minimum-current (least negative id)
    # on [peak_id, id_hi] where voltage-ellipse torque >= t_abs
    lo_b, hi_b = peak_id, id_hi
    for _ in range(26):
        mid = 0.5 * (lo_b + hi_b)
        iq_lim, te = max_feasible_iq_and_t(mid)
        if te >= t_abs:
            lo_b = mid
        else:
            hi_b = mid

    id_sol = lo_b
    # Solve exact iq on this id_sol to deliver t_abs
    denom = 1.5 * pole_pairs * (psi_pm + (ld - lq) * id_sol)
    iq_sol = t_abs / denom if denom > 1e-12 else 0.0
    iq_lim, _ = max_feasible_iq_and_t(id_sol)
    if iq_lim >= 0.0:
        iq_sol = min(iq_sol, iq_lim)
    return (id_sol, sign_iq * iq_sol, True)


def compute_p1_analytical_envelope(
    config: Mapping[str, Any],
    i_peak_a: float | None = None,
    temp_c: float = 20.0,
    v_util: float = 1.0,
) -> dict[str, Any]:
    """Compute exact analytical P1 motor performance envelope (MTPA torque, corner speed, max power)."""
    m = config["motor"]
    inv = config["inverter"]
    p = int(m["pole_pairs"])
    rs = float(m["Rs_20c_ohm"]) * (1.0 + float(m["alpha_cu_per_k"]) * (temp_c - 20.0))
    ld = float(m["Ld_h"])
    lq = float(m["Lq_h"])
    psi_pm = float(m["psi_pm_20c_vs"]) * (1.0 + float(m["alpha_pm_per_k"]) * (temp_c - 20.0))
    vdc = float(inv["vdc_nom_v"])
    n_max_rpm = float(m["n_max_rpm"])
    i_peak = float(m.get("i_mtpa_peak_a", 360.0)) if i_peak_a is None else float(i_peak_a)

    # Peak MTPA torque at i_peak
    id_mtpa, iq_mtpa = mtpa_currents_for_is(i_peak, psi_pm, ld, lq)
    t_peak_nm = ipmsm_torque(id_mtpa, iq_mtpa, psi_pm, ld, lq, p)
    t_pm_nm = 1.5 * p * psi_pm * iq_mtpa
    t_rel_nm = 1.5 * p * (ld - lq) * id_mtpa * iq_mtpa

    # Exact base / corner speed where MTPA point hits voltage limit V_s_max = v_util * Vdc / sqrt(3)
    v_s_max = v_util * vdc * INV_SQRT3
    psi_d = ld * id_mtpa + psi_pm
    psi_q = lq * iq_mtpa
    # Solve (Rs*id - we*psi_q)^2 + (Rs*iq + we*psi_d)^2 = v_s_max^2 for we > 0
    a_q = psi_d * psi_d + psi_q * psi_q
    b_q = 2.0 * rs * (iq_mtpa * psi_d - id_mtpa * psi_q)
    c_q = rs * rs * (id_mtpa * id_mtpa + iq_mtpa * iq_mtpa) - v_s_max * v_s_max
    omega_e_base = (-b_q + math.sqrt(max(0.0, b_q * b_q - 4.0 * a_q * c_q))) / (2.0 * a_q)
    omega_m_base = omega_e_base / p
    n_base_rpm = omega_m_base * RADS_TO_RPM
    p_mech_base_w = t_peak_nm * omega_m_base

    # Characteristic current & no-load back-EMF corner speed
    i_char_a = psi_pm / ld
    n_noload_fw_rpm = (v_s_max / psi_pm) / p * RADS_TO_RPM

    # Sweep torque-speed-power envelope from 0 to n_max_rpm
    rpms = np.linspace(100.0, n_max_rpm, 240)
    max_power_w = 0.0
    max_power_rpm = 0.0
    torque_at_nmax_nm = 0.0
    power_at_nmax_w = 0.0
    for rpm in rpms:
        wm = float(rpm) * RPM_TO_RADS
        we = p * wm
        id_o, iq_o, _ = optimal_dq_currents(
            t_peak_nm * 1.5, we, vdc, rs, ld, lq, psi_pm, p, i_peak, v_util=v_util
        )
        te = ipmsm_torque(id_o, iq_o, psi_pm, ld, lq, p)
        pm = te * wm
        if pm > max_power_w:
            max_power_w = pm
            max_power_rpm = float(rpm)
        torque_at_nmax_nm = te
        power_at_nmax_w = pm

    return {
        "i_peak_a": i_peak,
        "temp_c": temp_c,
        "vdc_v": vdc,
        "v_util": v_util,
        "v_s_max_v": v_s_max,
        "id_mtpa_a": id_mtpa,
        "iq_mtpa_a": iq_mtpa,
        "mtpa_beta_deg": math.degrees(math.atan2(-id_mtpa, iq_mtpa)),
        "peak_torque_nm": t_peak_nm,
        "pm_torque_nm": t_pm_nm,
        "reluctance_torque_nm": t_rel_nm,
        "reluctance_torque_share_pct": 100.0 * t_rel_nm / max(t_peak_nm, 1e-9),
        "characteristic_current_a": i_char_a,
        "base_speed_rpm": n_base_rpm,
        "base_speed_rads": omega_m_base,
        "power_at_base_speed_kw": p_mech_base_w / 1000.0,
        "max_mechanical_power_kw": max_power_w / 1000.0,
        "max_power_speed_rpm": max_power_rpm,
        "noload_fw_onset_rpm": n_noload_fw_rpm,
        "torque_at_nmax_nm": torque_at_nmax_nm,
        "power_at_nmax_kw": power_at_nmax_w / 1000.0,
    }


def svpwm_duties(vd: float, vq: float, theta_e: float, vdc: float) -> tuple[float, float, float]:
    """Inverse Park + Inverse Clarke + min-max zero-sequence SVPWM duty cycles in [0, 1]."""
    c = math.cos(theta_e)
    s = math.sin(theta_e)
    v_alpha = vd * c - vq * s
    v_beta = vd * s + vq * c

    va = v_alpha
    vb = -0.5 * v_alpha + HALF_SQRT3 * v_beta
    vc = -0.5 * v_alpha - HALF_SQRT3 * v_beta

    v_max = max(va, vb, vc)
    v_min = min(va, vb, vc)
    v_zero = -0.5 * (v_max + v_min)

    inv_vdc = 1.0 / max(vdc, 1.0)
    da = 0.5 + (va + v_zero) * inv_vdc
    db = 0.5 + (vb + v_zero) * inv_vdc
    dc = 0.5 + (vc + v_zero) * inv_vdc

    return (
        0.0 if da < 0.0 else (1.0 if da > 1.0 else da),
        0.0 if db < 0.0 else (1.0 if db > 1.0 else db),
        0.0 if dc < 0.0 else (1.0 if dc > 1.0 else dc),
    )


# ---------------------------------------------------------------------------
# Main IPMSM Plant Simulator
# ---------------------------------------------------------------------------


class IPMSMPlant:
    """High-precision float64 IPMSM + 2-level inverter + thermal + sensor + battery + vehicle plant."""

    def __init__(
        self,
        config: Mapping[str, Any] | str | Path | None = None,
        *,
        ideal_inverter: bool = False,
        use_battery_model: bool = False,
        load_mode: str = "dyno",
        quantize_sensors: bool = True,
        sensor_noise_enabled: bool = True,
        t_init_c: Sequence[float] | None = None,
        rng_seed: int | None = None,
    ) -> None:
        if config is None:
            self.config = load_config(DEFAULT_CONFIG_PATH)
        elif isinstance(config, (str, Path)):
            self.config = load_config(config)
        else:
            self.config = copy.deepcopy(dict(config))

        self.config_sha256 = compute_config_sha256(self.config)
        sim = self.config["simulation"]
        m = self.config["motor"]
        inv = self.config["inverter"]
        sens = self.config["sensors"]
        th = self.config["thermal"]
        st = th["steinmetz"]

        self.dt_s = float(sim["dt_s"])
        self.rng_seed = int(sim["rng_seed"]) if rng_seed is None else int(rng_seed)
        self.rng = np.random.default_rng(self.rng_seed)

        # Motor parameters
        self.pole_pairs = int(m["pole_pairs"])
        self.rs_20c_ohm = float(m["Rs_20c_ohm"])
        self.alpha_cu_per_k = float(m["alpha_cu_per_k"])
        self.ld_nom_h = float(m["Ld_h"])
        self.lq_nom_h = float(m["Lq_h"])
        self.psi_pm_20c_vs = float(m["psi_pm_20c_vs"])
        self.alpha_pm_per_k = float(m["alpha_pm_per_k"])
        self.j_motor_kgm2 = float(m["J_kgm2"])
        self.b_nms = float(m["B_nms"])
        self.i_max_peak_a = float(m["i_max_peak_a"])
        self.n_max_rpm = float(m["n_max_rpm"])
        self.saturation_enabled = bool(m.get("saturation_enabled", False))
        self.sat_lut = SaturationLUT(m["saturation_lut"]) if "saturation_lut" in m else None

        # Steinmetz iron loss parameters
        self.k_h = float(st["k_h"])
        self.k_e = float(st["k_e"])
        self.alpha_f = float(st["alpha_f"])
        self.beta_b = float(st["beta_b"])
        self.psi_ref_vs = float(st.get("psi_ref_vs", self.psi_pm_20c_vs))
        self._kh_scale = self.k_h * ((self.pole_pairs / TWO_PI) ** self.alpha_f)
        self._ke_scale = self.k_e * ((self.pole_pairs / TWO_PI) ** 2)

        # Sub-models
        self.inverter = TwoLevelInverter(inv, ideal_inverter=ideal_inverter)
        self.thermal = ThermalNetwork4Node(th, t_init_override=t_init_c)
        self.battery = BatteryModel(self.config["battery"])
        self.vehicle = VehicleModel(self.config["vehicle"])

        # Modes
        if load_mode not in ("dyno", "vehicle"):
            raise ValueError(f"load_mode must be 'dyno' or 'vehicle', got '{load_mode}'")
        self.load_mode = load_mode
        self.use_battery_model = bool(use_battery_model)

        # Sensor config (SIM-05)
        self.adc_bits = int(sens["adc_bits"])
        self.adc_levels = float(1 << self.adc_bits)
        self.i_fs_a = float(sens["i_fs_a"])
        self.i_lsb_a = (2.0 * self.i_fs_a) / self.adc_levels
        self.i_offset_cfg = tuple(float(x) for x in sens["i_offset_a"])
        self.i_gain_err_cfg = tuple(float(x) for x in sens["i_gain_err"])
        self.i_noise_std_a = float(sens["i_noise_std_a"])
        self.enc_bits = int(sens["enc_bits"])
        self.enc_counts = float(1 << self.enc_bits)
        self.enc_quantization_enabled = bool(sens.get("enc_quantization_enabled", True))
        self.vdc_bits = int(sens["vdc_bits"])
        self.vdc_fs_v = float(sens.get("vdc_fs_v", 600.0))
        self.vdc_lsb_v = self.vdc_fs_v / float(1 << self.vdc_bits)
        self.vdc_noise_std_v = float(sens["vdc_noise_std_v"])
        self.temp_sensor_tau_s = float(sens["temp_sensor_tau_s"])
        self.quantize_sensors = bool(quantize_sensors)
        self.sensor_noise_enabled = bool(sensor_noise_enabled)

        # Runtime state
        self.faults = FaultConfig()
        self.t_s = 0.0
        self.step_count = 0
        self.id_a = 0.0
        self.iq_a = 0.0
        self.omega_m_rads = 0.0
        self.theta_m_rad = 0.0
        self.vdc_v = self.battery.ocv() if self.use_battery_model else self.inverter.vdc_nom_v
        self._i_dc_filt_a = 0.0
        self.duty_abc = (0.5, 0.5, 0.5)
        self._pwm_sched = (
            self.inverter.phase_edge_schedule(0.5),
            self.inverter.phase_edge_schedule(0.5),
            self.inverter.phase_edge_schedule(0.5),
        )
        self.ocp_tripped = False
        self.ocp_trip_count = 0
        self.ocp_trip_current_a = 0.0

        # Filtered temperature sensor states
        self._t_meas = list(self.thermal.temps_c)
        self.sensors = SensorReadings(
            vdc_v=self.vdc_v,
            t_winding_c=self._t_meas[0],
            t_stator_c=self._t_meas[1],
            t_magnet_c=self._t_meas[2],
            t_coolant_c=self._t_meas[3],
        )
        self.energy = EnergyBalance()
        self.reset_energy_tracker()

        # Last step outputs
        self.last_te_nm = 0.0
        self.last_ia_a = 0.0
        self.last_ib_a = 0.0
        self.last_ic_a = 0.0
        self.last_va_v = 0.0
        self.last_vb_v = 0.0
        self.last_vc_v = 0.0
        self.last_i_dc_a = 0.0
        self.last_t_load_nm = 0.0

        # Precompute PWM step cadence (exact integer when T_pwm / dt is integer, e.g. 50)
        self._steps_per_pwm = round(self.inverter.t_pwm_s / self.dt_s)
        self._exact_pwm_div = abs(self._steps_per_pwm * self.dt_s - self.inverter.t_pwm_s) < 1e-12
        self._midpoint_step = self._steps_per_pwm // 2

    @property
    def j_eff_kgm2(self) -> float:
        if self.load_mode == "vehicle":
            return self.j_motor_kgm2 + self.vehicle.reflected_inertia_kgm2()
        return self.j_motor_kgm2

    @property
    def rs_ohm(self) -> float:
        return self.rs_20c_ohm * (1.0 + self.alpha_cu_per_k * (self.thermal.t_winding_c - 20.0))

    @property
    def psi_pm_vs(self) -> float:
        return self.psi_pm_20c_vs * (1.0 + self.alpha_pm_per_k * (self.thermal.t_magnet_c - 20.0))

    @property
    def theta_e_rad(self) -> float:
        return (self.pole_pairs * self.theta_m_rad) % TWO_PI

    @property
    def omega_e_rads(self) -> float:
        return self.pole_pairs * self.omega_m_rads

    @property
    def speed_rpm(self) -> float:
        return self.omega_m_rads * RADS_TO_RPM

    def inductances(self, id_a: float | None = None, iq_a: float | None = None) -> tuple[float, float]:
        if not self.saturation_enabled or self.sat_lut is None:
            return (self.ld_nom_h, self.lq_nom_h)
        return self.sat_lut.apparent_inductances(
            self.id_a if id_a is None else id_a,
            self.iq_a if iq_a is None else iq_a,
        )

    def magnetic_energy_j(self, id_a: float | None = None, iq_a: float | None = None) -> float:
        """Total 3-phase magnetic stored energy: 1.5 * (0.5*Ld*id^2 + 0.5*Lq*iq^2)."""
        id_v = self.id_a if id_a is None else id_a
        iq_v = self.iq_a if iq_a is None else iq_a
        ld, lq = self.inductances(id_v, iq_v)
        return 0.75 * (ld * id_v * id_v + lq * iq_v * iq_v)

    def kinetic_energy_j(self, omega_m_rads: float | None = None) -> float:
        wm = self.omega_m_rads if omega_m_rads is None else omega_m_rads
        return 0.5 * self.j_eff_kgm2 * wm * wm

    def dq_to_abc(self, id_a: float, iq_a: float, theta_e: float) -> tuple[float, float, float]:
        c = math.cos(theta_e)
        s = math.sin(theta_e)
        i_alpha = id_a * c - iq_a * s
        i_beta = id_a * s + iq_a * c
        ia = i_alpha
        ib = -0.5 * i_alpha + HALF_SQRT3 * i_beta
        ic = -0.5 * i_alpha - HALF_SQRT3 * i_beta
        return (ia, ib, ic)

    def reset(
        self,
        *,
        omega_m_rads: float = 0.0,
        theta_m_rad: float = 0.0,
        id_a: float = 0.0,
        iq_a: float = 0.0,
        t_init_c: Sequence[float] | None = None,
        soc: float | None = None,
        rng_seed: int | None = None,
    ) -> None:
        self.t_s = 0.0
        self.step_count = 0
        self.id_a = float(id_a)
        self.iq_a = float(iq_a)
        self.omega_m_rads = float(omega_m_rads)
        self.theta_m_rad = float(theta_m_rad) % TWO_PI
        if t_init_c is not None:
            self.thermal.set_temps(t_init_c)
        else:
            self.thermal.set_temps(self.config["thermal"].get("T_init_c", [25.0, 25.0, 25.0, 40.0]))
        self.battery.reset(soc)
        self._i_dc_filt_a = 0.0
        self.vdc_v = (
            self.battery.terminal_voltage(0.0, self.faults.vdc_sag_v, self.inverter.vdc_min_v)
            if self.use_battery_model
            else max(self.inverter.vdc_min_v, self.inverter.vdc_nom_v - self.faults.vdc_sag_v)
        )
        self.ocp_tripped = False
        self.ocp_trip_count = 0
        self.ocp_trip_current_a = 0.0
        self.set_duty((0.5, 0.5, 0.5))
        if rng_seed is not None:
            self.rng = np.random.default_rng(int(rng_seed))
        else:
            self.rng = np.random.default_rng(self.rng_seed)
        self._t_meas = list(self.thermal.temps_c)
        ia, ib, ic = self.dq_to_abc(self.id_a, self.iq_a, self.theta_e_rad)
        self.last_ia_a, self.last_ib_a, self.last_ic_a = ia, ib, ic
        self.sensors = SensorReadings(
            ia_a=ia,
            ib_a=ib,
            ic_a=ic,
            theta_m_rad=self.theta_m_rad,
            theta_e_rad=self.theta_e_rad,
            omega_m_rads=self.omega_m_rads,
            vdc_v=self.vdc_v,
            t_winding_c=self._t_meas[0],
            t_stator_c=self._t_meas[1],
            t_magnet_c=self._t_meas[2],
            t_coolant_c=self._t_meas[3],
            midpoint_sampled=False,
        )
        self.reset_energy_tracker()

    def reset_fault(self) -> None:
        """Explicitly clear latched overcurrent protection fault (SIM-13)."""
        self.ocp_tripped = False

    def reset_energy_tracker(self) -> None:
        """Zero cumulative energy counters starting from current magnetic & kinetic energy."""
        self.energy.reset(self.magnetic_energy_j(), self.kinetic_energy_j())

    def set_faults(self, faults: FaultConfig) -> None:
        self.faults = faults

    def set_thermal_time_lapse(self, factor: float) -> None:
        self.thermal.set_time_lapse(factor)

    def set_duty(self, duty_abc: Sequence[float]) -> None:
        da = float(min(max(duty_abc[0], 0.0), 1.0))
        db = float(min(max(duty_abc[1], 0.0), 1.0))
        dc = float(min(max(duty_abc[2], 0.0), 1.0))
        self.duty_abc = (da, db, dc)
        self._pwm_sched = (
            self.inverter.phase_edge_schedule(da),
            self.inverter.phase_edge_schedule(db),
            self.inverter.phase_edge_schedule(dc),
        )

    def _quantize_current(self, val: float) -> float:
        clamped = min(max(val, -self.i_fs_a), self.i_fs_a - self.i_lsb_a)
        if not self.quantize_sensors:
            return clamped
        return round(clamped / self.i_lsb_a) * self.i_lsb_a

    def _quantize_vdc(self, val: float) -> float:
        clamped = min(max(val, 0.0), self.vdc_fs_v - self.vdc_lsb_v)
        if not self.quantize_sensors:
            return clamped
        return round(clamped / self.vdc_lsb_v) * self.vdc_lsb_v

    def _quantize_encoder(self, theta_m: float) -> float:
        tm = theta_m % TWO_PI
        if not (self.quantize_sensors and self.enc_quantization_enabled):
            return tm
        counts = math.floor(tm / TWO_PI * self.enc_counts) % int(self.enc_counts)
        return (counts / self.enc_counts) * TWO_PI

    def _sample_sensors(self, dt_s: float, is_midpoint: bool) -> None:
        # Temperature sensor first-order filter (tau scaled consistently with thermal time-lapse)
        tau_eff = self.temp_sensor_tau_s / self.thermal.time_lapse_factor
        alpha_t = dt_s / (tau_eff + dt_s)
        true_temps = self.thermal.temps_c
        for k in range(4):
            self._t_meas[k] += alpha_t * (true_temps[k] - self._t_meas[k])

        self.sensors.t_winding_c = self._t_meas[0]
        self.sensors.t_stator_c = self._t_meas[1]
        self.sensors.t_magnet_c = self._t_meas[2]
        self.sensors.t_coolant_c = self._t_meas[3]
        self.sensors.midpoint_sampled = is_midpoint

        if is_midpoint:
            # Strict synchronous PWM midpoint sampling of ADC currents, encoder angle, and Vdc (SIM-05)
            tm_q = self._quantize_encoder(self.theta_m_rad)
            self.sensors.theta_m_rad = tm_q
            self.sensors.theta_e_rad = (self.pole_pairs * tm_q) % TWO_PI
            self.sensors.omega_m_rads = self.omega_m_rads

            ia_t, ib_t, ic_t = self.dq_to_abc(self.id_a, self.iq_a, self.theta_e_rad)
            off = self.faults.sensor_offset_a
            gerr = self.faults.sensor_gain_err
            if self.sensor_noise_enabled:
                n_a, n_b, n_c, n_v = self.rng.normal(0.0, 1.0, size=4)
                n_a *= self.i_noise_std_a
                n_b *= self.i_noise_std_a
                n_c *= self.i_noise_std_a
                n_v *= self.vdc_noise_std_v
            else:
                n_a = n_b = n_c = n_v = 0.0

            ia_m = ia_t * (1.0 + self.i_gain_err_cfg[0] + gerr[0]) + self.i_offset_cfg[0] + off[0] + n_a
            ib_m = ib_t * (1.0 + self.i_gain_err_cfg[1] + gerr[1]) + self.i_offset_cfg[1] + off[1] + n_b
            ic_m = ic_t * (1.0 + self.i_gain_err_cfg[2] + gerr[2]) + self.i_offset_cfg[2] + off[2] + n_c

            self.sensors.ia_a = self._quantize_current(ia_m)
            self.sensors.ib_a = self._quantize_current(ib_m)
            self.sensors.ic_a = self._quantize_current(ic_m)
            self.sensors.vdc_v = self._quantize_vdc(self.vdc_v + n_v)

    def _iron_loss_torque(self, omega_m: float, psi_d: float, psi_q: float) -> float:
        psi_mag = math.hypot(psi_d, psi_q)
        b_rel = psi_mag / self.psi_ref_vs
        abs_w = abs(omega_m)
        if abs_w < 1e-12:
            return 0.0
        s_w = math.tanh(omega_m / 0.5)
        if self.alpha_f == 1.0:
            t_hyst = self._kh_scale * (b_rel ** self.beta_b)
        else:
            t_hyst = self._kh_scale * (abs_w ** (self.alpha_f - 1.0)) * (b_rel ** self.beta_b)
        t_eddy = self._ke_scale * abs_w * b_rel * b_rel
        return s_w * (t_hyst + t_eddy)

    def _compute_step_pwm_fractions(self, tau0: float, tau1: float) -> tuple[
        tuple[float, float, float, int, int],
        tuple[float, float, float, int, int],
        tuple[float, float, float, int, int],
    ]:
        t_pwm = self.inverter.t_pwm_s
        if tau1 <= t_pwm + 1e-15:
            t1c = t_pwm if tau1 > t_pwm else tau1
            fa = self.inverter.step_fractions_from_schedule(self._pwm_sched[0], tau0, t1c, self.ocp_tripped)
            fb = self.inverter.step_fractions_from_schedule(self._pwm_sched[1], tau0, t1c, self.ocp_tripped)
            fc = self.inverter.step_fractions_from_schedule(self._pwm_sched[2], tau0, t1c, self.ocp_tripped)
            return (fa, fb, fc)

        # Handle non-integer T_pwm/dt wrap-around cleanly
        dt1 = t_pwm - tau0
        dt2 = tau1 - t_pwm
        w1 = dt1 / (dt1 + dt2)
        w2 = dt2 / (dt1 + dt2)
        out = []
        for idx in range(3):
            s = self._pwm_sched[idx]
            a1 = self.inverter.step_fractions_from_schedule(s, tau0, t_pwm, self.ocp_tripped)
            a2 = self.inverter.step_fractions_from_schedule(s, 0.0, dt2, self.ocp_tripped)
            out.append((
                w1 * a1[0] + w2 * a2[0],
                w1 * a1[1] + w2 * a2[1],
                w1 * a1[2] + w2 * a2[2],
                a1[3] + a2[3],
                a1[4] + a2[4],
            ))
        return (out[0], out[1], out[2])

    def _ode_rhs(
        self,
        id_v: float,
        iq_v: float,
        wm: float,
        tm: float,
        rs: float,
        psi_pm: float,
        vdc: float,
        j_eff: float,
        t_load_cmd: float,
        hold_speed: bool,
        road_grade_rad: float,
        fracs: tuple[
            tuple[float, float, float, int, int],
            tuple[float, float, float, int, int],
            tuple[float, float, float, int, int],
        ],
        diode_blocked: bool,
    ) -> tuple[float, float, float, float, float, float, float, float, float, float, float, float, float, float]:
        """Evaluate electrical+mechanical ODE derivatives and exact stage powers.

        Returns:
            (did, diq, dwm, dtm, p_dc, p_inv, p_cu, p_iron, p_fric, p_shaft, de_mag, de_kin, te, i_dc_tot)
        """
        p = self.pole_pairs
        te_rad = p * tm
        we = p * wm
        c = math.cos(te_rad)
        s = math.sin(te_rad)

        if not self.saturation_enabled or self.sat_lut is None:
            ld, lq = self.ld_nom_h, self.lq_nom_h
        else:
            ld, lq = self.sat_lut.apparent_inductances(id_v, iq_v)

        psi_d = ld * id_v + psi_pm
        psi_q = lq * iq_v

        if diode_blocked:
            # All gates OFF and 6-pulse diode bridge reverse-biased -> open circuit (i=0)
            did = 0.0
            diq = 0.0
            te = 0.0
            p_dc = 0.0
            p_inv = 0.0
            p_cu = 0.0
            de_mag = 0.0
            i_dc_tot = 0.0
        else:
            # Inverse Park + Inverse Clarke: (id, iq) -> (ia, ib, ic)
            i_alpha = id_v * c - iq_v * s
            i_beta = id_v * s + iq_v * c
            ia = i_alpha
            ib = -0.5 * i_alpha + HALF_SQRT3 * i_beta
            ic = -0.5 * i_alpha - HALF_SQRT3 * i_beta

            mask = self.faults.open_switch_phase_bitmask
            fa, fb, fc = fracs
            vpa, idc_a, pc_a, psw_a = self.inverter.evaluate_leg(
                ia, fa[0], fa[1], fa[2], fa[3], fa[4], vdc, self.dt_s,
                bool(mask & 1), bool(mask & 8),
            )
            vpb, idc_b, pc_b, psw_b = self.inverter.evaluate_leg(
                ib, fb[0], fb[1], fb[2], fb[3], fb[4], vdc, self.dt_s,
                bool(mask & 2), bool(mask & 16),
            )
            vpc, idc_c, pc_c, psw_c = self.inverter.evaluate_leg(
                ic, fc[0], fc[1], fc[2], fc[3], fc[4], vdc, self.dt_s,
                bool(mask & 4), bool(mask & 32),
            )

            # Star-connected isolated neutral: va + vb + vc = 0
            vn = (vpa + vpb + vpc) / 3.0
            va = vpa - vn
            vb = vpb - vn
            vc = vpc - vn

            # Clarke + Park: (va, vb, vc) -> (vd, vq)
            v_alpha = va
            v_beta = (vb - vc) * INV_SQRT3
            vd = v_alpha * c + v_beta * s
            vq = -v_alpha * s + v_beta * c

            dpsi_d = vd - rs * id_v + we * psi_q
            dpsi_q = vq - rs * iq_v - we * psi_d

            if not self.saturation_enabled or self.sat_lut is None:
                did = dpsi_d / ld
                diq = dpsi_q / lq
            else:
                ldd, ldq, lqd, lqq = self.sat_lut.differential_inductance_matrix(id_v, iq_v)
                det = ldd * lqq - ldq * lqd
                did = (lqq * dpsi_d - ldq * dpsi_q) / det
                diq = (-lqd * dpsi_d + ldd * dpsi_q) / det

            te = 1.5 * p * (psi_d * iq_v - psi_q * id_v)
            p_sw = psw_a + psw_b + psw_c
            p_inv = pc_a + pc_b + pc_c + p_sw
            i_dc_tot = idc_a + idc_b + idc_c + (p_sw / max(vdc, 1.0))
            p_dc = vdc * i_dc_tot
            p_cu = 1.5 * rs * (id_v * id_v + iq_v * iq_v)
            de_mag = 1.5 * (id_v * dpsi_d + iq_v * dpsi_q)

        # Mechanical ODE & losses
        t_fric = self.b_nms * wm
        t_iron = self._iron_loss_torque(wm, psi_d, psi_q)
        p_fric = t_fric * wm
        p_iron = t_iron * wm

        if hold_speed:
            dwm = 0.0
            t_load_eff = te - t_fric - t_iron
        else:
            t_load_eff = (
                self.vehicle.load_torque_nm(wm, road_grade_rad)
                if self.load_mode == "vehicle"
                else t_load_cmd
            )
            dwm = (te - t_load_eff - t_fric - t_iron) / j_eff

        p_shaft = t_load_eff * wm
        de_kin = j_eff * wm * dwm
        return (did, diq, dwm, wm, p_dc, p_inv, p_cu, p_iron, p_fric, p_shaft, de_mag, de_kin, te, i_dc_tot)

    def step(
        self,
        duty_abc: Sequence[float] | None = None,
        *,
        t_load_nm: float = 0.0,
        road_grade_rad: float = 0.0,
        hold_speed: bool = False,
        update_thermal: bool = True,
    ) -> dict[str, float]:
        """Advance plant by exactly one fixed step dt_s (<= 1.0 us) using RK4."""
        if duty_abc is not None:
            self.set_duty(duty_abc)

        dt = self.dt_s
        rs = self.rs_ohm
        psi_pm = self.psi_pm_vs
        j_eff = self.j_eff_kgm2

        # DC-link voltage update (battery or stiff DC source + optional sag fault)
        if self.use_battery_model:
            self.vdc_v = self.battery.terminal_voltage(
                self._i_dc_filt_a, self.faults.vdc_sag_v, self.inverter.vdc_min_v
            )
        else:
            self.vdc_v = max(self.inverter.vdc_min_v, self.inverter.vdc_nom_v - self.faults.vdc_sag_v)
        vdc = self.vdc_v

        # Instantaneous overcurrent protection check (SIM-13)
        ia0, ib0, ic0 = self.dq_to_abc(self.id_a, self.iq_a, self.theta_e_rad)
        i_peak_now = max(abs(ia0), abs(ib0), abs(ic0))
        if not self.ocp_tripped and i_peak_now > self.inverter.i_ocp_trip_a:
            self.ocp_tripped = True
            self.ocp_trip_count += 1
            self.ocp_trip_current_a = i_peak_now

        # Determine if 6-pulse diode bridge is reverse-biased after OCP trip
        diode_blocked = False
        if self.ocp_tripped:
            i_dq_mag = math.hypot(self.id_a, self.iq_a)
            v_ll_emf = SQRT3 * abs(self.omega_e_rads) * psi_pm
            i_diode_thresh = max(0.25, (vdc / self.ld_nom_h) * dt)
            if i_dq_mag < i_diode_thresh and v_ll_emf < (vdc + 2.0 * self.inverter.v_diode_v):
                self.id_a = 0.0
                self.iq_a = 0.0
                diode_blocked = True

        # PWM step fractions over [tau0, tau0 + dt]
        t_pwm = self.inverter.t_pwm_s
        if self._exact_pwm_div:
            step_in_pwm = self.step_count % self._steps_per_pwm
            tau0 = step_in_pwm * dt
            tau1 = tau0 + dt
        else:
            tau0 = self.t_s % t_pwm
            tau1 = tau0 + dt

        fracs = self._compute_step_pwm_fractions(tau0, tau1)

        # RK4 integration of (id, iq, omega_m, theta_m) + exact RK4 power quadrature
        id0, iq0, wm0, tm0 = self.id_a, self.iq_a, self.omega_m_rads, self.theta_m_rad
        k1 = self._ode_rhs(id0, iq0, wm0, tm0, rs, psi_pm, vdc, j_eff, t_load_nm, hold_speed, road_grade_rad, fracs, diode_blocked)
        k2 = self._ode_rhs(
            id0 + 0.5 * dt * k1[0],
            iq0 + 0.5 * dt * k1[1],
            wm0 + 0.5 * dt * k1[2],
            tm0 + 0.5 * dt * k1[3],
            rs, psi_pm, vdc, j_eff, t_load_nm, hold_speed, road_grade_rad, fracs, diode_blocked,
        )
        k3 = self._ode_rhs(
            id0 + 0.5 * dt * k2[0],
            iq0 + 0.5 * dt * k2[1],
            wm0 + 0.5 * dt * k2[2],
            tm0 + 0.5 * dt * k2[3],
            rs, psi_pm, vdc, j_eff, t_load_nm, hold_speed, road_grade_rad, fracs, diode_blocked,
        )
        k4 = self._ode_rhs(
            id0 + dt * k3[0],
            iq0 + dt * k3[1],
            wm0 + dt * k3[2],
            tm0 + dt * k3[3],
            rs, psi_pm, vdc, j_eff, t_load_nm, hold_speed, road_grade_rad, fracs, diode_blocked,
        )

        w6 = dt / 6.0
        self.id_a = id0 + w6 * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0])
        self.iq_a = iq0 + w6 * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1])
        self.omega_m_rads = wm0 + w6 * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2])
        self.theta_m_rad = (tm0 + w6 * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3])) % TWO_PI

        # Post-step OCP latch check (catches rapid current rise inside the step)
        ia1, ib1, ic1 = self.dq_to_abc(self.id_a, self.iq_a, self.theta_e_rad)
        i_peak_post = max(abs(ia1), abs(ib1), abs(ic1))
        if not self.ocp_tripped and i_peak_post > self.inverter.i_ocp_trip_a:
            self.ocp_tripped = True
            self.ocp_trip_count += 1
            self.ocp_trip_current_a = i_peak_post

        # Exact RK4 step-averaged powers
        inv6 = 1.0 / 6.0
        p_dc = (k1[4] + 2.0 * k2[4] + 2.0 * k3[4] + k4[4]) * inv6
        p_inv = (k1[5] + 2.0 * k2[5] + 2.0 * k3[5] + k4[5]) * inv6
        p_cu = (k1[6] + 2.0 * k2[6] + 2.0 * k3[6] + k4[6]) * inv6
        p_iron = (k1[7] + 2.0 * k2[7] + 2.0 * k3[7] + k4[7]) * inv6
        p_fric = (k1[8] + 2.0 * k2[8] + 2.0 * k3[8] + k4[8]) * inv6
        p_shaft = (k1[9] + 2.0 * k2[9] + 2.0 * k3[9] + k4[9]) * inv6
        de_mag = (k1[10] + 2.0 * k2[10] + 2.0 * k3[10] + k4[10]) * inv6
        de_kin = (k1[11] + 2.0 * k2[11] + 2.0 * k3[11] + k4[11]) * inv6
        te_avg = (k1[12] + 2.0 * k2[12] + 2.0 * k3[12] + k4[12]) * inv6
        i_dc_avg = (k1[13] + 2.0 * k2[13] + 2.0 * k3[13] + k4[13]) * inv6

        # Update battery SOC & DC-link bus current filter (tau = 50 us = 1 PWM period)
        alpha_idc = dt / (t_pwm + dt)
        self._i_dc_filt_a += alpha_idc * (i_dc_avg - self._i_dc_filt_a)
        if self.use_battery_model:
            self.battery.step(dt, i_dc_avg)

        # Update thermal network
        if update_thermal:
            self.thermal.step(dt, p_cu, p_iron, p_inv)

        # Update energy balance tracker (SIM-10)
        eb = self.energy
        eb.p_dc_w = p_dc
        eb.p_inv_w = p_inv
        eb.p_cu_w = p_cu
        eb.p_iron_w = p_iron
        eb.p_fric_w = p_fric
        eb.p_shaft_w = p_shaft
        eb.de_mag_dt_w = de_mag
        eb.de_kin_dt_w = de_kin
        eb.p_mech_w = p_shaft + de_kin
        eb.e_dc_j += p_dc * dt
        eb.e_inv_j += p_inv * dt
        eb.e_cu_j += p_cu * dt
        eb.e_iron_j += p_iron * dt
        eb.e_fric_j += p_fric * dt
        eb.e_shaft_j += p_shaft * dt
        if self.saturation_enabled:
            eb.e_mag_end_j += de_mag * dt
        else:
            eb.e_mag_end_j = self.magnetic_energy_j()
        eb.e_kin_end_j = self.kinetic_energy_j()
        eb.duration_s += dt

        # Advance time & sample sensors (strictly at PWM midpoint)
        self.step_count += 1
        self.t_s = self.step_count * dt

        if self._exact_pwm_div:
            is_midpoint = (self.step_count % self._steps_per_pwm) == self._midpoint_step
        else:
            half_pwm = 0.5 * t_pwm
            is_midpoint = tau0 < half_pwm <= tau1

        self._sample_sensors(dt, is_midpoint)

        self.last_te_nm = te_avg
        self.last_ia_a, self.last_ib_a, self.last_ic_a = ia1, ib1, ic1
        self.last_i_dc_a = i_dc_avg
        self.last_t_load_nm = t_load_nm if not hold_speed else (p_shaft / self.omega_m_rads if abs(self.omega_m_rads) > 1e-9 else 0.0)

        return {
            "t_s": self.t_s,
            "id_a": self.id_a,
            "iq_a": self.iq_a,
            "ia_a": ia1,
            "ib_a": ib1,
            "ic_a": ic1,
            "te_nm": te_avg,
            "omega_m_rads": self.omega_m_rads,
            "speed_rpm": self.omega_m_rads * RADS_TO_RPM,
            "theta_e_rad": self.theta_e_rad,
            "vdc_v": vdc,
            "i_dc_a": i_dc_avg,
            "p_dc_w": p_dc,
            "p_mech_w": p_shaft + de_kin,
            "p_shaft_w": p_shaft,
            "p_cu_w": p_cu,
            "p_inv_w": p_inv,
            "p_iron_w": p_iron,
            "p_fric_w": p_fric,
            "de_mag_dt_w": de_mag,
            "e_mag_j": eb.e_mag_end_j,
            "ocp_tripped": float(self.ocp_tripped),
            "midpoint_sampled": float(is_midpoint),
        }

    def step_pwm_cycle(
        self,
        duty_abc: Sequence[float],
        *,
        t_load_nm: float = 0.0,
        road_grade_rad: float = 0.0,
        hold_speed: bool = False,
    ) -> dict[str, float]:
        """Run one complete PWM period (50 x 1.0 us steps) with duty latched at period start.

        Optimized scalar inner loop executing identical RK4 + 7 ns edge-averaged physics as 50x step().
        """
        if not self._exact_pwm_div or self.saturation_enabled:
            self.set_duty(duty_abc)
            out: dict[str, float] = {}
            for _ in range(self._steps_per_pwm):
                out = self.step(
                    t_load_nm=t_load_nm,
                    road_grade_rad=road_grade_rad,
                    hold_speed=hold_speed,
                )
            return out

        self.set_duty(duty_abc)
        n_steps = self._steps_per_pwm
        mid_step = self._midpoint_step
        dt = self.dt_s
        t_pwm = self.inverter.t_pwm_s
        p = self.pole_pairs
        ld = self.ld_nom_h
        lq = self.lq_nom_h
        inv_ld = 1.0 / ld
        inv_lq = 1.0 / lq
        rs = self.rs_ohm
        psi_pm = self.psi_pm_vs
        b_nms = self.b_nms
        j_eff = self.j_eff_kgm2
        inv_j = 1.0 / j_eff
        kh_scale = self._kh_scale
        ke_scale = self._ke_scale
        alpha_f = self.alpha_f
        beta_b = self.beta_b
        inv_psi_ref = 1.0 / self.psi_ref_vs

        inv = self.inverter
        ideal = inv.ideal_inverter
        v_ce = 0.0 if ideal else inv.v_ce_sat_v
        r_ce = 0.0 if ideal else inv.r_ce_ohm
        v_d = 0.0 if ideal else inv.v_diode_v
        r_d = 0.0 if ideal else inv.r_diode_ohm
        e_sw_on = inv.e_sw_on_j
        e_sw_off = inv.e_sw_off_j
        inv_sw_ref = 1.0 / (inv.sw_v_ref_v * inv.sw_i_ref_a * dt)
        i_ocp = inv.i_ocp_trip_a
        v_diode_block_bias = 2.0 * inv.v_diode_v
        vdc_min = inv.vdc_min_v
        vdc_nom = inv.vdc_nom_v

        mask = self.faults.open_switch_phase_bitmask
        ou_a, ou_b, ou_c = bool(mask & 1), bool(mask & 2), bool(mask & 4)
        ol_a, ol_b, ol_c = bool(mask & 8), bool(mask & 16), bool(mask & 32)
        has_open_fault = mask != 0
        vdc_sag = self.faults.vdc_sag_v
        use_batt = self.use_battery_model
        veh_mode = self.load_mode == "vehicle"
        sched_a, sched_b, sched_c = self._pwm_sched

        id_v = self.id_a
        iq_v = self.iq_a
        wm = self.omega_m_rads
        tm = self.theta_m_rad
        ocp = self.ocp_tripped
        i_dc_filt = self._i_dc_filt_a
        alpha_idc = dt / (t_pwm + dt)

        # Accumulators over the PWM cycle
        e_dc_cyc = 0.0
        e_inv_cyc = 0.0
        e_cu_cyc = 0.0
        e_iron_cyc = 0.0
        e_fric_cyc = 0.0
        e_shaft_cyc = 0.0
        te_sum = 0.0
        i_dc_sum = 0.0
        p_dc = p_inv = p_cu = p_iron = p_fric = p_shaft = de_mag = de_kin = te_avg = i_dc_avg = 0.0

        _cos = math.cos
        _sin = math.sin
        _tanh = math.tanh
        _hypot = math.hypot
        _sqrt3 = SQRT3
        _inv_sqrt3 = INV_SQRT3
        _hsqrt3 = HALF_SQRT3
        _twopi = TWO_PI
        w6 = dt / 6.0
        inv6 = 1.0 / 6.0
        inv_dt = 1.0 / dt

        def eval_leg_fast(
            iph: float,
            fh: float,
            fl: float,
            fd: float,
            non: int,
            noff: int,
            vdc_l: float,
            ou: bool,
            ol: bool,
        ) -> tuple[float, float, float, float]:
            if ideal and not has_open_fault:
                if fd > 1e-9:
                    return (0.0, 0.0, 0.0, 0.0) if iph >= 0.0 else (vdc_l, iph, 0.0, 0.0)
                return (fh * vdc_l, fh * iph, 0.0, 0.0)
            efh = fh
            efl = fl
            efd = fd
            if ou and iph >= 0.0:
                efd += efh
                efh = 0.0
            if ol and iph < 0.0:
                efd += efl
                efl = 0.0
            if iph >= 0.0:
                fld = efl + efd
                vp = efh * (vdc_l - v_ce - r_ce * iph) - fld * (v_d + r_d * iph)
                idc_c = efh * iph
                pc = (efh * (v_ce + r_ce * iph) + fld * (v_d + r_d * iph)) * iph
                ai = iph
            else:
                ai = -iph
                fhd = efh + efd
                vp = fhd * (vdc_l + v_d + r_d * ai) + efl * (v_ce + r_ce * ai)
                idc_c = fhd * iph
                pc = (fhd * (v_d + r_d * ai) + efl * (v_ce + r_ce * ai)) * ai
            psw = (non * e_sw_on + noff * e_sw_off) * (vdc_l * ai * inv_sw_ref) if (non or noff) else 0.0
            return (vp, idc_c, pc, psw)

        def stage_rhs(
            id_s: float,
            iq_s: float,
            wm_s: float,
            tm_s: float,
            vdc_s: float,
            fa: tuple[float, float, float, int, int],
            fb: tuple[float, float, float, int, int],
            fc: tuple[float, float, float, int, int],
            blocked: bool,
        ) -> tuple[float, float, float, float, float, float, float, float, float, float, float, float, float, float]:
            te_r = p * tm_s
            we_s = p * wm_s
            cs = _cos(te_r)
            sn = _sin(te_r)
            psi_d = ld * id_s + psi_pm
            psi_q = lq * iq_s

            if blocked:
                did = diq = te_s = pdc_s = pinv_s = pcu_s = dem_s = idc_t = 0.0
            else:
                ial = id_s * cs - iq_s * sn
                ibe = id_s * sn + iq_s * cs
                ia_s = ial
                ib_s = -0.5 * ial + _hsqrt3 * ibe
                ic_s = -0.5 * ial - _hsqrt3 * ibe

                vpa, idca, pca, pswa = eval_leg_fast(ia_s, fa[0], fa[1], fa[2], fa[3], fa[4], vdc_s, ou_a, ol_a)
                vpb, idcb, pcb, pswb = eval_leg_fast(ib_s, fb[0], fb[1], fb[2], fb[3], fb[4], vdc_s, ou_b, ol_b)
                vpc, idcc, pcc, pswc = eval_leg_fast(ic_s, fc[0], fc[1], fc[2], fc[3], fc[4], vdc_s, ou_c, ol_c)

                vn = (vpa + vpb + vpc) * (1.0 / 3.0)
                va_s = vpa - vn
                vb_s = vpb - vn
                vc_s = vpc - vn
                vbe = (vb_s - vc_s) * _inv_sqrt3
                vd_s = va_s * cs + vbe * sn
                vq_s = -va_s * sn + vbe * cs

                dpsid = vd_s - rs * id_s + we_s * psi_q
                dpsiq = vq_s - rs * iq_s - we_s * psi_d
                did = dpsid * inv_ld
                diq = dpsiq * inv_lq
                te_s = 1.5 * p * (psi_d * iq_s - psi_q * id_s)
                psw_t = pswa + pswb + pswc
                pinv_s = pca + pcb + pcc + psw_t
                idc_t = idca + idcb + idcc + psw_t / (vdc_s if vdc_s > 1.0 else 1.0)
                pdc_s = vdc_s * idc_t
                pcu_s = 1.5 * rs * (id_s * id_s + iq_s * iq_s)
                dem_s = 1.5 * (id_s * dpsid + iq_s * dpsiq)

            tfr = b_nms * wm_s
            aw = wm_s if wm_s >= 0.0 else -wm_s
            if aw < 1e-12:
                tir = 0.0
            else:
                br = _hypot(psi_d, psi_q) * inv_psi_ref
                th_part = kh_scale * (br ** beta_b) if alpha_f == 1.0 else kh_scale * (aw ** (alpha_f - 1.0)) * (br ** beta_b)
                tir = _tanh(wm_s * 2.0) * (th_part + ke_scale * aw * br * br)

            pfr = tfr * wm_s
            pir = tir * wm_s
            if hold_speed:
                dwm_s = 0.0
                tl_eff = te_s - tfr - tir
            else:
                tl_eff = self.vehicle.load_torque_nm(wm_s, road_grade_rad) if veh_mode else t_load_nm
                dwm_s = (te_s - tl_eff - tfr - tir) * inv_j

            psh = tl_eff * wm_s
            dek = j_eff * wm_s * dwm_s
            return (did, diq, dwm_s, wm_s, pdc_s, pinv_s, pcu_s, pir, pfr, psh, dem_s, dek, te_s, idc_t)

        # Unpack schedules for fast overlap inside loop
        ha0, ha1, la0a, la1a, la0b, la1b, swa = sched_a
        hb0, hb1, lb0a, lb1a, lb0b, lb1b, swb = sched_b
        hc0, hc1, lc0a, lc1a, lc0b, lc1b, swc = sched_c
        sw_check = not ideal

        def fast_frac(
            h0: float, h1: float, l0a: float, l1a: float, l0b: float, l1b: float, swf: float,
            t0: float, t1: float, ocp_f: bool,
        ) -> tuple[float, float, float, int, int]:
            if ocp_f:
                return (0.0, 0.0, 1.0, 0, 0)
            ovh = (min(t1, h1) - max(t0, h0)) if (h1 > t0 and h0 < t1 and h1 > h0) else 0.0
            ovl = 0.0
            if l1a > t0 and l0a < t1 and l1a > l0a:
                ovl += min(t1, l1a) - max(t0, l0a)
            if l1b > t0 and l0b < t1 and l1b > l0b:
                ovl += min(t1, l1b) - max(t0, l0b)
            fh = ovh * inv_dt
            fl = ovl * inv_dt
            fd = 1.0 - fh - fl
            if fd < 0.0:
                fd = 0.0
            non = 0
            noff = 0
            if sw_check and swf > 0.5:
                if t0 <= h0 < t1:
                    non = 1
                if t0 <= h1 < t1:
                    noff = 1
            return (fh, fl, fd, non, noff)

        vdc = vdc_nom
        ia1 = ib1 = ic1 = 0.0
        for step_idx in range(n_steps):
            if use_batt:
                vdc = self.battery.terminal_voltage(i_dc_filt, vdc_sag, vdc_min)
            else:
                vdc = vdc_nom - vdc_sag
                if vdc < vdc_min:
                    vdc = vdc_min

            # Pre-step OCP check
            te_r0 = p * tm
            c0 = _cos(te_r0)
            s0 = _sin(te_r0)
            ial0 = id_v * c0 - iq_v * s0
            ibe0 = id_v * s0 + iq_v * c0
            ia0 = ial0
            ib0 = -0.5 * ial0 + _hsqrt3 * ibe0
            ic0 = -0.5 * ial0 - _hsqrt3 * ibe0
            ipk = max(abs(ia0), abs(ib0), abs(ic0))
            if not ocp and ipk > i_ocp:
                ocp = True
                self.ocp_tripped = True
                self.ocp_trip_count += 1
                self.ocp_trip_current_a = ipk

            blocked = False
            if ocp:
                i_diode_thresh = max(0.25, (vdc * inv_ld) * dt)
                if _hypot(id_v, iq_v) < i_diode_thresh and (_sqrt3 * abs(p * wm) * psi_pm) < (vdc + v_diode_block_bias):
                    id_v = 0.0
                    iq_v = 0.0
                    blocked = True

            tau0 = (self.step_count % n_steps) * dt
            tau1 = tau0 + dt
            fa = fast_frac(ha0, ha1, la0a, la1a, la0b, la1b, swa, tau0, tau1, ocp)
            fb = fast_frac(hb0, hb1, lb0a, lb1a, lb0b, lb1b, swb, tau0, tau1, ocp)
            fc = fast_frac(hc0, hc1, lc0a, lc1a, lc0b, lc1b, swc, tau0, tau1, ocp)

            k1 = stage_rhs(id_v, iq_v, wm, tm, vdc, fa, fb, fc, blocked)
            k2 = stage_rhs(id_v + 0.5 * dt * k1[0], iq_v + 0.5 * dt * k1[1], wm + 0.5 * dt * k1[2], tm + 0.5 * dt * k1[3], vdc, fa, fb, fc, blocked)
            k3 = stage_rhs(id_v + 0.5 * dt * k2[0], iq_v + 0.5 * dt * k2[1], wm + 0.5 * dt * k2[2], tm + 0.5 * dt * k2[3], vdc, fa, fb, fc, blocked)
            k4 = stage_rhs(id_v + dt * k3[0], iq_v + dt * k3[1], wm + dt * k3[2], tm + dt * k3[3], vdc, fa, fb, fc, blocked)

            id_v += w6 * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0])
            iq_v += w6 * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1])
            wm += w6 * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2])
            tm = (tm + w6 * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3])) % _twopi

            te_r1 = p * tm
            c1 = _cos(te_r1)
            s1 = _sin(te_r1)
            ial1 = id_v * c1 - iq_v * s1
            ibe1 = id_v * s1 + iq_v * c1
            ia1 = ial1
            ib1 = -0.5 * ial1 + _hsqrt3 * ibe1
            ic1 = -0.5 * ial1 - _hsqrt3 * ibe1
            ipk1 = max(abs(ia1), abs(ib1), abs(ic1))
            if not ocp and ipk1 > i_ocp:
                ocp = True
                self.ocp_tripped = True
                self.ocp_trip_count += 1
                self.ocp_trip_current_a = ipk1

            p_dc = (k1[4] + 2.0 * k2[4] + 2.0 * k3[4] + k4[4]) * inv6
            p_inv = (k1[5] + 2.0 * k2[5] + 2.0 * k3[5] + k4[5]) * inv6
            p_cu = (k1[6] + 2.0 * k2[6] + 2.0 * k3[6] + k4[6]) * inv6
            p_iron = (k1[7] + 2.0 * k2[7] + 2.0 * k3[7] + k4[7]) * inv6
            p_fric = (k1[8] + 2.0 * k2[8] + 2.0 * k3[8] + k4[8]) * inv6
            p_shaft = (k1[9] + 2.0 * k2[9] + 2.0 * k3[9] + k4[9]) * inv6
            de_mag = (k1[10] + 2.0 * k2[10] + 2.0 * k3[10] + k4[10]) * inv6
            de_kin = (k1[11] + 2.0 * k2[11] + 2.0 * k3[11] + k4[11]) * inv6
            te_avg = (k1[12] + 2.0 * k2[12] + 2.0 * k3[12] + k4[12]) * inv6
            i_dc_avg = (k1[13] + 2.0 * k2[13] + 2.0 * k3[13] + k4[13]) * inv6

            e_dc_cyc += p_dc * dt
            e_inv_cyc += p_inv * dt
            e_cu_cyc += p_cu * dt
            e_iron_cyc += p_iron * dt
            e_fric_cyc += p_fric * dt
            e_shaft_cyc += p_shaft * dt
            te_sum += te_avg
            i_dc_sum += i_dc_avg

            i_dc_filt += alpha_idc * (i_dc_avg - i_dc_filt)
            if use_batt:
                self.battery.step(dt, i_dc_avg)

            self.step_count += 1
            if (self.step_count % n_steps) == mid_step:
                # Commit intermediate state for exact PWM midpoint sensor sampling
                self.id_a = id_v
                self.iq_a = iq_v
                self.omega_m_rads = wm
                self.theta_m_rad = tm
                self.vdc_v = vdc
                self._sample_sensors(mid_step * dt, True)

        # Commit end-of-cycle state
        self.id_a = id_v
        self.iq_a = iq_v
        self.omega_m_rads = wm
        self.theta_m_rad = tm
        self.vdc_v = vdc
        self._i_dc_filt_a = i_dc_filt
        self.t_s = self.step_count * dt

        # Thermal update once per 50 us PWM cycle using exact cycle-averaged losses
        cyc_dt = n_steps * dt
        self.thermal.step(cyc_dt, e_cu_cyc / cyc_dt, e_iron_cyc / cyc_dt, e_inv_cyc / cyc_dt)
        self._sample_sensors((n_steps - mid_step) * dt, False)

        # Commit energy tracker
        eb = self.energy
        eb.p_dc_w = e_dc_cyc / cyc_dt
        eb.p_inv_w = e_inv_cyc / cyc_dt
        eb.p_cu_w = e_cu_cyc / cyc_dt
        eb.p_iron_w = e_iron_cyc / cyc_dt
        eb.p_fric_w = e_fric_cyc / cyc_dt
        eb.p_shaft_w = e_shaft_cyc / cyc_dt
        eb.de_mag_dt_w = de_mag
        eb.de_kin_dt_w = de_kin
        eb.p_mech_w = eb.p_shaft_w + de_kin
        eb.e_dc_j += e_dc_cyc
        eb.e_inv_j += e_inv_cyc
        eb.e_cu_j += e_cu_cyc
        eb.e_iron_j += e_iron_cyc
        eb.e_fric_j += e_fric_cyc
        eb.e_shaft_j += e_shaft_cyc
        eb.e_mag_end_j = 0.75 * (ld * id_v * id_v + lq * iq_v * iq_v)
        eb.e_kin_end_j = 0.5 * j_eff * wm * wm
        eb.duration_s += cyc_dt

        self.last_te_nm = te_sum / n_steps
        self.last_ia_a, self.last_ib_a, self.last_ic_a = ia1, ib1, ic1
        self.last_i_dc_a = i_dc_sum / n_steps
        self.last_t_load_nm = t_load_nm if not hold_speed else (eb.p_shaft_w / wm if abs(wm) > 1e-9 else 0.0)

        return {
            "t_s": self.t_s,
            "id_a": self.id_a,
            "iq_a": self.iq_a,
            "ia_a": ia1,
            "ib_a": ib1,
            "ic_a": ic1,
            "ia_adc_a": self.sensors.ia_a,
            "ib_adc_a": self.sensors.ib_a,
            "ic_adc_a": self.sensors.ic_a,
            "te_nm": self.last_te_nm,
            "omega_m_rads": self.omega_m_rads,
            "speed_rpm": self.omega_m_rads * RADS_TO_RPM,
            "theta_e_rad": self.theta_e_rad,
            "vdc_v": self.vdc_v,
            "i_dc_a": self.last_i_dc_a,
            "p_dc_w": eb.p_dc_w,
            "p_mech_w": eb.p_mech_w,
            "p_shaft_w": eb.p_shaft_w,
            "p_cu_w": eb.p_cu_w,
            "p_inv_w": eb.p_inv_w,
            "p_iron_w": eb.p_iron_w,
            "p_fric_w": eb.p_fric_w,
            "e_mag_j": eb.e_mag_end_j,
            "t_winding_c": self.thermal.t_winding_c,
            "t_stator_c": self.thermal.t_stator_c,
            "t_magnet_c": self.thermal.t_magnet_c,
            "t_coolant_c": self.thermal.t_coolant_c,
            "soc": self.battery.soc,
            "ocp_tripped": float(self.ocp_tripped),
        }


# ---------------------------------------------------------------------------
# Reference Float64 FOC Controller (CTL-04)
# ---------------------------------------------------------------------------


class ReferenceFOCController:
    """Float64 reference FOC controller for closed-loop validation & P1 verification (CTL-04)."""

    def __init__(self, config: Mapping[str, Any], *, j_eff_kgm2: float | None = None) -> None:
        m = config["motor"]
        ctl = config["controller"]

        self.pole_pairs = int(m["pole_pairs"])
        self.rs_20c_ohm = float(m["Rs_20c_ohm"])
        self.alpha_cu_per_k = float(m["alpha_cu_per_k"])
        self.ld_h = float(m["Ld_h"])
        self.lq_h = float(m["Lq_h"])
        self.psi_pm_20c_vs = float(m["psi_pm_20c_vs"])
        self.alpha_pm_per_k = float(m["alpha_pm_per_k"])
        self.i_mtpa_peak_a = float(m.get("i_mtpa_peak_a", 360.0))
        self.j_eff_kgm2 = float(m["J_kgm2"]) if j_eff_kgm2 is None else float(j_eff_kgm2)

        self.current_bw_hz = float(ctl["current_bw_hz"])
        self.speed_bw_hz = float(ctl["speed_bw_hz"])
        self.derate_temp_start_c = float(ctl["derate_temp_start_c"])
        self.derate_temp_max_c = float(ctl["derate_temp_max_c"])
        self.v_util_margin = float(ctl.get("v_util_margin", 0.96))
        self.f_foc_hz = float(ctl.get("f_foc_hz", 20000.0))
        self.ts_foc_s = 1.0 / self.f_foc_hz

        # Current loop PI gains: Kp = w_cc * L for exact 1000 Hz bandwidth,
        # Ki = w_cc * (Rs + 0.2 * w_cc * L) (~78 deg phase margin, fast dead-time disturbance rejection)
        w_cc = TWO_PI * self.current_bw_hz
        self.kp_d = w_cc * self.ld_h
        self.ki_d = w_cc * (self.rs_20c_ohm + 0.2 * w_cc * self.ld_h)
        self.kp_q = w_cc * self.lq_h
        self.ki_q = w_cc * (self.rs_20c_ohm + 0.2 * w_cc * self.lq_h)

        # Speed loop gains
        w_sc = TWO_PI * self.speed_bw_hz
        self.kp_spd = self.j_eff_kgm2 * w_sc
        self.ki_spd = self.j_eff_kgm2 * (w_sc * w_sc) / 5.0

        # States
        self.int_d = 0.0
        self.int_q = 0.0
        self.int_spd = 0.0
        self.fw_id_trim_a = 0.0
        self.last_id_ref_a = 0.0
        self.last_iq_ref_a = 0.0
        self.last_in_fw = False
        self.last_derate_factor = 1.0
        self.last_vd_v = 0.0
        self.last_vq_v = 0.0

    def reset(self) -> None:
        self.int_d = 0.0
        self.int_q = 0.0
        self.int_spd = 0.0
        self.fw_id_trim_a = 0.0
        self.last_id_ref_a = 0.0
        self.last_iq_ref_a = 0.0
        self.last_in_fw = False
        self.last_derate_factor = 1.0
        self.last_vd_v = 0.0
        self.last_vq_v = 0.0

    def thermal_derate_factor(self, t_winding_c: float, t_magnet_c: float) -> float:
        t_hot = max(t_winding_c, t_magnet_c)
        if t_hot <= self.derate_temp_start_c:
            return 1.0
        if t_hot >= self.derate_temp_max_c:
            return 0.0
        return (self.derate_temp_max_c - t_hot) / (self.derate_temp_max_c - self.derate_temp_start_c)

    def step_speed_loop(self, omega_m_ref_rads: float, omega_m_meas_rads: float, dt_s: float, t_max_nm: float) -> float:
        err = omega_m_ref_rads - omega_m_meas_rads
        t_unsat = self.kp_spd * err + self.int_spd
        t_cmd = max(-t_max_nm, min(t_max_nm, t_unsat))
        # Anti-windup conditional integration
        if (abs(t_unsat) <= t_max_nm) or (t_unsat * err < 0.0):
            self.int_spd += self.ki_spd * err * dt_s
            self.int_spd = max(-t_max_nm, min(t_max_nm, self.int_spd))
        return t_cmd

    def step_current_foc(
        self,
        t_ref_nm: float,
        sensors: SensorReadings,
        *,
        dt_s: float | None = None,
        use_temp_adaptation: bool = True,
        id_ref_override: float | None = None,
        iq_ref_override: float | None = None,
    ) -> tuple[float, float, float]:
        """Execute one 20 kHz FOC cycle from midpoint-sampled sensors -> SVPWM duties (da, db, dc)."""
        ts = self.ts_foc_s if dt_s is None else float(dt_s)
        theta_e = sensors.theta_e_rad
        omega_e = self.pole_pairs * sensors.omega_m_rads
        vdc = max(sensors.vdc_v, 50.0)

        # Temperature-adapted electrical parameters
        if use_temp_adaptation:
            rs = self.rs_20c_ohm * (1.0 + self.alpha_cu_per_k * (sensors.t_winding_c - 20.0))
            psi_pm = self.psi_pm_20c_vs * (1.0 + self.alpha_pm_per_k * (sensors.t_magnet_c - 20.0))
        else:
            rs = self.rs_20c_ohm
            psi_pm = self.psi_pm_20c_vs

        # Thermal derating (CTL-04)
        derate = self.thermal_derate_factor(sensors.t_winding_c, sensors.t_magnet_c)
        self.last_derate_factor = derate
        i_lim = self.i_mtpa_peak_a * derate

        # Clarke + Park on ADC-sampled currents
        ia, ib, ic = sensors.ia_a, sensors.ib_a, sensors.ic_a
        i_alpha = (2.0 / 3.0) * (ia - 0.5 * ib - 0.5 * ic)
        i_beta = (ib - ic) * INV_SQRT3
        c = math.cos(theta_e)
        s = math.sin(theta_e)
        id_m = i_alpha * c + i_beta * s
        iq_m = -i_alpha * s + i_beta * c

        # Reference generation (MTPA + Field Weakening + MTPV)
        if id_ref_override is not None and iq_ref_override is not None:
            id_ref = float(id_ref_override)
            iq_ref = float(iq_ref_override)
            in_fw = False
        else:
            id_ref, iq_ref, in_fw = optimal_dq_currents(
                t_ref_nm,
                omega_e,
                vdc,
                rs,
                self.ld_h,
                self.lq_h,
                psi_pm,
                self.pole_pairs,
                i_lim,
                v_util=self.v_util_margin,
            )
            # Apply closed-loop voltage-saturation FW trim (keeps current loop out of saturation under dead-time/sag)
            id_ref = max(-i_lim, id_ref + self.fw_id_trim_a)
            iq_cap = math.sqrt(max(0.0, i_lim * i_lim - id_ref * id_ref))
            iq_ref = max(-iq_cap, min(iq_cap, iq_ref))
            if self.fw_id_trim_a < -0.5:
                in_fw = True

        self.last_id_ref_a = id_ref
        self.last_iq_ref_a = iq_ref
        self.last_in_fw = in_fw

        # Decoupled PI current controllers
        err_d = id_ref - id_m
        err_q = iq_ref - iq_m

        vd_ff = -omega_e * self.lq_h * iq_m
        vq_ff = omega_e * (self.ld_h * id_m + psi_pm)

        vd_unsat = self.kp_d * err_d + self.int_d + vd_ff
        vq_unsat = self.kp_q * err_q + self.int_q + vq_ff

        v_max = vdc * INV_SQRT3
        v_mag = math.hypot(vd_unsat, vq_unsat)
        v_ff_mag = math.hypot(vd_ff, vq_ff)
        if v_mag > v_max:
            scale = v_max / v_mag
            vd = vd_unsat * scale
            vq = vq_unsat * scale
            # Back-calculation anti-windup
            self.int_d += (self.ki_d * err_d + 2.0 * (vd - vd_unsat) / self.ld_h * self.ld_h / ts * 0.1) * ts
            self.int_q += (self.ki_q * err_q + 2.0 * (vq - vq_unsat) / self.lq_h * self.lq_h / ts * 0.1) * ts
            # Closed-loop FW trim activates only when steady-state back-EMF/voltage approaches limit
            if v_ff_mag > 0.85 * v_max and id_ref_override is None:
                self.fw_id_trim_a = max(-i_lim, self.fw_id_trim_a - 50.0 * (v_mag - v_max) * ts)
        else:
            vd = vd_unsat
            vq = vq_unsat
            self.int_d += self.ki_d * err_d * ts
            self.int_q += self.ki_q * err_q * ts
            if self.fw_id_trim_a < 0.0 and v_mag < 0.95 * v_max:
                self.fw_id_trim_a = min(0.0, self.fw_id_trim_a + 500.0 * ts)

        # Clamp integrators defensively
        self.int_d = max(-v_max, min(v_max, self.int_d))
        self.int_q = max(-v_max, min(v_max, self.int_q))
        self.last_vd_v = vd
        self.last_vq_v = vq

        # Compensate 1.0 * Ts transport delay from midpoint sample to next PWM cycle center
        theta_comp = theta_e + omega_e * ts
        return svpwm_duties(vd, vq, theta_comp, vdc)
