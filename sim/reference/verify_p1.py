# SPDX-License-Identifier: MIT
"""Analytical & dynamic verification of Parameter Set P1 and golden vector generator (VAL-01..VAL-04)."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import sys
from pathlib import Path
from typing import Any, Mapping

import numpy as np

# Allow execution as either `python sim/reference/verify_p1.py` or `python -m sim.reference.verify_p1`
REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim.reference.config_loader import (  # noqa: E402
    DEFAULT_CONFIG_PATH,
    compute_config_sha256,
    load_config,
)
from sim.reference.ipmsm_plant import (  # noqa: E402
    IPMSMPlant,
    RADS_TO_RPM,
    RPM_TO_RADS,
    ReferenceFOCController,
    compute_p1_analytical_envelope,
)

DEFAULT_SUMMARY_PATH = Path(__file__).resolve().parent / "p1_verification_summary.json"
DEFAULT_VECTORS_DIR = Path(__file__).resolve().parent / "golden_vectors"


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _write_vector_pair(
    out_dir: Path,
    stem: str,
    columns: list[str],
    data: np.ndarray,
) -> dict[str, Any]:
    """Write deterministic CSV + NPZ golden vector pair and return manifest entry."""
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / f"{stem}.csv"
    npz_path = out_dir / f"{stem}.npz"

    with csv_path.open("w", encoding="utf-8", newline="\n") as fh:
        writer = csv.writer(fh, lineterminator="\n")
        writer.writerow(columns)
        for row in data:
            writer.writerow([f"{val:.10g}" for val in row])

    npz_dict = {col: data[:, idx].astype(np.float64) for idx, col in enumerate(columns)}
    np.savez_compressed(npz_path, **npz_dict)

    rel_csv = csv_path.relative_to(REPO_ROOT).as_posix()
    rel_npz = npz_path.relative_to(REPO_ROOT).as_posix()
    return {
        "name": stem,
        "rows": int(data.shape[0]),
        "columns": columns,
        "csv_path": rel_csv,
        "csv_sha256": _sha256_file(csv_path),
        "npz_path": rel_npz,
        "npz_sha256": _sha256_file(npz_path),
    }


def verify_val02_energy_balance(config: Mapping[str, Any]) -> dict[str, Any]:
    """VAL-02: Verify 1.0 s steady-state AND dynamic torque-step energy balance <= 0.5%."""
    # 1. Steady-state 1.0 s at 3000 rpm, 150 N*m with real 20 kHz / 7 ns inverter
    plant = IPMSMPlant(
        config,
        ideal_inverter=False,
        quantize_sensors=True,
        sensor_noise_enabled=True,
        t_init_c=[20.0, 20.0, 20.0, 40.0],
    )
    foc = ReferenceFOCController(config)
    plant.reset(omega_m_rads=3000.0 * RPM_TO_RADS, t_init_c=[20.0, 20.0, 20.0, 40.0])

    # 30 ms settling warmup (600 PWM cycles)
    for _ in range(600):
        duty = foc.step_current_foc(150.0, plant.sensors)
        plant.step_pwm_cycle(duty, hold_speed=True)

    # Measure exact 1.0 s window (20,000 PWM cycles = 1,000,000 x 1 us steps)
    plant.reset_energy_tracker()
    te_acc = 0.0
    n_cycles_1s = int(round(1.0 * float(config["inverter"]["f_pwm_hz"])))
    for _ in range(n_cycles_1s):
        duty = foc.step_current_foc(150.0, plant.sensors)
        res = plant.step_pwm_cycle(duty, hold_speed=True)
        te_acc += res["te_nm"]
    steady_eb = plant.energy.summary()
    steady_te_avg = te_acc / n_cycles_1s
    steady_eff_pct = 100.0 * steady_eb["p_mech_avg_w"] / max(steady_eb["p_dc_avg_w"], 1.0)

    # 2. Dynamic torque step + rotor acceleration (0 -> 233.5 N*m, free rotor J=0.025, 20 ms)
    p_dyn = IPMSMPlant(
        config,
        ideal_inverter=False,
        quantize_sensors=True,
        sensor_noise_enabled=True,
        t_init_c=[20.0, 20.0, 20.0, 40.0],
    )
    foc_dyn = ReferenceFOCController(config)
    p_dyn.reset(omega_m_rads=1500.0 * RPM_TO_RADS, t_init_c=[20.0, 20.0, 20.0, 40.0])
    p_dyn.reset_energy_tracker()
    for _ in range(400):
        duty = foc_dyn.step_current_foc(250.0, p_dyn.sensors)
        p_dyn.step_pwm_cycle(duty, t_load_nm=80.0, hold_speed=False)
    dyn_eb = p_dyn.energy.summary()

    passed = (steady_eb["balance_error_pct"] <= 0.5) and (dyn_eb["balance_error_pct"] <= 0.5)
    return {
        "requirement": "VAL-02",
        "threshold_pct": 0.5,
        "passed": bool(passed),
        "steady_state_1s": {
            "speed_rpm": 3000.0,
            "torque_cmd_nm": 150.0,
            "torque_avg_nm": steady_te_avg,
            "drive_efficiency_pct": steady_eff_pct,
            **steady_eb,
        },
        "dynamic_transient_20ms": {
            "final_speed_rpm": p_dyn.speed_rpm,
            **dyn_eb,
        },
    }


def verify_val03_harmonics_and_vector(
    config: Mapping[str, Any],
    vectors_dir: Path,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """VAL-03: Compare 6k+/-1 phase current harmonics (real vs ideal inverter, >= 20 dB reduction)."""
    rpm = 1500.0  # f_m = 25 Hz, f_e = 100 Hz (p = 4) -> 50 ms = exact 5 electrical cycles
    t_cmd = 100.0
    n_warmup = 800  # 40 ms
    n_rec = 1000  # 50 ms = 5 exact electrical periods at 100 Hz (zero FFT leakage)
    h_orders = (5, 7, 11, 13, 17, 19)

    def _run(ideal_inv: bool, quantize: bool, noise: bool) -> dict[str, np.ndarray]:
        plant = IPMSMPlant(
            config,
            ideal_inverter=ideal_inv,
            quantize_sensors=quantize,
            sensor_noise_enabled=noise,
            t_init_c=[20.0, 20.0, 20.0, 40.0],
        )
        foc = ReferenceFOCController(config)
        plant.reset(omega_m_rads=rpm * RPM_TO_RADS, t_init_c=[20.0, 20.0, 20.0, 40.0])
        for _ in range(n_warmup):
            duty = foc.step_current_foc(t_cmd, plant.sensors)
            plant.step_pwm_cycle(duty, hold_speed=True)

        t_arr = np.zeros(n_rec)
        th_arr = np.zeros(n_rec)
        da = np.zeros(n_rec)
        db = np.zeros(n_rec)
        dc = np.zeros(n_rec)
        ia = np.zeros(n_rec)
        ib = np.zeros(n_rec)
        ic = np.zeros(n_rec)
        ia_adc = np.zeros(n_rec)
        te = np.zeros(n_rec)
        for k in range(n_rec):
            duty = foc.step_current_foc(t_cmd, plant.sensors)
            res = plant.step_pwm_cycle(duty, hold_speed=True)
            t_arr[k] = res["t_s"]
            th_arr[k] = res["theta_e_rad"]
            da[k], db[k], dc[k] = duty
            ia[k] = res["ia_a"]
            ib[k] = res["ib_a"]
            ic[k] = res["ic_a"]
            ia_adc[k] = res["ia_adc_a"]
            te[k] = res["te_nm"]
        return {
            "t_s": t_arr,
            "theta_e_rad": th_arr,
            "duty_a": da,
            "duty_b": db,
            "duty_c": dc,
            "ia": ia,
            "ib": ib,
            "ic": ic,
            "ia_adc": ia_adc,
            "te": te,
        }

    def _analyze_fft(sig: np.ndarray) -> tuple[float, float, dict[str, float]]:
        spec = np.abs(np.fft.rfft(sig)) * (2.0 / len(sig))
        f1 = float(spec[5])
        per_h = {f"h{h}": float(spec[5 * h]) for h in h_orders}
        h_rms = float(math.sqrt(sum(v * v for v in per_h.values())))
        return f1, h_rms, per_h

    # Full realistic 12-bit quantized + noisy sensors
    rec_real_sens = _run(ideal_inv=False, quantize=True, noise=True)
    rec_ideal_sens = _run(ideal_inv=True, quantize=True, noise=True)
    f1_r_s, hr_s, per_r_s = _analyze_fft(rec_real_sens["ia_adc"])
    f1_i_s, hi_s, per_i_s = _analyze_fft(rec_ideal_sens["ia_adc"])
    db_sens = 20.0 * math.log10(max(hr_s, 1e-12) / max(hi_s, 1e-12))

    # Clean noise-free plant waveforms (also exported as golden vector gv03)
    rec_real_clean = _run(ideal_inv=False, quantize=False, noise=False)
    rec_ideal_clean = _run(ideal_inv=True, quantize=False, noise=False)
    f1_r_c, hr_c, per_r_c = _analyze_fft(rec_real_clean["ia_adc"])
    f1_i_c, hi_c, per_i_c = _analyze_fft(rec_ideal_clean["ia_adc"])
    db_clean = 20.0 * math.log10(max(hr_c, 1e-12) / max(hi_c, 1e-12))

    cols = [
        "t_s",
        "theta_e_rad",
        "duty_a_real",
        "duty_b_real",
        "duty_c_real",
        "ia_real_a",
        "ib_real_a",
        "ic_real_a",
        "te_real_nm",
        "duty_a_ideal",
        "duty_b_ideal",
        "duty_c_ideal",
        "ia_ideal_a",
        "ib_ideal_a",
        "ic_ideal_a",
        "te_ideal_nm",
    ]
    mat = np.column_stack([
        rec_real_clean["t_s"],
        rec_real_clean["theta_e_rad"],
        rec_real_clean["duty_a"],
        rec_real_clean["duty_b"],
        rec_real_clean["duty_c"],
        rec_real_clean["ia_adc"],
        rec_real_clean["ib"],
        rec_real_clean["ic"],
        rec_real_clean["te"],
        rec_ideal_clean["duty_a"],
        rec_ideal_clean["duty_b"],
        rec_ideal_clean["duty_c"],
        rec_ideal_clean["ia_adc"],
        rec_ideal_clean["ib"],
        rec_ideal_clean["ic"],
        rec_ideal_clean["te"],
    ])
    vec_entry = _write_vector_pair(vectors_dir, "gv03_deadtime_distortion", cols, mat)

    passed = (db_sens >= 20.0) and (db_clean >= 20.0)
    val03_report = {
        "requirement": "VAL-03",
        "threshold_db": 20.0,
        "passed": bool(passed),
        "operating_point": {"speed_rpm": rpm, "f_elec_hz": 100.0, "torque_cmd_nm": t_cmd, "window_cycles": 5},
        "with_12bit_adc_and_noise": {
            "fundamental_real_a": f1_r_s,
            "fundamental_ideal_a": f1_i_s,
            "h_6kpm1_rms_real_a": hr_s,
            "h_6kpm1_rms_ideal_a": hi_s,
            "harmonic_reduction_db": db_sens,
            "real_harmonics_a": per_r_s,
            "ideal_harmonics_a": per_i_s,
        },
        "clean_reference_waveforms": {
            "fundamental_real_a": f1_r_c,
            "fundamental_ideal_a": f1_i_c,
            "h_6kpm1_rms_real_a": hr_c,
            "h_6kpm1_rms_ideal_a": hi_c,
            "harmonic_reduction_db": db_clean,
            "real_harmonics_a": per_r_c,
            "ideal_harmonics_a": per_i_c,
        },
    }
    return val03_report, vec_entry


def verify_val04_field_weakening_and_vector(
    config: Mapping[str, Any],
    env_ideal: Mapping[str, Any],
    env_ctl: Mapping[str, Any],
    vectors_dir: Path,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """VAL-04: Dynamic ramp across base/corner speed into field weakening & MTPV up to 12000 rpm."""
    plant = IPMSMPlant(
        config,
        ideal_inverter=False,
        quantize_sensors=True,
        sensor_noise_enabled=True,
        t_init_c=[20.0, 20.0, 20.0, 40.0],
    )
    foc = ReferenceFOCController(config)
    plant.reset(omega_m_rads=1000.0 * RPM_TO_RADS, t_init_c=[20.0, 20.0, 20.0, 40.0])

    # Warmup at 1000 rpm under full peak torque command (360 A MTPA)
    for _ in range(400):
        duty = foc.step_current_foc(250.0, plant.sensors)
        plant.step_pwm_cycle(duty, hold_speed=True)

    n_cyc = 4400  # 220 ms ramp from 1000 -> 12000 rpm
    rpms = np.linspace(1000.0, 12000.0, n_cyc)
    cols = [
        "t_s",
        "speed_rpm",
        "duty_a",
        "duty_b",
        "duty_c",
        "vdc_v",
        "id_ref_a",
        "iq_ref_a",
        "id_a",
        "iq_a",
        "te_nm",
        "p_dc_w",
        "p_mech_w",
        "in_fw",
    ]
    mat = np.zeros((n_cyc, len(cols)), dtype=np.float64)

    for k in range(n_cyc):
        plant.omega_m_rads = float(rpms[k]) * RPM_TO_RADS
        duty = foc.step_current_foc(250.0, plant.sensors)
        res = plant.step_pwm_cycle(duty, hold_speed=True)
        mat[k] = (
            res["t_s"],
            float(rpms[k]),
            duty[0],
            duty[1],
            duty[2],
            res["vdc_v"],
            foc.last_id_ref_a,
            foc.last_iq_ref_a,
            res["id_a"],
            res["iq_a"],
            res["te_nm"],
            res["p_dc_w"],
            res["te_nm"] * plant.omega_m_rads,
            float(foc.last_in_fw),
        )

    vec_entry = _write_vector_pair(vectors_dir, "gv02_field_weakening_ramp", cols, mat)

    id_arr = mat[:, 8]
    iq_arr = mat[:, 9]
    te_arr = mat[:, 10]
    p_em_kw = mat[:, 12] / 1000.0
    fw_arr = mat[:, 13]

    id_mtpa = float(env_ideal["id_mtpa_a"])
    peak_te_mtpa_dyn = float(np.mean(te_arr[(rpms >= 1400.0) & (rpms <= 1800.0)]))
    fw_flag_idx = int(np.argmax(fw_arr > 0.5))
    fw_id_idx = int(np.argmax(id_arr < (id_mtpa - 5.0)))
    fw_onset_flag_rpm = float(rpms[fw_flag_idx])
    fw_onset_id_rpm = float(rpms[fw_id_idx])
    max_p_dyn_kw = float(np.max(p_em_kw))
    max_p_dyn_rpm = float(rpms[int(np.argmax(p_em_kw))])

    # Verify FW onset is within 5% of analytical controller corner speed and peak torque within 1%
    rel_err_fw_pct = 100.0 * abs(fw_onset_flag_rpm - float(env_ctl["base_speed_rpm"])) / float(env_ctl["base_speed_rpm"])
    rel_err_te_pct = 100.0 * abs(peak_te_mtpa_dyn - float(env_ideal["peak_torque_nm"])) / float(env_ideal["peak_torque_nm"])
    passed = (
        (not plant.ocp_tripped)
        and (rel_err_fw_pct <= 5.0)
        and (rel_err_te_pct <= 1.0)
        and (float(id_arr[-1]) < -300.0)
        and (float(te_arr[-1]) > 70.0)
    )

    val04_report = {
        "requirement": "VAL-04",
        "passed": bool(passed),
        "analytical_corner_speed_ideal_rpm": float(env_ideal["base_speed_rpm"]),
        "analytical_corner_speed_ctl_rpm": float(env_ctl["base_speed_rpm"]),
        "dynamic_fw_onset_flag_rpm": fw_onset_flag_rpm,
        "dynamic_fw_onset_id_minus_5a_rpm": fw_onset_id_rpm,
        "fw_onset_error_vs_ctl_pct": rel_err_fw_pct,
        "dynamic_peak_torque_mtpa_nm": peak_te_mtpa_dyn,
        "analytical_peak_torque_mtpa_nm": float(env_ideal["peak_torque_nm"]),
        "peak_torque_error_pct": rel_err_te_pct,
        "dynamic_max_em_power_kw": max_p_dyn_kw,
        "dynamic_max_em_power_rpm": max_p_dyn_rpm,
        "at_12000_rpm": {
            "id_a": float(id_arr[-1]),
            "iq_a": float(iq_arr[-1]),
            "te_nm": float(te_arr[-1]),
            "p_em_kw": float(p_em_kw[-1]),
        },
        "max_stator_current_a": float(np.max(np.hypot(id_arr, iq_arr))),
        "ocp_tripped": bool(plant.ocp_tripped),
    }
    return val04_report, vec_entry


def generate_gv01_torque_step(config: Mapping[str, Any], vectors_dir: Path) -> dict[str, Any]:
    """Generate 1.0 us tick-by-tick golden stimulus/response vector for VAL-01 HLS verification."""
    plant = IPMSMPlant(
        config,
        ideal_inverter=False,
        quantize_sensors=False,
        sensor_noise_enabled=False,
        t_init_c=[20.0, 20.0, 20.0, 40.0],
    )
    foc = ReferenceFOCController(config)
    plant.reset(omega_m_rads=2000.0 * RPM_TO_RADS, t_init_c=[20.0, 20.0, 20.0, 40.0])

    # 5.0 ms at 1.0 us fixed step = 5000 steps (100 PWM periods):
    #   0.0..1.0 ms: T_ref = 0 N*m
    #   1.0..3.0 ms: T_ref = 150 N*m
    #   3.0..5.0 ms: T_ref = 233.5 N*m (360 A peak MTPA step)
    n_steps = 5000
    cols = [
        "t_s",
        "duty_a",
        "duty_b",
        "duty_c",
        "vdc_v",
        "t_load_nm",
        "id_a",
        "iq_a",
        "ia_a",
        "ib_a",
        "ic_a",
        "te_nm",
        "omega_m_rads",
        "theta_e_rad",
        "p_dc_w",
        "p_mech_w",
        "p_cu_w",
        "p_inv_w",
        "p_iron_w",
        "p_fric_w",
        "de_mag_dt_w",
        "e_mag_j",
    ]
    mat = np.zeros((n_steps, len(cols)), dtype=np.float64)
    duty = (0.5, 0.5, 0.5)
    t_load = 50.0

    for k in range(n_steps):
        if k % 50 == 0:
            t_ms = k * 1.0e-3
            if t_ms < 1.0:
                t_ref = 0.0
            elif t_ms < 3.0:
                t_ref = 150.0
            else:
                t_ref = 233.5
            duty = foc.step_current_foc(t_ref, plant.sensors)
            plant.set_duty(duty)
        res = plant.step(t_load_nm=t_load, hold_speed=False)
        mat[k] = (
            res["t_s"],
            duty[0],
            duty[1],
            duty[2],
            res["vdc_v"],
            t_load,
            res["id_a"],
            res["iq_a"],
            res["ia_a"],
            res["ib_a"],
            res["ic_a"],
            res["te_nm"],
            res["omega_m_rads"],
            res["theta_e_rad"],
            res["p_dc_w"],
            res["p_mech_w"],
            res["p_cu_w"],
            res["p_inv_w"],
            res["p_iron_w"],
            res["p_fric_w"],
            res["de_mag_dt_w"],
            res["e_mag_j"],
        )

    entry = _write_vector_pair(vectors_dir, "gv01_torque_step", cols, mat)
    entry["dt_s"] = plant.dt_s
    entry["energy_balance_error_pct"] = plant.energy.balance_error_pct
    return entry


def run_verification(
    config_path: Path = DEFAULT_CONFIG_PATH,
    summary_path: Path = DEFAULT_SUMMARY_PATH,
    vectors_dir: Path = DEFAULT_VECTORS_DIR,
) -> dict[str, Any]:
    """Execute complete P1 analytical + dynamic verification and write summary + golden vectors."""
    config = load_config(config_path)
    config_sha = compute_config_sha256(config)

    # Analytical P1 envelopes (ideal SVPWM voltage limit & controller 0.96 utilization margin)
    env_ideal = compute_p1_analytical_envelope(config, i_peak_a=360.0, temp_c=20.0, v_util=1.0)
    env_ctl = compute_p1_analytical_envelope(config, i_peak_a=360.0, temp_c=20.0, v_util=float(config["controller"]["v_util_margin"]))

    # Thermal network modal analysis (SIM-06)
    plant_th = IPMSMPlant(config)
    taus = [float(x) for x in plant_th.thermal.compute_time_constants_s()]
    magnet_step_tau_s = float(plant_th.thermal.compute_magnet_step_tau_s())

    # Dynamic validations + golden vectors
    gv01 = generate_gv01_torque_step(config, vectors_dir)
    val02 = verify_val02_energy_balance(config)
    val03, gv03 = verify_val03_harmonics_and_vector(config, vectors_dir)
    val04, gv02 = verify_val04_field_weakening_and_vector(config, env_ideal, env_ctl, vectors_dir)

    all_passed = bool(val02["passed"] and val03["passed"] and val04["passed"] and gv01["energy_balance_error_pct"] <= 0.5)

    summary: dict[str, Any] = {
        "spdx_license_identifier": "MIT",
        "parameter_set": config["parameter_set"],
        "schema_version": config["schema_version"],
        "config_path": config_path.resolve().relative_to(REPO_ROOT).as_posix(),
        "config_sha256": config_sha,
        "all_checks_passed": all_passed,
        "analytical_p1_20c_360a": env_ideal,
        "analytical_p1_20c_360a_ctl_margin": env_ctl,
        "thermal_network": {
            "eigenmode_taus_s": taus,
            "magnet_step_tau_63pct_s": magnet_step_tau_s,
            "target_magnet_tau_s": 600.0,
        },
        "validations": {
            "VAL-02_energy_balance": val02,
            "VAL-03_inverter_harmonics": val03,
            "VAL-04_field_weakening": val04,
        },
        "golden_vectors": [gv01, gv02, gv03],
    }

    summary_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8", newline="\n")
    return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Verify Ocean Drive E Parameter Set P1 & generate golden vectors.")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH)
    parser.add_argument("--summary", type=Path, default=DEFAULT_SUMMARY_PATH)
    parser.add_argument("--vectors-dir", type=Path, default=DEFAULT_VECTORS_DIR)
    args = parser.parse_args(argv)

    summary = run_verification(args.config, args.summary, args.vectors_dir)
    env = summary["analytical_p1_20c_360a"]
    v2 = summary["validations"]["VAL-02_energy_balance"]
    v3 = summary["validations"]["VAL-03_inverter_harmonics"]
    v4 = summary["validations"]["VAL-04_field_weakening"]
    th = summary["thermal_network"]

    print(f"Ocean Drive E — Parameter Set {summary['parameter_set']} Verification")
    print(f"  Config SHA-256          : {summary['config_sha256']}")
    print(f"  Peak Torque (360A MTPA) : {env['peak_torque_nm']:.4f} N*m (PM {env['pm_torque_nm']:.2f} + Rel {env['reluctance_torque_nm']:.2f}, id={env['id_mtpa_a']:.2f} A, iq={env['iq_mtpa_a']:.2f} A)")
    print(f"  Base / Corner Speed     : {env['base_speed_rpm']:.2f} rpm (ideal Vdc/sqrt3) | {v4['dynamic_fw_onset_flag_rpm']:.2f} rpm (dynamic closed-loop)")
    print(f"  Power @ Base Speed      : {env['power_at_base_speed_kw']:.3f} kW | Max Power (<=12k rpm): {env['max_mechanical_power_kw']:.3f} kW")
    print(f"  Thermal Magnet Tau      : {th['magnet_step_tau_63pct_s']:.2f} s (eigenmodes: {[round(x, 2) for x in th['eigenmode_taus_s']]})")
    print(f"  VAL-02 Energy Balance   : {'PASS' if v2['passed'] else 'FAIL'} (1s steady={v2['steady_state_1s']['balance_error_pct']:.6f}%, transient={v2['dynamic_transient_20ms']['balance_error_pct']:.6f}%, limit<=0.5%)")
    print(f"  VAL-03 6k+/-1 Harmonics : {'PASS' if v3['passed'] else 'FAIL'} (12-bit ADC+noise={v3['with_12bit_adc_and_noise']['harmonic_reduction_db']:.2f} dB, clean={v3['clean_reference_waveforms']['harmonic_reduction_db']:.2f} dB, limit>=20 dB)")
    print(f"  VAL-04 Field Weakening  : {'PASS' if v4['passed'] else 'FAIL'} (onset={v4['dynamic_fw_onset_flag_rpm']:.2f} rpm, 12krpm Te={v4['at_12000_rpm']['te_nm']:.2f} N*m, P={v4['at_12000_rpm']['p_em_kw']:.2f} kW)")
    try:
        summary_disp = args.summary.resolve().relative_to(REPO_ROOT).as_posix()
    except ValueError:
        summary_disp = args.summary.name
    print(f"  Summary written to      : {summary_disp}")
    for gv in summary["golden_vectors"]:
        print(f"  Golden vector           : {gv['csv_path']} ({gv['rows']} rows, sha256={gv['csv_sha256'][:16]}...)")

    return 0 if summary["all_checks_passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
