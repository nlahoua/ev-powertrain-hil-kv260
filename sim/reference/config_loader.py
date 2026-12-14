# SPDX-License-Identifier: MIT
"""Versioned Parameter Set P1 configuration loader, SHA-256 hasher, and C header generator (ARC-06)."""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path
from typing import Any, Mapping

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent / "configs" / "p1_default.json"


def canonical_config_json(config: Mapping[str, Any]) -> str:
    """Return canonical deterministic JSON representation for hashing (ARC-06)."""
    return json.dumps(config, sort_keys=True, separators=(",", ":"), ensure_ascii=True)


def compute_config_sha256(config: Mapping[str, Any]) -> str:
    """Compute canonical deterministic SHA-256 hex digest of a configuration mapping."""
    canonical = canonical_config_json(config)
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()


def validate_config(config: Mapping[str, Any]) -> None:
    """Validate Parameter Set P1 schema and physical parameter bounds."""
    required_sections = (
        "simulation",
        "motor",
        "inverter",
        "sensors",
        "thermal",
        "battery",
        "vehicle",
        "controller",
        "acts",
    )
    for sec in required_sections:
        if sec not in config:
            raise ValueError(f"Missing required config section: '{sec}'")

    sim = config["simulation"]
    if not (0.0 < float(sim["dt_s"]) <= 1.0e-6):
        raise ValueError(f"simulation.dt_s must be in (0, 1e-6], got {sim['dt_s']}")
    if float(sim["f_pl_clk_hz"]) <= 0.0:
        raise ValueError("simulation.f_pl_clk_hz must be positive")

    motor = config["motor"]
    if int(motor["pole_pairs"]) <= 0:
        raise ValueError("motor.pole_pairs must be positive")
    for key in ("Rs_20c_ohm", "Ld_h", "Lq_h", "psi_pm_20c_vs", "J_kgm2", "i_max_peak_a", "n_max_rpm"):
        if float(motor[key]) <= 0.0:
            raise ValueError(f"motor.{key} must be positive, got {motor[key]}")
    if float(motor["B_nms"]) < 0.0:
        raise ValueError("motor.B_nms must be non-negative")

    inv = config["inverter"]
    t_dead = float(inv["t_dead_s"])
    t_dead_min = float(inv.get("t_dead_min_s", 0.1e-6))
    t_dead_max = float(inv.get("t_dead_max_s", 2.0e-6))
    if not (t_dead_min <= t_dead <= t_dead_max):
        raise ValueError(f"inverter.t_dead_s={t_dead} outside [{t_dead_min}, {t_dead_max}]")
    if float(inv["vdc_nom_v"]) <= 0.0 or float(inv["f_pwm_hz"]) <= 0.0:
        raise ValueError("inverter.vdc_nom_v and f_pwm_hz must be positive")
    if float(inv["i_ocp_trip_a"]) <= 0.0:
        raise ValueError("inverter.i_ocp_trip_a must be positive")

    sens = config["sensors"]
    for key in ("adc_bits", "enc_bits", "vdc_bits"):
        if int(sens[key]) < 8 or int(sens[key]) > 24:
            raise ValueError(f"sensors.{key} out of [8, 24]: {sens[key]}")
    if len(sens["i_offset_a"]) != 3 or len(sens["i_gain_err"]) != 3:
        raise ValueError("sensors.i_offset_a and i_gain_err must have length 3")
    if float(sens["temp_sensor_tau_s"]) <= 0.0:
        raise ValueError("sensors.temp_sensor_tau_s must be positive")

    th = config["thermal"]
    if list(th["nodes"]) != ["winding", "stator", "magnet", "coolant"]:
        raise ValueError(f"thermal.nodes must be ['winding', 'stator', 'magnet', 'coolant'], got {th['nodes']}")
    tl = float(th["time_lapse_factor"])
    tl_min = float(th.get("time_lapse_min", 1.0))
    tl_max = float(th.get("time_lapse_max", 100.0))
    if not (tl_min <= tl <= tl_max):
        raise ValueError(f"thermal.time_lapse_factor={tl} outside [{tl_min}, {tl_max}]")
    for node in th["nodes"]:
        if float(th["C_j_per_k"][node]) <= 0.0:
            raise ValueError(f"thermal.C_j_per_k.{node} must be positive")

    batt = config["battery"]
    if not (0.0 <= float(batt["soc_init"]) <= 1.0):
        raise ValueError("battery.soc_init must be in [0, 1]")
    if float(batt["capacity_ah"]) <= 0.0 or float(batt["r_int_ohm"]) < 0.0:
        raise ValueError("battery.capacity_ah must be > 0 and r_int_ohm >= 0")
    soc_lut = batt["ocv_soc_lut"]["soc"]
    ocv_lut = batt["ocv_soc_lut"]["ocv_v"]
    if len(soc_lut) < 2 or len(soc_lut) != len(ocv_lut):
        raise ValueError("battery.ocv_soc_lut soc/ocv_v arrays must have equal length >= 2")

    veh = config["vehicle"]
    for key in ("mass_kg", "wheel_radius_m", "gear_ratio"):
        if float(veh[key]) <= 0.0:
            raise ValueError(f"vehicle.{key} must be positive")
    if not (0.0 < float(veh["drivetrain_eff"]) <= 1.0):
        raise ValueError("vehicle.drivetrain_eff must be in (0, 1]")

    ctl = config["controller"]
    if float(ctl["current_bw_hz"]) <= 0.0 or float(ctl["speed_bw_hz"]) <= 0.0:
        raise ValueError("controller bandwidths must be positive")
    if float(ctl["derate_temp_max_c"]) <= float(ctl["derate_temp_start_c"]):
        raise ValueError("controller.derate_temp_max_c must exceed derate_temp_start_c")

    acts = config["acts"]
    if len(acts) != 7:
        raise ValueError(f"Expected 7 Act descriptors (Act 0..6), got {len(acts)}")
    act_ids = [int(a["act_id"]) for a in acts]
    if act_ids != [0, 1, 2, 3, 4, 5, 6]:
        raise ValueError(f"acts.act_id must be [0..6], got {act_ids}")


def load_config(path: str | Path | None = None, *, validate: bool = True) -> dict[str, Any]:
    """Load a versioned Ocean Drive E JSON configuration file."""
    cfg_path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    raw = cfg_path.read_text(encoding="utf-8")
    config = json.loads(raw)
    if validate:
        validate_config(config)
    return config


def load_config_with_hash(path: str | Path | None = None, *, validate: bool = True) -> tuple[dict[str, Any], str]:
    """Load configuration and return (config_dict, canonical_sha256_hex)."""
    config = load_config(path, validate=validate)
    return config, compute_config_sha256(config)


def _fmt_f(val: float) -> str:
    return f"{float(val):.9g}f"


def _fmt_d(val: float) -> str:
    return f"{float(val):.15g}"


def generate_c_header(config: Mapping[str, Any]) -> str:
    """Generate deterministic C99/C++17 header `ode_p1_config_gen.h` from Parameter Set config."""
    validate_config(config)
    sha_hex = compute_config_sha256(config)
    sha_words = [int(sha_hex[i : i + 8], 16) for i in range(0, 64, 8)]

    sim = config["simulation"]
    m = config["motor"]
    inv = config["inverter"]
    sens = config["sensors"]
    th = config["thermal"]
    st = th["steinmetz"]
    batt = config["battery"]
    veh = config["vehicle"]
    ctl = config["controller"]

    soc_pts = batt["ocv_soc_lut"]["soc"]
    ocv_pts = batt["ocv_soc_lut"]["ocv_v"]

    lines = [
        "/* SPDX-License-Identifier: MIT */",
        "/*",
        " * AUTO-GENERATED FILE — DO NOT EDIT MANUALLY.",
        " * Generated by sim/reference/config_loader.py (ARC-06).",
        f" * Parameter Set : {config.get('parameter_set', 'P1')} (schema {config.get('schema_version', '1.0.0')})",
        f" * Canonical SHA : {sha_hex}",
        " */",
        "",
        "#ifndef ODE_P1_CONFIG_GEN_H",
        "#define ODE_P1_CONFIG_GEN_H",
        "",
        "#include <stdint.h>",
        "",
        "/* Canonical JSON SHA-256 fingerprint (ARC-06) */",
        f'#define ODE_P1_CONFIG_SHA256_STR "{sha_hex}"',
    ]
    for idx, word in enumerate(sha_words):
        lines.append(f"#define ODE_P1_CONFIG_SHA256_W{idx} 0x{word:08X}u")

    lines.extend([
        "",
        "/* Simulation Timing */",
        f"#define ODE_P1_DT_S                 {_fmt_d(sim['dt_s'])}",
        f"#define ODE_P1_PL_CLK_HZ            {_fmt_d(sim['f_pl_clk_hz'])}",
        f"#define ODE_P1_RNG_SEED             {int(sim['rng_seed'])}u",
        "",
        "/* Motor (IPMSM) */",
        f"#define ODE_P1_POLE_PAIRS           {int(m['pole_pairs'])}",
        f"#define ODE_P1_RS_20C_OHM           {_fmt_f(m['Rs_20c_ohm'])}",
        f"#define ODE_P1_ALPHA_CU_PER_K       {_fmt_f(m['alpha_cu_per_k'])}",
        f"#define ODE_P1_LD_H                 {_fmt_f(m['Ld_h'])}",
        f"#define ODE_P1_LQ_H                 {_fmt_f(m['Lq_h'])}",
        f"#define ODE_P1_PSI_PM_20C_VS        {_fmt_f(m['psi_pm_20c_vs'])}",
        f"#define ODE_P1_ALPHA_PM_PER_K       {_fmt_f(m['alpha_pm_per_k'])}",
        f"#define ODE_P1_J_KGM2               {_fmt_f(m['J_kgm2'])}",
        f"#define ODE_P1_B_NMS                {_fmt_f(m['B_nms'])}",
        f"#define ODE_P1_I_MAX_PEAK_A         {_fmt_f(m['i_max_peak_a'])}",
        f"#define ODE_P1_I_MTPA_PEAK_A        {_fmt_f(m.get('i_mtpa_peak_a', 360.0))}",
        f"#define ODE_P1_N_MAX_RPM            {_fmt_f(m['n_max_rpm'])}",
        "",
        "/* Inverter (2-level 3-phase) */",
        f"#define ODE_P1_VDC_NOM_V            {_fmt_f(inv['vdc_nom_v'])}",
        f"#define ODE_P1_VDC_MIN_V            {_fmt_f(inv.get('vdc_min_v', 150.0))}",
        f"#define ODE_P1_F_PWM_HZ             {_fmt_f(inv['f_pwm_hz'])}",
        f"#define ODE_P1_T_DEAD_S             {_fmt_f(inv['t_dead_s'])}",
        f"#define ODE_P1_T_DEAD_MIN_S         {_fmt_f(inv.get('t_dead_min_s', 0.1e-6))}",
        f"#define ODE_P1_T_DEAD_MAX_S         {_fmt_f(inv.get('t_dead_max_s', 2.0e-6))}",
        f"#define ODE_P1_V_CE_SAT_V           {_fmt_f(inv['v_ce_sat_v'])}",
        f"#define ODE_P1_R_CE_OHM             {_fmt_f(inv['r_ce_ohm'])}",
        f"#define ODE_P1_V_DIODE_V            {_fmt_f(inv['v_diode_v'])}",
        f"#define ODE_P1_R_DIODE_OHM          {_fmt_f(inv['r_diode_ohm'])}",
        f"#define ODE_P1_I_OCP_TRIP_A         {_fmt_f(inv['i_ocp_trip_a'])}",
        "",
        "/* Sensors (SIM-05) */",
        f"#define ODE_P1_ADC_BITS             {int(sens['adc_bits'])}",
        f"#define ODE_P1_I_FS_A               {_fmt_f(sens['i_fs_a'])}",
        f"#define ODE_P1_I_NOISE_STD_A        {_fmt_f(sens['i_noise_std_a'])}",
        f"#define ODE_P1_ENC_BITS             {int(sens['enc_bits'])}",
        f"#define ODE_P1_VDC_BITS             {int(sens['vdc_bits'])}",
        f"#define ODE_P1_VDC_FS_V             {_fmt_f(sens.get('vdc_fs_v', 600.0))}",
        f"#define ODE_P1_VDC_NOISE_STD_V      {_fmt_f(sens['vdc_noise_std_v'])}",
        f"#define ODE_P1_TEMP_SENSOR_TAU_S    {_fmt_f(sens['temp_sensor_tau_s'])}",
        "",
        "/* Thermal 4-Node Network (SIM-06) */",
        f"#define ODE_P1_T_AMBIENT_C          {_fmt_f(th['T_ambient_c'])}",
        f"#define ODE_P1_T_COOLANT_IN_C       {_fmt_f(th['T_coolant_in_c'])}",
        f"#define ODE_P1_C_WINDING_JK         {_fmt_f(th['C_j_per_k']['winding'])}",
        f"#define ODE_P1_C_STATOR_JK          {_fmt_f(th['C_j_per_k']['stator'])}",
        f"#define ODE_P1_C_MAGNET_JK          {_fmt_f(th['C_j_per_k']['magnet'])}",
        f"#define ODE_P1_C_COOLANT_JK         {_fmt_f(th['C_j_per_k']['coolant'])}",
        f"#define ODE_P1_G_WS_WK              {_fmt_f(th['G_w_per_k']['winding_stator'])}",
        f"#define ODE_P1_G_WC_WK              {_fmt_f(th['G_w_per_k']['winding_coolant'])}",
        f"#define ODE_P1_G_SC_WK              {_fmt_f(th['G_w_per_k']['stator_coolant'])}",
        f"#define ODE_P1_G_SM_WK              {_fmt_f(th['G_w_per_k']['stator_magnet'])}",
        f"#define ODE_P1_G_SAMB_WK            {_fmt_f(th['G_w_per_k']['stator_ambient'])}",
        f"#define ODE_P1_G_MAMB_WK            {_fmt_f(th['G_w_per_k']['magnet_ambient'])}",
        f"#define ODE_P1_G_CIN_WK             {_fmt_f(th['G_w_per_k']['coolant_inlet'])}",
        f"#define ODE_P1_STEINMETZ_KH         {_fmt_f(st['k_h'])}",
        f"#define ODE_P1_STEINMETZ_KE         {_fmt_f(st['k_e'])}",
        f"#define ODE_P1_STEINMETZ_ALPHA_F    {_fmt_f(st['alpha_f'])}",
        f"#define ODE_P1_STEINMETZ_BETA_B     {_fmt_f(st['beta_b'])}",
        f"#define ODE_P1_THERMAL_TIME_LAPSE   {_fmt_f(th['time_lapse_factor'])}",
        "",
        "/* Battery (SIM-12) */",
        f"#define ODE_P1_BATT_SOC_INIT        {_fmt_f(batt['soc_init'])}",
        f"#define ODE_P1_BATT_CAPACITY_AH     {_fmt_f(batt['capacity_ah'])}",
        f"#define ODE_P1_BATT_R_INT_OHM       {_fmt_f(batt['r_int_ohm'])}",
        f"#define ODE_P1_BATT_OCV_LUT_LEN     {len(soc_pts)}",
        "static const float ODE_P1_BATT_SOC_LUT[ODE_P1_BATT_OCV_LUT_LEN] = {",
        "    " + ", ".join(_fmt_f(x) for x in soc_pts),
        "};",
        "static const float ODE_P1_BATT_OCV_LUT[ODE_P1_BATT_OCV_LUT_LEN] = {",
        "    " + ", ".join(_fmt_f(x) for x in ocv_pts),
        "};",
        "",
        "/* Vehicle (SIM-08) */",
        f"#define ODE_P1_VEH_MASS_KG          {_fmt_f(veh['mass_kg'])}",
        f"#define ODE_P1_VEH_CD_A_M2          {_fmt_f(veh['cd_a_m2'])}",
        f"#define ODE_P1_VEH_C_RR             {_fmt_f(veh['c_rr'])}",
        f"#define ODE_P1_VEH_WHEEL_RADIUS_M   {_fmt_f(veh['wheel_radius_m'])}",
        f"#define ODE_P1_VEH_GEAR_RATIO       {_fmt_f(veh['gear_ratio'])}",
        f"#define ODE_P1_VEH_DRIVETRAIN_EFF   {_fmt_f(veh['drivetrain_eff'])}",
        "",
        "/* Controller (CTL-04) */",
        f"#define ODE_P1_CTL_CURRENT_BW_HZ    {_fmt_f(ctl['current_bw_hz'])}",
        f"#define ODE_P1_CTL_SPEED_BW_HZ      {_fmt_f(ctl['speed_bw_hz'])}",
        f"#define ODE_P1_CTL_DERATE_START_C   {_fmt_f(ctl['derate_temp_start_c'])}",
        f"#define ODE_P1_CTL_DERATE_MAX_C     {_fmt_f(ctl['derate_temp_max_c'])}",
        f"#define ODE_P1_CTL_V_UTIL_MARGIN    {_fmt_f(ctl.get('v_util_margin', 0.96))}",
        "",
        "#endif /* ODE_P1_CONFIG_GEN_H */",
        "",
    ])
    return "\n".join(lines)


def export_c_header(
    config_or_path: Mapping[str, Any] | str | Path | None = None,
    out_path: str | Path = "ode_p1_config_gen.h",
) -> Path:
    """Write generated C header `ode_p1_config_gen.h` to disk and return its Path."""
    if isinstance(config_or_path, Mapping):
        config = config_or_path
    else:
        config = load_config(config_or_path)
    header_text = generate_c_header(config)
    dest = Path(out_path)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(header_text, encoding="utf-8", newline="\n")
    return dest


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Ocean Drive E P1 config loader and C header exporter.")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH, help="Path to JSON config file.")
    parser.add_argument("--sha256", action="store_true", help="Print canonical SHA-256 hash.")
    parser.add_argument("--export-header", type=Path, default=None, help="Output path for ode_p1_config_gen.h.")
    args = parser.parse_args(argv)

    config, sha_hex = load_config_with_hash(args.config)
    if args.sha256 or args.export_header is None:
        print(sha_hex)
    if args.export_header is not None:
        written = export_c_header(config, args.export_header)
        print(f"Wrote {written} (sha256={sha_hex})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
