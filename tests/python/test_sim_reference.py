# SPDX-License-Identifier: MIT
"""Unit tests for Ocean Drive E float64 IPMSM physics reference simulator (SIM-01..SIM-13, VAL-01..VAL-04)."""

from __future__ import annotations

import copy
import hashlib
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim.reference.config_loader import (  # noqa: E402
    DEFAULT_CONFIG_PATH,
    compute_config_sha256,
    export_c_header,
    load_config,
    validate_config,
)
from sim.reference.ipmsm_plant import (  # noqa: E402
    FaultConfig,
    IPMSMPlant,
    RPM_TO_RADS,
    ReferenceFOCController,
    ThermalNetwork4Node,
    compute_p1_analytical_envelope,
    ipmsm_torque,
    mtpa_currents_for_is,
    mtpa_currents_for_torque,
)


def _fft_harmonics(signal: np.ndarray, cycles_in_window: int, orders: tuple[int, ...]) -> tuple[float, float, dict[int, float]]:
    spec = np.abs(np.fft.rfft(signal)) * (2.0 / len(signal))
    f1 = float(spec[cycles_in_window])
    vals = {h: float(spec[cycles_in_window * h]) for h in orders}
    rms = float(math.sqrt(sum(v * v for v in vals.values())))
    return f1, rms, vals


class TestConfigLoaderARC06(unittest.TestCase):
    def test_sha256_determinism_and_key_order_invariance(self) -> None:
        cfg1 = load_config(DEFAULT_CONFIG_PATH)
        sha1 = compute_config_sha256(cfg1)
        self.assertEqual(len(sha1), 64)
        self.assertTrue(all(c in "0123456789abcdef" for c in sha1))

        # Reverse top-level and nested dict key ordering -> canonical SHA-256 must be identical
        cfg_rev = {k: cfg1[k] for k in reversed(list(cfg1.keys()))}
        cfg_rev["motor"] = {k: cfg1["motor"][k] for k in reversed(list(cfg1["motor"].keys()))}
        self.assertEqual(compute_config_sha256(cfg_rev), sha1)

        # Mutating any physical parameter must change SHA-256
        cfg_mod = copy.deepcopy(cfg1)
        cfg_mod["motor"]["Rs_20c_ohm"] = 0.011
        self.assertNotEqual(compute_config_sha256(cfg_mod), sha1)

    def test_validation_rejects_out_of_range_params(self) -> None:
        cfg = load_config(DEFAULT_CONFIG_PATH)
        self.assertEqual(len(cfg["acts"]), 7)

        bad_dt = copy.deepcopy(cfg)
        bad_dt["simulation"]["dt_s"] = 2.0e-6
        with self.assertRaises(ValueError):
            validate_config(bad_dt)

        bad_tdead = copy.deepcopy(cfg)
        bad_tdead["inverter"]["t_dead_s"] = 5.0e-6
        with self.assertRaises(ValueError):
            validate_config(bad_tdead)

        bad_tl = copy.deepcopy(cfg)
        bad_tl["thermal"]["time_lapse_factor"] = 250.0
        with self.assertRaises(ValueError):
            validate_config(bad_tl)

    def test_c_header_export_contains_sha_and_p1_defines(self) -> None:
        cfg = load_config(DEFAULT_CONFIG_PATH)
        sha = compute_config_sha256(cfg)
        with tempfile.TemporaryDirectory() as tmp:
            hdr_path = export_c_header(cfg, Path(tmp) / "ode_p1_config_gen.h")
            text = hdr_path.read_text(encoding="utf-8")
            self.assertTrue(text.startswith("/* SPDX-License-Identifier: MIT */"))
            self.assertIn(f'#define ODE_P1_CONFIG_SHA256_STR "{sha}"', text)
            self.assertIn("#define ODE_P1_POLE_PAIRS", text)
            self.assertIn("#define ODE_P1_LD_H", text)
            self.assertIn("#define ODE_P1_LQ_H", text)
            self.assertIn("#define ODE_P1_I_OCP_TRIP_A", text)
            self.assertIn("ODE_P1_BATT_OCV_LUT", text)


class TestMTPAAndFieldWeakening(unittest.TestCase):
    def test_mtpa_optimality_and_torque_360a(self) -> None:
        cfg = load_config(DEFAULT_CONFIG_PATH)
        m = cfg["motor"]
        p = int(m["pole_pairs"])
        ld, lq, psi = float(m["Ld_h"]), float(m["Lq_h"]), float(m["psi_pm_20c_vs"])
        i_s = 360.0

        id_opt, iq_opt = mtpa_currents_for_is(i_s, psi, ld, lq)
        self.assertLess(id_opt, 0.0)
        self.assertGreater(iq_opt, 0.0)
        self.assertAlmostEqual(math.hypot(id_opt, iq_opt), i_s, places=9)

        t_opt = ipmsm_torque(id_opt, iq_opt, psi, ld, lq, p)
        self.assertAlmostEqual(t_opt, 233.5044, places=3)

        # Verify strict global maximum along |I|=360 A circle
        beta_opt = math.atan2(-id_opt, iq_opt)
        for dbeta_deg in (-5.0, -0.5, 0.5, 5.0):
            b = beta_opt + math.radians(dbeta_deg)
            t_pert = ipmsm_torque(-i_s * math.sin(b), i_s * math.cos(b), psi, ld, lq, p)
            self.assertGreater(t_opt, t_pert)

        # Verify inverse lookup for positive & negative torque
        for t_req in (50.0, 150.0, -120.0, 233.5):
            id_r, iq_r = mtpa_currents_for_torque(t_req, psi, ld, lq, p, i_s)
            self.assertAlmostEqual(ipmsm_torque(id_r, iq_r, psi, ld, lq, p), t_req, places=3)

    def test_analytical_envelope_and_val04_field_weakening(self) -> None:
        cfg = load_config(DEFAULT_CONFIG_PATH)
        env = compute_p1_analytical_envelope(cfg, i_peak_a=360.0, temp_c=20.0, v_util=1.0)
        self.assertAlmostEqual(env["peak_torque_nm"], 233.5044, places=2)
        self.assertAlmostEqual(env["characteristic_current_a"], 350.0, places=3)
        self.assertGreater(env["base_speed_rpm"], 3400.0)
        self.assertLess(env["base_speed_rpm"], 3800.0)
        self.assertGreater(env["power_at_base_speed_kw"], 85.0)
        self.assertGreater(env["max_mechanical_power_kw"], 110.0)

        # Dynamic closed-loop check below and well above corner speed
        plant = IPMSMPlant(cfg, ideal_inverter=False, quantize_sensors=True, sensor_noise_enabled=True, t_init_c=[20.0, 20.0, 20.0, 40.0])
        foc = ReferenceFOCController(cfg)

        # Below corner speed (2000 rpm): achieves MTPA peak torque (~233.5 Nm) without FW
        plant.reset(omega_m_rads=2000.0 * RPM_TO_RADS, t_init_c=[20.0, 20.0, 20.0, 40.0])
        for _ in range(300):
            duty = foc.step_current_foc(250.0, plant.sensors)
            res = plant.step_pwm_cycle(duty, hold_speed=True)
        self.assertFalse(foc.last_in_fw)
        self.assertAlmostEqual(res["te_nm"], env["peak_torque_nm"], delta=3.0)

        # Above corner speed (9000 rpm): enters deep field weakening with id < id_mtpa - 80 A
        foc.reset()
        plant.reset(omega_m_rads=9000.0 * RPM_TO_RADS, id_a=-300.0, iq_a=100.0, t_init_c=[20.0, 20.0, 20.0, 40.0])
        for _ in range(400):
            duty = foc.step_current_foc(250.0, plant.sensors)
            res = plant.step_pwm_cycle(duty, hold_speed=True)
        self.assertTrue(foc.last_in_fw)
        self.assertLess(res["id_a"], env["id_mtpa_a"] - 80.0)
        self.assertGreater(res["te_nm"], 85.0)
        self.assertFalse(plant.ocp_tripped)


class TestEnergyBalanceVAL02(unittest.TestCase):
    def test_step_pwm_cycle_matches_50x_step(self) -> None:
        cfg = load_config(DEFAULT_CONFIG_PATH)
        p_fast = IPMSMPlant(cfg, ideal_inverter=False, quantize_sensors=True, sensor_noise_enabled=True, t_init_c=[20.0, 20.0, 20.0, 40.0])
        p_ref = IPMSMPlant(cfg, ideal_inverter=False, quantize_sensors=True, sensor_noise_enabled=True, t_init_c=[20.0, 20.0, 20.0, 40.0])
        p_fast.reset(omega_m_rads=2000.0 * RPM_TO_RADS, id_a=-60.0, iq_a=140.0, t_init_c=[20.0, 20.0, 20.0, 40.0])
        p_ref.reset(omega_m_rads=2000.0 * RPM_TO_RADS, id_a=-60.0, iq_a=140.0, t_init_c=[20.0, 20.0, 20.0, 40.0])

        for duty in ((0.64, 0.42, 0.29), (0.31, 0.72, 0.51), (0.52, 0.24, 0.69)):
            p_fast.step_pwm_cycle(duty, t_load_nm=50.0)
            p_ref.set_duty(duty)
            for _ in range(50):
                p_ref.step(t_load_nm=50.0)

        self.assertAlmostEqual(p_fast.id_a, p_ref.id_a, places=6)
        self.assertAlmostEqual(p_fast.iq_a, p_ref.iq_a, places=6)
        self.assertAlmostEqual(p_fast.omega_m_rads, p_ref.omega_m_rads, places=8)
        self.assertEqual(p_fast.sensors.ia_a, p_ref.sensors.ia_a)
        self.assertAlmostEqual(p_fast.energy.e_dc_j, p_ref.energy.e_dc_j, places=9)

    def test_val02_steady_transient_regen_and_saturation(self) -> None:
        cfg = load_config(DEFAULT_CONFIG_PATH)

        # 1. Steady-state real inverter (0.15 s = 3000 cycles = 150k steps)
        plant = IPMSMPlant(cfg, ideal_inverter=False, quantize_sensors=True, sensor_noise_enabled=True, t_init_c=[20.0, 20.0, 20.0, 40.0])
        foc = ReferenceFOCController(cfg)
        plant.reset(omega_m_rads=3000.0 * RPM_TO_RADS, t_init_c=[20.0, 20.0, 20.0, 40.0])
        for _ in range(400):
            plant.step_pwm_cycle(foc.step_current_foc(150.0, plant.sensors), hold_speed=True)
        plant.reset_energy_tracker()
        for _ in range(3000):
            plant.step_pwm_cycle(foc.step_current_foc(150.0, plant.sensors), hold_speed=True)
        eb_ss = plant.energy.summary()
        self.assertLessEqual(eb_ss["balance_error_pct"], 0.5)
        self.assertGreater(eb_ss["p_dc_avg_w"], 40000.0)
        self.assertGreater(eb_ss["p_inv_avg_w"], 400.0)
        self.assertGreater(eb_ss["p_iron_avg_w"], 300.0)

        # 2. Violent torque-step + mechanical acceleration transient (verifies dE_mag/dt & dE_kin/dt)
        p_tr = IPMSMPlant(cfg, ideal_inverter=False, quantize_sensors=False, sensor_noise_enabled=False, t_init_c=[20.0, 20.0, 20.0, 40.0])
        foc_tr = ReferenceFOCController(cfg)
        p_tr.reset(omega_m_rads=1500.0 * RPM_TO_RADS, t_init_c=[20.0, 20.0, 20.0, 40.0])
        p_tr.reset_energy_tracker()
        for _ in range(400):
            p_tr.step_pwm_cycle(foc_tr.step_current_foc(233.5, p_tr.sensors), t_load_nm=40.0, hold_speed=False)
        eb_tr = p_tr.energy.summary()
        self.assertGreater(eb_tr["delta_e_mag_j"], 20.0)
        self.assertGreater(eb_tr["delta_e_kin_j"], 100.0)
        self.assertLessEqual(eb_tr["balance_error_pct"], 0.5)

        # 3. Regenerative braking with battery model (SIM-12)
        p_reg = IPMSMPlant(cfg, ideal_inverter=False, use_battery_model=True, quantize_sensors=False, sensor_noise_enabled=False, t_init_c=[20.0, 20.0, 20.0, 40.0])
        foc_reg = ReferenceFOCController(cfg)
        p_reg.reset(omega_m_rads=3000.0 * RPM_TO_RADS, soc=0.80, t_init_c=[20.0, 20.0, 20.0, 40.0])
        for _ in range(300):
            p_reg.step_pwm_cycle(foc_reg.step_current_foc(-120.0, p_reg.sensors), hold_speed=True)
        soc_before = p_reg.battery.soc
        p_reg.reset_energy_tracker()
        for _ in range(600):
            p_reg.step_pwm_cycle(foc_reg.step_current_foc(-120.0, p_reg.sensors), hold_speed=True)
        self.assertLess(p_reg.energy.e_dc_j, -500.0)
        self.assertGreater(p_reg.battery.soc, soc_before)
        self.assertLessEqual(p_reg.energy.balance_error_pct, 0.5)

        # 4. Saturation LUT enabled
        cfg_sat = copy.deepcopy(cfg)
        cfg_sat["motor"]["saturation_enabled"] = True
        p_sat = IPMSMPlant(cfg_sat, ideal_inverter=False, quantize_sensors=False, sensor_noise_enabled=False)
        p_sat.reset(omega_m_rads=2000.0 * RPM_TO_RADS, id_a=-150.0, iq_a=250.0)
        ld_sat, lq_sat = p_sat.inductances()
        self.assertLess(ld_sat, float(cfg["motor"]["Ld_h"]))
        self.assertLess(lq_sat, float(cfg["motor"]["Lq_h"]))
        for _ in range(100):
            p_sat.step((0.7, 0.4, 0.3), hold_speed=True)
        self.assertLessEqual(p_sat.energy.balance_error_pct, 0.5)


class TestInverterHarmonicsVAL03(unittest.TestCase):
    def test_val03_real_vs_ideal_6kpm1_reduction_gt_20db(self) -> None:
        cfg = load_config(DEFAULT_CONFIG_PATH)
        rpm = 1500.0  # f_e = 100 Hz -> 50 ms = 5 exact cycles
        h_orders = (5, 7, 11, 13, 17, 19)

        def measure_h6kpm1(ideal_inv: bool, t_dead_s: float = 1.0e-6, noisy: bool = True) -> float:
            c = copy.deepcopy(cfg)
            c["inverter"]["t_dead_s"] = t_dead_s
            plant = IPMSMPlant(c, ideal_inverter=ideal_inv, quantize_sensors=noisy, sensor_noise_enabled=noisy, t_init_c=[20.0, 20.0, 20.0, 40.0])
            foc = ReferenceFOCController(c)
            plant.reset(omega_m_rads=rpm * RPM_TO_RADS, t_init_c=[20.0, 20.0, 20.0, 40.0])
            for _ in range(700):
                plant.step_pwm_cycle(foc.step_current_foc(100.0, plant.sensors), hold_speed=True)
            ia = np.zeros(1000)
            for k in range(1000):
                res = plant.step_pwm_cycle(foc.step_current_foc(100.0, plant.sensors), hold_speed=True)
                ia[k] = res["ia_adc_a"]
            _, h_rms, _ = _fft_harmonics(ia, 5, h_orders)
            return h_rms

        h_real_noisy = measure_h6kpm1(False, 1.0e-6, noisy=True)
        h_ideal_noisy = measure_h6kpm1(True, 1.0e-6, noisy=True)
        db_noisy = 20.0 * math.log10(max(h_real_noisy, 1e-12) / max(h_ideal_noisy, 1e-12))
        self.assertGreaterEqual(db_noisy, 20.0)

        # Increasing dead-time from 0.5 us to 2.0 us must monotonically increase 6k+/-1 distortion
        h_td05 = measure_h6kpm1(False, 0.5e-6, noisy=False)
        h_td20 = measure_h6kpm1(False, 2.0e-6, noisy=False)
        self.assertGreater(h_td20, h_td05 * 2.0)


class TestOvercurrentLatchSIM13(unittest.TestCase):
    def test_ocp_trip_gate_shutoff_and_explicit_reset(self) -> None:
        cfg = load_config(DEFAULT_CONFIG_PATH)
        plant = IPMSMPlant(cfg, ideal_inverter=False, quantize_sensors=False, sensor_noise_enabled=False)
        plant.reset(omega_m_rads=0.0)

        # Command full rail-to-rail voltage to drive phase A above 400 A OCP trip
        for _ in range(1000):
            plant.step((1.0, 0.0, 0.0), hold_speed=True)
            if plant.ocp_tripped:
                break
        self.assertTrue(plant.ocp_tripped)
        self.assertGreater(plant.ocp_trip_current_a, 400.0)

        # Continue commanding full duty while latched: gates must stay OFF and current decays to zero
        for _ in range(1000):
            plant.step((1.0, 0.0, 0.0), hold_speed=True)
        self.assertTrue(plant.ocp_tripped)
        self.assertAlmostEqual(plant.id_a, 0.0, places=6)
        self.assertAlmostEqual(plant.iq_a, 0.0, places=6)

        # Explicit reset_fault() re-enables gating
        plant.reset_fault()
        self.assertFalse(plant.ocp_tripped)
        for _ in range(100):
            plant.step((1.0, 0.0, 0.0), hold_speed=True)
        self.assertGreater(plant.id_a, 50.0)


class TestThermalNetworkSIM06SIM07AndDerating(unittest.TestCase):
    def test_magnet_time_constant_600s_and_time_lapse_scaling(self) -> None:
        cfg = load_config(DEFAULT_CONFIG_PATH)
        th_1x = ThermalNetwork4Node(cfg["thermal"])
        taus = th_1x.compute_time_constants_s()
        magnet_tau = th_1x.compute_magnet_step_tau_s()

        # Magnet thermal time constant must be ~600 s (10 min +/- 10%)
        self.assertGreaterEqual(float(taus[-1]), 540.0)
        self.assertLessEqual(float(taus[-1]), 660.0)
        self.assertGreaterEqual(magnet_tau, 540.0)
        self.assertLessEqual(magnet_tau, 660.0)

        # Time-lapse scaling: 100 s at 1x must match 1.0 s at 100x
        th_100x = ThermalNetwork4Node(cfg["thermal"])
        th_100x.set_time_lapse(100.0)
        for _ in range(1000):
            th_1x.step(0.1, p_cu_w=2000.0, p_iron_w=600.0)
            th_100x.step(0.001, p_cu_w=2000.0, p_iron_w=600.0)
        for t1, t100 in zip(th_1x.temps_c, th_100x.temps_c):
            self.assertAlmostEqual(t1, t100, delta=0.05)

    def test_electrothermal_coupling_and_ctl04_derating(self) -> None:
        cfg = load_config(DEFAULT_CONFIG_PATH)
        plant = IPMSMPlant(cfg, t_init_c=[20.0, 20.0, 20.0, 40.0])
        rs_cold = plant.rs_ohm
        psi_cold = plant.psi_pm_vs

        plant.thermal.set_temps([120.0, 80.0, 100.0, 45.0])
        self.assertAlmostEqual(plant.rs_ohm, rs_cold * (1.0 + 0.00393 * 100.0), places=9)
        self.assertAlmostEqual(plant.psi_pm_vs, psi_cold * (1.0 - 0.0012 * 80.0), places=9)

        foc = ReferenceFOCController(cfg)
        self.assertEqual(foc.thermal_derate_factor(135.0, 80.0), 1.0)
        self.assertAlmostEqual(foc.thermal_derate_factor(150.0, 80.0), 0.5, places=6)
        self.assertEqual(foc.thermal_derate_factor(165.0, 80.0), 0.0)


class TestFaultInjectionSIM09AndSensorsSIM05(unittest.TestCase):
    def test_open_switch_fault_produces_dc_and_even_harmonics(self) -> None:
        cfg = load_config(DEFAULT_CONFIG_PATH)
        rpm = 1500.0  # f_e = 100 Hz

        def run_case(mask: int) -> tuple[float, float, float]:
            plant = IPMSMPlant(cfg, ideal_inverter=False, quantize_sensors=False, sensor_noise_enabled=False, t_init_c=[20.0, 20.0, 20.0, 40.0])
            foc = ReferenceFOCController(cfg)
            plant.reset(omega_m_rads=rpm * RPM_TO_RADS, t_init_c=[20.0, 20.0, 20.0, 40.0])
            plant.set_faults(FaultConfig(open_switch_phase_bitmask=mask))
            for _ in range(700):
                plant.step_pwm_cycle(foc.step_current_foc(100.0, plant.sensors), hold_speed=True)
            ia = np.zeros(1000)
            for k in range(1000):
                res = plant.step_pwm_cycle(foc.step_current_foc(100.0, plant.sensors), hold_speed=True)
                ia[k] = res["ia_adc_a"]
            dc = abs(float(np.mean(ia)))
            _, _, h_map = _fft_harmonics(ia, 5, (2, 4))
            return dc, h_map[2], h_map[4]

        dc_ok, h2_ok, _ = run_case(0)
        dc_flt, h2_flt, h4_flt = run_case(1)  # Phase A upper switch open

        self.assertLess(dc_ok, 0.5)
        self.assertLess(h2_ok, 0.5)
        self.assertGreater(dc_flt, 15.0)
        self.assertGreater(h2_flt, 10.0)
        self.assertGreater(h4_flt, 1.0)

    def test_sensor_offset_gain_vdc_sag_and_midpoint_sampling(self) -> None:
        cfg = load_config(DEFAULT_CONFIG_PATH)
        plant = IPMSMPlant(cfg, ideal_inverter=False, quantize_sensors=True, sensor_noise_enabled=False)
        plant.reset(omega_m_rads=1000.0 * RPM_TO_RADS, id_a=-40.0, iq_a=100.0)
        plant.set_faults(FaultConfig(sensor_offset_a=(12.5, -5.0, 0.0), sensor_gain_err=(0.05, 0.0, 0.0), vdc_sag_v=60.0))

        # Step through one complete 50-step PWM cycle and confirm strict midpoint-only ADC sampling
        midpoint_steps = []
        ia_before_mid = plant.sensors.ia_a
        for step_idx in range(50):
            res = plant.step((0.6, 0.45, 0.35), hold_speed=True)
            if res["midpoint_sampled"] > 0.5:
                midpoint_steps.append(step_idx)
                ia_true_mid = plant.last_ia_a
                expected_ia_meas = ia_true_mid * 1.05 + 12.5
                self.assertAlmostEqual(plant.sensors.ia_a, expected_ia_meas, delta=plant.i_lsb_a)
                self.assertAlmostEqual(plant.sensors.vdc_v, 340.0, delta=plant.vdc_lsb_v)
            elif step_idx < 24:
                self.assertEqual(plant.sensors.ia_a, ia_before_mid)

        self.assertEqual(midpoint_steps, [24])  # step_count becomes 25 -> 25 us exact midpoint

        # Encoder quantization toggle check
        plant.enc_quantization_enabled = True
        q_angle = plant._quantize_encoder(0.1234567)
        plant.enc_quantization_enabled = False
        exact_angle = plant._quantize_encoder(0.1234567)
        self.assertAlmostEqual(exact_angle, 0.1234567, places=9)
        self.assertNotEqual(q_angle, exact_angle)

    def test_vehicle_load_and_battery_droop(self) -> None:
        cfg = load_config(DEFAULT_CONFIG_PATH)
        plant = IPMSMPlant(cfg, use_battery_model=True, load_mode="vehicle", quantize_sensors=False, sensor_noise_enabled=False)
        t_low = plant.vehicle.load_torque_nm(100.0 * RPM_TO_RADS)
        t_high = plant.vehicle.load_torque_nm(6000.0 * RPM_TO_RADS)
        t_uphill = plant.vehicle.load_torque_nm(1000.0 * RPM_TO_RADS, road_grade_rad=0.08)
        t_flat = plant.vehicle.load_torque_nm(1000.0 * RPM_TO_RADS, road_grade_rad=0.0)
        self.assertGreater(t_high, t_low)
        self.assertGreater(t_uphill, t_flat)

        v_ocv = plant.battery.ocv(0.80)
        self.assertAlmostEqual(v_ocv, 400.0, places=3)
        v_load = plant.battery.terminal_voltage(200.0)
        self.assertAlmostEqual(v_load, 400.0 - 200.0 * 0.045, places=6)


class TestVerificationSummaryAndGoldenVectors(unittest.TestCase):
    def test_summary_and_golden_vector_checksums(self) -> None:
        summary_path = REPO_ROOT / "sim" / "reference" / "p1_verification_summary.json"
        self.assertTrue(summary_path.is_file(), "Run `python sim/reference/verify_p1.py` before running this test")
        summary = json.loads(summary_path.read_text(encoding="utf-8"))

        cfg = load_config(DEFAULT_CONFIG_PATH)
        self.assertEqual(summary["config_sha256"], compute_config_sha256(cfg))
        self.assertTrue(summary["all_checks_passed"])
        self.assertTrue(summary["validations"]["VAL-02_energy_balance"]["passed"])
        self.assertTrue(summary["validations"]["VAL-03_inverter_harmonics"]["passed"])
        self.assertTrue(summary["validations"]["VAL-04_field_weakening"]["passed"])

        self.assertEqual(len(summary["golden_vectors"]), 3)
        for gv in summary["golden_vectors"]:
            for key_p, key_h in (("csv_path", "csv_sha256"), ("npz_path", "npz_sha256")):
                fpath = REPO_ROOT / gv[key_p]
                self.assertTrue(fpath.is_file(), f"Missing golden vector file: {fpath}")
                actual_sha = hashlib.sha256(fpath.read_bytes()).hexdigest()
                self.assertEqual(actual_sha, gv[key_h])


if __name__ == "__main__":
    unittest.main()
