/* SPDX-License-Identifier: MIT */
/*
 * Ocean Drive E — Standalone C99 SIL Closed-Loop Runner CLI (ARC-07)
 *
 * Runs the exact firmware/r5f/foc_core.c against the C99 IPMSM + Inverter +
 * 12-bit Sensor + 1 kHz EV Vehicle Dynamics plant (sil_plant.c).
 *
 * Scenarios:
 *   torque_step  - Step torque 0 -> +150 Nm -> -100 Nm -> 0 Nm
 *   ramp_fw      - Full-torque ramp 0 -> 12,000 rpm (VAL-04 field weakening)
 *   chirp_bode   - Synchronized log-chirp on iq_ref (CTL-08 / VAL-05 Bode)
 *   sensorless   - HFI lock-in + PLL startup & low-speed run -> AF blend (VAL-08)
 *   delay_osc    - Act 2 extra dead-time phase-margin oscillation comparison
 *   fault        - Act 5 NN thermal derating (NN-08) + encoder/HW fault injection
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "foc_core.h"
#include "sil_plant.h"

#define RUN_PI      3.14159265358979323846
#define RUN_RAD2DEG (180.0 / RUN_PI)
#define RUN_RPM_PER_RAD_S (60.0 / (2.0 * RUN_PI))

static double wrap_pi_deg(float a, float b) {
    double d = (double)a - (double)b;
    while (d > RUN_PI) {
        d -= 2.0 * RUN_PI;
    }
    while (d < -RUN_PI) {
        d += 2.0 * RUN_PI;
    }
    return d * RUN_RAD2DEG;
}

static void write_csv_header(FILE *fp) {
    fprintf(fp,
            "t_s,rpm_true,rpm_est,theta_el_true_rad,theta_el_est_rad,"
            "theta_err_el_deg,torque_ref_nm,torque_true_nm,torque_est_nm,"
            "torque_lim_nm,id_ref_a,id_true_a,iq_ref_a,iq_true_a,"
            "vd_cmd_v,vq_cmd_v,da,db,dc,vdc_v,fw_active,derate_factor,"
            "derating_active,hfi_carrier_v,hfi_demod_a,hfi_blend,"
            "excite_sig_a,excite_freq_hz,veh_kph,fault_latched\n");
}

static void write_csv_row(FILE *fp,
                          const OdeSilPlant   *pl,
                          const OdeFocCmd     *cmd,
                          const OdeFocOutputs *out) {
    double rpm_true = (double)pl->omega_mech_true * RUN_RPM_PER_RAD_S;
    double rpm_est  = (double)out->omega_mech_est * RUN_RPM_PER_RAD_S;
    double err_deg  = wrap_pi_deg(pl->theta_el_true, out->theta_est);
    double veh_kph  = (double)pl->veh_speed_mps * 3.6;

    fprintf(fp,
            "%.6f,%.2f,%.2f,%.5f,%.5f,%.3f,%.3f,%.3f,%.3f,%.3f,"
            "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.5f,%.5f,%.5f,%.2f,"
            "%u,%.4f,%u,%.3f,%.5f,%.4f,%.4f,%.2f,%.3f,%u\n",
            pl->sim_time_s, rpm_true, rpm_est,
            (double)pl->theta_el_true, (double)out->theta_est, err_deg,
            (double)cmd->torque_ref_nm, (double)pl->torque_true_nm,
            (double)out->torque_est_nm, (double)out->torque_lim_nm,
            (double)out->id_ref, (double)pl->id_true,
            (double)out->iq_ref, (double)pl->iq_true,
            (double)out->vd_cmd, (double)out->vq_cmd,
            (double)out->da, (double)out->db, (double)out->dc,
            (double)pl->vdc_true_v,
            (unsigned)out->fw_active, (double)out->derate_factor,
            (unsigned)out->derating_active,
            (double)out->hfi_carrier, (double)out->hfi_demod,
            (double)out->hfi_blend,
            (double)out->excite_signal, (double)out->excite_freq_hz,
            veh_kph, (unsigned)out->fault_latched);
}

static int run_torque_step(FILE *csv, double duration_s, uint32_t decimate) {
    OdeFocParams fp;
    foc_params_default_p1(&fp);
    OdeSilPlantParams pp;
    sil_plant_params_default_p1(&pp);
    pp.load_mode = ODE_SIL_LOAD_VEHICLE;
    fp.j_inertia_kgm2 = sil_plant_effective_inertia(&pp);

    OdeFocState foc;
    foc_core_init(&foc, &fp);
    OdeSilPlant plant;
    sil_plant_init(&plant, &pp, 0x1001u);

    OdeFocCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = ODE_MODE_TORQUE;
    cmd.enc_enabled = 1u;
    cmd.decoupling_enabled = 1u;
    cmd.sensorless_fallback = 1u;

    uint32_t steps = (uint32_t)(duration_s * (double)fp.f_pwm_hz);
    double peak_torque = 0.0;
    double final_torque = 0.0;
    double max_kph = 0.0;

    for (uint32_t k = 0u; k < steps; ++k) {
        double t = (double)k / (double)fp.f_pwm_hz;
        if (t < 0.05) {
            cmd.torque_ref_nm = 0.0f;
        } else if (t < 0.55) {
            cmd.torque_ref_nm = 150.0f;
        } else if (t < 0.85) {
            cmd.torque_ref_nm = -100.0f;
        } else {
            cmd.torque_ref_nm = 0.0f;
        }

        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);

        if ((double)plant.torque_true_nm > peak_torque) {
            peak_torque = (double)plant.torque_true_nm;
        }
        if ((double)plant.veh_speed_mps * 3.6 > max_kph) {
            max_kph = (double)plant.veh_speed_mps * 3.6;
        }
        if (t >= 0.50 && t < 0.505) {
            final_torque = (double)plant.torque_true_nm;
        }
        if (csv != NULL && (k % decimate) == 0u) {
            write_csv_row(csv, &plant, &cmd, &out);
        }
    }

    printf("[SIL torque_step] steps=%u peak_Te=%.2f Nm plateau_Te(t=0.5s)=%.2f Nm "
           "max_veh=%.2f km/h faults=0x%x\n",
           steps, peak_torque, final_torque, max_kph, (unsigned)foc.fault_latched);
    return 0;
}

static int run_ramp_fw(FILE *csv, uint32_t decimate) {
    OdeFocParams fp;
    foc_params_default_p1(&fp);
    OdeSilPlantParams pp;
    sil_plant_params_default_p1(&pp);
    /* Dyno free inertia so 0 -> 12,000 rpm completes cleanly in ~1.5 s */
    pp.load_mode = ODE_SIL_LOAD_DYNO_FREE;
    pp.j_rotor_kgm2 = 0.12f;
    pp.b_viscous_nms = 0.002f;
    fp.j_inertia_kgm2 = pp.j_rotor_kgm2;

    OdeFocState foc;
    foc_core_init(&foc, &fp);
    OdeSilPlant plant;
    sil_plant_init(&plant, &pp, 0x2002u);

    float t_max = foc_calc_mtpa_max_torque(&fp);
    float w_el_corner_pred = foc_calc_fw_corner_omega_el(&fp, t_max, fp.v_dc_nom_v);
    double rpm_corner_pred = ((double)w_el_corner_pred / (double)fp.pole_pairs) *
                             RUN_RPM_PER_RAD_S;

    OdeFocCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = ODE_MODE_TORQUE;
    cmd.torque_ref_nm = t_max;
    cmd.enc_enabled = 1u;
    cmd.decoupling_enabled = 1u;

    double rpm_fw_onset = -1.0;
    double rpm_max = 0.0;
    double torque_at_12k = 0.0;
    double id_at_12k = 0.0;
    double iq_at_12k = 0.0;
    uint32_t max_steps = (uint32_t)(2.0 * (double)fp.f_pwm_hz);

    for (uint32_t k = 0u; k < max_steps; ++k) {
        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);

        double rpm = (double)plant.omega_mech_true * RUN_RPM_PER_RAD_S;
        if (rpm > rpm_max) {
            rpm_max = rpm;
        }
        if (rpm_fw_onset < 0.0 && out.fw_active) {
            rpm_fw_onset = rpm;
        }
        if (csv != NULL && (k % decimate) == 0u) {
            write_csv_row(csv, &plant, &cmd, &out);
        }
        if (rpm >= 12000.0) {
            torque_at_12k = (double)plant.torque_true_nm;
            id_at_12k = (double)plant.id_true;
            iq_at_12k = (double)plant.iq_true;
            break;
        }
    }

    double corner_err_pct = 100.0 * (rpm_fw_onset - rpm_corner_pred) / rpm_corner_pred;
    printf("[SIL ramp_fw VAL-04] T_max=%.2f Nm | corner_pred=%.1f rpm "
           "corner_obs=%.1f rpm (err=%+.2f%%) | @12krpm: Te=%.2f Nm "
           "(id=%.1f A, iq=%.1f A) | max_rpm=%.1f\n",
           (double)t_max, rpm_corner_pred, rpm_fw_onset, corner_err_pct,
           torque_at_12k, id_at_12k, iq_at_12k, rpm_max);
    return 0;
}

static int run_chirp_bode(FILE *csv, uint8_t extra_delay, uint32_t decimate) {
    OdeFocParams fp;
    foc_params_default_p1(&fp);
    OdeSilPlantParams pp;
    sil_plant_params_default_p1(&pp);
    pp.load_mode = ODE_SIL_LOAD_DYNO_SPEED_LOCK;
    pp.omega_lock_rad_s = 100.0f; /* ~955 rpm */
    pp.sensor_noise_en = 0u;      /* Clean frequency response measurement */
    pp.quantize_12bit_en = 1u;

    OdeFocState foc;
    foc_core_init(&foc, &fp);
    OdeSilPlant plant;
    sil_plant_init(&plant, &pp, 0x3003u);

    OdeExciteCfg exc;
    memset(&exc, 0, sizeof(exc));
    exc.mode = ODE_EXCITE_CHIRP_LOG;
    exc.amplitude_a = 20.0f;
    exc.f_start_hz = 50.0f;
    exc.f_end_hz = 2500.0f;
    exc.duration_s = 0.50f;
    exc.repeat = 0u;
    foc_configure_excitation(&foc, &exc);

    OdeFocCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = ODE_MODE_TORQUE;
    cmd.torque_ref_nm = 60.0f;
    cmd.enc_enabled = 1u;
    cmd.decoupling_enabled = 1u;
    cmd.extra_delay_steps = extra_delay;

    /* Run 20 ms settle before chirp, then 500 ms log chirp */
    uint32_t total_steps = (uint32_t)(0.52 * (double)fp.f_pwm_hz);
    /* Estimate local gain around 200 Hz, 1000 Hz (bw_i), and 2000 Hz */
    double ref_p[3] = {0.0, 0.0, 0.0};
    double out_p[3] = {0.0, 0.0, 0.0};
    double iq_dc = 0.0;
    uint32_t cnt[3] = {0u, 0u, 0u};

    for (uint32_t k = 0u; k < total_steps; ++k) {
        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);

        if (k < 400u) {
            iq_dc = 0.98 * iq_dc + 0.02 * (double)plant.iq_true;
        } else if (out.excite_active) {
            double f = (double)out.excite_freq_hz;
            double x = (double)out.excite_signal;
            double y = (double)plant.iq_true - iq_dc;
            int band = -1;
            if (f >= 160.0 && f <= 240.0) {
                band = 0;
            } else if (f >= 900.0 && f <= 1100.0) {
                band = 1;
            } else if (f >= 1800.0 && f <= 2200.0) {
                band = 2;
            }
            if (band >= 0) {
                ref_p[band] += x * x;
                out_p[band] += y * y;
                cnt[band]++;
            }
        }
        if (csv != NULL && (k % decimate) == 0u) {
            write_csv_row(csv, &plant, &cmd, &out);
        }
    }

    double g200  = (ref_p[0] > 0.0) ? 10.0 * log10(out_p[0] / ref_p[0]) : 0.0;
    double g1000 = (ref_p[1] > 0.0) ? 10.0 * log10(out_p[1] / ref_p[1]) : 0.0;
    double g2000 = (ref_p[2] > 0.0) ? 10.0 * log10(out_p[2] / ref_p[2]) : 0.0;
    printf("[SIL chirp_bode VAL-05] extra_delay=%u | |T(200Hz)|=%+.2f dB "
           "|T(1kHz)|=%+.2f dB |T(2kHz)|=%+.2f dB (n=%u/%u/%u)\n",
           (unsigned)extra_delay, g200, g1000, g2000,
           cnt[0], cnt[1], cnt[2]);
    return 0;
}

static int run_sensorless(FILE *csv, uint32_t decimate) {
    OdeFocParams fp;
    foc_params_default_p1(&fp);
    OdeSilPlantParams pp;
    sil_plant_params_default_p1(&pp);
    pp.load_mode = ODE_SIL_LOAD_DYNO_FREE;
    pp.j_rotor_kgm2 = 0.08f;
    pp.b_viscous_nms = 0.01f;
    fp.j_inertia_kgm2 = pp.j_rotor_kgm2;

    OdeFocState foc;
    foc_core_init(&foc, &fp);
    OdeSilPlant plant;
    sil_plant_init(&plant, &pp, 0x4004u);

    /* Start rotor with +25 deg electrical offset unbeknownst to controller! */
    float init_el_rad = (float)(25.0 * RUN_PI / 180.0);
    sil_plant_set_mech_state(&plant, init_el_rad / (float)pp.pole_pairs, 0.0f);

    OdeFocCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = ODE_MODE_SPEED;
    cmd.enc_enabled = 0u; /* Pure sensorless! */
    cmd.decoupling_enabled = 1u;

    /*
     * Phase 1 (0.00 - 0.15 s): Standstill HFI lock-in from 25 deg el offset
     * Phase 2 (0.15 - 0.65 s): Low-speed sensorless run at 180 rpm (~75 rad/s el, 100% HFI)
     * Phase 3 (0.65 - 1.25 s): Accelerate to 900 rpm (~377 rad/s el, HFI -> Active-Flux blend)
     */
    uint32_t total_steps = (uint32_t)(1.25 * (double)fp.f_pwm_hz);
    double hfi_sq_sum = 0.0;
    double hfi_max_abs = 0.0;
    uint32_t hfi_n = 0u;
    double af_sq_sum = 0.0;
    uint32_t af_n = 0u;

    for (uint32_t k = 0u; k < total_steps; ++k) {
        double t = (double)k / (double)fp.f_pwm_hz;
        if (t < 0.15) {
            cmd.omega_ref_rad_s = 0.0f;
        } else if (t < 0.65) {
            cmd.omega_ref_rad_s = (float)(180.0 / RUN_RPM_PER_RAD_S);
        } else {
            cmd.omega_ref_rad_s = (float)(900.0 / RUN_RPM_PER_RAD_S);
        }

        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);

        double err_deg = wrap_pi_deg(plant.theta_el_true, out.theta_est);
        if (t >= 0.30 && t < 0.65) {
            hfi_sq_sum += err_deg * err_deg;
            if (fabs(err_deg) > hfi_max_abs) {
                hfi_max_abs = fabs(err_deg);
            }
            hfi_n++;
        } else if (t >= 0.95 && t < 1.25) {
            af_sq_sum += err_deg * err_deg;
            af_n++;
        }

        if (csv != NULL && (k % decimate) == 0u) {
            write_csv_row(csv, &plant, &cmd, &out);
        }
    }

    double hfi_rms = (hfi_n > 0u) ? sqrt(hfi_sq_sum / (double)hfi_n) : 999.0;
    double af_rms  = (af_n > 0u) ? sqrt(af_sq_sum / (double)af_n) : 999.0;
    printf("[SIL sensorless VAL-08] init_offset=25.0 deg_el | "
           "HFI@180rpm RMS=%.2f deg_el (max=%.2f deg_el) | "
           "AF@900rpm RMS=%.2f deg_el | final_rpm=%.1f\n",
           hfi_rms, hfi_max_abs, af_rms,
           (double)plant.omega_mech_true * RUN_RPM_PER_RAD_S);
    return 0;
}

static void measure_step_overshoot(uint8_t extra_delay,
                                   FILE *csv,
                                   uint32_t decimate,
                                   double *peak_iq_out,
                                   double *osc_rms_out) {
    OdeFocParams fp;
    foc_params_default_p1(&fp);
    OdeSilPlantParams pp;
    sil_plant_params_default_p1(&pp);
    pp.load_mode = ODE_SIL_LOAD_DYNO_SPEED_LOCK;
    pp.omega_lock_rad_s = 100.0f;
    pp.sensor_noise_en = 0u;

    OdeFocState foc;
    foc_core_init(&foc, &fp);
    OdeSilPlant plant;
    sil_plant_init(&plant, &pp, 0x5005u);

    OdeFocCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = ODE_MODE_TORQUE;
    cmd.enc_enabled = 1u;
    cmd.decoupling_enabled = 1u;
    cmd.extra_delay_steps = extra_delay;

    uint32_t steps = 400u; /* 20 ms */
    double peak_iq = 0.0;
    double sq_err = 0.0;
    uint32_t n_err = 0u;

    for (uint32_t k = 0u; k < steps; ++k) {
        cmd.torque_ref_nm = (k >= 20u) ? 100.0f : 0.0f;
        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);

        if (k >= 20u) {
            if ((double)plant.iq_true > peak_iq) {
                peak_iq = (double)plant.iq_true;
            }
            if (k >= 80u) {
                double e = (double)plant.iq_true - (double)out.iq_ref;
                sq_err += e * e;
                n_err++;
            }
        }
        if (csv != NULL && (k % decimate) == 0u) {
            write_csv_row(csv, &plant, &cmd, &out);
        }
    }

    *peak_iq_out = peak_iq;
    *osc_rms_out = (n_err > 0u) ? sqrt(sq_err / (double)n_err) : 0.0;
}

static int run_delay_osc(FILE *csv, uint8_t extra_delay, uint32_t decimate) {
    double p0 = 0.0, rms0 = 0.0;
    double pn = 0.0, rmsn = 0.0;
    measure_step_overshoot(0u, NULL, decimate, &p0, &rms0);
    measure_step_overshoot(extra_delay, csv, decimate, &pn, &rmsn);
    printf("[SIL delay_osc Act2] delay=0: peak_iq=%.2f A tail_rms=%.2f A | "
           "delay=%u: peak_iq=%.2f A tail_rms=%.2f A\n",
           p0, rms0, (unsigned)extra_delay, pn, rmsn);
    return 0;
}

static int run_fault(FILE *csv, uint32_t decimate) {
    OdeFocParams fp;
    foc_params_default_p1(&fp);
    OdeSilPlantParams pp;
    sil_plant_params_default_p1(&pp);
    pp.load_mode = ODE_SIL_LOAD_DYNO_FREE;
    pp.j_rotor_kgm2 = 0.15f;
    fp.j_inertia_kgm2 = pp.j_rotor_kgm2;

    OdeFocState foc;
    foc_core_init(&foc, &fp);
    OdeSilPlant plant;
    sil_plant_init(&plant, &pp, 0x6006u);

    OdeFocCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = ODE_MODE_TORQUE;
    cmd.torque_ref_nm = 250.0f;
    cmd.enc_enabled = 1u;
    cmd.decoupling_enabled = 1u;
    cmd.sensorless_fallback = 1u;

    uint32_t steps = (uint32_t)(0.40 * (double)fp.f_pwm_hz);
    float derate_at_150 = 1.0f;
    float derate_at_165 = 1.0f;
    uint8_t fell_back_sensorless = 0u;
    uint8_t safe_off_tripped = 0u;

    for (uint32_t k = 0u; k < steps; ++k) {
        double t = (double)k / (double)fp.f_pwm_hz;
        plant.override_t_mag_nn_en = 1u;
        if (t < 0.08) {
            plant.override_t_mag_nn_c = 130.0f;
        } else if (t < 0.16) {
            plant.override_t_mag_nn_c = 150.0f; /* 60% limit */
        } else if (t < 0.24) {
            plant.override_t_mag_nn_c = 165.0f; /* 20% floor */
        } else {
            plant.override_t_mag_nn_c = 120.0f;
        }

        /* At t = 0.25 s drop encoder -> verify bumpless sensorless fallback */
        plant.inject_enc_invalid = (t >= 0.25 && t < 0.32) ? 1u : 0u;
        /* At t = 0.33 s inject external HW fault -> verify SAFE_OFF trip */
        plant.inject_fault_flags = (t >= 0.33) ? ODE_FAULT_EXTERNAL_HW : ODE_FAULT_NONE;

        OdeFocSensors sens;
        OdeFocOutputs out;
        sil_plant_read_sensors(&plant, &sens);
        foc_core_step(&foc, &sens, &cmd, &out);
        sil_plant_step(&plant, &out);

        if (t >= 0.12 && t < 0.13) {
            derate_at_150 = out.derate_factor;
        }
        if (t >= 0.20 && t < 0.21) {
            derate_at_165 = out.derate_factor;
        }
        if (t >= 0.26 && t < 0.31 && out.using_sensorless && out.pwm_enable) {
            fell_back_sensorless = 1u;
        }
        if (t >= 0.34 && out.pwm_enable == 0u &&
            (out.fault_latched & ODE_FAULT_EXTERNAL_HW)) {
            safe_off_tripped = 1u;
        }

        if (csv != NULL && (k % decimate) == 0u) {
            write_csv_row(csv, &plant, &cmd, &out);
        }
    }

    printf("[SIL fault Act5/NN-08] derate@150C=%.2f derate@165C=%.2f "
           "enc_fallback=%u hw_safe_off=%u faults=0x%x\n",
           (double)derate_at_150, (double)derate_at_165,
           (unsigned)fell_back_sensorless, (unsigned)safe_off_tripped,
           (unsigned)foc.fault_latched);
    return 0;
}

static void print_usage(const char *prog) {
    printf("Usage: %s --scenario <name> [--csv <file>] [--duration <s>] "
           "[--delay <0..8>] [--decimate <N>]\n"
           "Scenarios: torque_step, ramp_fw, chirp_bode, sensorless, delay_osc, fault, all\n",
           prog);
}

int main(int argc, char **argv) {
    const char *scenario = "all";
    const char *csv_path = NULL;
    double duration_s = 1.0;
    uint8_t extra_delay = 3u;
    uint32_t decimate = 10u;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) {
            scenario = argv[++i];
        } else if (strcmp(argv[i], "--csv") == 0 && i + 1 < argc) {
            csv_path = argv[++i];
        } else if (strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
            duration_s = atof(argv[++i]);
        } else if (strcmp(argv[i], "--delay") == 0 && i + 1 < argc) {
            int d = atoi(argv[++i]);
            if (d < 0) d = 0;
            if (d > (int)ODE_FOC_MAX_DELAY_STEPS) d = (int)ODE_FOC_MAX_DELAY_STEPS;
            extra_delay = (uint8_t)d;
        } else if (strcmp(argv[i], "--decimate") == 0 && i + 1 < argc) {
            int dec = atoi(argv[++i]);
            decimate = (dec > 0) ? (uint32_t)dec : 1u;
        } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            print_usage(argv[0]);
            return 0;
        } else {
            fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            print_usage(argv[0]);
            return 1;
        }
    }

    FILE *csv = NULL;
    if (csv_path != NULL && strcmp(scenario, "all") != 0) {
        csv = fopen(csv_path, "w");
        if (csv == NULL) {
            fprintf(stderr, "Failed to open CSV output: %s\n", csv_path);
            return 1;
        }
        write_csv_header(csv);
    }

    int rc = 0;
    if (strcmp(scenario, "torque_step") == 0) {
        rc = run_torque_step(csv, duration_s, decimate);
    } else if (strcmp(scenario, "ramp_fw") == 0) {
        rc = run_ramp_fw(csv, decimate);
    } else if (strcmp(scenario, "chirp_bode") == 0) {
        rc = run_chirp_bode(csv, extra_delay, decimate);
    } else if (strcmp(scenario, "sensorless") == 0) {
        rc = run_sensorless(csv, decimate);
    } else if (strcmp(scenario, "delay_osc") == 0) {
        rc = run_delay_osc(csv, extra_delay, decimate);
    } else if (strcmp(scenario, "fault") == 0) {
        rc = run_fault(csv, decimate);
    } else if (strcmp(scenario, "all") == 0) {
        rc |= run_torque_step(NULL, 1.0, decimate);
        rc |= run_ramp_fw(NULL, decimate);
        rc |= run_chirp_bode(NULL, 0u, decimate);
        rc |= run_sensorless(NULL, decimate);
        rc |= run_delay_osc(NULL, extra_delay, decimate);
        rc |= run_fault(NULL, decimate);
    } else {
        fprintf(stderr, "Unknown scenario: %s\n", scenario);
        print_usage(argv[0]);
        rc = 1;
    }

    if (csv != NULL) {
        fclose(csv);
    }
    return rc;
}
