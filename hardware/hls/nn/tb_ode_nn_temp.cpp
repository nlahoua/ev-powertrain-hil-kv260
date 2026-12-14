// SPDX-License-Identifier: MIT
/*
 * Ocean Drive E — Vitis HLS C-Simulation Testbench for ode_nn_temp
 * Verifies:
 *   1. ARC-06 model SHA-256 hash readback (ODE_NN_MODEL_HASH_LO/HI).
 *   2. NN-06 (MUSS) 0-LSB exact bit parity on EVERY vector in sim/train/test_vectors_nn.csv
 *      across T_magnet (Q8.8 & Q8.7) and T_winding (Q8.8 & Q8.7).
 *   3. NN-08 hardware linear thermal derating across 130 C -> 140 C -> 150 C -> 160 C -> 165 C
 *      (1.0 -> 0.2 limp-home floor, ODE_NN_STAT_DERATING assertion, and disable override).
 *   4. On-chip multi-timescale EWMA feature preprocessor smoke test (FEAT_DIRECT=0).
 */

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "ode_nn_temp.h"

struct GoldenVector {
    int     vec_id;
    int     profile_id;
    double  t_therm_s;
    int16_t x_q10[ODE_NN_N_IN];
    int32_t exp_t_mag_q8_8;
    int32_t exp_t_wnd_q8_8;
    int16_t exp_t_mag_q8_7;
    int16_t exp_t_wnd_q8_7;
    double  true_t_mag_c;
    double  true_t_wnd_c;
};

static bool load_golden_csv(std::vector<GoldenVector> &out) {
    const char *candidates[] = {
        "test_vectors_nn.csv",
        "../../../sim/train/test_vectors_nn.csv",
        "../../../../sim/train/test_vectors_nn.csv",
        "../../../../../sim/train/test_vectors_nn.csv"
    };

    std::ifstream ifs;
    const char *opened = nullptr;
    for (size_t k = 0; k < sizeof(candidates) / sizeof(candidates[0]); ++k) {
        ifs.open(candidates[k]);
        if (ifs.is_open()) {
            opened = candidates[k];
            break;
        }
        ifs.clear();
    }
    if (!opened) {
        std::fprintf(stderr, "[TB ERROR] Could not open test_vectors_nn.csv\n");
        return false;
    }

    std::string line;
    if (!std::getline(ifs, line)) {
        std::fprintf(stderr, "[TB ERROR] Empty CSV file: %s\n", opened);
        return false;
    }

    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        std::stringstream ss(line);
        std::string tok;
        std::vector<std::string> cols;
        while (std::getline(ss, tok, ',')) {
            cols.push_back(tok);
        }
        if (cols.size() < 25u) {
            std::fprintf(stderr, "[TB ERROR] Malformed CSV row with %zu columns\n", cols.size());
            return false;
        }
        GoldenVector gv;
        gv.vec_id     = std::atoi(cols[0].c_str());
        gv.profile_id = std::atoi(cols[1].c_str());
        gv.t_therm_s  = std::atof(cols[2].c_str());
        for (int i = 0; i < (int)ODE_NN_N_IN; ++i) {
            gv.x_q10[i] = (int16_t)std::atoi(cols[3 + i].c_str());
        }
        gv.exp_t_mag_q8_8 = (int32_t)std::atol(cols[19].c_str());
        gv.exp_t_wnd_q8_8 = (int32_t)std::atol(cols[20].c_str());
        gv.exp_t_mag_q8_7 = (int16_t)std::atoi(cols[21].c_str());
        gv.exp_t_wnd_q8_7 = (int16_t)std::atoi(cols[22].c_str());
        gv.true_t_mag_c   = std::atof(cols[23].c_str());
        gv.true_t_wnd_c   = std::atof(cols[24].c_str());
        out.push_back(gv);
    }
    std::printf("[TB] Loaded %zu golden test vectors from %s\n", out.size(), opened);
    return !out.empty();
}

static bool test_nn08_derating_curve() {
    std::printf("\n[TB] Testing NN-08 hardware linear derating curve (130 -> 140 -> 150 -> 160 -> 165 C)...\n");
    const int32_t t_warn_mag = ODE_TO_Q8_8(140.0);
    const int32_t t_crit_mag = ODE_TO_Q8_8(160.0);
    const int32_t t_warn_wnd = ODE_TO_Q8_8(160.0);
    const int32_t t_crit_wnd = ODE_TO_Q8_8(180.0);
    const int32_t t_wnd_safe = ODE_TO_Q8_8(100.0);

    struct CheckPt {
        double   temp_c;
        uint16_t exp_scale;
        int      tol_lsb;
        bool     exp_derating;
        bool     exp_warn;
        bool     exp_crit;
    };
    const CheckPt pts[] = {
        {130.0, 65535u, 0, false, false, false},
        {140.0, 65535u, 0, false, true,  false},
        {145.0, 52428u, 1, true,  true,  false}, /* 0.8000 */
        {150.0, 39321u, 1, true,  true,  false}, /* 0.6000 */
        {155.0, 26214u, 1, true,  true,  false}, /* 0.4000 */
        {160.0, 13107u, 0, true,  true,  true }, /* 0.2000 */
        {165.0, 13107u, 0, true,  true,  true }  /* 0.2000 floor */
    };

    bool ok = true;
    for (size_t i = 0; i < sizeof(pts) / sizeof(pts[0]); ++i) {
        uint16_t scale = 0u;
        uint16_t stat  = 0u;
        ode_nn_compute_derating(
            ODE_TO_Q8_8(pts[i].temp_c), t_wnd_safe,
            t_warn_mag, t_crit_mag, t_warn_wnd, t_crit_wnd,
            true, &scale, &stat
        );
        int diff = std::abs((int)scale - (int)pts[i].exp_scale);
        bool got_der = (stat & ODE_NN_STAT_DERATING) != 0u;
        bool got_wrn = (stat & ODE_NN_STAT_MAG_WARN) != 0u;
        bool got_crt = (stat & ODE_NN_STAT_MAG_CRIT) != 0u;
        std::printf(
            "  T_mag=%5.1f C -> scale=%5u (%.4f, exp=%5u) | derating=%d warn=%d crit=%d\n",
            pts[i].temp_c, (unsigned)scale, (double)scale / 65536.0, (unsigned)pts[i].exp_scale,
            (int)got_der, (int)got_wrn, (int)got_crt
        );
        if (diff > pts[i].tol_lsb || got_der != pts[i].exp_derating ||
            got_wrn != pts[i].exp_warn || got_crt != pts[i].exp_crit) {
            std::fprintf(stderr, "[TB ERROR] NN-08 mismatch at %.1f C!\n", pts[i].temp_c);
            ok = false;
        }
    }

    /* Verify derate_en == false keeps full torque scale while still asserting WARN/CRIT status */
    uint16_t scale_dis = 0u, stat_dis = 0u;
    ode_nn_compute_derating(
        ODE_TO_Q8_8(165.0), t_wnd_safe,
        t_warn_mag, t_crit_mag, t_warn_wnd, t_crit_wnd,
        false, &scale_dis, &stat_dis
    );
    if (scale_dis != 65535u || (stat_dis & ODE_NN_STAT_DERATING) != 0u || (stat_dis & ODE_NN_STAT_MAG_CRIT) == 0u) {
        std::fprintf(stderr, "[TB ERROR] NN-08 derate_en=0 check failed!\n");
        ok = false;
    }

    /* Verify custom non-default span (e.g. 120 -> 150 C, 30 C span) at midpoint 135 C -> 0.6000 */
    uint16_t scale_cust = 0u, stat_cust = 0u;
    ode_nn_compute_derating(
        ODE_TO_Q8_8(135.0), t_wnd_safe,
        ODE_TO_Q8_8(120.0), ODE_TO_Q8_8(150.0), t_warn_wnd, t_crit_wnd,
        true, &scale_cust, &stat_cust
    );
    if (std::abs((int)scale_cust - 39321) > 1 || (stat_cust & ODE_NN_STAT_DERATING) == 0u) {
        std::fprintf(stderr, "[TB ERROR] NN-08 custom span check failed (got %u)!\n", (unsigned)scale_cust);
        ok = false;
    }

    std::printf("[TB] NN-08 derating checks: %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

int main() {
    std::vector<GoldenVector> vectors;
    if (!load_golden_csv(vectors)) {
        return 1;
    }

    volatile uint64_t sim_time64 = 1000ULL;
    uint32_t hash_lo = 0u, hash_hi = 0u;
    int32_t  t_mag_est = 0, t_wnd_est = 0;
    uint32_t derate_scale = 0u, derate_status = 0u;
    uint32_t lat_cyc = 0u, lat_max = 0u, infer_cnt = 0u;
    int16_t  pl_t_mag = 0, pl_t_wnd = 0;
    uint16_t pl_scale = 0u, pl_stat = 0u;

    int32_t t_warn_mag = ODE_TO_Q8_8(140.0);
    int32_t t_crit_mag = ODE_TO_Q8_8(160.0);
    int32_t t_warn_wnd = ODE_TO_Q8_8(160.0);
    int32_t t_crit_wnd = ODE_TO_Q8_8(180.0);

    /* 1. Reset state and verify ARC-06 model hash fingerprint */
    ode_nn_temp(
        ODE_NN_CTRL_RESET_STATE,
        t_warn_mag, t_crit_mag, t_warn_wnd, t_crit_wnd,
        &hash_lo, &hash_hi,
        0, 0, 0, 0, 0, 0, ODE_TO_Q8_8(25.0),
        &t_mag_est, &t_wnd_est, &derate_scale, &derate_status,
        &lat_cyc, &lat_max, &infer_cnt,
        ODE_TO_Q8_8(40.0),
        0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u,
        &sim_time64,
        0, 0, 0, 0, 0, 0, ODE_TO_Q8_8(25.0), ODE_TO_Q8_8(40.0),
        &pl_t_mag, &pl_t_wnd, &pl_scale, &pl_stat
    );
    if (hash_lo != ODE_NN_MODEL_HASH_LO_VAL || hash_hi != ODE_NN_MODEL_HASH_HI_VAL) {
        std::fprintf(stderr, "[TB ERROR] Model hash mismatch: got 0x%08X_%08X exp 0x%08X_%08X\n",
                     hash_hi, hash_lo, ODE_NN_MODEL_HASH_HI_VAL, ODE_NN_MODEL_HASH_LO_VAL);
        return 2;
    }
    std::printf("[TB] ARC-06 Model Hash Verified: 0x%08X_%08X\n", hash_hi, hash_lo);

    /* 2. Evaluate EVERY golden test vector for 0-LSB bit-exact parity (NN-06 MUSS) */
    size_t exact_matches = 0u;
    size_t mismatches = 0u;
    size_t derate_active_hits = 0u;
    double sum_abs_mag = 0.0, max_abs_mag = 0.0;
    double sum_abs_wnd = 0.0, max_abs_wnd = 0.0;

    for (size_t idx = 0; idx < vectors.size(); ++idx) {
        const GoldenVector &gv = vectors[idx];
        sim_time64 += 50ULL;

        uint32_t ctrl = ODE_NN_CTRL_ENABLE | ODE_NN_CTRL_DERATE_EN | ODE_NN_CTRL_FEAT_DIRECT;
        ode_nn_temp(
            ctrl,
            t_warn_mag, t_crit_mag, t_warn_wnd, t_crit_wnd,
            &hash_lo, &hash_hi,
            0, 0, 0, 0, 0, 0, 0,
            &t_mag_est, &t_wnd_est, &derate_scale, &derate_status,
            &lat_cyc, &lat_max, &infer_cnt,
            0,
            ode_nn_pack_feat_pair(gv.x_q10[0],  gv.x_q10[1]),
            ode_nn_pack_feat_pair(gv.x_q10[2],  gv.x_q10[3]),
            ode_nn_pack_feat_pair(gv.x_q10[4],  gv.x_q10[5]),
            ode_nn_pack_feat_pair(gv.x_q10[6],  gv.x_q10[7]),
            ode_nn_pack_feat_pair(gv.x_q10[8],  gv.x_q10[9]),
            ode_nn_pack_feat_pair(gv.x_q10[10], gv.x_q10[11]),
            ode_nn_pack_feat_pair(gv.x_q10[12], gv.x_q10[13]),
            ode_nn_pack_feat_pair(gv.x_q10[14], gv.x_q10[15]),
            &sim_time64,
            0, 0, 0, 0, 0, 0, 0, 0,
            &pl_t_mag, &pl_t_wnd, &pl_scale, &pl_stat
        );

        bool bit_ok = (t_mag_est == gv.exp_t_mag_q8_8) &&
                      (t_wnd_est == gv.exp_t_wnd_q8_8) &&
                      (pl_t_mag  == gv.exp_t_mag_q8_7) &&
                      (pl_t_wnd  == gv.exp_t_wnd_q8_7) &&
                      (pl_scale  == (uint16_t)derate_scale) &&
                      (pl_stat   == (uint16_t)derate_status);

        if (bit_ok) {
            exact_matches++;
        } else {
            if (mismatches < 10u) {
                std::fprintf(
                    stderr,
                    "[TB MISMATCH] vec=%d: mag_q8=%d(exp %d) wnd_q8=%d(exp %d) mag_q7=%d(exp %d) wnd_q7=%d(exp %d)\n",
                    gv.vec_id,
                    (int)t_mag_est, (int)gv.exp_t_mag_q8_8,
                    (int)t_wnd_est, (int)gv.exp_t_wnd_q8_8,
                    (int)pl_t_mag,  (int)gv.exp_t_mag_q8_7,
                    (int)pl_t_wnd,  (int)gv.exp_t_wnd_q8_7
                );
            }
            mismatches++;
        }

        if ((derate_status & ODE_NN_STAT_DERATING) != 0u) {
            derate_active_hits++;
        }

        double em = std::fabs(ODE_FROM_Q8_8(t_mag_est) - gv.true_t_mag_c);
        double ew = std::fabs(ODE_FROM_Q8_8(t_wnd_est) - gv.true_t_wnd_c);
        sum_abs_mag += em;
        sum_abs_wnd += ew;
        if (em > max_abs_mag) max_abs_mag = em;
        if (ew > max_abs_wnd) max_abs_wnd = ew;
    }

    double mae_mag = sum_abs_mag / (double)vectors.size();
    double mae_wnd = sum_abs_wnd / (double)vectors.size();

    std::printf(
        "\n[TB] NN-06 Bit-Exact Verification: %zu / %zu vectors 0-LSB EXACT (%zu mismatches)\n",
        exact_matches, vectors.size(), mismatches
    );
    std::printf(
        "[TB] Golden Vector Accuracy: T_mag MAE=%.4f K Max=%.4f K | T_wnd MAE=%.4f K Max=%.4f K\n",
        mae_mag, max_abs_mag, mae_wnd, max_abs_wnd
    );
    std::printf(
        "[TB] Live MLP Derating Activations on Golden Set: %zu vectors, infer_count=%u\n",
        derate_active_hits, (unsigned)infer_cnt
    );

    if (mismatches != 0u || infer_cnt != (uint32_t)vectors.size() || derate_active_hits == 0u) {
        std::fprintf(stderr, "[TB ERROR] NN-06 verification FAILED!\n");
        return 3;
    }

    /* 3. Verify NN-08 derating ramp across 130 -> 140 -> 150 -> 160 -> 165 C */
    if (!test_nn08_derating_curve()) {
        return 4;
    }

    /* 4. Autonomous on-chip EWMA preprocessor smoke test (FEAT_DIRECT=0, HOST_INPUT=1) */
    std::printf("\n[TB] Testing on-chip EWMA preprocessor (HOST_INPUT=1, FEAT_DIRECT=0)...\n");
    int32_t t_mag_cold = 0, t_wnd_cold = 0;
    for (int step = 0; step < 80; ++step) {
        uint32_t ctrl = ODE_NN_CTRL_ENABLE | ODE_NN_CTRL_DERATE_EN | ODE_NN_CTRL_HOST_INPUT;
        if (step == 0) ctrl |= ODE_NN_CTRL_RESET_STATE;
        ode_nn_temp(
            ctrl,
            t_warn_mag, t_crit_mag, t_warn_wnd, t_crit_wnd,
            &hash_lo, &hash_hi,
            ODE_TO_Q16_16(-200.0), ODE_TO_Q16_16(290.0),
            ODE_TO_Q16_16(-120.0), ODE_TO_Q16_16(150.0),
            ODE_TO_Q16_16(360.0),  ODE_TO_Q16_16(400.0),
            ODE_TO_Q8_8(25.0),
            &t_mag_est, &t_wnd_est, &derate_scale, &derate_status,
            &lat_cyc, &lat_max, &infer_cnt,
            ODE_TO_Q8_8(45.0),
            0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u,
            &sim_time64,
            0, 0, 0, 0, 0, 0, 0, 0,
            &pl_t_mag, &pl_t_wnd, &pl_scale, &pl_stat
        );
        if (step == 0) {
            t_mag_cold = t_mag_est;
            t_wnd_cold = t_wnd_est;
        }
    }
    std::printf(
        "  EWMA cold -> heated (80 steps): T_mag %.2f -> %.2f C | T_wnd %.2f -> %.2f C\n",
        ODE_FROM_Q8_8(t_mag_cold), ODE_FROM_Q8_8(t_mag_est),
        ODE_FROM_Q8_8(t_wnd_cold), ODE_FROM_Q8_8(t_wnd_est)
    );
    if (t_mag_est <= t_mag_cold || t_wnd_est <= t_wnd_cold) {
        std::fprintf(stderr, "[TB ERROR] EWMA thermal heating direction check failed!\n");
        return 5;
    }

    std::printf("\n[TB] ALL CHECKS PASSED (ARC-06, NN-06 0-LSB, NN-08, EWMA)!\n");
    return 0;
}
