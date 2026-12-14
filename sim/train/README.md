<!-- SPDX-License-Identifier: MIT -->
# Offline Thermal Dataset Generation & Quantized NN Training (`sim/train`)

> **Upstream Physics Reference:** [`../reference/ipmsm_plant.py`](../reference/ipmsm_plant.py) (`sim/reference/configs/p1_default.json`)  
> **Downstream HLS Consumer:** [`../../hardware/hls/nn/`](../../hardware/hls/nn/) (`ode_nn_temp`, `ode_nn_weights.h`)  
> **ABI & Provenance Contracts:** [`../../hardware/common/ode_regs.h`](../../hardware/common/ode_regs.h), [`dataset_manifest.json`](dataset_manifest.json), [`nn_eval_report.json`](nn_eval_report.json)

---

## 1. Pipeline Overview (`NN-01`..`NN-07`, `VAL-07`)

1. **Drive-Cycle Dataset Synthesis ([`generate_dataset.py`](generate_dataset.py)):**
   - Simulates **28 full drive profiles** (`27,600` thermal samples at `dt_therm = 2.0 s`, `100x` thermal time-lapse, `1,800–2,400 s` thermal duration per profile) using `IPMSMPlant` + `ReferenceFOCController` with genuine 20 kHz / 7 ns dead-time PWM bursts and 12-bit quantized noisy ADC/encoder readings.
   - Covers urban stop-and-go, winter cold start, high-speed Autobahn field weakening up to 12,000 rpm, steep alpine pass ascent + regen descent, aggressive dyno torque pulses, orthogonal copper-only vs iron-only loss excitations, coolant-loop ramps, CTL-04 derating endurance, and extended thermal soak/cool-down across **`5.0..176.2 °C`** on `T_magnet` and **`5.1..295.6 °C`** on `T_winding`.
   - **Strict Whole-Profile Split (`NN-04 MUSS`):** `18` Train (`17,400` samples) / `5` Validation (`5,100` samples) / `5` completely unseen Held-Out Test (`5,100` samples) profiles. Zero profile overlap; z-score normalization fitted strictly on Train only.
   - **Strict Measurable Features Only (`NN-01 MUSS`):** 16 features derived exclusively from measured `id, iq, ud, uq, omega_m`, nominal `Te_est(id, iq)`, `T_coolant`, `T_ambient`, and strictly causal multi-timescale EWMAs (`tau = 15, 90, 300, 600 s`). Zero true `T_magnet` or `T_winding` leakage into inputs.
   - Outputs `thermal_dataset.npz` and canonical SHA-256 manifest [`dataset_manifest.json`](dataset_manifest.json).

2. **Quantization-Aware Training & HLS Export ([`train_temp_nn.py`](train_temp_nn.py)):**
   - Trains a `16 -> 24 -> 16 -> 2` ReLU MLP (`842` parameters, `800` MACs) using exact `AP_TRN`/`AP_SAT` Straight-Through Estimator QAT (`ap_fixed<16,6>` inputs/weights/biases, `ap_fixed<20,9>` hidden ReLU activations, `ap_fixed<36,16>`/`<40,19>` accumulators, `T_c = 8 * y_raw + 96`).
   - Verified with **`Brevitas 0.13.4`** (`QuantIdentity`/`QuantLinear`/`QuantReLU` parity) and **`hls4ml 1.3.1`** (`backend='Vitis'`, `part='xck26-sfvc784-2LV-c'`, `clock_period=7.0 ns`, `Strategy='Resource'`).
   - Exports:
     - [`temp_nn_checkpoint.pt`](temp_nn_checkpoint.pt): PyTorch checkpoint + normalization stats + raw `int16` Q5.10 weights
     - [`nn_eval_report.json`](nn_eval_report.json): Full Train / Val / Unseen Test metrics (float32 & bit-exact `ap_fixed`), per-profile breakdown, and tool/SHA-256 provenance
     - [`test_vectors_nn.csv`](test_vectors_nn.csv): `507` stratified golden test vectors spanning all 5 unseen test profiles for `NN-06` 0-LSB C-simulation
     - [`../../hardware/hls/nn/ode_nn_weights.h`](../../hardware/hls/nn/ode_nn_weights.h): C++ quantized weights, on-chip EWMA normalization constants, and `ARC-06` 64-bit model hash (`0xBA1AAA04_9688D15A`)

---

## 2. Measured Unseen Held-Out Test Accuracy (`NN-07`, `VAL-07`)

Evaluated in bit-exact `ap_fixed<16,6>/<20,9>` across all **5 completely unseen test drive profiles (`5,100` samples)**:

| Target | Unseen Test MAE | Unseen Test RMSE | Unseen Test P99 | Unseen Test Max | Target (`NN-07` / `VAL-07`) | Status |
|---|---:|---:|---:|---:|---|---|
| **`T_magnet` (MUSS)** | **`0.7645 K`** | `1.1982 K` | `4.3042 K` | **`4.7381 K`** | MAE `<= 2.0 K`, Max `<= 6.0 K` | **PASS** |
| **`T_winding` (SOLL)** | **`0.9530 K`** | `1.2475 K` | `3.1969 K` | **`7.5685 K`** | Reported honestly (`NN-02`) | **VERIFIED** |

### Per-Profile Unseen Test Breakdown (`ap_fixed`)

| Unseen Test Profile | `T_magnet` Range | `T_magnet` MAE / Max | `T_winding` Range | `T_winding` MAE / Max |
|---|---|---|---|---|
| `test_01_unseen_urban_suburban` | `24.00 .. 77.52 °C` | `0.473 K` / `1.757 K` | `24.07 .. 136.19 °C` | `1.064 K` / `3.207 K` |
| `test_02_unseen_autobahn_fw_sprint` | `44.05 .. 160.58 °C` | `0.929 K` / `4.738 K` | `44.48 .. 295.52 °C` | `1.049 K` / `3.197 K` |
| `test_03_unseen_alpine_pass_regen` | `20.04 .. 124.02 °C` | `0.399 K` / `1.520 K` | `20.48 .. 240.97 °C` | `0.500 K` / `1.580 K` |
| `test_04_unseen_dyno_thermal_pulse` | `36.03 .. 127.65 °C` | `1.646 K` / `4.527 K` | `36.92 .. 238.10 °C` | `1.097 K` / `7.569 K` |
| `test_05_unseen_soak_cooldown` | `42.04 .. 158.77 °C` | `0.432 K` / `2.868 K` | `42.94 .. 295.52 °C` | `1.005 K` / `2.539 K` |

---

## 3. Reproduction Commands

```powershell
# 1. Generate 28-profile thermal dataset (strict 18/5/5 whole-profile split)
python sim/train/generate_dataset.py --workers 10

# 2. Train quantized 16->24->16->2 MLP and export HLS weights & 507 golden test vectors
python sim/train/train_temp_nn.py --epochs 450 --batch-size 256 --lr 0.003 --num-test-vectors 500
```

---

## 4. Requirement Traceability & Status

- **Requirements:** `ARC-06`, `NN-01`..`NN-07`, `VAL-06`, `VAL-07`, `GEM-02`, `GEM-04`, `GEM-07`, `GEM-10`.
- **Verification Status:** **Dataset generation, strict profile split (`NN-04`), QAT training (`Brevitas 0.13.4` + `hls4ml 1.3.1`), `NN-07`/`VAL-07` unseen test accuracy, and `NN-06` 0-LSB C-sim parity PASSED.**
