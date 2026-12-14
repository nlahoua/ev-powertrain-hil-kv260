<!-- SPDX-License-Identifier: MIT -->
# PL Quantized Virtual Magnet & Winding Temperature NN (`hardware/hls/nn`)

> **Target Device:** AMD Kria KV260 (`xck26-sfvc784-2LV-c`) · **Toolchain:** Vitis HLS / Vivado `2026.2`  
> **Single PL Clock Domain:** `clk_pl_0` @ `142.857143 MHz` (`7.000 ns` period; `ARC-02`, `ARC-05`)  
> **Register ABI:** [`../../common/ode_regs.h`](../../common/ode_regs.h) (`ODE_FPD_NN_BASE = 0xA0030000`, UIO `"ode_nn_temp"`)  
> **Exported IP Archive:** `hardware/build/ip/ode_nn_temp_ip.zip` (VLNV `oceandrive:hls:ode_nn_temp:1.0`)

---

## 1. Architecture & Fixed-Point Specification (`NN-01`..`NN-08`)

`ode_nn_temp` is a deterministic fixed-point virtual thermal sensor IP predicting both rotor permanent magnet temperature ($\hat{T}_{\text{mag}}$, `NN-02` MUSS) and stator winding temperature ($\hat{T}_{\text{wnd}}$, `NN-02` SOLL) strictly from measurable electrical and environmental signals (`NN-01`):

- **Topology:** `16 -> 24 -> 16 -> 2` quantized MLP with ReLU hidden activations (`842` parameters, `800` MACs), trained with quantization-aware training in [`../../../sim/train/train_temp_nn.py`](../../../sim/train/train_temp_nn.py) (`Brevitas 0.13.4` + `hls4ml 1.3.1` Vitis backend verified).
- **Exact `ap_fixed` Bitwidths (matched bit-for-bit with Python fixed-point reference):**
  - Normalized feature inputs, weights, biases: `ap_fixed<16, 6, AP_TRN, AP_SAT>` (`Q5.10`, LSB $= 2^{-10}$)
  - Hidden ReLU activations: `ap_fixed<20, 9, AP_TRN, AP_SAT>` (`Q8.11`, LSB $= 2^{-11}$, fused directly into L2/L3 MAC pipelines)
  - Layer accumulators: `ap_fixed<36, 16, AP_TRN, AP_WRAP>` (L1) and `ap_fixed<40, 19, AP_TRN, AP_WRAP>` (L2/L3, zero overflow by construction, DSP48E2-native MAC accumulation)
  - Zero-multiplier affine output mapping: $T\;[^{\circ}\text{C}] = 8 \cdot y_{\text{raw}} + 96 \Rightarrow \text{Q8.8} = (\text{acc}_{3,\text{Q21}} \gg 10) + (96 \ll 8)$
- **Dual Input Modes:**
  - **Autonomous PL / Raw Host Mode (`ODE_NN_CTRL_FEAT_DIRECT = 0`):** Consumes measurable electrical inputs ($i_d, i_q, u_d, u_q, \omega_m, V_{dc}, T_{\text{amb}}, T_{\text{coolant}}$) either from direct PL wires (`pl_*_in`, `HOST_INPUT=0`) or AXI-Lite (`ODE_NN_REG_IN_*`, `HOST_INPUT=1`), updates the on-chip 16-feature multi-timescale EWMA bank ($\tau \in \{15, 90, 300, 600\}\;\text{s}$), and normalizes in fixed point.
  - **Direct Golden-Vector Mode (`ODE_NN_CTRL_FEAT_DIRECT = 1`, bit 4):** Feeds 16 pre-normalized `ap_fixed<16,6>` features via packed AXI-Lite words `FEAT_PAIR0..7` (`0x00C0..0x00F8`) directly into the MLP core for deterministic `NN-06` verification.
- **Hardware Linear Thermal Derating (`NN-08`):** Zero-divider 64-entry reciprocal LUT implements linear torque derating from `1.0` (`0xFFFF` in Q0.16) at $T_{\text{warn}}$ (default `140 °C` magnet / `160 °C` winding) down to `0.2` (`13107` in Q0.16) at $T_{\text{crit}}$ (default `160 °C` magnet / `180 °C` winding), asserting `ODE_NN_STAT_DERATING` (bit 5) directly into `ode_timebase64`.
- **Cycle-Accurate Latency & Model Provenance (`ARC-05`, `ARC-06`):** Latches start/end timestamps from `ode_timebase64/time64_out` (`time64_in`) into `ODE_NN_REG_LATENCY_CYC` / `ODE_NN_REG_LATENCY_MAX` and exposes the 64-bit model SHA-256 fingerprint (`0xBA1AAA04_9688D15A`) in `ODE_NN_REG_MODEL_HASH_LO/HI`.

---

## 2. Interface Summary

| Port / Aperture | Direction | Spec |
|---|---|---|
| `s_axi_control` | Slave (A53 FPD) | `0xA0030000`, 64 KB, `generic-uio` (`"ode_nn_temp"`). Offsets `0x0010..0x00B0` locked to `ode_regs.h`; extended registers `0x00B8` (`in_t_coolant`) and `0x00C0..0x00F8` (`feat_pair0..7`). |
| `time64_in` | Input wire (`ap_none`) | Direct 64-bit PL cycle counter from `ode_timebase64/time64_out` |
| `pl_*_in` | Input wires (`ap_none`) | Direct PL telemetry (`id, iq, ud, uq, omega, vdc, t_amb, t_cool`) from `ode_hil_plant` |
| `nn_t_mag_out`, `nn_t_wnd_out`, `nn_derate_scale_out`, `nn_derate_status_out` | Output wires (`ap_none`) | Q8.7 signed temperatures (`int16_t`), Q0.16 derating scale, and `ODE_NN_STAT_*` status wired to `ode_timebase64` |

---

## 3. Vitis HLS `2026.2` Measured Results (`xck26-sfvc784-2LV-c`)

Reproduce C-sim, C-synth, and IP export cleanly into `hardware/build/hls_nn/` and `hardware/build/ip/`:

```powershell
vitis-run --mode hls --tcl hardware/hls/nn/run_hls.tcl
```

### Timing & Latency (`NN-05`)

| Scope | Target Clock | Estimated Clock (`Fmax`) | Latency (Cycles / Time @ 142.857 MHz) | II (Cycles) | Max Inference Rate | Target |
|---|---|---|---|---|---|---|
| **Full `ode_nn_temp` IP (worst-case live EWMA + MLP + NN-08)** | `7.000 ns` | `4.769 ns` (`209.70 MHz`) | **`107` cyc (`749 ns` = `0.749 us`)** | `108` | `1.323 MHz` | `<= 1.0 us`, `>= 10 kHz` (**PASS**) |
| **`ode_nn_mlp_core` (16→24→16→2 MLP)** | `7.000 ns` | `3.812 ns` (`262.33 MHz`) | **`69` cyc (`483 ns` = `0.483 us`)** | `70` | `2.041 MHz` | `<= 1.0 us`, `>= 10 kHz` (**PASS**) |
| `ode_nn_preprocess_ewma` (16-feat EWMA + z-score) | `7.000 ns` | `4.722 ns` (`211.77 MHz`) | `24` cyc (`168 ns`) | `25` | — | — |
| `compute_single_channel_derate` (`NN-08`) | `7.000 ns` | `4.769 ns` (`209.69 MHz`) | `3` cyc (`21 ns`) | `4` | — | — |

### Resource Utilization (`NFR-07`)

| Module | LUT (`117,120` avail) | FF (`234,240` avail) | DSP48E2 (`1,248` avail) | BRAM_18K (`288` avail) | Budget |
|---|---:|---:|---:|---:|---|
| **Full `ode_nn_temp` IP** | **`6,766` (`5.78%`)** | **`5,914` (`2.52%`)** | **`57` (`4.57%`)** | **`0` (`0.00%`)** | `<= 6%` LUT, `<= 6%` DSP, `<= 2%` BRAM (**PASS**) |
| `ode_nn_mlp_core` alone | `1,941` (`1.66%`) | `2,214` (`0.95%`) | `44` (`3.53%`) | `0` (`0.00%`) | — |
| `ode_nn_preprocess_ewma` | `1,063` (`0.91%`) | `1,079` (`0.46%`) | `11` (`0.88%`) | `0` (`0.00%`) | — |
| `control_s_axi` | `1,960` (`1.67%`) | `1,176` (`0.50%`) | `0` (`0.00%`) | `0` (`0.00%`) | — |
| `compute_single_channel_derate` | `412` (`0.35%`) | `97` (`0.04%`) | `2` (`0.16%`) | `0` (`0.00%`) | — |

### C-Simulation Verification (`NN-06`, `NN-08`, `ARC-06`)

- **Model Hash (`ARC-06`):** `0xBA1AAA04_9688D15A` verified on AXI-Lite readback.
- **Bit-Exact Parity (`NN-06 MUSS`):** **`507 / 507` golden vectors** from `sim/train/test_vectors_nn.csv` matched Python fixed-point reference with **0-LSB error** across `t_mag_est` (Q8.8), `t_wnd_est` (Q8.8), `nn_t_mag_out` (Q8.7), and `nn_t_wnd_out` (Q8.7).
- **Thermal Derating (`NN-08`):** Verified exact ramp across `130 °C -> 1.0000 (65535)`, `140 °C -> 1.0000 (65535, WARN=1)`, `145 °C -> 0.8000 (52428)`, `150 °C -> 0.6000 (39321)`, `155 °C -> 0.4000 (26214)`, `160 °C -> 0.2000 (13107, CRIT=1)`, `165 °C -> 0.2000 (13107)`, `derate_en=0` override, custom 30 °C span, and 309 live derating triggers on unseen test vectors.

---

## 4. Requirement Traceability & Status

- **Requirements:** `ARC-02`, `ARC-05`, `ARC-06`, `NN-01`..`NN-08`, `NFR-07`, `VAL-06`, `VAL-07`, `GEM-02`, `GEM-04`, `GEM-07`, `GEM-10`.
- **Verification Status:** **C-Sim (`507/507` 0-LSB), C-Synth (`Vitis HLS 2026.2`), and Vivado IP Export (`ode_nn_temp_ip.zip`) PASSED**; full KV260 bitstream P&R and on-board validation pending Vivado system integration.
