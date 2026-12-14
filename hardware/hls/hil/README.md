<!-- SPDX-License-Identifier: MIT -->
# PL Real-Time IPMSM + 2-Level Inverter + 4-Node Thermal HIL Plant (`hardware/hls/hil`)

> **Target Device:** AMD Kria KV260 (`xck26-sfvc784-2LV-c`) · **Toolchain:** Vitis HLS / Vivado `2026.2`  
> **PL Clock Domain:** `clk_pl_0` @ `142.857143 MHz` (`7.000 ns` period; HLS target `6.667 ns` / `150 MHz`, `NFR-06`)  
> **IP VLNV:** `oceandrive:hls:ode_hil_plant:1.0` (`hardware/build/ip/ode_hil_plant_ip.zip`)  
> **Register ABI:** [`../../common/ode_regs.h`](../../common/ode_regs.h) (`ODE_FPD_HIL_BASE = 0xA0020000`, UIO `"ode_hil_plant"`)

---

## Architecture Overview

`ode_hil_plant` implements a deterministic `1.0 us` real-time fixed-point hardware-in-the-loop (HIL) electric drive plant in Programmable Logic using DSP48E2-aligned `ap_fixed` arithmetic (zero double-precision division or trig inside the step loop):

1. **Exact 7 ns 2-Level 3-Phase Inverter (`SIM-01`, `SIM-02`, `VAL-03`):**
   - Center-aligned 20 kHz PWM carrier (`7,143` PL cycles @ `142.857 MHz`, `50.001 us` period, 50 sub-steps per PWM cycle) with exact on-time fraction integration across every `1.0 us` step.
   - Models configurable dead-time (`0.1..2.0 us`, default `1.0 us` = `143` ticks), current-sign-dependent freewheeling diode conduction during dead-time, IGBT/diode conduction drops (`V_ce`, `R_ce`, `V_f`, `R_d`), and switching energy losses (`E_on`, `E_off`).
   - Supports a runtime ideal-switch mode (`ODE_HIL_EXT_IDEAL_INVERTER` or `ODE_HIL_CTRL_DEADTIME_EN = 0`) with zero dead-time and lossless switches for `VAL-03` 6k±1 harmonic comparison.
2. **IPMSM Electromagnetic & Mechanical ODE Solver (`SIM-03`, `SIM-04`, `VAL-01`):**
   - Two-stage Heun (RK2) integration of `(i_d, i_q, omega_m, theta_m)` using `ap_fixed<26,10>` current states, `ap_fixed<32,12>` speed state, 36-bit mechanical turn accumulator, and 18-bit DSP-native RHS datapath (`12 cycles` per RHS evaluation via 3 unrolled inverter legs).
   - Single dual-port `1024 x 36b` BRAM quarter-wave `sin/cos` LUT (`1 BRAM36 = 2 BRAM_18K`, linear interpolation) and `256 x 28b` BRAM Steinmetz `(B_rel^2)^0.9` LUT (`1 BRAM_18K`).
   - Optional 8×8 bilinear `Ld(id, iq)` / `Lq(id, iq)` magnetic saturation LUT (`ODE_HIL_CTRL_SAT_EN`) and runtime parameter mismatch scaling (`ODE_FAULT_PARAM_MISMATCH`) in LUTRAM (`0 BRAM`), executing in parallel with the PWM edge scheduler.
3. **4-Node Lumped Thermal Network (`SIM-06`, `SIM-07`):**
   - Winding, stator, magnet, and coolant nodes plus 1st-order filtered winding/coolant temperature sensors updated every PWM period (`50 us`) with copper loss (`Rs(Tw)` feedback), Steinmetz iron loss (`85%` stator / `15%` magnet), `psi_PM(Tm)` magnet flux feedback, and configurable thermal time-lapse factor `1..100x` (`ODE_HIL_EXT_TIMELAPSE_MASK`).
4. **12-Bit Midpoint Sensors, Fault Injection & Safety (`SIM-05`, `SIM-09`, `SIM-13`):**
   - Midpoint-sampled 12-bit offset-binary ADC currents (`ia, ib, ic`), DC-link voltage (`vdc`), and toggleable 12-bit encoder (`enc_theta_m/e`, `enc_index`, `enc_omega`) with 4-trinomial Fibonacci LFSR CLT Gaussian-like noise (`ODE_HIL_CTRL_NOISE_EN`).
   - Runtime fault injection: open-switch half-bridge (`ODE_FAULT_OPEN_SW_A/B/C` + optional lower-IGBT mask in `ext_cfg`), current sensor offset (`ODE_FAULT_I_OFFSET`), current sensor gain (`ODE_FAULT_I_GAIN`), DC-link sag (`ODE_FAULT_VDC_SAG`), encoder freeze (`ODE_FAULT_ENC_LOSS`), and parameter mismatch (`ODE_FAULT_PARAM_MISMATCH`).
   - Immediate latched overcurrent protection (`SIM-13`): latches `ocp_trip_out = 1` when `max(|ia|, |ib|, |ic|) > i_ocp_trip` (`400 A` default), forces all 6 gates OFF, and clears only on explicit `ODE_HIL_CTRL_OCP_RESET` after current decays below threshold.
5. **Continuous First-Law Energy Balance (`SIM-10`, `VAL-02`):**
   - Tracks cumulative and 1-second-windowed `E_dc`, `P_dc`, `P_mech`, `P_loss`, stored magnetic+kinetic energy, and energy balance residual `E_resid`.
6. **128-Bit HP AXI Trace DMA (`VAL-06`):**
   - Writes 32-byte `OdeTraceSample` records (`2 x 128-bit` beats) into CMA DDR via `m_axi_trace` with configurable decimation, ring wrap, and drop counter.

---

## Source Files

| File | Description |
|---|---|
| [`ode_hil_plant.h`](ode_hil_plant.h) | Top-level synthesizable prototype, DSP fixed-point typedefs, and bit-exact BRAM window register indices |
| [`ode_hil_luts.h`](ode_hil_luts.h) | Precomputed `sin/cos` quarter-wave ROM (`1024x36b`), Steinmetz `x^0.9` ROM (`256x28b`), `100/(100+pct)` LUT, and 8×8 saturation LUT |
| [`ode_hil_plant.cpp`](ode_hil_plant.cpp) | Full synthesizable Vitis HLS C++ implementation (`ode_hil_plant`) |
| [`tb_ode_hil_plant.cpp`](tb_ode_hil_plant.cpp) | 7-test verification suite validating `VAL-01`, `VAL-02`, `VAL-03`, `SIM-05/06/07`, `SIM-09`, `SIM-13`, and 128-bit Trace DMA against Python float64 golden vectors |
| [`run_hls.tcl`](run_hls.tcl) | Vitis HLS `2026.2` batch script (C-sim → C-synth → Vivado IP Catalog export → report copy into gitignored `hardware/build/`) |

---

## AXI4-Lite Register Map (`s_axi_control` @ `0xA0020000`)

All `hardware/common/ode_regs.h` byte offsets (`0x0010..0x0150`) are preserved **100% bit-exact** using scalar Trace DMA registers plus six power-of-2 aligned BRAM-backed register windows (`12 BRAM_18K` total):

| Offset Range | Port / Window | Access | Contents (`ode_regs.h` Mapping) |
|---|---|---|---|
| `0x0000..0x000C` | `ap_ctrl_hs` | RW | Standard Vitis HLS control (`AP_CTRL`, `GIE`, `IER`, `ISR`) |
| `0x0010..0x0014` | `trace_mem` | RW | `ODE_HIL_REG_TRACE_BASE_LO` / `HI` (64-bit CMA base address) |
| `0x001C` | `trace_capacity` | RW | `ODE_HIL_REG_TRACE_CAPACITY` (power-of-2 sample slots) |
| `0x0024` | `trace_ctrl` | RW | `ODE_HIL_REG_TRACE_CTRL` (enable, wrap, decimation, ptr reset) |
| `0x002C` | `trace_wr_idx` | RO | `ODE_HIL_REG_TRACE_WR_IDX` (total written samples) |
| `0x0034` | `trace_dropped` | RO | `ODE_HIL_REG_TRACE_DROPPED` (dropped sample counter) |
| `0x0040..0x007F` | `cfg_ctrl[16]` | RW BRAM | `ODE_HIL_REG_CTRL` (`0x40`) .. `ODE_HIL_REG_LD_UH` (`0x78`) at even word indices `0, 2, .., 14` |
| `0x0080..0x00BF` | `cfg_motor[16]` | RW BRAM | `ODE_HIL_REG_LQ_UH` (`0x80`) .. `ODE_HIL_REG_FAULT_MASK` (`0xB8`) at even word indices `0, 2, .., 14` |
| `0x00C0..0x00DF` | `fault_cfg[8]` | RW BRAM | `ODE_HIL_REG_FAULT_I_OFFSET` (`0xC0`) .. `ODE_HIL_REG_FAULT_PARAM_PCT` (`0xD8`) at indices `0, 2, 4, 6` |
| `0x00E0..0x00FF` | `stat_ro[8]` | RO BRAM | `ODE_HIL_REG_STATUS` (`0xE0`), `STEP_COUNT` (`0xE8`), `LAST_STEP_CYC` (`0xF0`), `TRUE_IA` (`0xF8`) at indices `0, 2, 4, 6` |
| `0x0100..0x017F` | `telem_ro[32]` | RO BRAM | `ODE_HIL_REG_TRUE_IB` (`0x100`) .. `ODE_HIL_REG_TRUE_LOSS_W` (`0x150`) at even indices `0..20`; extended RO telemetry at `0x158..0x178` (`P_dc`, `P_mech`, `E_resid_mJ`, `E_dc_J`, `P_dc_1s`, `P_resid_1s`, `trace_ts_hi16` at `0x170`, `therm_aux_q87`, `therm_filt_q87`) |
| `0x0180..0x018F` | `ext_cfg[4]` | RW BRAM | `FLAGS` (`0x180`: thermal time-lapse `[7:0]`, ideal inverter, dyno hold-speed, encoder quant toggle, energy reset, init-state loader, lower-IGBT open-switch mask), `INIT_OMEGA` (`0x184`), `INIT_ID_IQ` (`0x188`), `INIT_THETA_M` (`0x18C`) |

Direct synchronous PL ports (`ap_none`, `142.857 MHz`) connect to `ode_timebase64` and `ode_nn_temp`:
- **Inputs:** `time64_in`, `pwm_duty_a/b/c_in`, `pwm_gate_en_in`, `nn_t_mag_in`, `theta_est_in`
- **Outputs:** `pwm_irq_out`, `pwm_reload_out`, `ocp_trip_out`, `hil_miss_out`, `hil_running_out`, `adc_ia/ib/ic/vdc_out`, `enc_theta_m/e_out`, `enc_index_out`, `enc_omega_out`, `pwm_carrier_out`, `pwm_period_out`, `hil_step_cycles_out`, `hil_step_done_out`

> **ABI Note (`trace_ts_hi16`):** Vitis HLS reserves 8 bytes per RO scalar AXI-Lite port, so placing a scalar at `0x003C` would collide with `ODE_HIL_REG_CTRL` at `0x0040`. The 16-bit timestamp epoch high word (`time64_in[63:48]`) is therefore exposed at `telem_ro[ODE_HIL_TR_TRACE_TS_HI16]` (`0x0170`) with zero collision across `0x0010..0x0150`.

---

## Verified C-Simulation Results (Vitis HLS `2026.2`, `csim_design -clean -O`)

All 7 testbench checks pass with `0 errors` against the Python float64 reference (`sim/reference/golden_vectors/`):

| Test | Requirement | Verified Metric | Limit | Result |
|---|---|---|---|---|
| **Test 1:** `gv01_torque_step.csv` (5,000 ticks @ `1 us`) | `VAL-01`, `VAL-02` | Worst RMS current `0.0916%` (`id=0.3662 A`, `iq=0.1399 A`, `ia=0.2741 A`, `ib=0.3281 A`, `ic=0.1606 A`); RMS `Te = 0.2247 Nm` (`0.0962%` of `233.5 Nm`); `E_resid = 0.06804%` (`0.1327 J / 195.09 J`) | `<= 1.0%` (`VAL-01`), `<= 0.5%` (`VAL-02`) | **PASS** |
| **Test 2:** `gv02_field_weakening_ramp.csv` (220,000 steps, 1k→12k rpm) | `VAL-01` | RMS `id = 1.8795 A` (`0.4699%`), `iq = 0.4742 A` (`0.1186%`), `Te = 0.7783 Nm` (`0.3333%`); at 12k rpm `id=-354.54 A` (ref `-351.54`), `iq=82.53 A` (ref `83.12`), `Te=87.38 Nm` (ref `86.81`) | `<= 1.0%` | **PASS** |
| **Test 3:** `gv03_deadtime_distortion.csv` (Real vs Ideal) | `VAL-01`, `VAL-03` | Real: RMS `ia = 0.0609%`, `Te = 0.0539%` (`6k±1 RMS = 2.5159 A`); Ideal: RMS `ia = 0.0451%`, `Te = 0.0504%` (`6k±1 RMS = 0.00897 A`); Harmonic reduction **`48.96 dB`** | `<= 1.0%` (`VAL-01`), `>= 20.0 dB` (`VAL-03`) | **PASS** |
| **Test 4:** 1.0 s Closed-Loop Steady State (`1,000,000` steps @ 3,000 rpm, 150 Nm) | `VAL-02`, Zero Drift | Cumulative `E_dc = 47,269.85 J`, `E_resid = 3.28448 J` (**`0.00695%`**); 1 s window `P_dc = 47,261.0 W`, `P_resid = 3.2734 W` (**`0.00693%`**); `Te` drift `144.598 -> 144.588 Nm` (`|delta| = 0.0101 Nm`) | `<= 0.5%`, zero drift | **PASS** |
| **Test 5:** Overcurrent Protection | `SIM-13` | Trip at step 357 (`ia = 401.10 A > 400 A`), gates forced OFF (`|ia| = 0.0000 A`, `latched = 1`), cleared only after `ODE_HIL_CTRL_OCP_RESET` (`cleared = 1`) | Latched trip + explicit reset | **PASS** |
| **Test 6:** Runtime Fault Injection | `SIM-09` | Open-SW A (`120.12 A -> 0.19 A`), I-Offset (`err = 0.021 A`), I-Gain (`err = 0.104 A`), Vdc-Sag (`400 -> 300.0 V`, ADC `299.9 V`), Enc-Loss (frozen at `2` while `true_theta_e = 819`) | Exact physical response | **PASS** |
| **Test 7:** Sensors, Thermal, Sat LUT, 128-bit Trace DMA | `SIM-05/06/07`, `VAL-06` | PWM sync `200/200`, ADC CLT noise `mean = 0.014 A, std = 0.349 A`, Thermal `Tw 25.00 -> 25.64 C` (filt `25.12 C`), `Tm 25.00 -> 25.02 C`, Trace DMA `wr_idx = 1000` (wrapped in 256, `vdc = 400.00 V`, `t_mag = 25.02 C`) | Functional verification | **PASS** |

---

## Verified Synthesis Results (Vitis HLS `2026.2`, `xck26-sfvc784-2LV-c`)

Report artifact: `hardware/build/hls_hil/ode_hil_plant_csynth.rpt`  
Exported IP zip: `hardware/build/ip/ode_hil_plant_ip.zip` (`oceandrive:hls:ode_hil_plant:1.0`)

| Metric | Measured (`ode_hil_plant`) | Budget / Target | Utilization / Margin |
|---|---|---|---|
| **Estimated Clock (`Fmax`)** | **`4.867 ns` (`205.47 MHz`)** | `<= 6.667 ns` (`150 MHz` HLS / `142.857 MHz` PL, `NFR-06`) | **+43.8% Fmax margin** on `142.857 MHz` |
| **Latency (cycles)** | **`38 .. 98 cycles`** (II `39 .. 99`) | `<= 100 cycles` (`<= 142` hard cap, `SIM-04`, `NFR-01`) | **PASS** (`0.253 .. 0.653 us` @ 150 MHz; `0.266 .. 0.686 us` @ 142.857 MHz) |
| **LUT** | **`14,048 / 117,120`** | `<= 12%` (`<= 14,054`, `NFR-07`) | **`11.99%`** (HLS report: `11%`) |
| **FF** | **`11,161 / 234,240`** | Lean | **`4.76%`** (HLS report: `4%`) |
| **DSP48E2** | **`111 / 1,248`** | `<= 10%` (`<= 124`, `NFR-07`) | **`8.89%`** (HLS report: `8%`) |
| **BRAM_18K (BRAM36)** | **`15 / 288` (`7.5 / 144 BRAM36`)** | `<= 6%` (`<= 17.28 BRAM_18K`, `NFR-07`) | **`5.21%`** (HLS report: `5%`) |
| **URAM** | **`0 / 64`** | `0` | **`0%`** |

---

## Reproducing Build & Verification

From Windows PowerShell (with Vitis `2026.2` installed at `F:\Xilinx\2026.2\Vitis`):

```powershell
Set-Location hardware\hls\hil
F:\Xilinx\2026.2\Vitis\bin\vitis-run.bat --mode hls --tcl run_hls.tcl
```

All HLS project files, synthesis reports, and the packaged Vivado IP zip are generated under the gitignored `hardware/build/` directory (`hardware/build/hls_hil/` and `hardware/build/ip/ode_hil_plant_ip.zip`).
