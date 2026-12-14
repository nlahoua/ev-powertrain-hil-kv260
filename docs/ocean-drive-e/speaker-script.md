<!-- SPDX-License-Identifier: MIT -->
# Ocean Drive E — 14-Minute Live Demo Speaker Script (`DEM-08`)

Target audience: **PhD Physicists & CTOs** · Total runtime: **14 minutes + Q&A** · Platform: **AMD Kria KV260 (single-digit watt SoM)**

> **Honesty Rule (`DEM-08`, `NFR-13`):** All live numbers appear below as `[LIVE: ...]` placeholders. Never quote fixed or memorized values — point directly at the live telemetry on the screen, where every value carries its unit, provenance badge (`[GEM]` / `[BER]` / `[SOLL]`), and simulation/wall clock.

---

## Presenter Hotkeys Quick Reference (`DEM-01`, `DEM-02`)

| Key / Presenter | Action |
|---|---|
| `PageDown` / `N` | Next Act (`0 -> 6`) |
| `PageUp` / `B` | Previous Act |
| `Backspace` | Restart current Act cleanly (`<= 2 s`) |
| `F1`–`F5` | Screen Mode A (Drive), B (Lab Grid), C (Focus + LaTeX), D (Architecture X-Ray), E (Timescale Zoom) |
| `Z` | Synchronous Freeze on exact 64-bit PL timestamp (measurement keeps running!) |
| `M` | Open Live Parameter & Fault Menu (`DEM-05`) |
| `L` | Switch screen language live (`DE <-> EN`, `VIS-19`) |
| `A` | Toggle Booth Auto-Loop Mode (`DEM-07`) |

---

## Act 0 — Opening: Everything Runs Live on One Chip (`1 min`)

- **Screen:** Mode A (Drive in golden-hour lighting with 3 live mini-graphs) → switch to Mode D (Architecture X-Ray, `VIS-11`).
- **Live Intervention:** Accelerate (`W` / throttle step).
- **Talking Points:**
  - *"What you see driving across the screen is not a game with a fake physics curve. Every kilometer per hour comes from a full Hardware-in-the-Loop electric powertrain running right now on this single Kria KV260 board at `[LIVE: SOM_POWER_W]` watts."*
  - *(Press `F4` → Mode D Architecture X-Ray)*
  - *"Look inside the K26C chip: five distinct compute engines running concurrently, each in its native timescale — FPGA logic at `142.857 MHz` (`7 ns` ticks) simulating the inverter and motor in `[LIVE: HIL_STEP_US]` microseconds; an Arm Cortex-R5F running bare-metal in TCM for the `20 kHz` field-oriented controller; quad Cortex-A53 running vehicle dynamics, FFT, and Bode estimation at `1 kHz`; a fixed-point neural network in FPGA logic; and the Mali-400 GPU rendering the 3D scene and instruments at `[LIVE: FPS]` fps."*
  - *"Every number on this screen is measured or computed live — nothing pre-recorded, no hidden averages."*

---

## Act 1 — Eleven Orders of Magnitude in Real Time (`2 min`)

- **Screen:** Mode E (Continuous Timescale Zoom `10 s -> 10 ns`, `VIS-20`), then Timescale Ladder (`VIS-12`).
- **Live Intervention:** Hold / trigger Zoom sweep (`PageDown` / Zoom key).
- **Talking Points:**
  - *"An electric drive spans eleven orders of magnitude in time simultaneously. Watch the decade counter at the top right as we zoom continuously into live hardware traces:"*
  - *"`10^1 s` — vehicle trip and thermal evolution (`~10 min` magnet time constant)."*
  - *"`10^-1 s` — ACC radar and longitudinal control at `20 Hz` / `1 kHz`."*
  - *"`10^-4 s` — `20 kHz` FOC current loop (`50 us` period) executing on the R5F in `[LIVE: R5F_ISR_MAX_US]` microseconds."*
  - *"`10^-6 s` — the FPGA HIL solver stepping the IPMSM differential equations every `[LIVE: HIL_STEP_US]` microseconds."*
  - *"`10^-8 s` — single `7 ns` PWM switching edges and the `1 us` inverter dead-time blanking window."*
  - *(Switch to `VIS-12` Timescale Ladder)*: *"Every loop sits on its log-time axis with its measured jitter bar right beside the design specification."*

---

## Act 2 — Drive Physics & Control Theory Live (`3 min`)

- **Screen:** Mode B (Lab Grid: `VIS-01` Oscilloscope, `VIS-02` $i_d$–$i_q$ plane, `VIS-03` 4096-pt FFT, `VIS-04` Current-Loop Bode).
- **Live Intervention:** Open Parameter Menu (`M`) → step **Extra Dead-Time** (`0 -> 1 -> 2 -> 3` samples, `CTL-07`) while chirp excitation (`CTL-08`) updates the Bode plot.
- **Talking Points:**
  - **Geometry (`VIS-02`):** *"Field weakening is pure geometry. Watch the dashed amber voltage ellipse shrink as `1 / omega` while speed rises past `[LIVE: CORNER_RPM]` rpm. The operating point rides the MTPA hyperbola until it collides with the shrinking ellipse, then slides along the intersection toward the characteristic current at `-350 A`."*
  - **Symmetry (`VIS-03`):** *"Look at the 4096-point Hann FFT. Because a balanced three-phase inverter has half-wave and three-phase symmetry, dead-time distortion cannot produce even or triple-n harmonics — the spikes land exclusively at `6k +/- 1` (5th, 7th, 11th, 13th) in phase currents and `6k` in $dq$. Current THD is `[LIVE: THD_PCT]` %."*
  - **Stability (`VIS-04`):** *"Our double-buffered `20 kHz` PWM introduces exactly `1.5` sample periods (`75 us`) of pure delay. The dashed amber curve is the analytical Bode prediction: `1 kHz` crossover, `63°` phase margin. Live `H1` measurement reads `[LIVE: BODE_FC_HZ]` Hz crossover and `[LIVE: BODE_PM_DEG]` degrees phase margin with coherence `[LIVE: BODE_COH]`."*
  - *(Increase Extra Dead-Time step by step)*: *"Now watch what happens as we inject integer sample delays: the phase curve drops linearly with frequency, phase margin collapses to `[LIVE: BODE_PM_DEG]` degrees, and right on cue the $i_q$ current trace in the oscilloscope breaks into resonant oscillation."*

---

## Act 3 — A Lock-In Amplifier Inside the Motor Controller (`2 min`)

- **Screen:** Mode C (Focus on `VIS-05` Sensorless + LaTeX HFI Lock-In Formula Panel).
- **Live Intervention:** Toggle **Encoder OFF** (`CTL-07` — switch to pure sensorless operation at low speed / standstill!).
- **Talking Points:**
  - *"Physicists love lock-in amplifiers — and modern EV motor controllers hide one inside the current loop."*
  - *"At low speed, back-EMF vanishes. How do we know rotor angle without a shaft encoder? Because an interior PMSM is magnetically anisotropic ($L_d \neq L_q$). We inject a `1 kHz` sinusoidal voltage carrier on our estimated $\hat{d}$-axis and synchronously demodulate the $\hat{q}$-axis current response."*
  - *(Switch Encoder OFF)*: *"The encoder is now disconnected — the R5F has zero access to the true angle (`CTL-01`). Look at the demodulated curve tracking the theoretical $\sin(2\Delta\theta)$ law: the PLL locks onto the rotor with `[LIVE: SENSORLESS_RMS_DEG]` degrees electrical RMS error."*

---

## Act 4 — Virtual Temperature Sensor in FPGA Logic (`2 min`)

- **Screen:** `VIS-06` (Magnet & Winding Temperature + NN Error Histogram + Derating Limit) alongside Mountain-Pass Drive.
- **Live Intervention:** Activate **Thermal Time-Lapse** (e.g. `50x`, `SIM-07`) — point explicitly to the persistent amber `THERMIK-ZEITRAFFER` banner!
- **Talking Points:**
  - *"You cannot wire a thermocouple onto a spinning neodymium rotor magnet inside a sealed EV motor. Yet if the magnet exceeds `140–150 °C`, permanent demagnetization occurs."*
  - *"A fixed-point quantized neural network in the FPGA estimates magnet temperature strictly from measurable electrical signals, coolant temperature, and multi-timescale EWMA history — zero access to the true temperature."*
  - *"Notice I am being upfront about two things: first, temperature changes over minutes, so the neural network's value here is observability of an unmeasurable state, not raw speed — even though our PL core computes an inference in `[LIVE: NN_LATENCY_NS]` ns (`[LIVE: NN_LUT_PCT]` % LUT). Second, because a 10-minute magnet time constant exceeds our talk, I am turning on the **Thermal-Only Time-Lapse** — clearly flagged at the top bar while all electrical and control loops stay in 1:1 real time."*
  - *"Watch the NN estimate track true magnet temperature with `[LIVE: NN_ERR_K]` K live error. As soon as the estimate crosses `140 °C`, the R5F controller automatically engages torque derating (`[LIVE: DERATE_PCT]` %) to save the magnet."*

---

## Act 5 — Physical Fingerprints of Hardware Faults (`2 min`)

- **Screen:** Mode B (`VIS-01` Oscilloscope, `VIS-02` $i_d$–$i_q$, `VIS-03` FFT with active fault-frequency markers).
- **Live Intervention:** Inject faults one by one (`SIM-09`): (1) Open Switch in Phase A, (2) Current Sensor Offset, (3) Current Sensor Gain Error.
- **Talking Points:**
  - *"Every hardware fault breaks a specific symmetry and leaves a mathematically predictable spectral fingerprint:"*
  - *(Inject Open Switch)*: *"An open IGBT breaks half-wave symmetry — immediately creating a DC component and even harmonics (`2f_e, 4f_e, ...`), highlighted right at the predicted FFT markers."*
  - *(Clear, inject Current Sensor Offset)*: *"A DC offset on one phase current sensor transforms through the Park matrix at electrical frequency `1 * f_e` — appearing as a sharp ripple at `[LIVE: F_EL_HZ]` Hz in $dq$ and a circle in the $i_d$–$i_q$ plane."*
  - *(Clear, inject Current Sensor Gain Error)*: *"A phase gain mismatch creates a negative-sequence component rotating backwards against the rotor — appearing at exactly twice the electrical frequency, `2 * f_e` = `[LIVE: F_2EL_HZ]` Hz in $dq$."*

---

## Act 6 — Honest Numbers: Determinism Under Fire (`2 min`)

- **Screen:** `VIS-10` (Performance, Log Latency Histograms, Power, PL Resources) & `VIS-09` (Live `float64` Validation).
- **Live Intervention:** Toggle **Full System Stress Load** (`NFR-11`: 3D rendering + 4-channel PL video filter + continuous DMA bursts) and optionally switch FOC comparison to **Isolated Cortex-A53 Linux (`CTL-10`)**!
- **Talking Points:**
  - *"First question any physicist asks: 'Does the FPGA fixed-point simulation actually agree with double precision?' Look at `VIS-09`: the A53 continuously re-simulates live PL trace segments in `float64` `double` against the exact same gate signals. Current RMS residual is `[LIVE: VAL01_I_PCT]` %, energy balance residual is `[LIVE: VAL02_PCT]` %."*
  - *"Now the systems question: what happens to real-time determinism under heavy DDR and GPU contention? Watch the BRAM latency histograms — these are NOT samples; the FPGA bins every single iteration of the `20 kHz` loop."*
  - *(Enable 3D + PL filter + DMA stress)*: *"Under full load, total K26 SOM power is `[LIVE: SOM_POWER_W]` W. On the Cortex-A53 Linux comparison (`isolcpus`, `SCHED_FIFO`, `-O3` NEON), DDR and kernel interference visibly stretches the tail of the latency histogram (`p99 = [LIVE: A53_P99_US] us`, `max = [LIVE: A53_MAX_US] us`). On the Cortex-R5F executing out of TCM, the distribution stays rock-solid: `p50 = [LIVE: R5F_P50_US] us`, `p99 = [LIVE: R5F_P99_US] us`, `max = [LIVE: R5F_MAX_US] us`, and **`[LIVE: R5F_MISSES]` deadline misses**."*
  - *"Thank you — the parameter menu is live, so ask any 'what if' question and we can change inductance, dead-time, bandwidth, or faults right now."*
