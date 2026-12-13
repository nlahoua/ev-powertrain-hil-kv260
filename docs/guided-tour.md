# Guided Presentation Mode & HUD Reference

Feature walkthrough and on-screen telemetry reference for the **96-second guided presentation mode** (`os/scripts/present_ocean_drive.sh`).

---

## 1. Launch Commands

| Mode | Command on KV260 |
|---|---|
| **Continuous HDMI Presentation (96 s loop)** | `~/present_ocean_drive.sh` |
| **Single 96 s Pass (exits on finish)** | `~/present_ocean_drive.sh --once` |
| **Interactive Manual Drive + Telemetry HUD** | `~/start_ocean_drive.sh --hud --fpga-tiles` |
| **Full-Res 1280x720 4x4 PL Downscale** | `~/present_ocean_drive.sh --once --fpga-fullres` |

*(Each launcher automatically stops `gdm3` for exclusive `/dev/dri/card0` DRM master access and restores it cleanly on exit.)*

---

## 2. 8-Chapter Guided Sequence (`96 s`)

| Chapter | Time | Scene & Camera | PL PiP Overlay State | Demonstrated Capabilities |
|---|---|---|---|---|
| **01** | `0–12 s` | Golden Hour, `DRIVE (CHASE)` | `2x2` Col `Preset 0` (Emboss / Neon / Thermal / NV) | Smooth-grid coupe body, Fresnel glass, baked `1024x2048` sunlight occlusion map, Pure-Pursuit lane following |
| **02** | `12–23 s` | Golden Hour, `DRIVE (HOOD)` | `2x2` Col `Preset 0` | Acceleration and braking kinematics, low-angle specular road and hood reflections |
| **03** | `23–35 s` | 90° West Turn, `DRIVE (CHASE)` | `1x4` Bottom Strip `Preset 1` (Sharpen + Synthwave) | Adaptive HUD pill placement above `1x4` strip, corner speed modulation |
| **04** | `35–49 s` | Rainy Neon Midnight, `DRIVE (CHASE)` | `Preset 1` -> `Preset 0` at `42 s` | Anisotropic wet-asphalt highlights, 86 dynamic street lamps, live parity-corrected cubemap probes |
| **05** | `49–60 s` | Midnight, `DRIVE (ORBIT)` | `2x2` Col `Preset 2` (Gray Sobel / Gaussian / NV) | 360° hero-car orbit showing smooth normals and runtime programmable 3x3 PL convolution kernels |
| **06** | `60–72 s` | Tropical Afternoon, `DRIVE (CHASE)` | OFF (`60–67 s`) -> ON (`67–72 s`) | Direct visual comparison between full-screen GPU HDR post-FX (`4x MSAA` / bloom / rays) and PS+PL PiP compositing |
| **07** | `72–84 s` | Skyline Panorama, `FREEWALK` | `2x2` Col `Preset 0` | Aerial architectural pass over boardwalk, beach, and downtown blocks showing `BatchCell` frustum culling |
| **08** | `84–96 s` | Golden Hour, `AUTOPILOT` | `2x2` Col `Preset 0` | Cinematic multi-angle showcase finale and lap reset (or clean exit under `--once`) |

---

## 3. On-Screen Telemetry Glossary

- **`FPS` / `ms` / `MAX` + 48-sample Sparkline:** Smoothed frame cadence plotted against the `40 ms` reference line (`50 Hz / vsync 2` on HDMI). During offline `--record-raw` capture, the sparkline box displays `REC - offline, fixed 25 fps timestep` / `OFFLINE CAPTURE (NOT REAL-TIME)` instead of a frame-rate readout.
- **`GPU: vp_w x vp_h -> win_w x win_h T<0..3> <N>xMSAA`:** Internal FBO resolution (`T0` `960x540`, `T1` `896x504`, `T2` `832x468`, `T3` `768x432`) adjusted dynamically by KMS VBlank misses.
- **`GEO: <N> DRAWS | <V>K VERTS`:** Spatial-grid (`BatchCell`) frustum-culled draw call and vertex counters (`63.7K` static vertices total).
- **`PL : <ms> <kCY> <MP/s> <Preset>`:** Live cycle duration read from AXI-Lite `CYCLE_COUNT` (`free_cycle_counter.v`) converted at `142.857 MHz`, plus DMA throughput across 128-bit `S_AXI_HP0/HP1`.
- **`IP (synth): 6.9%LUT 4.5%BRAM 3.9%DSP`:** Static Vivado routed utilization of `ocean_drive_filters` (`docs/assets/reports/vivado_utilization.rpt`); hidden automatically when the PL overlay is inactive (`!fpga.available`).
- **`SYS:` & `PWR:`:** Cortex-A53 CPU load (`/proc/stat`), process RSS (`/proc/self/statm`), **INA260** SOM power (`W`), and **Xilinx AMS** PS/PL die temperatures (`°C`).

---

## 4. Runtime Keyboard Controls

| Key | Action |
|---|---|
| `T` | Toggle guided presentation mode (`W A S D` for manual driving) |
| `H` | Toggle Telemetry HUD overlay |
| `F` / `G` | Toggle FPGA PiP tiles / cycle filter presets & layout |
| `1` / `2` / `3` | Switch lighting mood (`Golden Hour` / `Rainy Neon Midnight` / `Tropical Afternoon`) |
| `V` / `C` | Cycle camera (`CHASE` / `HOOD` / `ORBIT`) / drive mode (`AUTOPILOT` / `DRIVE` / `FREEWALK`) |
| `Esc` / `X` | Exit cleanly and restore `gdm3` |
