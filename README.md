# Ocean Drive KV260

[![CI](https://github.com/nlahoua/ocean-drive-kv260/actions/workflows/ci.yml/badge.svg)](https://github.com/nlahoua/ocean-drive-kv260/actions/workflows/ci.yml)

**Ocean Drive KV260** pairs a C99 compositor-less Linux DRM/KMS/GBM + OpenGL ES 2.0 3D driving engine on the Arm Mali-400 MP2 GPU with a **4-channel Vitis HLS video filter co-processor** (`128`-bit AXI4 DMA) in Programmable Logic and `/dev/od_cma` on the **AMD Kria KV260** (`xck26-sfvc784-2LV-c`).

---

## Showcase Media & Release Assets

![Ocean Drive KV260 Preview](docs/media/ocean_drive_preview.gif)

- **Preview GIF (`docs/media/ocean_drive_preview.gif`):** *How captured:* Offline fixed-timestep (`25 fps`) Mali-400 render with active PL tiles (`--record-raw`; HUD displays `REC - offline, fixed 25 fps timestep`). Video (`.mp4`), `.bit.bin`, `.dtbo`, `od_cma.ko`, and `SHA256SUMS` live on GitHub Releases (`v1.0.0`).
- **HUD Screenshots:** *How captured:* Real-time HDMI `--live-shots` on KV260 (`1280x720 @ 50 Hz`, `--vsync 2`, `--fpga-tiles`), showing active Mali-400 3D + PL 4-filter tiles (`24.5-25.3 FPS`, `PL : 1.44ms 205kCY 40MP/s`):

| Golden Hour HUD | Rainy Neon Midnight | Coastal Coupe Orbit | Skyline Survey |
|---|---|---|---|
| ![Golden Hour](docs/media/01_golden_hour_hud.png) | ![Rainy Neon](docs/media/02_rainy_neon_hud.png) | ![Coupe Orbit](docs/media/03_hero_orbit_hud.png) | ![Skyline](docs/media/04_aerial_skyline_hud.png) |

---

## Measured on KV260 vs. Design Targets

All figures link to committed KV260 logs (`data/measured/20261213_kv260/`), summaries (`data/processed/summary.md`), or EDA reports ([`docs/evaluation.md`](docs/evaluation.md)).

![KV260 Scenario Overview](docs/assets/eval_scenario_overview.png)

| Metric | Measured Result | Conditions & `n` (2026-12-13) | Evidence |
|---|---|---|---|
| **Routed PL Clock & Closure** | `142.857 MHz`, `WNS = +1.294 ns` | Vivado `2026.2`, `0 / 41,693` failing | [`vivado_timing_summary.rpt`](docs/assets/reports/vivado_timing_summary.rpt) |
| **Routed PL Utilization** | `8,119` LUT (`6.93%`), `6.5` BRAM (`4.51%`), `48` DSP (`3.85%`) | Post-route `bd_wrapper`, `0 / 189` IOBs | [`vivado_utilization.rpt`](docs/assets/reports/vivado_utilization.rpt) |
| **`S3` Live HDMI (PS+PL `320x180`)** | `40.49` mean / `40.02` med / `47.48` p95 / `60.00` p99 ms | `3x96 s` (`n=6,750`, `2.22%` late VBlanks, `52.9%` `>40ms`, `3814 mW`) | [`telemetry.csv`](data/measured/20261213_kv260/telemetry.csv) |
| **`S1` Mali-Only vs. `S0` Idle** | `40.50` mean / `40.00` med ms (`3797` vs. `3175 mW`) | `3x96 s` (`n=6,744`), `+17 mW` PL delta | [`summary.md`](data/processed/summary.md) |
| **`S4` Full-Res PL (`1280x720`)** | `50.88` mean / `39.96` med / `109.53` p95 ms | `3x96 s` (`n=5,095`, `2.451 ms` PL) | [`summary.md`](data/processed/summary.md) |
| **PL vs. A53 `-O3` (`320x180`)** | `1.437 ms` HW (`1.441` wall) vs. `9.325` (1T) / `2.875` ms (4T) | **`6.49x`** (1T) / **`2.00x`** (4T) HW, scalar C99 (`n=25`) | [`cpu_vs_pl_benchmark.json`](data/measured/20261213_kv260/cpu_vs_pl_benchmark.json) |
| **PL vs. A53 `-O3` (`1280x720`)** | `2.449 ms` HW (`2.521` wall) vs. `14.089` (1T) / `4.306` ms (4T) | **`5.75x`** (1T) / **`1.76x`** (4T) HW, `0` px diffs (`n=25`) | [`cpu_vs_pl_benchmark.json`](data/measured/20261213_kv260/cpu_vs_pl_benchmark.json) |

- **Targets (`25 FPS` & `< 10%` PL):** `S3` holds `40.02 ms` median (`24.69 FPS` mean, `2.22%` late VBlanks; `52.9%` of raw intervals slightly exceed `40.000 ms` from 50 Hz jitter); PL uses `< 7%` resources with `0` display pins.

---

## Architecture

```mermaid
flowchart LR
    PS["PS (Cortex-A53 + Mali-400 MP2, Ubuntu 24.04)"] -->|"UIO MMIO 0xA0000000 + od_cma DDR"| PL["PL Filter IP @ 142.857 MHz (Sobel / Thermal / Conv3x3 / NV)"]
    PL -->|"640x360 Atlas via S_AXI_HP1_FPD"| PS
    PS -->|"DRM/KMS + GBM Page Flip"| HDMI["PS DisplayPort -> Carrier HDMI"]
```

---

## What Was Hard

- **Mali-400 Isolation & Wayland Breakage:** Global `libegl-mali-xlnx` breaks GNOME (`mutter` 46), and Weston requires missing `EGL_KHR_surfaceless_context`; isolating `libMali` via `LD_LIBRARY_PATH` and stopping `gdm3` solved both ([`docs/lessons-learned.md`](docs/lessons-learned.md)).
- **`142.857 MHz` Clock Alignment:** ZynqMP PS PLL dividers rounded `clk_pl_0` to `7.000 ns`, requiring `OD_FPGA_PL_CLK_HZ` and cycle-to-ms telemetry checks to match `142.857 MHz`.
- **Unpipelined HLS Row Loop:** `stage_tile_writer` serializes row bursts (`168,660` cycles vs. `57,600`-beat lower bound; analyzed in [`hardware/hls/README.md`](hardware/hls/README.md#throughput-analysis)).
- **Kernel `vermagic` & USB Hub Quirk:** Kernel upgrades invalidate `od_cma.ko`, and warm reboots drop the carrier USB5744 hub until `dwc3-xilinx` is rebound.

---

## Quickstart

### Host Offscreen Preview & Automated Tests (Docker Mesa)

```bash
git clone https://github.com/nlahoua/ocean-drive-kv260.git && cd ocean-drive-kv260
docker build -t kv260-preview -f engine/tools/docker/Dockerfile engine/tools/docker
bash tools/check_regression.sh                  # Mesa -Werror + 12 golden frames + HLS SHA-256
make -C tests/c test && make -C hardware/cpu_reference test && make -C tests/hls test
python3 -m unittest discover -s tests/python -v && python3 tools/check_links.py
```

### Build & Run on KV260 Hardware (`Ubuntu 24.04`, `6.8.0-1036-xilinx`)

```bash
make deploy BOARD=kv260 BOARD_DIR=~/ocean_drive_src
ssh kv260 'cd ~/ocean_drive_src/hardware/driver && make'
ssh -t kv260 'cd ~/ocean_drive_pkg && sudo ./install_on_kv260.sh'
ssh kv260 'cd ~/ocean_drive_src/engine && make PLATFORM=mali -j4 && cd ../hardware/selftest && make && sudo ./fpga_selftest'
ssh -t kv260 '~/present_ocean_drive.sh --once'
```

*(See [`os/flash.md`](os/flash.md) for microSD setup, isolated `~/mali-test/lib`, and `gdm3` DRM-master handoff.)*

---

## Known Limitations

- **Tail VBlank Misses & `S4` Readback:** `S3` drops `2.22%` of VBlank intervals (`p95 = 47.48 ms`, `p99 = 60.00 ms`); `S4` full-res `glReadPixels` stalls lower effective throughput to `19.65 FPS` (`mean = 50.88 ms`).
- **Mali-400 Alpha-to-Coverage:** Alpha-to-coverage degrades palm fronds under Mali MSAA; standard alpha blending is active by default ([`engine/main.c`](engine/main.c)).
- **Windows-Tested Vivado Flow:** [`hardware/build_all.ps1`](hardware/build_all.ps1) targets Windows Vivado `2026.2`; Linux commands in [`hardware/README.md`](hardware/README.md) are manual equivalents.
- **Kernel Lock & Host `llvmpipe`:** `od_cma.ko` targets kernel `6.8.0-1036-xilinx`; Docker `llvmpipe` checks pixel logic only, not Mali FP16/MSAA performance.
- **`IP (synth)` & SOM Power Scope:** `IP (synth)` shows static routed utilization when PL is active; `INA260` measures K26 SOM power only (excluding carrier and PSU losses).

---

## Documentation & License

[`docs/design-decisions.md`](docs/design-decisions.md) · [`docs/lessons-learned.md`](docs/lessons-learned.md) · [`docs/hardware.md`](docs/hardware.md) · [`docs/evaluation.md`](docs/evaluation.md) · [`docs/guided-tour.md`](docs/guided-tour.md) · [`hardware/hls/README.md`](hardware/hls/README.md) · [`CONTRIBUTING.md`](CONTRIBUTING.md) · [`CHANGELOG.md`](CHANGELOG.md)

Licensed under [**MIT**](LICENSE) (userspace engine, HLS C++, Verilog RTL, scripts, docs) and [**`GPL-2.0-only`**](hardware/driver/od_cma.c) (`od_cma.ko`, `GPL-2.0 WITH Linux-syscall-note` in [`od_cma.h`](hardware/driver/od_cma.h)). Proprietary `libMali` libraries are not redistributed in Git.
