# Ocean Drive KV260 — Automated Verification Suites

Host-runnable unit, simulation, and visual regression tests requiring neither KV260 hardware nor Vivado/Vitis EDA tools.

## Suites

1. **C99 Unit Tests (`tests/c/`) — `make -C tests/c test`**
   - `-O2 -Wall -Wextra -Werror -std=c99`: verifies `engine/math3d.h`, `engine/atmosphere.c`, and `hardware/common/fpga_filter_regs.h` bitpacking and geometry invariants.
2. **Bit-Exact C99 CPU Reference (`hardware/cpu_reference/`) — `make -C hardware/cpu_reference test`**
   - Pure-C99 integer-exact implementations of all 4 PL filters + 4x4 box downscale + Y-flip + BGRA swap (`1` and `4` POSIX threads, standalone FIPS 180-4 SHA-256).
3. **HLS C++17 Shim & Golden-Model Testbench (`tests/hls/`) — `make -C tests/hls test`**
   - C++17 shims (`ap_int.h`, `hls_stream.h`) execute `hardware/hls/tb_ocean_drive_filters.cpp`, verify `640x360` P6 output against versioned [`golden_sha256.txt`](hls/golden_sha256.txt), and assert byte-for-byte `memcmp == 0` parity against `cpu_filters.c` (`1T` and `4T`) on both `1280x720` downscale and `320x180` direct modes.
4. **Python Telemetry Tests (`tests/python/`) — `python3 -m unittest discover -s tests/python -v`**
   - Tests `analysis/evaluate.py --strict` (positive + negative power consistency), `analysis/logger.py --mock-sysfs --once`, `analysis/merge_campaign.py` + `raw_frames/` parsing, and `hardware/bom.csv` schema integrity (no open placeholder tokens).
5. **Visual & Full-Pipeline Regression (`tools/check_regression.sh`)**
   - Builds `PLATFORM=mesa -Werror` in `kv260-preview`, renders all 3 moods (`mood0`..`mood2`), diffs against `160x90` golden masters in `tests/golden/` (`MAX_MEAN_DIFF=0.05`, `MAX_PIXEL_DIFF=2`), and verifies HLS CSIM SHA-256.
