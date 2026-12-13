# Contributing to Ocean Drive KV260

Thank you for contributing to **Ocean Drive KV260** — a native C99 Linux DRM/KMS/GBM + OpenGL ES 2.0 engine paired with a Vitis HLS / Vivado Programmable Logic accelerator and Linux CMA kernel driver for the AMD Kria KV260.

## 1. Branching & Commit Conventions

- Branch from `main` using `feat/<scope>-<desc>`, `fix/<scope>-<desc>`, `docs/<desc>`, or `ci/<desc>`.
- Follow [Conventional Commits](https://www.conventionalcommits.org/): `<type>(<scope>): <imperative summary>` (`feat`, `fix`, `docs`, `refactor`, `perf`, `test`, `build`, `ci`, `chore`; scopes: `engine`, `hls`, `vivado`, `driver`, `os`, `analysis`, `ci`, `docs`).
- Releases follow SemVer (`MAJOR.MINOR.PATCH`): changing `hardware/common/fpga_filter_regs.h`, CMA `ioctl` ABI, or CLI flags increments `MAJOR`.

## 2. Host Verification Before PRs

Build the reproducible Mesa `llvmpipe` container once:

```bash
docker build -t kv260-preview -f engine/tools/docker/Dockerfile engine/tools/docker
```

Run the host verification suite (matching [`.github/workflows/ci.yml`](.github/workflows/ci.yml)):

```bash
bash tools/check_regression.sh
make -C tests/c test
make -C hardware/cpu_reference test
make -C tests/hls test
python3 -m unittest discover -s tests/python -v
python3 tools/check_links.py
bash tools/check_brand_and_secrets.sh --scope ci
```

## 3. PR Checklist

- Compiles with `PLATFORM=mesa CC="gcc -Werror"` (0 warnings); shell scripts use LF (`\n`), mode `100755`, and pass `shellcheck`.
- All new source files carry an `SPDX-License-Identifier` header (`MIT` for userspace/HDL/scripts, `GPL-2.0-only` / `GPL-2.0 WITH Linux-syscall-note` for `hardware/driver/`).
- Numeric claims cite committed `data/` or `docs/assets/reports/` artifacts alongside capture conditions; hardware PL changes include updated reports and pass `fpga_selftest` bit-exact parity.

## 4. Binary Release Artifacts

Compiled bitstreams (`ocean-drive-filters.bit.bin`), overlays (`ocean-drive-filters.dtbo`), `shell.json`, `od_cma.ko` (`6.8.0-1036-xilinx`), and the full offline fixed-25-fps 720p render capture (`ocean_drive_kv260_demo.mp4`) are published as GitHub Release assets with `SHA256SUMS.txt` rather than stored in Git.
