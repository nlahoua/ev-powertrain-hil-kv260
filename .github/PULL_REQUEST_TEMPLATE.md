## Summary
<!-- Describe what this PR changes and link the related issue (e.g. Closes #12). -->

## Change Scope
- [ ] `engine/` (C99 renderer, shaders, DRM/KMS/GBM, HUD, presentation)
- [ ] `hardware/` (Vitis HLS IP, RTL, Vivado Tcl, CPU reference, CMA driver, selftest, BOM)
- [ ] `os/` (KV260 provisioning docs, `udev`, `systemd`, launch scripts)
- [ ] `analysis/` / `data/`
- [ ] `tests/` / `.github/` / `tools/`
- [ ] `docs/` (README, hardware, evaluation, design decisions, lessons learned)

## Target Environment & Hardware Verification
- **Host Build (`PLATFORM=mesa -Werror`):** [ ] Passed  [ ] N/A
- **KV260 Target (`6.8.0-1036-xilinx`):** [ ] Verified on silicon  [ ] Host/docs only
  - **PL Overlay (`xmutil` / UIO):** <!-- e.g. ocean-drive-filters loaded or N/A -->
  - **GPU Renderer (`GL_RENDERER`):** <!-- e.g. Mali-400 MP / Mesa llvmpipe -->

## Regression & Hygiene Checklist
- [ ] **Regression Check:** `bash tools/check_regression.sh` passes (`tests/golden/` + `tests/hls/` golden SHA-256).
- [ ] **Unit Tests:** `make -C tests/c test`, `make -C hardware/cpu_reference test`, `make -C tests/hls test`, and `python3 -m unittest discover -s tests/python -v` pass.
- [ ] **Shell & Line Endings:** Modified `.sh` scripts use LF (`\n`), mode `100755`, and pass `shellcheck`.
- [ ] **Secrets & Paths:** `bash tools/check_brand_and_secrets.sh --scope ci` reports zero hits.
- [ ] **Evidence:** All reported numbers cite committed `data/` or `docs/assets/reports/` artifacts and exact capture conditions.
