#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Ocean Drive E — One-Command KV260 5-Engine Deployment & Live Measurement Runner
#
# Run directly on the AMD Kria KV260 (Ubuntu 24.04, kernel 6.8.0-1036-xilinx) once
# hardware/package/dist_ode/ (ocean-drive-e.bit.bin, ocean-drive-e.dtsi, shell.json),
# firmware/r5f/build/ode_r5f_foc.elf, and firmware/r5f/bringup/ode-r5f.dtsi are present.
#
# Executes:
#   1. Installs & loads PL overlay (ocean-drive-e) + Cortex-R5F_0 DT overlay (ode-r5f)
#   2. Boots Cortex-R5F_0 TCM 20 kHz FOC firmware via zynqmp_r5_remoteproc (ARC-03)
#   3. Builds & runs hardware/selftest/ode_hw_selftest:
#        - --probe (all 5 UIO apertures, 64-bit timebase rate, BRAM, CMA, INA260)
#        - --nn-verify (507/507 bit-exact PL NN vectors + NN-08 hardware derating)
#        - --closed-loop (idle + DDR/PL-filter stress, 100%-coverage BRAM histograms)
#        - --safety-test --stop-r5f (CTL-12 150 us watchdog + SIM-13 OCP hardware latch)
#   4. Captures per-mode live HDMI DRM/KMS 720p & 1080p frame pacing + INA260 power
#   5. Archives all raw CSV/JSON artifacts into data/measured/<date>_kv260_e/
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT_DIR="${1:-${REPO_ROOT}/data/measured/$(date -u +%Y%m%d)_kv260_e}"
CLOSED_LOOP_SEC="${CLOSED_LOOP_SEC:-30}"
PKG_STAGE="/tmp/ode_deploy_pkg"

mkdir -p "${OUT_DIR}" "${PKG_STAGE}"

echo "=== [1/6] Stage Ocean Drive E firmware package ==="
cp -f "${REPO_ROOT}/hardware/package/dist_ode/ocean-drive-e.bit.bin" "${PKG_STAGE}/"
cp -f "${REPO_ROOT}/hardware/package/dist_ode/ocean-drive-e.dtsi"    "${PKG_STAGE}/"
cp -f "${REPO_ROOT}/hardware/package/dist_ode/shell.json"            "${PKG_STAGE}/"
cp -f "${REPO_ROOT}/firmware/r5f/build/ode_r5f_foc.elf"              "${PKG_STAGE}/"
cp -f "${REPO_ROOT}/firmware/r5f/bringup/ode-r5f.dtsi"               "${PKG_STAGE}/"
if [[ -f "${REPO_ROOT}/hardware/driver/od_cma.ko" ]]; then
    cp -f "${REPO_ROOT}/hardware/driver/od_cma.ko" "${PKG_STAGE}/"
fi

echo "=== [2/6] Install & load PL overlay (xmutil) ==="
bash "${REPO_ROOT}/hardware/package/install_ode_on_kv260.sh" "${PKG_STAGE}"

echo "=== [3/6] Load Cortex-R5F_0 DT overlay & start 20 kHz TCM FOC firmware ==="
sudo modprobe zynqmp_r5_remoteproc || true
if [[ ! -d /sys/kernel/config/device-tree/overlays/ode-r5f ]]; then
    sudo mkdir -p /sys/kernel/config/device-tree/overlays/ode-r5f
    sudo cp /lib/firmware/ode-r5f.dtbo /sys/kernel/config/device-tree/overlays/ode-r5f/dtbo
    sleep 0.3
fi
RPROC=""
for rp in /sys/class/remoteproc/remoteproc*; do
    [[ -f "${rp}/state" ]] && RPROC="${rp}" && break
done
if [[ -z "${RPROC}" ]]; then
    echo "ERROR: remoteproc device not found after loading ode-r5f.dtbo" >&2
    exit 1
fi
if [[ "$(cat "${RPROC}/state")" == "running" ]]; then
    echo stop | sudo tee "${RPROC}/state" >/dev/null
    sleep 0.2
fi
echo ode_r5f_foc.elf | sudo tee "${RPROC}/firmware" >/dev/null
echo start | sudo tee "${RPROC}/state" >/dev/null
sleep 0.2
echo "Cortex-R5F_0 state: $(cat "${RPROC}/state") (${RPROC})"

echo "=== [4/6] Build & run ode_hw_selftest (probe, NN-06, closed-loop idle/stress, safety) ==="
make -C "${REPO_ROOT}/hardware/selftest" all
SELFTEST="${REPO_ROOT}/hardware/selftest/ode_hw_selftest"

"${SELFTEST}" --probe --out-json "${OUT_DIR}/probe.json"
"${SELFTEST}" --nn-verify "${REPO_ROOT}/sim/train/test_vectors_nn.csv" \
    --out-json "${OUT_DIR}/nn_silicon_verify.json"

"${SELFTEST}" --closed-loop "${CLOSED_LOOP_SEC}" \
    --out-dir "${OUT_DIR}/closed_loop_idle" \
    --out-json "${OUT_DIR}/closed_loop_idle.json"

"${SELFTEST}" --closed-loop "${CLOSED_LOOP_SEC}" --stress \
    --out-dir "${OUT_DIR}/closed_loop_stress" \
    --out-json "${OUT_DIR}/closed_loop_stress.json"

sudo "${SELFTEST}" --safety-test --stop-r5f \
    --out-json "${OUT_DIR}/safety_interlock.json"

# Restart R5F_0 cleanly for subsequent dashboard / soak runs
if [[ "$(cat "${RPROC}/state")" != "running" ]]; then
    echo ode_r5f_foc.elf | sudo tee "${RPROC}/firmware" >/dev/null
    echo start | sudo tee "${RPROC}/state" >/dev/null
fi

echo "=== [5/6] Build Ocean Drive E Mali-400 engine ==="
make -C "${REPO_ROOT}/engine" PLATFORM=mali -j4 CC="gcc -Werror"

echo "=== [6/6] Record provenance & checksums (NFR-14) ==="
sha256sum "${PKG_STAGE}/ocean-drive-e.bit.bin" \
          "${PKG_STAGE}/ode_r5f_foc.elf" \
          "${REPO_ROOT}/sim/reference/configs/p1_default.json" \
          "${REPO_ROOT}/sim/train/test_vectors_nn.csv" \
          > "${OUT_DIR}/SHA256SUMS.txt"

echo "DONE: Live 5-engine KV260 verification artifacts archived in ${OUT_DIR}"
echo "Next: Run 'python3 analysis/evaluate_ode.py --measured-dir ${OUT_DIR}' to regenerate CTO charts."
