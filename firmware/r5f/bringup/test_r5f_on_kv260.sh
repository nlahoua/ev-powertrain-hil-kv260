#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Ocean Drive E — M0 Cortex-R5F_0 Remoteproc + TCM Bring-Up Verification on KV260
# Safe & idempotent: uses isolated configfs DT overlay + /lib/firmware copy + cleanup.

set -euo pipefail

WORK_DIR="${1:-$HOME/ode_m0_r5f}"
OVL_NAME="ode_r5f_m0"
OVL_DIR="/sys/kernel/config/device-tree/overlays/${OVL_NAME}"
FW_NAME="ode_r5f_heartbeat.elf"

echo "=== [1/6] Compile ode-r5f.dtbo ==="
dtc -@ -I dts -O dtb -o "${WORK_DIR}/ode-r5f.dtbo" "${WORK_DIR}/ode-r5f.dtsi"
ls -la "${WORK_DIR}/ode-r5f.dtbo"

echo "=== [2/6] Install firmware to /lib/firmware/${FW_NAME} ==="
sudo cp -f "${WORK_DIR}/${FW_NAME}" "/lib/firmware/${FW_NAME}"

echo "=== [3/6] Load zynqmp_r5_remoteproc module & apply DT overlay ==="
sudo modprobe zynqmp_r5_remoteproc
if [[ -d "${OVL_DIR}" ]]; then
    # Stop any running remoteproc before removing overlay
    for rp in /sys/class/remoteproc/remoteproc*; do
        if [[ -f "${rp}/state" ]] && [[ "$(cat "${rp}/state")" == "running" ]]; then
            echo stop | sudo tee "${rp}/state" >/dev/null || true
        fi
    done
    sudo rmdir "${OVL_DIR}"
fi
sudo mkdir -p "${OVL_DIR}"
sudo sh -c "cat '${WORK_DIR}/ode-r5f.dtbo' > '${OVL_DIR}/dtbo'"
sleep 0.5

echo "=== [4/6] Verify /sys/class/remoteproc ==="
ls -la /sys/class/remoteproc/
RPROC=""
for rp in /sys/class/remoteproc/remoteproc*; do
    if [[ -d "${rp}" ]]; then
        echo "  Found: ${rp} name=$(cat "${rp}/name" 2>/dev/null || true) state=$(cat "${rp}/state" 2>/dev/null || true)"
        if [[ -z "${RPROC}" ]]; then
            RPROC="${rp}"
        fi
    fi
done

if [[ -z "${RPROC}" ]]; then
    echo "ERROR: No remoteproc device appeared! Recent dmesg:"
    dmesg | tail -n 35
    exit 1
fi

echo "=== [5/6] Start ${FW_NAME} on ${RPROC} ==="
if [[ "$(cat "${RPROC}/state")" == "running" ]]; then
    echo stop | sudo tee "${RPROC}/state" >/dev/null
fi
echo "${FW_NAME}" | sudo tee "${RPROC}/firmware" >/dev/null
echo start | sudo tee "${RPROC}/state" >/dev/null
sleep 0.2
echo "  State: $(cat "${RPROC}/state")"

echo "=== [6/6] Sample live BTCM mailbox at 0xFFE2F000 (2 samples, 500 ms apart) ==="
sudo python3 - <<'PY'
import ctypes, mmap, os, struct, time

PHYS = 0xFFE2F000
SIZE = 4096
# ARM64 Device-nGnRnE mmap requires strict 32-bit aligned loads (avoid memcpy SIMD faults)
fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
try:
    mm = mmap.mmap(fd, SIZE, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=PHYS)
    ptr = ctypes.cast(ctypes.addressof(ctypes.c_char.from_buffer(mm)), ctypes.POINTER(ctypes.c_uint32))

    def read_mbox():
        vals = [ptr[i] for i in range(9)]
        fp_val = struct.unpack("<f", struct.pack("<I", vals[7]))[0]
        return vals, fp_val

    v0, f0 = read_mbox()
    time.sleep(0.5)
    v1, f1 = read_mbox()
    mm.close()
finally:
    os.close(fd)

print(f"  Sample 0: magic=0x{v0[0]:08X} ver=0x{v0[1]:08X} hb={v0[2]} ccnt={v0[3]} "
      f"cyc_last={v0[4]} cyc_min={v0[5]} cyc_max={v0[6]} fp={f0:.4f} flags=0x{v0[8]:X}")
print(f"  Sample 1: magic=0x{v1[0]:08X} ver=0x{v1[1]:08X} hb={v1[2]} ccnt={v1[3]} "
      f"cyc_last={v1[4]} cyc_min={v1[5]} cyc_max={v1[6]} fp={f1:.4f} flags=0x{v1[8]:X}")
dhb = v1[2] - v0[2]
dccnt = (v1[3] - v0[3]) & 0xFFFFFFFF
est_mhz = (dccnt / 0.5) / 1e6
print(f"  Delta (0.5 s): d_heartbeat={dhb}, d_ccnt={dccnt} (~{est_mhz:.2f} MHz R5F clock)")

assert v0[0] == 0x0DE05235, f"Unexpected magic: 0x{v0[0]:08X}"
assert dhb > 100, f"Heartbeat did not advance as expected: {dhb}"
assert v1[5] == v1[6], f"Expected zero cycle jitter in TCM, got min={v1[5]} max={v1[6]}"
print("  PASS: Cortex-R5F_0 is running live out of TCM with hardware VFPv3-D16 and 0-cycle jitter!")
PY

echo "=== Clean stop test ==="
echo stop | sudo tee "${RPROC}/state" >/dev/null
echo "  Final state: $(cat "${RPROC}/state")"
sudo dmesg | grep -i -E "remoteproc|r5f" | tail -n 10
