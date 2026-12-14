#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Ocean Drive E — Reproducible KV260 Determinism & Endurance Soak Campaign Runner
#
# Executes verified live-silicon campaigns on AMD Kria KV260:
#   - Pre-flight: 5-aperture UIO probe, 0-LSB NN-06/NN-08 audit, optional safety audit
#   - 1-hour determinism soak (NFR-01, NFR-02, VAL-06):
#       3,600 s -> 72,000,000 FOC ISR cycles (20 kHz) + 3,600,000,000 HIL steps (1 MHz)
#   - 2-hour endurance soak (NFR-08):
#       7,200 s (2 x 3,600 s seamless legs avoiding 32-bit HIL total-counter saturation)
#       with continuous INA260 power, Xilinx AMS thermal & RSS memory-leak tracking
#   - Full NFR-14 provenance metadata written to meta.json (git commit, config SHA-256,
#     bitstream SHA-256, R5F ELF SHA-256, kernel, CPU governor, pass/fail verdicts)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

MODE="soak-1h"
DURATION_OVERRIDE=""
STRESS_FLAG=0
SKIP_PREFLIGHT=0
RUN_SAFETY=0
SAFETY_STOP_R5F=0
TIMELAPSE=1
POLL_INTERVAL_S=5
OUT_ROOT="${REPO_ROOT}/artifacts/soak"
CONFIG_PATH="${REPO_ROOT}/sim/reference/configs/p1_default.json"
NN_CSV_PATH="${REPO_ROOT}/sim/train/test_vectors_nn.csv"
BITSTREAM_PATH="/lib/firmware/xilinx/ocean-drive-e/ocean-drive-e.bit.bin"
R5F_FW_PATH="/lib/firmware/ode_r5f_foc.elf"
SELFTEST_BIN="${REPO_ROOT}/hardware/selftest/ode_hw_selftest"

usage() {
    cat <<EOF
Usage: $0 [options]

Modes (--mode):
  soak-1h        1-hour determinism soak (3600 s: 72M FOC + 3.6B HIL steps) [default]
  endurance-2h   2-hour endurance soak (7200 s: 2x3600 s legs + continuous RSS/INA260)
  full           Preflight + 1h baseline soak + 1h --stress soak (NFR-11)
  smoke          60 s fast end-to-end verification run

Options:
  --mode <name>            Campaign mode (soak-1h | endurance-2h | full | smoke)
  --duration <sec>         Override per-leg duration in seconds
  --stress                 Enable NFR-11 CPU/DDR/NEON + PL Filter DMA interference
  --timelapse <1..100>     Thermal time-lapse factor (default: 1)
  --run-safety             Include --safety-test in preflight
  --safety-stop-r5f        Also run destructive remoteproc0 halt/recover in safety test (needs root)
  --skip-preflight         Skip --probe and --nn-verify preflight
  --out-root <dir>         Output parent directory (default: ${OUT_ROOT})
  --config <path>          Config JSON for NFR-14 SHA-256 (default: ${CONFIG_PATH})
  --bitstream <path>       Loaded bitstream .bit.bin for SHA-256 (default: ${BITSTREAM_PATH})
  --r5f-fw <path>          Loaded R5F ELF for SHA-256 (default: ${R5F_FW_PATH})
  --nn-csv <path>          Golden NN CSV path (default: ${NN_CSV_PATH})
  --selftest-bin <path>    Path to ode_hw_selftest binary (default: ${SELFTEST_BIN})
  -h, --help               Show this help
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --mode)             MODE="$2"; shift 2 ;;
        --duration)         DURATION_OVERRIDE="$2"; shift 2 ;;
        --stress)           STRESS_FLAG=1; shift ;;
        --timelapse)        TIMELAPSE="$2"; shift 2 ;;
        --run-safety)       RUN_SAFETY=1; shift ;;
        --safety-stop-r5f)  RUN_SAFETY=1; SAFETY_STOP_R5F=1; shift ;;
        --skip-preflight)   SKIP_PREFLIGHT=1; shift ;;
        --out-root)         OUT_ROOT="$2"; shift 2 ;;
        --config)           CONFIG_PATH="$2"; shift 2 ;;
        --bitstream)        BITSTREAM_PATH="$2"; shift 2 ;;
        --r5f-fw)           R5F_FW_PATH="$2"; shift 2 ;;
        --nn-csv)           NN_CSV_PATH="$2"; shift 2 ;;
        --selftest-bin)     SELFTEST_BIN="$2"; shift 2 ;;
        -h|--help)          usage; exit 0 ;;
        *)                  echo "ERROR: Unknown option: $1" >&2; usage; exit 2 ;;
    esac
done

sha256_or_missing() {
    local p="$1"
    if [[ -f "$p" ]]; then
        sha256sum "$p" | awk '{print $1}'
    else
        echo "MISSING"
    fi
}

find_hwmon_by_name() {
    local pat="$1"
    local d name
    for d in /sys/class/hwmon/hwmon*; do
        [[ -r "${d}/name" ]] || continue
        name="$(tr -d '\r\n' < "${d}/name")"
        if [[ "${name}" == *"${pat}"* ]]; then
            echo "${d}"
            return 0
        fi
    done
    return 1
}

read_sysfs_num() {
    local p="$1"
    if [[ -r "$p" ]]; then
        tr -d '\r\n ' < "$p"
    else
        echo "0"
    fi
}

MON_PID=""
cleanup() {
    if [[ -n "${MON_PID}" ]] && kill -0 "${MON_PID}" 2>/dev/null; then
        kill "${MON_PID}" 2>/dev/null || true
        wait "${MON_PID}" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

# Ensure ode_hw_selftest binary exists (build on board if needed)
if [[ ! -x "${SELFTEST_BIN}" ]]; then
    echo "[soak] Building ode_hw_selftest in ${REPO_ROOT}/hardware/selftest..."
    make -C "${REPO_ROOT}/hardware/selftest" ode_hw_selftest
fi
if [[ ! -x "${SELFTEST_BIN}" ]]; then
    echo "ERROR: ode_hw_selftest binary not found or not executable: ${SELFTEST_BIN}" >&2
    exit 1
fi

UTC_TAG="$(date -u +%Y%m%dT%H%M%SZ)"
UTC_START="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
RUN_DIR="${OUT_ROOT}/${UTC_TAG}_${MODE}"
mkdir -p "${RUN_DIR}"

echo "========================================================================"
echo " Ocean Drive E — KV260 Hardware Soak Campaign"
echo "   Mode      : ${MODE} (stress=${STRESS_FLAG}, timelapse=${TIMELAPSE}x)"
echo "   Run Dir   : ${RUN_DIR}"
echo "   UTC Start : ${UTC_START}"
echo "========================================================================"

# Collect NFR-14 provenance metadata before starting
GIT_COMMIT="$(git -C "${REPO_ROOT}" rev-parse HEAD 2>/dev/null || echo 'UNKNOWN')"
GIT_DIRTY="$(git -C "${REPO_ROOT}" status --porcelain 2>/dev/null | wc -l | tr -d ' ')"
CONFIG_SHA="$(sha256_or_missing "${CONFIG_PATH}")"
BITSTREAM_SHA="$(sha256_or_missing "${BITSTREAM_PATH}")"
R5F_FW_SHA="$(sha256_or_missing "${R5F_FW_PATH}")"
SELFTEST_SHA="$(sha256_or_missing "${SELFTEST_BIN}")"
NN_CSV_SHA="$(sha256_or_missing "${NN_CSV_PATH}")"
HOST_UNAME="$(uname -a)"
OS_PRETTY="$(awk -F= '/^PRETTY_NAME=/{gsub(/"/,"",$2); print $2}' /etc/os-release 2>/dev/null || echo 'Linux')"
CPU_GOV="$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null || echo 'unknown')"
FPGA_STATE="$(cat /sys/class/fpga_manager/fpga0/state 2>/dev/null || echo 'unknown')"
RPROC_STATE="$(cat /sys/class/remoteproc/remoteproc0/state 2>/dev/null || echo 'unknown')"

echo "[soak] Provenance:"
echo "  git_commit    : ${GIT_COMMIT} (dirty_files=${GIT_DIRTY})"
echo "  config_sha256 : ${CONFIG_SHA}"
echo "  bit_sha256    : ${BITSTREAM_SHA}"
echo "  r5f_sha256    : ${R5F_FW_SHA}"
echo "  fpga0/rproc0  : ${FPGA_STATE} / ${RPROC_STATE} | cpu_gov=${CPU_GOV}"

if [[ "${FPGA_STATE}" != "operating" ]]; then
    echo "WARN: fpga0 state is '${FPGA_STATE}' (expected 'operating')." >&2
fi
if [[ "${RPROC_STATE}" != "running" ]]; then
    echo "WARN: remoteproc0 state is '${RPROC_STATE}' (expected 'running' with ode_r5f_foc.elf)." >&2
fi

# Discover hwmon sensors once
INA_DIR="$(find_hwmon_by_name ina260 || true)"
AMS_DIR="$(find_hwmon_by_name ams || true)"
echo "[soak] Sensors: INA260=${INA_DIR:-NONE} | AMS=${AMS_DIR:-NONE}"

# Start continuous background INA260 + AMS + RSS memory-leak monitor
SYS_CSV="${RUN_DIR}/system_rss_power.csv"
PID_FILE="${RUN_DIR}/.active_child.pid"
echo "timestamp_utc,t_rel_s,child_pid,rss_kb,vmsize_kb,mem_avail_mb,cma_free_mb,ina_power_w,ina_volt_v,ina_curr_a,ams_lpd_c,ams_fpd_c,ams_pl_c" > "${SYS_CSV}"

start_monitor() {
    local t0_epoch
    t0_epoch="$(date +%s)"
    while true; do
        local now_utc now_ep t_rel cpid rss_kb vmsz_kb mem_avail_kb cma_free_kb
        local p_uw v_mv i_ma t1_mc t2_mc t3_mc
        now_utc="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
        now_ep="$(date +%s)"
        t_rel=$((now_ep - t0_epoch))
        cpid=0
        rss_kb=0
        vmsz_kb=0
        if [[ -r "${PID_FILE}" ]]; then
            cpid="$(tr -d '\r\n ' < "${PID_FILE}" || echo 0)"
            if [[ "${cpid}" =~ ^[0-9]+$ ]] && [[ "${cpid}" -gt 0 ]] && [[ -r "/proc/${cpid}/status" ]]; then
                rss_kb="$(awk '/^VmRSS:/{print $2}' "/proc/${cpid}/status" 2>/dev/null || echo 0)"
                vmsz_kb="$(awk '/^VmSize:/{print $2}' "/proc/${cpid}/status" 2>/dev/null || echo 0)"
                rss_kb="${rss_kb:-0}"
                vmsz_kb="${vmsz_kb:-0}"
            fi
        fi
        mem_avail_kb="$(awk '/^MemAvailable:/{print $2}' /proc/meminfo 2>/dev/null || echo 0)"
        cma_free_kb="$(awk '/^CmaFree:/{print $2}' /proc/meminfo 2>/dev/null || echo 0)"
        p_uw="$( [[ -n "${INA_DIR}" ]] && read_sysfs_num "${INA_DIR}/power1_input" || echo 0 )"
        v_mv="$( [[ -n "${INA_DIR}" ]] && read_sysfs_num "${INA_DIR}/in1_input"    || echo 0 )"
        i_ma="$( [[ -n "${INA_DIR}" ]] && read_sysfs_num "${INA_DIR}/curr1_input"  || echo 0 )"
        t1_mc="$( [[ -n "${AMS_DIR}" ]] && read_sysfs_num "${AMS_DIR}/temp1_input" || echo 0 )"
        t2_mc="$( [[ -n "${AMS_DIR}" ]] && read_sysfs_num "${AMS_DIR}/temp2_input" || echo 0 )"
        t3_mc="$( [[ -n "${AMS_DIR}" ]] && read_sysfs_num "${AMS_DIR}/temp3_input" || echo 0 )"

        awk -v ts="${now_utc}" -v tr="${t_rel}" -v pid="${cpid}" \
            -v rss="${rss_kb}" -v vms="${vmsz_kb}" \
            -v ma="${mem_avail_kb:-0}" -v cf="${cma_free_kb:-0}" \
            -v puw="${p_uw:-0}" -v vmv="${v_mv:-0}" -v ima="${i_ma:-0}" \
            -v t1="${t1_mc:-0}" -v t2="${t2_mc:-0}" -v t3="${t3_mc:-0}" \
            'BEGIN {
                printf "%s,%d,%d,%d,%d,%.2f,%.2f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f\n",
                    ts, tr, pid, rss, vms, ma/1024.0, cf/1024.0,
                    puw/1e6, vmv/1e3, ima/1e3, t1/1e3, t2/1e3, t3/1e3;
            }' >> "${SYS_CSV}"
        sleep "${POLL_INTERVAL_S}"
    done
}

start_monitor &
MON_PID=$!

OVERALL_RC=0
PROBE_PASS="skipped"
NN_PASS="skipped"
SAFETY_PASS="skipped"
LEGS_JSON=""

run_tracked_cmd() {
    local log_file="$1"
    shift
    "$@" > >(tee "${log_file}") 2>&1 &
    local pid=$!
    echo "${pid}" > "${PID_FILE}"
    local rc=0
    wait "${pid}" || rc=$?
    echo "0" > "${PID_FILE}"
    return "${rc}"
}

# ---- Phase 1: Pre-flight Verification ----
if [[ "${SKIP_PREFLIGHT}" -eq 0 ]]; then
    echo ""
    echo "=== [Preflight 1/2] Hardware 5-Aperture Probe ==="
    if run_tracked_cmd "${RUN_DIR}/probe.log" \
        "${SELFTEST_BIN}" --probe --out-json "${RUN_DIR}/probe.json"; then
        PROBE_PASS="true"
    else
        PROBE_PASS="false"
        OVERALL_RC=1
    fi

    if [[ -f "${NN_CSV_PATH}" ]]; then
        echo ""
        echo "=== [Preflight 2/2] Silicon NN-06 0-LSB & NN-08 Derating Audit ==="
        if run_tracked_cmd "${RUN_DIR}/nn_verify.log" \
            "${SELFTEST_BIN}" --nn-verify "${NN_CSV_PATH}" --out-json "${RUN_DIR}/nn_verify.json"; then
            NN_PASS="true"
        else
            NN_PASS="false"
            OVERALL_RC=1
        fi
    else
        echo "WARN: Golden NN CSV missing at ${NN_CSV_PATH}; skipping --nn-verify." >&2
    fi

    if [[ "${RUN_SAFETY}" -eq 1 ]]; then
        echo ""
        echo "=== [Preflight Extra] CTL-12 Watchdog & SIM-13 OCP Safety Test ==="
        SAFETY_ARGS=(--safety-test --out-json "${RUN_DIR}/safety_test.json")
        if [[ "${SAFETY_STOP_R5F}" -eq 1 ]]; then
            SAFETY_ARGS+=(--stop-r5f)
        fi
        if run_tracked_cmd "${RUN_DIR}/safety_test.log" "${SELFTEST_BIN}" "${SAFETY_ARGS[@]}"; then
            SAFETY_PASS="true"
        else
            SAFETY_PASS="false"
            OVERALL_RC=1
        fi
    fi
fi

run_soak_leg() {
    local leg_name="$1"
    local dur_s="$2"
    local stress_on="$3"
    local leg_dir="${RUN_DIR}/${leg_name}"
    mkdir -p "${leg_dir}"

    echo ""
    echo "=== [Soak Leg: ${leg_name}] duration=${dur_s}s stress=${stress_on} timelapse=${TIMELAPSE}x ==="
    local args=(--closed-loop "${dur_s}" --timelapse "${TIMELAPSE}" --out-dir "${leg_dir}" --out-json "${leg_dir}/summary.json")
    if [[ "${stress_on}" -eq 1 ]]; then
        args+=(--stress)
    fi

    local leg_pass="true"
    if ! run_tracked_cmd "${leg_dir}/console.log" "${SELFTEST_BIN}" "${args[@]}"; then
        leg_pass="false"
        OVERALL_RC=1
    fi

    local entry
    entry="$(printf '{"name": "%s", "duration_s": %s, "stress": %s, "pass": %s, "summary_json": "%s/summary.json"}' \
        "${leg_name}" "${dur_s}" "$( [[ "${stress_on}" -eq 1 ]] && echo true || echo false )" \
        "${leg_pass}" "${leg_name}")"
    if [[ -n "${LEGS_JSON}" ]]; then
        LEGS_JSON="${LEGS_JSON}, ${entry}"
    else
        LEGS_JSON="${entry}"
    fi
}

# ---- Phase 2: Execute Selected Soak Campaign ----
case "${MODE}" in
    smoke)
        DUR="${DURATION_OVERRIDE:-60}"
        run_soak_leg "smoke_${DUR}s" "${DUR}" "${STRESS_FLAG}"
        ;;
    soak-1h)
        DUR="${DURATION_OVERRIDE:-3600}"
        run_soak_leg "soak_1h_${DUR}s" "${DUR}" "${STRESS_FLAG}"
        ;;
    endurance-2h)
        # Two seamless 3600 s legs (7200 s total) prevent uint32 hist_hil_step total saturation (>4.294e9)
        LEG_DUR="${DURATION_OVERRIDE:-3600}"
        run_soak_leg "endurance_leg1_${LEG_DUR}s" "${LEG_DUR}" "${STRESS_FLAG}"
        run_soak_leg "endurance_leg2_${LEG_DUR}s" "${LEG_DUR}" "${STRESS_FLAG}"
        ;;
    full)
        DUR="${DURATION_OVERRIDE:-3600}"
        run_soak_leg "baseline_1h_${DUR}s" "${DUR}" 0
        run_soak_leg "stress_1h_${DUR}s"   "${DUR}" 1
        ;;
    *)
        echo "ERROR: Invalid --mode '${MODE}'" >&2
        exit 2
        ;;
esac

# Stop monitor cleanly before summarizing CSV
cleanup
MON_PID=""
rm -f "${PID_FILE}"

UTC_END="$(date -u +%Y-%m-%dT%H:%M:%SZ)"

# Summarize RSS memory leak & INA260 power from system_rss_power.csv
SYS_STATS="$(awk -F',' '
NR == 1 { next }
{
    n++;
    t = $2 + 0;
    rss = $4 + 0;
    ma = $6 + 0;
    cf = $7 + 0;
    pw = $8 + 0;
    vv = $9 + 0;
    ia = $10 + 0;
    tpl = $13 + 0;
    if (n == 1) { ma_start = ma; cf_start = cf; }
    ma_end = ma; cf_end = cf;
    if (rss > 0) {
        if (rss_n == 0) { rss_first = rss; t_rss_first = t; }
        rss_last = rss; t_rss_last = t;
        if (rss > rss_max) rss_max = rss;
        rss_n++;
    }
    if (pw > 0) {
        if (pw_n == 0 || pw < pw_min) pw_min = pw;
        if (pw > pw_max) pw_max = pw;
        pw_sum += pw; vv_sum += vv; ia_sum += ia; pw_n++;
    }
    if (tpl > tpl_max) tpl_max = tpl;
}
END {
    dt_hr = (t_rss_last > t_rss_first) ? ((t_rss_last - t_rss_first) / 3600.0) : 0.0;
    drift_mb = (rss_n > 1) ? ((rss_last - rss_first) / 1024.0) : 0.0;
    drift_mb_hr = (dt_hr > 0.001) ? (drift_mb / dt_hr) : 0.0;
    pw_avg = (pw_n > 0) ? (pw_sum / pw_n) : 0.0;
    vv_avg = (pw_n > 0) ? (vv_sum / pw_n) : 0.0;
    ia_avg = (pw_n > 0) ? (ia_sum / pw_n) : 0.0;
    leak_ok = (drift_mb <= 5.0) ? "true" : "false";
    printf "%d %d %d %.4f %.4f %s %.2f %.2f %.2f %.2f %d %.4f %.4f %.4f %.4f %.4f %.2f",
        rss_first+0, rss_last+0, rss_max+0, drift_mb, drift_mb_hr, leak_ok,
        ma_start+0, ma_end+0, cf_start+0, cf_end+0,
        pw_n+0, pw_avg, pw_min+0, pw_max+0, vv_avg, ia_avg, tpl_max+0;
}' "${SYS_CSV}")"

read -r RSS_FIRST RSS_LAST RSS_MAX RSS_DRIFT_MB RSS_DRIFT_MB_HR RSS_LEAK_OK \
        MEM_AVAIL_START MEM_AVAIL_END CMA_FREE_START CMA_FREE_END \
        INA_N INA_AVG_W INA_MIN_W INA_MAX_W INA_AVG_V INA_AVG_A AMS_PL_MAX <<< "${SYS_STATS}"

if [[ "${RSS_LEAK_OK}" != "true" ]]; then
    OVERALL_RC=1
fi

META_JSON="${RUN_DIR}/meta.json"
cat > "${META_JSON}" <<EOF
{
  "spdx_license_identifier": "MIT",
  "project": "Ocean Drive E",
  "schema_version": "1.0.0",
  "mode": "${MODE}",
  "utc_start": "${UTC_START}",
  "utc_end": "${UTC_END}",
  "overall_pass": $( [[ "${OVERALL_RC}" -eq 0 ]] && echo "true" || echo "false" ),
  "provenance_nfr14": {
    "git_commit": "${GIT_COMMIT}",
    "git_dirty_files": ${GIT_DIRTY},
    "config_path": "${CONFIG_PATH}",
    "config_sha256": "${CONFIG_SHA}",
    "bitstream_path": "${BITSTREAM_PATH}",
    "bitstream_sha256": "${BITSTREAM_SHA}",
    "r5f_firmware_path": "${R5F_FW_PATH}",
    "r5f_firmware_sha256": "${R5F_FW_SHA}",
    "selftest_bin_path": "${SELFTEST_BIN}",
    "selftest_bin_sha256": "${SELFTEST_SHA}",
    "nn_csv_path": "${NN_CSV_PATH}",
    "nn_csv_sha256": "${NN_CSV_SHA}",
    "host_uname": "${HOST_UNAME}",
    "os_pretty_name": "${OS_PRETTY}",
    "cpu_governor": "${CPU_GOV}",
    "fpga0_state": "${FPGA_STATE}",
    "remoteproc0_state": "${RPROC_STATE}"
  },
  "campaign_params": {
    "stress": $( [[ "${STRESS_FLAG}" -eq 1 ]] && echo "true" || echo "false" ),
    "timelapse": ${TIMELAPSE},
    "poll_interval_s": ${POLL_INTERVAL_S}
  },
  "preflight": {
    "probe_pass": "${PROBE_PASS}",
    "nn_verify_pass": "${NN_PASS}",
    "safety_test_pass": "${SAFETY_PASS}"
  },
  "legs": [${LEGS_JSON}],
  "endurance_nfr08": {
    "rss_first_kb": ${RSS_FIRST},
    "rss_last_kb": ${RSS_LAST},
    "rss_max_kb": ${RSS_MAX},
    "rss_drift_mb": ${RSS_DRIFT_MB},
    "rss_drift_mb_per_hr": ${RSS_DRIFT_MB_HR},
    "rss_leak_ok": ${RSS_LEAK_OK},
    "mem_avail_start_mb": ${MEM_AVAIL_START},
    "mem_avail_end_mb": ${MEM_AVAIL_END},
    "cma_free_start_mb": ${CMA_FREE_START},
    "cma_free_end_mb": ${CMA_FREE_END}
  },
  "power_thermal": {
    "ina260_samples": ${INA_N},
    "ina260_avg_w": ${INA_AVG_W},
    "ina260_min_w": ${INA_MIN_W},
    "ina260_max_w": ${INA_MAX_W},
    "ina260_avg_v": ${INA_AVG_V},
    "ina260_avg_a": ${INA_AVG_A},
    "ams_pl_max_c": ${AMS_PL_MAX}
  }
}
EOF

echo ""
echo "========================================================================"
echo " Ocean Drive E Soak Campaign Complete"
echo "   Overall Verdict : $( [[ "${OVERALL_RC}" -eq 0 ]] && echo "PASS" || echo "FAIL" )"
echo "   RSS Leak Check  : first=${RSS_FIRST} KB last=${RSS_LAST} KB max=${RSS_MAX} KB drift=${RSS_DRIFT_MB} MB (${RSS_DRIFT_MB_HR} MB/hr) -> ${RSS_LEAK_OK}"
echo "   INA260 Power    : avg=${INA_AVG_W} W (min=${INA_MIN_W} W, max=${INA_MAX_W} W) | AMS PL max=${AMS_PL_MAX} C"
echo "   Provenance JSON : ${META_JSON}"
echo "========================================================================"
exit "${OVERALL_RC}"
