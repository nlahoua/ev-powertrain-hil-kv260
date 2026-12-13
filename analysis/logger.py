#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Synchronized hardware telemetry logger for Ocean Drive KV260.

Collects Linux /proc and sysfs telemetry (CPU per-core load & cpufreq, RAM/CMA,
INA260 SOM power/voltage/current, Xilinx AMS LPD/FPD/PL temperatures & voltages)
with UTC ISO 8601 timestamps, writes provenance metadata to meta.json, and
optionally ingests engine --log-csv and OCEAN_STATS=2 logs.

Note on [PATH] discovery:
  On Ubuntu 24.04 (6.8.0-1015-xilinx), hwmon indices (/sys/class/hwmon/hwmonN)
  and IIO device indices depend on kernel probe order. This logger scans hwmon
  `name` attributes for `ina260` and `ams`/`xilinx_ams` and falls back to
  explicit --ina260-dir / --ams-dir overrides ([PATH] placeholders in docs).
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import glob
import hashlib
import json
import math
import os
import platform
import re
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


DEFAULT_PL_CLK_HZ = 142_857_143  # Vivado routed clk_pl_0 (7.000 ns period)

CSV_COLUMNS = [
    "timestamp_utc",
    "t_rel_s",
    "scenario_id",
    "run_id",
    "synthetic",
    "cpu_pct",
    "cpu0_pct",
    "cpu1_pct",
    "cpu2_pct",
    "cpu3_pct",
    "cpu0_freq_mhz",
    "cpu1_freq_mhz",
    "cpu2_freq_mhz",
    "cpu3_freq_mhz",
    "mem_total_mb",
    "mem_available_mb",
    "mem_used_mb",
    "cma_total_mb",
    "cma_free_mb",
    "power_mw",
    "voltage_mv",
    "current_ma",
    "temp_lpd_c",
    "temp_fpd_c",
    "temp_pl_c",
    "ams_vcc_pspll_mv",
    "ams_vcc_psintlp_mv",
    "ams_vcc_psintfp_mv",
    "ams_vccint_mv",
    # Optional synchronized engine / OCEAN_STATS columns
    "dyn_tier",
    "vp_w",
    "vp_h",
    "fps",
    "frame_ms",
    "late_frames",
    "draws",
    "verts",
    "fpga_on",
    "fpga_preset",
    "fpga_cycles",
    "fpga_ms",
]


def utc_now_iso() -> str:
    return dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%fZ")


def read_text(path: Path) -> Optional[str]:
    try:
        return path.read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return None


def read_float(path: Path, scale: float = 1.0) -> Optional[float]:
    raw = read_text(path)
    if raw is None or raw == "":
        return None
    try:
        return float(raw.split()[0]) * scale
    except ValueError:
        return None


def read_proc_stat() -> Dict[str, Tuple[int, int]]:
    """Return {cpu_label: (idle_ticks, total_ticks)} from /proc/stat."""
    out: Dict[str, Tuple[int, int]] = {}
    text = read_text(Path("/proc/stat"))
    if not text:
        return out
    for line in text.splitlines():
        if not line.startswith("cpu"):
            continue
        parts = line.split()
        label = parts[0]
        if label != "cpu" and not re.fullmatch(r"cpu\d+", label):
            continue
        nums = [int(x) for x in parts[1:] if x.isdigit()]
        if len(nums) < 4:
            continue
        idle = nums[3] + (nums[4] if len(nums) > 4 else 0)
        total = sum(nums)
        out[label] = (idle, total)
    return out


def compute_cpu_pcts(
    prev: Dict[str, Tuple[int, int]], curr: Dict[str, Tuple[int, int]]
) -> Dict[str, Optional[float]]:
    res: Dict[str, Optional[float]] = {}
    for key in ("cpu", "cpu0", "cpu1", "cpu2", "cpu3"):
        if key not in prev or key not in curr:
            res[key] = None
            continue
        p_idle, p_tot = prev[key]
        c_idle, c_tot = curr[key]
        d_tot = c_tot - p_tot
        d_idle = c_idle - p_idle
        if d_tot <= 0:
            res[key] = None
            continue
        pct = max(0.0, min(100.0, 100.0 * float(d_tot - d_idle) / float(d_tot)))
        res[key] = round(pct, 2)
    return res


def read_cpufreq_mhz() -> Dict[str, Optional[float]]:
    freqs: Dict[str, Optional[float]] = {}
    for idx in range(4):
        base = Path(f"/sys/devices/system/cpu/cpu{idx}/cpufreq")
        val = read_float(base / "scaling_cur_freq", scale=0.001)
        if val is None:
            val = read_float(base / "cpuinfo_cur_freq", scale=0.001)
        freqs[f"cpu{idx}_freq_mhz"] = round(val, 2) if val is not None else None
    return freqs


def read_mem_and_cma() -> Dict[str, Optional[float]]:
    res: Dict[str, Optional[float]] = {
        "mem_total_mb": None,
        "mem_available_mb": None,
        "mem_used_mb": None,
        "cma_total_mb": None,
        "cma_free_mb": None,
    }
    text = read_text(Path("/proc/meminfo"))
    if text:
        kv: Dict[str, float] = {}
        for line in text.splitlines():
            m = re.match(r"^([A-Za-z0-9_()]+):\s+(\d+)\s+kB", line)
            if m:
                kv[m.group(1)] = float(m.group(2)) / 1024.0
        if "MemTotal" in kv:
            res["mem_total_mb"] = round(kv["MemTotal"], 2)
        if "MemAvailable" in kv:
            res["mem_available_mb"] = round(kv["MemAvailable"], 2)
        if res["mem_total_mb"] is not None and res["mem_available_mb"] is not None:
            res["mem_used_mb"] = round(res["mem_total_mb"] - res["mem_available_mb"], 2)
        if "CmaTotal" in kv:
            res["cma_total_mb"] = round(kv["CmaTotal"], 2)
        if "CmaFree" in kv:
            res["cma_free_mb"] = round(kv["CmaFree"], 2)

    # Optional /proc/cma* probe if kernel exposes custom CMA proc entries
    if res["cma_free_mb"] is None:
        for cma_path in sorted(glob.glob("/proc/cma*")):
            cma_text = read_text(Path(cma_path))
            if cma_text:
                m_free = re.search(r"free[:\s]+(\d+)", cma_text, re.IGNORECASE)
                if m_free:
                    res["cma_free_mb"] = round(float(m_free.group(1)) / (1024.0 * 1024.0), 2)
                    break
    return res


def discover_hwmon_dirs(
    ina260_override: Optional[str], ams_override: Optional[str]
) -> Dict[str, str]:
    """Locate INA260 and Xilinx AMS hwmon directories dynamically."""
    paths: Dict[str, str] = {
        "ina260_dir": ina260_override or "[PATH: /sys/class/hwmon/hwmonN (name=ina260*) not found]",
        "ams_dir": ams_override or "[PATH: /sys/class/hwmon/hwmonN (name=ams*) not found]",
        "thermal_fallback": "[PATH: /sys/class/thermal/thermal_zone0/temp not found]",
    }

    if not ina260_override or not ams_override:
        for hw_dir in sorted(Path("/sys/class/hwmon").glob("hwmon*")):
            name = (read_text(hw_dir / "name") or "").lower()
            if not ina260_override and name.startswith("ina260"):
                paths["ina260_dir"] = str(hw_dir)
            if not ams_override and (name.startswith("ams") or "xilinx_ams" in name):
                paths["ams_dir"] = str(hw_dir)

    tz0 = Path("/sys/class/thermal/thermal_zone0/temp")
    if tz0.exists():
        paths["thermal_fallback"] = str(tz0)

    return paths


def read_ina260(ina_dir_str: str) -> Dict[str, Optional[float]]:
    out: Dict[str, Optional[float]] = {
        "power_mw": None,
        "voltage_mv": None,
        "current_ma": None,
    }
    if ina_dir_str.startswith("[PATH"):
        return out
    ina_dir = Path(ina_dir_str)
    if not ina_dir.is_dir():
        return out

    # hwmon standard: power1_input is microwatts -> mW, in1_input is mV, curr1_input is mA
    pwr_uw = read_float(ina_dir / "power1_input")
    if pwr_uw is not None and 0.0 <= pwr_uw < 100_000_000.0:
        out["power_mw"] = round(pwr_uw / 1000.0, 2)

    volt_mv = read_float(ina_dir / "in1_input")
    if volt_mv is None:
        volt_mv = read_float(ina_dir / "in0_input")
    if volt_mv is not None and 0.0 <= volt_mv < 50_000.0:
        out["voltage_mv"] = round(volt_mv, 2)

    curr_ma = read_float(ina_dir / "curr1_input")
    if curr_ma is not None and -50_000.0 <= curr_ma < 50_000.0:
        out["current_ma"] = round(curr_ma, 2)

    return out


def read_ams(ams_dir_str: str, thermal_fallback: str) -> Dict[str, Optional[float]]:
    out: Dict[str, Optional[float]] = {
        "temp_lpd_c": None,
        "temp_fpd_c": None,
        "temp_pl_c": None,
        "ams_vcc_pspll_mv": None,
        "ams_vcc_psintlp_mv": None,
        "ams_vcc_psintfp_mv": None,
        "ams_vccint_mv": None,
    }
    if not ams_dir_str.startswith("[PATH"):
        ams_dir = Path(ams_dir_str)
        if ams_dir.is_dir():
            # Matches hud.c convention on KV260 (temp1=LPD, temp2=FPD, temp3=PL)
            for idx, col in ((1, "temp_lpd_c"), (2, "temp_fpd_c"), (3, "temp_pl_c")):
                val_mc = read_float(ams_dir / f"temp{idx}_input")
                if val_mc is not None and 0.0 < val_mc < 150_000.0:
                    out[col] = round(val_mc * 0.001, 2)

            # Optional AMS rail voltages ([PATH] channel mapping varies by kernel DTS)
            for idx, col in (
                (0, "ams_vcc_pspll_mv"),
                (1, "ams_vcc_psintlp_mv"),
                (2, "ams_vcc_psintfp_mv"),
                (3, "ams_vccint_mv"),
            ):
                val_mv = read_float(ams_dir / f"in{idx}_input")
                if val_mv is not None and 0.0 < val_mv < 10_000.0:
                    out[col] = round(val_mv, 2)

    if out["temp_fpd_c"] is None and not thermal_fallback.startswith("[PATH"):
        val_mc = read_float(Path(thermal_fallback))
        if val_mc is not None and 0.0 < val_mc < 150_000.0:
            out["temp_fpd_c"] = round(val_mc * 0.001, 2)

    return out


def generate_mock_sample(t_rel: float, scenario_id: str) -> Dict[str, Optional[float]]:
    """Deterministic synthetic readings for offline --mock-sysfs validation."""
    phase = 0.5 * math.sin(t_rel * 0.7)
    base_power = {"S0": 2850.0, "S1": 3620.0, "S2": 3690.0, "S3": 3920.0, "S4": 4110.0, "S5": 3950.0}.get(
        scenario_id, 3850.0
    )
    voltage_mv = round(12000.0 + 12.0 * math.cos(t_rel * 0.4), 2)
    power_mw = round(base_power + 85.0 * phase, 2)
    current_ma = round((power_mw * 1000.0) / voltage_mv, 2)
    cpu_base = {"S0": 6.5, "S1": 18.0, "S2": 20.5, "S3": 23.5, "S4": 24.5, "S5": 23.0}.get(scenario_id, 22.0)
    return {
        "cpu_pct": round(cpu_base + 2.5 * abs(phase), 2),
        "cpu0_pct": round(cpu_base + 5.0 * abs(phase), 2),
        "cpu1_pct": round(cpu_base * 0.9, 2),
        "cpu2_pct": round(cpu_base * 0.85, 2),
        "cpu3_pct": round(cpu_base * 0.8, 2),
        "cpu0_freq_mhz": 1333.33,
        "cpu1_freq_mhz": 1333.33,
        "cpu2_freq_mhz": 1333.33,
        "cpu3_freq_mhz": 1333.33,
        "mem_total_mb": 3920.0,
        "mem_available_mb": 2650.0,
        "mem_used_mb": 1270.0,
        "cma_total_mb": 512.0,
        "cma_free_mb": 468.0,
        "power_mw": power_mw,
        "voltage_mv": voltage_mv,
        "current_ma": current_ma,
        "temp_lpd_c": round(24.8 + 0.03 * t_rel, 2),
        "temp_fpd_c": round(25.4 + 0.04 * t_rel, 2),
        "temp_pl_c": round(23.8 + 0.035 * t_rel, 2),
        "ams_vcc_pspll_mv": 1200.0,
        "ams_vcc_psintlp_mv": 850.0,
        "ams_vcc_psintfp_mv": 850.0,
        "ams_vccint_mv": 850.0,
    }


def load_engine_csv(path: Optional[str]) -> List[Dict[str, Any]]:
    if not path:
        return []
    p = Path(path)
    if not p.is_file():
        print(f"[logger] WARNING: --engine-csv '{path}' not found; skipping.", file=sys.stderr)
        return []
    rows: List[Dict[str, Any]] = []
    with p.open("r", encoding="utf-8", newline="") as fh:
        for row in csv.DictReader(fh):
            try:
                t = float(row.get("sim_t", "0") or 0.0)
            except ValueError:
                continue
            rows.append({"t": t, "row": row})
    return rows


def load_ocean_stats_log(path: Optional[str]) -> List[Dict[str, Any]]:
    """Parse OCEAN_STATS=1/2 [loop] lines emitted by main.c."""
    if not path:
        return []
    p = Path(path)
    if not p.is_file():
        print(f"[logger] WARNING: --ocean-stats-log '{path}' not found; skipping.", file=sys.stderr)
        return []
    pattern = re.compile(
        r"late frames\s+(\d+)"
    )
    entries: List[Dict[str, Any]] = []
    idx = 0
    for line in p.read_text(encoding="utf-8", errors="replace").splitlines():
        m = pattern.search(line)
        if m:
            entries.append({"seq": idx, "late_frames": int(m.group(1))})
            idx += 1
    return entries


def find_nearest_engine_row(
    engine_rows: List[Dict[str, Any]], target_t: float, max_delta_s: float = 1.0
) -> Optional[Dict[str, str]]:
    if not engine_rows:
        return None
    best = min(engine_rows, key=lambda item: abs(item["t"] - target_t))
    if abs(best["t"] - target_t) <= max_delta_s:
        return best["row"]
    return None


def collect_provenance_meta(
    args: argparse.Namespace,
    sysfs_paths: Dict[str, str],
    out_dir: Path,
    sample_count: int,
    synthetic: bool,
) -> Dict[str, Any]:
    git_commit = "unknown"
    try:
        git_commit = (
            subprocess.check_output(
                ["git", "rev-parse", "HEAD"],
                stderr=subprocess.DEVNULL,
                text=True,
            ).strip()
            or "unknown"
        )
    except Exception:
        pass

    os_name = platform.platform()
    os_release = read_text(Path("/etc/os-release"))
    if os_release:
        m = re.search(r'^PRETTY_NAME="([^"]+)"', os_release, re.MULTILINE)
        if m:
            os_name = m.group(1)

    boot_firmware = read_text(Path("/sys/firmware/devicetree/base/model")) or "unknown"
    boot_firmware = boot_firmware.replace("\x00", "").strip() or "unknown"

    bitstream_hash = "unknown"
    bit_candidates: List[Path] = []
    if args.bitstream_path:
        bit_candidates.append(Path(args.bitstream_path))
    bit_candidates.extend(sorted(Path("/lib/firmware/xilinx").glob("*/*.bit.bin")))
    for bp in bit_candidates:
        if bp.is_file():
            h = hashlib.sha256()
            with bp.open("rb") as fh:
                for chunk in iter(lambda: fh.read(65536), b""):
                    h.update(chunk)
            bitstream_hash = f"sha256:{h.hexdigest()}"
            break

    pl_clk_hz = args.pl_clk_hz
    for clk_cand in (
        Path("/sys/kernel/debug/clk/fclk0/clk_rate"),
        Path("/sys/class/fclk/fclk0/set_rate"),
    ):
        rate = read_float(clk_cand)
        if rate is not None and rate > 1_000_000:
            pl_clk_hz = int(round(rate))
            break

    return {
        "schema_version": "1.0",
        "scenario_id": args.scenario,
        "run_id": args.run_id,
        "synthetic": synthetic,
        "created_utc": utc_now_iso(),
        "git_commit": git_commit,
        "os": os_name,
        "kernel": platform.release(),
        "boot_firmware": boot_firmware,
        "bitstream_hash": bitstream_hash,
        "pl_clk_hz": pl_clk_hz,
        "quality": args.quality,
        "ambient_temp_c": args.ambient_temp_c,
        "clock_offset_sec": args.clock_offset_sec,
        "sample_hz": args.sample_hz,
        "samples_written": sample_count,
        "output_dir": str(out_dir),
        "sysfs_paths": sysfs_paths,
        "notes": args.notes or "",
    }


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Ocean Drive KV260 synchronized sysfs & engine telemetry logger."
    )
    p.add_argument("--scenario", required=True, help="Scenario ID (e.g., S0..S5)")
    p.add_argument("--run-id", default="run01", help="Repeat run identifier (default: run01)")
    p.add_argument("--out-dir", default="data/raw", help="Base raw run directory (default: data/raw)")
    p.add_argument("--sample-hz", type=float, default=2.0, help="Polling frequency in Hz (default: 2.0)")
    p.add_argument("--duration-sec", type=float, default=0.0, help="Stop after N seconds (0 = until SIGINT/SIGTERM)")
    p.add_argument("--once", action="store_true", help="Collect a single synchronized sample and exit")
    p.add_argument("--quality", type=int, default=1, help="Engine render quality preset 0..2 (default: 1)")
    p.add_argument("--ambient-temp-c", type=float, default=None, help="Measured room ambient temp in C")
    p.add_argument("--clock-offset-sec", type=float, default=0.0, help="Offset between engine sim_t and logger t_rel_s")
    p.add_argument("--pl-clk-hz", type=int, default=DEFAULT_PL_CLK_HZ, help="PL fabric clock Hz (default: 142857143)")
    p.add_argument("--bitstream-path", default=None, help="Optional path to .bit.bin for SHA-256 provenance")
    p.add_argument("--ina260-dir", default=None, help="Override INA260 hwmon directory [PATH]")
    p.add_argument("--ams-dir", default=None, help="Override Xilinx AMS hwmon directory [PATH]")
    p.add_argument("--engine-csv", default=None, help="Optional engine --log-csv file to merge by timestamp")
    p.add_argument("--ocean-stats-log", default=None, help="Optional OCEAN_STATS=2 stdout log to merge late_frames")
    p.add_argument("--mock-sysfs", action="store_true", help="Emit deterministic synthetic telemetry (sets synthetic=true)")
    p.add_argument("--notes", default="", help="Free-form run notes stored in meta.json")
    return p.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    if args.sample_hz <= 0:
        print("[logger] ERROR: --sample-hz must be > 0", file=sys.stderr)
        return 2

    date_tag = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%d")
    safe_scen = re.sub(r"[^A-Za-z0-9_-]", "_", args.scenario)
    safe_run = re.sub(r"[^A-Za-z0-9_-]", "_", args.run_id)
    run_dir = Path(args.out_dir) / f"{date_tag}_{safe_scen}_{safe_run}"
    run_dir.mkdir(parents=True, exist_ok=True)
    csv_path = run_dir / "telemetry.csv"
    meta_path = run_dir / "meta.json"

    stop_requested = False

    def _handle_sig(signum: int, _frame: Any) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    sysfs_paths = discover_hwmon_dirs(args.ina260_dir, args.ams_dir)
    engine_rows = load_engine_csv(args.engine_csv)
    stats_entries = load_ocean_stats_log(args.ocean_stats_log)

    period_s = 1.0 / args.sample_hz
    t0 = time.monotonic()
    prev_stat = {} if args.mock_sysfs else read_proc_stat()
    if not args.mock_sysfs and prev_stat and not args.once:
        # Short baseline interval so sample 0 already has valid CPU utilization
        time.sleep(min(0.2, period_s))

    sample_count = 0
    with csv_path.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=CSV_COLUMNS)
        writer.writeheader()

        while not stop_requested:
            loop_start = time.monotonic()
            t_rel = loop_start - t0

            row: Dict[str, Any] = {col: "" for col in CSV_COLUMNS}
            row["timestamp_utc"] = utc_now_iso()
            row["t_rel_s"] = round(t_rel, 3)
            row["scenario_id"] = args.scenario
            row["run_id"] = args.run_id
            row["synthetic"] = "true" if args.mock_sysfs else "false"

            if args.mock_sysfs:
                row.update({k: v for k, v in generate_mock_sample(t_rel, args.scenario).items() if v is not None})
            else:
                curr_stat = read_proc_stat()
                cpus = compute_cpu_pcts(prev_stat, curr_stat)
                prev_stat = curr_stat
                row["cpu_pct"] = cpus.get("cpu") if cpus.get("cpu") is not None else ""
                for idx in range(4):
                    val = cpus.get(f"cpu{idx}")
                    row[f"cpu{idx}_pct"] = val if val is not None else ""
                for k, v in read_cpufreq_mhz().items():
                    row[k] = v if v is not None else ""
                for k, v in read_mem_and_cma().items():
                    row[k] = v if v is not None else ""
                for k, v in read_ina260(sysfs_paths["ina260_dir"]).items():
                    row[k] = v if v is not None else ""
                for k, v in read_ams(sysfs_paths["ams_dir"], sysfs_paths["thermal_fallback"]).items():
                    row[k] = v if v is not None else ""

            eng = find_nearest_engine_row(engine_rows, t_rel + args.clock_offset_sec)
            if eng:
                for k in (
                    "dyn_tier", "vp_w", "vp_h", "fps", "frame_ms",
                    "draws", "verts", "fpga_on", "fpga_preset",
                    "fpga_cycles", "fpga_ms",
                ):
                    if k in eng and eng[k] != "":
                        row[k] = eng[k]
            if stats_entries and sample_count < len(stats_entries):
                row["late_frames"] = stats_entries[sample_count]["late_frames"]

            writer.writerow(row)
            fh.flush()
            sample_count += 1

            if args.once:
                break
            if args.duration_sec > 0.0 and (time.monotonic() - t0) >= args.duration_sec:
                break

            elapsed = time.monotonic() - loop_start
            sleep_s = period_s - elapsed
            if sleep_s > 0.0:
                time.sleep(sleep_s)

    meta = collect_provenance_meta(args, sysfs_paths, run_dir, sample_count, synthetic=args.mock_sysfs)
    meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    print(f"[logger] Wrote {sample_count} samples -> {csv_path}")
    print(f"[logger] Wrote provenance -> {meta_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
