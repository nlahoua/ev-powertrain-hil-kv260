#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Merge multiple KV260 logger.py runs and --log-raw-csv frame logs into one campaign dataset.

Produces a unified data/measured/<date>_kv260/ bundle containing:
  - telemetry.csv        (synchronized 2 Hz sysfs rows + nearest raw frame metrics)
  - raw_frames/<S>_<R>.csv  (full per-frame --log-raw-csv traces per run)
  - meta.json            (combined provenance, synthetic=false, per-run metadata)
"""

from __future__ import annotations

import argparse
import bisect
import csv
import datetime as dt
import json
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


SCENARIO_ORDER = {"S0": 0, "S1": 1, "S2": 2, "S3": 3, "S4": 4, "S5": 5}


def parse_float(val: Any) -> Optional[float]:
    if val is None:
        return None
    s = str(val).strip()
    if s == "" or s.lower() in ("nan", "null", "none", "na"):
        return None
    try:
        return float(s)
    except ValueError:
        return None


def _run_sort_key(run_dir: Path, meta: Dict[str, Any]) -> Tuple[int, str, str, str]:
    scen = str(meta.get("scenario_id") or "")
    run_id = str(meta.get("run_id") or "")
    created = str(meta.get("created_utc") or "")
    return (SCENARIO_ORDER.get(scen, 99), scen, run_id, created or run_dir.name)


def load_raw_frames_indexed(raw_csv: Path) -> Tuple[List[float], List[Dict[str, str]]]:
    """Load engine --log-raw-csv rows indexed by monotonic elapsed seconds (t_mono_s - t0)."""
    if not raw_csv.is_file():
        return [], []
    times: List[float] = []
    rows: List[Dict[str, str]] = []
    t0: Optional[float] = None
    with raw_csv.open("r", encoding="utf-8", newline="") as fh:
        for row in csv.DictReader(fh):
            tm = parse_float(row.get("t_mono_s"))
            if tm is None:
                continue
            if t0 is None:
                t0 = tm
            times.append(tm - t0)
            rows.append(row)
    return times, rows


def lookup_nearest_raw(
    times: List[float], rows: List[Dict[str, str]], target_rel_s: float, max_delta_s: float = 1.0
) -> Optional[Dict[str, str]]:
    if not times:
        return None
    idx = bisect.bisect_left(times, target_rel_s)
    best_i = -1
    best_d = max_delta_s + 1.0
    for cand in (idx - 1, idx):
        if 0 <= cand < len(times):
            d = abs(times[cand] - target_rel_s)
            if d < best_d:
                best_d = d
                best_i = cand
    if best_i >= 0 and best_d <= max_delta_s:
        return rows[best_i]
    return None


def discover_run_dirs(campaign_dir: Path) -> List[Tuple[Path, Dict[str, Any]]]:
    found: List[Tuple[Path, Dict[str, Any]]] = []
    for sub in sorted(campaign_dir.iterdir()):
        if not sub.is_dir():
            continue
        csv_p = sub / "telemetry.csv"
        if not csv_p.is_file():
            continue
        meta_p = sub / "meta.json"
        meta: Dict[str, Any] = {}
        if meta_p.is_file():
            meta = json.loads(meta_p.read_text(encoding="utf-8"))
        found.append((sub, meta))
    found.sort(key=lambda item: _run_sort_key(item[0], item[1]))
    return found


def merge_campaign(campaign_dir: Path, out_dir: Path, copy_raw: bool = True) -> Dict[str, Any]:
    runs = discover_run_dirs(campaign_dir)
    if not runs:
        raise FileNotFoundError(f"No run directories with telemetry.csv found under '{campaign_dir}'")

    out_dir.mkdir(parents=True, exist_ok=True)
    raw_frames_out = out_dir / "raw_frames"
    if copy_raw:
        raw_frames_out.mkdir(parents=True, exist_ok=True)

    fieldnames: Optional[List[str]] = None
    merged_rows: List[Dict[str, Any]] = []
    run_summaries: List[Dict[str, Any]] = []
    cum_offset = 0.0
    gap_sec = 1.0

    any_synthetic = False
    first_meta: Dict[str, Any] = {}
    scenarios_desc: Dict[str, str] = {}

    for sub, meta in runs:
        if not first_meta and meta:
            first_meta = meta
        if meta.get("synthetic"):
            any_synthetic = True

        scen = str(meta.get("scenario_id") or "")
        run_id = str(meta.get("run_id") or sub.name)
        scen_notes = str(meta.get("notes") or "")
        if scen and scen not in scenarios_desc and scen_notes:
            scenarios_desc[scen] = scen_notes

        raw_csv = sub / "raw_frames.csv"
        raw_times, raw_rows = load_raw_frames_indexed(raw_csv)
        if copy_raw and raw_csv.is_file() and raw_rows:
            dest_raw = raw_frames_out / f"{scen or sub.name}_{run_id}.csv"
            dest_raw.write_text(raw_csv.read_text(encoding="utf-8"), encoding="utf-8")

        run_rows: List[Dict[str, Any]] = []
        with (sub / "telemetry.csv").open("r", encoding="utf-8", newline="") as fh:
            reader = csv.DictReader(fh)
            if fieldnames is None and reader.fieldnames:
                fieldnames = list(reader.fieldnames)
                if "raw_frame_ms" not in fieldnames:
                    fieldnames.append("raw_frame_ms")
            for row in reader:
                if not scen:
                    scen = (row.get("scenario_id") or "RUN").strip()
                t_local = parse_float(row.get("t_rel_s")) or 0.0
                matched = lookup_nearest_raw(raw_times, raw_rows, t_local)
                if matched:
                    rf_ms = parse_float(matched.get("raw_frame_ms"))
                    if rf_ms is not None and rf_ms > 0.0:
                        row["raw_frame_ms"] = f"{rf_ms:.3f}"
                        row["frame_ms"] = f"{rf_ms:.3f}"
                        row["fps"] = f"{1000.0 / rf_ms:.2f}"
                    for rk in ("dyn_tier", "vp_w", "vp_h", "draws", "verts", "fpga_on", "fpga_preset", "fpga_cycles", "fpga_ms"):
                        if rk in matched and matched[rk] != "":
                            row[rk] = matched[rk]
                else:
                    row.setdefault("raw_frame_ms", "")
                row["t_rel_s"] = f"{cum_offset + t_local:.3f}"
                run_rows.append(row)

        if run_rows:
            last_t = parse_float(run_rows[-1]["t_rel_s"]) or cum_offset
            cum_offset = last_t + gap_sec
            merged_rows.extend(run_rows)

        run_summaries.append({
            "scenario_id": scen,
            "run_id": run_id,
            "samples": len(run_rows),
            "raw_frames": len(raw_rows),
            "created_utc": meta.get("created_utc"),
            "clock_offset_sec": meta.get("clock_offset_sec"),
        })

    if not fieldnames or not merged_rows:
        raise ValueError("Merged campaign produced zero telemetry rows.")

    out_csv = out_dir / "telemetry.csv"
    with out_csv.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        for row in merged_rows:
            writer.writerow({k: row.get(k, "") for k in fieldnames})

    total_bytes = sum(p.stat().st_size for p in out_dir.rglob("*") if p.is_file())
    combined_meta = {
        "schema_version": "1.0",
        "synthetic": any_synthetic,
        "created_utc": dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "git_commit": first_meta.get("git_commit", "unknown"),
        "os": first_meta.get("os", "Ubuntu 24.04 LTS for Kria"),
        "kernel": first_meta.get("kernel", "6.8.0-1036-xilinx"),
        "boot_firmware": first_meta.get("boot_firmware", "AMD Kria KV260"),
        "bitstream_hash": first_meta.get("bitstream_hash", "unknown"),
        "pl_clk_hz": first_meta.get("pl_clk_hz", 142857143),
        "quality": first_meta.get("quality", 1),
        "ambient_temp_c": first_meta.get("ambient_temp_c"),
        "clock_offset_sec": first_meta.get("clock_offset_sec", 0.0),
        "sample_hz": first_meta.get("sample_hz", 2.0),
        "warmup_recommended_sec": 5.0,
        "total_bytes": total_bytes,
        "runs": run_summaries,
        "sysfs_paths": first_meta.get("sysfs_paths", {}),
    }
    (out_dir / "meta.json").write_text(json.dumps(combined_meta, indent=2) + "\n", encoding="utf-8")
    return combined_meta


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Merge KV260 measurement run directories into one dataset.")
    p.add_argument("--campaign-dir", required=True, help="Directory containing <run>/telemetry.csv subdirectories")
    p.add_argument("--out-dir", required=True, help="Output directory (e.g., data/measured/20261213_kv260)")
    p.add_argument("--no-copy-raw", action="store_true", help="Do not copy raw_frames.csv files")
    return p.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    meta = merge_campaign(Path(args.campaign_dir), Path(args.out_dir), copy_raw=not args.no_copy_raw)
    mb = meta["total_bytes"] / (1024.0 * 1024.0)
    print(f"[merge] Merged {len(meta['runs'])} run(s) -> {args.out_dir} ({mb:.2f} MiB)")
    if mb > 4.8:
        print("[merge] WARNING: dataset exceeds 4.8 MiB; trim or store overflow in Release assets.", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
