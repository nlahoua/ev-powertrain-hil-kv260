#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Telemetry statistical evaluator & Small Multiples chart generator.

Reads a telemetry CSV (plus optional meta.json) from data/sample/ or
data/raw/<date>_<scenario>_<run>/, discards configurable warmup windows,
computes descriptive & tail statistics (mean, median, p95, p99, stdev, min, max),
executes physical plausibility assertions (P ≈ U*I, cycles/clk_hz ≈ fpga_ms),
exports JSON & Markdown summaries to data/processed/, and renders Small Multiples
charts (strictly single y-axis per panel) to docs/assets/ using pure Pillow.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import math
import statistics
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from PIL import Image, ImageDraw, ImageFont

DEFAULT_PL_CLK_HZ = 142_857_143.0
FRAME_BUDGET_MS = 40.0  # 25 FPS @ 50 Hz / vsync 2

# Colorblind-safe Okabe-Ito inspired light-theme palette
BG_COLOR = (255, 255, 255)
PANEL_BG = (248, 250, 252)
PANEL_BORDER = (203, 213, 225)
GRID_COLOR = (226, 232, 240)
TEXT_PRIMARY = (15, 23, 42)
TEXT_MUTED = (71, 85, 105)
SYNTH_BG = (254, 243, 199)
SYNTH_BORDER = (217, 119, 6)
SYNTH_TEXT = (146, 64, 14)
WARMUP_TINT = (254, 243, 199)

PALETTE = [
    (0, 114, 178),    # Blue
    (213, 94, 0),     # Vermilion
    (0, 158, 115),    # Bluish green
    (230, 159, 0),    # Orange
    (204, 121, 167),  # Reddish purple
    (86, 180, 233),   # Sky blue
]
DEADLINE_COLOR = (220, 38, 38)


def _font(size: int) -> ImageFont.ImageFont:
    try:
        return ImageFont.load_default(size=size)
    except TypeError:
        return ImageFont.load_default()


def _text_size(draw: ImageDraw.ImageDraw, text: str, font: ImageFont.ImageFont) -> Tuple[int, int]:
    box = draw.textbbox((0, 0), text, font=font)
    return int(box[2] - box[0]), int(box[3] - box[1])


def parse_float(val: Any) -> Optional[float]:
    if val is None:
        return None
    s = str(val).strip()
    if s == "" or s.lower() in ("nan", "null", "none", "na"):
        return None
    try:
        v = float(s)
        return v if math.isfinite(v) else None
    except ValueError:
        return None


def percentile(sorted_vals: Sequence[float], q: float) -> float:
    if not sorted_vals:
        return 0.0
    if len(sorted_vals) == 1:
        return float(sorted_vals[0])
    idx = (len(sorted_vals) - 1) * q
    lo = int(math.floor(idx))
    hi = int(math.ceil(idx))
    if lo == hi:
        return float(sorted_vals[lo])
    frac = idx - lo
    return float(sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac)


def compute_stats(values: Sequence[float]) -> Dict[str, Any]:
    if not values:
        return {"count": 0}
    s = sorted(values)
    n = len(s)
    return {
        "count": n,
        "mean": round(statistics.mean(s), 4),
        "median": round(statistics.median(s), 4),
        "p95": round(percentile(s, 0.95), 4),
        "p99": round(percentile(s, 0.99), 4),
        "stdev": round(statistics.stdev(s), 4) if n >= 2 else 0.0,
        "min": round(s[0], 4),
        "max": round(s[-1], 4),
    }


def resolve_input_files(input_path: Path, meta_override: Optional[Path]) -> Tuple[Path, Optional[Path]]:
    if input_path.is_dir():
        for cand in ("telemetry.csv", "perf_kv260_sample.csv", "perf_kv260.csv"):
            p = input_path / cand
            if p.is_file():
                csv_path = p
                break
        else:
            csvs = sorted(input_path.glob("*.csv"))
            if not csvs:
                raise FileNotFoundError(f"No CSV file found in directory '{input_path}'")
            csv_path = csvs[0]
        meta_path = meta_override or (input_path / "meta.json")
    else:
        csv_path = input_path
        meta_path = meta_override or (input_path.parent / "meta.json")
    if not csv_path.is_file():
        raise FileNotFoundError(f"Telemetry CSV not found: {csv_path}")
    return csv_path, (meta_path if meta_path.is_file() else None)


def normalize_row(raw: Dict[str, str], idx: int) -> Dict[str, Any]:
    """Normalize both new logger.py CSVs and legacy docs/perf_kv260.csv rows."""
    t_rel = parse_float(raw.get("t_rel_s"))
    if t_rel is None:
        t_rel = parse_float(raw.get("sim_t"))
    if t_rel is None:
        t_rel = float(idx)

    scenario = (raw.get("scenario_id") or "").strip()
    if not scenario:
        ch = (raw.get("chapter") or "").strip()
        scenario = f"CH{ch}" if ch else "RUN"
    run_id = (raw.get("run_id") or "run01").strip()

    power_mw = parse_float(raw.get("power_mw"))
    if power_mw is None:
        pwr_w = parse_float(raw.get("power_w"))
        if pwr_w is not None and pwr_w >= 0:
            power_mw = round(pwr_w * 1000.0, 2)

    temp_fpd = parse_float(raw.get("temp_fpd_c"))
    if temp_fpd is None:
        temp_fpd = parse_float(raw.get("ps_temp_c"))

    temp_pl = parse_float(raw.get("temp_pl_c"))
    if temp_pl is None:
        temp_pl = parse_float(raw.get("pl_temp_c"))

    cpu_pct = parse_float(raw.get("cpu_pct"))
    if cpu_pct is not None and cpu_pct < 0:
        cpu_pct = None

    synth_raw = (raw.get("synthetic") or "").strip().lower()
    is_synth = synth_raw in ("1", "true", "yes")

    raw_frame_ms = parse_float(raw.get("raw_frame_ms"))
    frame_ms = raw_frame_ms if (raw_frame_ms is not None and raw_frame_ms > 0.0) else parse_float(raw.get("frame_ms"))
    fps = parse_float(raw.get("fps"))
    if raw_frame_ms is not None and raw_frame_ms > 0.0:
        fps = round(1000.0 / raw_frame_ms, 3)

    return {
        "row_idx": idx,
        "timestamp_utc": raw.get("timestamp_utc", ""),
        "t_rel_s": t_rel,
        "scenario_id": scenario,
        "run_id": run_id,
        "synthetic": is_synth,
        "dyn_tier": parse_float(raw.get("dyn_tier")),
        "fps": fps,
        "frame_ms": frame_ms,
        "raw_frame_ms": raw_frame_ms,
        "late_frames": parse_float(raw.get("late_frames")),
        "late_delta": parse_float(raw.get("late_delta")),
        "draws": parse_float(raw.get("draws")),
        "verts": parse_float(raw.get("verts")),
        "fpga_on": parse_float(raw.get("fpga_on")),
        "fpga_cycles": parse_float(raw.get("fpga_cycles")),
        "fpga_ms": parse_float(raw.get("fpga_ms")),
        "cpu_pct": cpu_pct,
        "power_mw": power_mw,
        "voltage_mv": parse_float(raw.get("voltage_mv")),
        "current_ma": parse_float(raw.get("current_ma")),
        "temp_lpd_c": parse_float(raw.get("temp_lpd_c")),
        "temp_fpd_c": temp_fpd,
        "temp_pl_c": temp_pl,
        "mem_used_mb": parse_float(raw.get("mem_used_mb")),
        "cma_free_mb": parse_float(raw.get("cma_free_mb")),
    }


def apply_warmup_filter(
    rows: List[Dict[str, Any]], warmup_sec: float, mode: str
) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
    if warmup_sec <= 0.0 or not rows:
        for r in rows:
            r["is_warmup"] = False
        return rows, []

    kept: List[Dict[str, Any]] = []
    discarded: List[Dict[str, Any]] = []
    if mode == "global":
        t0 = min(r["t_rel_s"] for r in rows)
        for r in rows:
            is_w = (r["t_rel_s"] - t0) < warmup_sec
            r["is_warmup"] = is_w
            (discarded if is_w else kept).append(r)
    else:
        group_t0: Dict[Tuple[str, str], float] = {}
        for r in rows:
            key = (r["scenario_id"], r["run_id"])
            if key not in group_t0 or r["t_rel_s"] < group_t0[key]:
                group_t0[key] = r["t_rel_s"]
        for r in rows:
            key = (r["scenario_id"], r["run_id"])
            is_w = (r["t_rel_s"] - group_t0[key]) < warmup_sec
            r["is_warmup"] = is_w
            (discarded if is_w else kept).append(r)
    return kept, discarded


def run_plausibility_checks(
    rows: Sequence[Dict[str, Any]],
    pl_clk_hz: float,
    power_tol: float,
    cycle_tol: float,
) -> List[Dict[str, Any]]:
    checks: List[Dict[str, Any]] = []

    # 1. P ≈ U * I (INA260)
    ui_errs: List[float] = []
    for r in rows:
        p, u, i = r["power_mw"], r["voltage_mv"], r["current_ma"]
        if p is not None and u is not None and i is not None and p > 0 and u > 0 and i > 0:
            p_calc_mw = (u * i) / 1000.0
            ui_errs.append(abs(p - p_calc_mw) / p)
    if ui_errs:
        s_errs = sorted(ui_errs)
        max_err = s_errs[-1]
        mean_err = statistics.mean(s_errs)
        median_err = statistics.median(s_errs)
        p95_err = percentile(s_errs, 0.95)
        passed = (
            (mean_err <= power_tol and median_err <= power_tol)
            if len(s_errs) >= 10
            else (max_err <= power_tol)
        )
        checks.append({
            "name": "power_ui_consistency",
            "status": "PASS" if passed else "FAIL",
            "samples": len(ui_errs),
            "mean_rel_err": round(mean_err, 6),
            "median_rel_err": round(median_err, 6),
            "p95_rel_err": round(p95_err, 6),
            "max_rel_err": round(max_err, 6),
            "tolerance": power_tol,
            "detail": (
                f"P_meas vs U*I/1000 across {len(ui_errs)} samples "
                f"(mean {mean_err:.2%}, median {median_err:.2%}, p95 {p95_err:.2%}, max {max_err:.2%})"
            ),
        })
    else:
        checks.append({
            "name": "power_ui_consistency",
            "status": "SKIP",
            "samples": 0,
            "detail": "voltage_mv and/or current_ma absent in input CSV",
        })

    # 2. cycles / clk_hz == fpga_ms
    cyc_errs: List[float] = []
    cyc_errs_150m: List[float] = []
    for r in rows:
        on, cyc, ms = r["fpga_on"], r["fpga_cycles"], r["fpga_ms"]
        if (on is None or on > 0) and cyc is not None and ms is not None and cyc > 0 and ms > 0:
            expected_ms = (cyc / pl_clk_hz) * 1000.0
            cyc_errs.append(abs(ms - expected_ms) / expected_ms)
            exp_150 = (cyc / 150_000_000.0) * 1000.0
            cyc_errs_150m.append(abs(ms - exp_150) / exp_150)

    if cyc_errs:
        max_err = max(cyc_errs)
        hint = ""
        if max_err > cycle_tol and cyc_errs_150m and max(cyc_errs_150m) <= cycle_tol:
            hint = " (matches 150.0 MHz nominal firmware constant rather than routed pl_clk_hz)"
        checks.append({
            "name": "pl_cycle_latency_consistency",
            "status": "PASS" if max_err <= cycle_tol else "FAIL",
            "samples": len(cyc_errs),
            "pl_clk_hz": pl_clk_hz,
            "max_rel_err": round(max_err, 6),
            "mean_rel_err": round(statistics.mean(cyc_errs), 6),
            "tolerance": cycle_tol,
            "detail": f"fpga_ms vs (fpga_cycles / {pl_clk_hz/1e6:.3f} MHz)*1000 (max rel err {max_err:.4%}){hint}",
        })
    else:
        checks.append({
            "name": "pl_cycle_latency_consistency",
            "status": "SKIP",
            "samples": 0,
            "detail": "No active PL cycle/latency samples",
        })

    # 3. Monotonic relative timestamps per scenario/run
    mono_violations = 0
    prev_t: Optional[float] = None
    for r in rows:
        if prev_t is not None and r["t_rel_s"] < prev_t:
            mono_violations += 1
        prev_t = r["t_rel_s"]
    checks.append({
        "name": "timestamp_monotonicity",
        "status": "PASS" if mono_violations == 0 else "FAIL",
        "samples": len(rows),
        "violations": mono_violations,
        "detail": f"t_rel_s non-decreasing check ({mono_violations} violations)",
    })

    # 4. Physical range bounds (power > 0, die temp in 0..125 C, cpu in 0..100%)
    range_bad = 0
    for r in rows:
        if r["power_mw"] is not None and not (100.0 <= r["power_mw"] <= 30000.0):
            range_bad += 1
        for tk in ("temp_lpd_c", "temp_fpd_c", "temp_pl_c"):
            if r[tk] is not None and not (0.0 <= r[tk] <= 125.0):
                range_bad += 1
        if r["cpu_pct"] is not None and not (0.0 <= r["cpu_pct"] <= 100.0):
            range_bad += 1
    checks.append({
        "name": "physical_range_bounds",
        "status": "PASS" if range_bad == 0 else "FAIL",
        "samples": len(rows),
        "violations": range_bad,
        "detail": f"Power 0.1..30W, Temps 0..125C, CPU 0..100% ({range_bad} violations)",
    })

    return checks


def summarize_by_scenario(
    rows: Sequence[Dict[str, Any]],
    raw_frame_rows: Optional[Sequence[Dict[str, Any]]] = None,
) -> Dict[str, Dict[str, Any]]:
    groups: Dict[str, List[Dict[str, Any]]] = {}
    for r in rows:
        groups.setdefault(r["scenario_id"], []).append(r)

    raw_groups: Dict[str, List[Dict[str, Any]]] = {}
    if raw_frame_rows:
        for rr in raw_frame_rows:
            raw_groups.setdefault(rr["scenario_id"], []).append(rr)

    metrics = [
        "frame_ms", "fps", "power_mw", "voltage_mv", "current_ma",
        "temp_lpd_c", "temp_fpd_c", "temp_pl_c",
        "cpu_pct", "fpga_ms", "fpga_cycles", "draws", "verts",
    ]
    frame_level_metrics = {"frame_ms", "fps", "fpga_ms", "fpga_cycles", "draws", "verts"}
    summary: Dict[str, Dict[str, Any]] = {}
    for sid in sorted(groups.keys()):
        g = groups[sid]
        rf = raw_groups.get(sid, [])
        m_stats: Dict[str, Any] = {}
        for m in metrics:
            src_rows = rf if (rf and m in frame_level_metrics) else g
            vals = [r[m] for r in src_rows if r[m] is not None]
            # For rendering/PL metrics in idle S0, ignore zero placeholders if all zero
            if m in frame_level_metrics:
                nz = [v for v in vals if v > 0]
                if nz:
                    vals = nz
                elif vals:
                    vals = []
            if vals:
                m_stats[m] = compute_stats(vals)

        # Derived KPIs (frame deadline miss % uses raw per-frame data when available)
        frame_src = rf if rf else g
        active_frames = [r for r in frame_src if r["frame_ms"] is not None and r["frame_ms"] > 0]
        derived: Dict[str, Any] = {}
        if active_frames:
            misses = sum(1 for r in active_frames if r["frame_ms"] > FRAME_BUDGET_MS)
            derived["deadline_40ms_miss_pct"] = round(100.0 * misses / len(active_frames), 2)
            late_deltas = [r["late_delta"] for r in active_frames if r.get("late_delta") is not None]
            if late_deltas:
                derived["vblank_late_events"] = int(round(sum(late_deltas)))

        active_sys = [r for r in g if r["frame_ms"] is not None and r["frame_ms"] > 0]
        if active_sys:
            epf = [
                (r["power_mw"] * r["frame_ms"]) / 1000.0
                for r in active_sys
                if r["power_mw"] is not None
            ]
            if epf:
                derived["energy_per_frame_mj"] = compute_stats(epf)
            fpw = [
                r["fps"] / (r["power_mw"] / 1000.0)
                for r in active_sys
                if r["fps"] is not None and r["power_mw"] is not None and r["power_mw"] > 0
            ]
            if fpw:
                derived["fps_per_watt"] = compute_stats(fpw)

        entry: Dict[str, Any] = {
            "sample_count": len(g),
            "metrics": m_stats,
            "derived": derived,
        }
        if rf:
            entry["raw_frame_count"] = len(rf)
        summary[sid] = entry
    return summary


# ---------------------------------------------------------------------------
# Pure Pillow Small Multiples Charts (ZERO dual y-axes)
# ---------------------------------------------------------------------------

def _draw_header(
    draw: ImageDraw.ImageDraw,
    width: int,
    title: str,
    subtitle: str,
    synthetic: bool,
) -> int:
    f_title = _font(22)
    f_sub = _font(13)
    f_badge = _font(13)
    draw.text((28, 18), title, fill=TEXT_PRIMARY, font=f_title)
    draw.text((28, 48), subtitle, fill=TEXT_MUTED, font=f_sub)
    if synthetic:
        badge = "SYNTHETIC SAMPLE REPLAY - NOT MEASURED HARDWARE DATA"
        bw, bh = _text_size(draw, badge, f_badge)
        bx0 = max(28, width - bw - 48)
        by0 = 20
        draw.rectangle([bx0, by0, bx0 + bw + 20, by0 + bh + 12], fill=SYNTH_BG, outline=SYNTH_BORDER, width=2)
        draw.text((bx0 + 10, by0 + 6), badge, fill=SYNTH_TEXT, font=f_badge)
    return 78


def _nice_bounds(vmin: float, vmax: float, include_zero: bool = True) -> Tuple[float, float]:
    if include_zero:
        vmin = min(0.0, vmin)
    if vmax <= vmin:
        vmax = vmin + 1.0
    span = vmax - vmin
    pad = span * 0.12
    lo = vmin if (include_zero and vmin == 0.0) else (vmin - pad)
    hi = vmax + pad
    return lo, hi


def _draw_y_grid(
    draw: ImageDraw.ImageDraw,
    px0: int,
    py0: int,
    px1: int,
    py1: int,
    ymin: float,
    ymax: float,
    ticks: int = 4,
    fmt: str = "{:.1f}",
) -> None:
    f_tick = _font(11)
    for t in range(ticks + 1):
        frac = t / float(ticks)
        val = ymin + frac * (ymax - ymin)
        y = int(round(py1 - frac * (py1 - py0)))
        draw.line([(px0, y), (px1, y)], fill=GRID_COLOR, width=1)
        lbl = fmt.format(val)
        tw, th = _text_size(draw, lbl, f_tick)
        draw.text((px0 - tw - 6, y - th // 2), lbl, fill=TEXT_MUTED, font=f_tick)


def render_scenario_overview_png(
    scenarios: Dict[str, Any],
    out_path: Path,
    synthetic: bool,
    warmup_sec: float,
    pl_clk_hz: float,
) -> None:
    W, H = 1440, 920
    img = Image.new("RGB", (W, H), BG_COLOR)
    draw = ImageDraw.Draw(img)
    top_y = _draw_header(
        draw,
        W,
        "Ocean Drive KV260 - Scenario Small Multiples (Post-Warmup)",
        f"Single-axis panels (no dual y-axes) | Warmup discarded: {warmup_sec:.1f}s | PL clk ref: {pl_clk_hz/1e6:.3f} MHz",
        synthetic,
    )

    sids = sorted(scenarios.keys())
    panels = [
        ("Frame Latency (ms)", [("frame_ms", "Mean ms", PALETTE[0])], FRAME_BUDGET_MS, "{:.1f}"),
        ("Render Throughput (FPS)", [("fps", "Mean FPS", PALETTE[2])], 25.0, "{:.1f}"),
        ("Total SOM Power - INA260 (mW)", [("power_mw", "Mean mW", PALETTE[3])], None, "{:.0f}"),
        ("Silicon Die Temp - AMS (C)", [("temp_fpd_c", "PS FPD", PALETTE[1]), ("temp_pl_c", "PL FPGA", PALETTE[2])], None, "{:.1f}"),
        ("ARM Cortex-A53 CPU Load (%)", [("cpu_pct", "Mean %", PALETTE[5])], None, "{:.1f}"),
        ("PL Filter Kernel Latency (ms)", [("fpga_ms", "Mean ms", PALETTE[4])], None, "{:.2f}"),
    ]

    cols_n, rows_n = 3, 2
    margin_x, margin_y = 28, 18
    gap_x, gap_y = 24, 24
    pw = (W - 2 * margin_x - (cols_n - 1) * gap_x) // cols_n
    ph = (H - top_y - margin_y - (rows_n - 1) * gap_y) // rows_n

    f_pt = _font(14)
    f_lbl = _font(11)
    f_leg = _font(11)

    for pidx, (ptitle, series, ref_line, fmt) in enumerate(panels):
        c = pidx % cols_n
        r = pidx // cols_n
        x0 = margin_x + c * (pw + gap_x)
        y0 = top_y + r * (ph + gap_y)
        x1 = x0 + pw
        y1 = y0 + ph

        draw.rectangle([x0, y0, x1, y1], fill=PANEL_BG, outline=PANEL_BORDER, width=1)
        draw.text((x0 + 14, y0 + 10), ptitle, fill=TEXT_PRIMARY, font=f_pt)

        # Legend at top right of panel
        lx = x1 - 14
        for mkey, lname, lcol in reversed(series):
            tw, _ = _text_size(draw, lname, f_leg)
            lx -= tw
            draw.text((lx, y0 + 12), lname, fill=TEXT_MUTED, font=f_leg)
            lx -= 14
            draw.rectangle([lx, y0 + 14, lx + 10, y0 + 24], fill=lcol)
            lx -= 10

        px0, py0, px1, py1 = x0 + 58, y0 + 44, x1 - 18, y1 - 34
        vals_all: List[float] = []
        for sid in sids:
            m_dict = scenarios[sid]["metrics"]
            for mkey, _, _ in series:
                if mkey in m_dict:
                    vals_all.append(m_dict[mkey]["p95"])
                    vals_all.append(m_dict[mkey]["mean"])
        if ref_line is not None:
            vals_all.append(ref_line)
        ymin, ymax = _nice_bounds(min(vals_all) if vals_all else 0.0, max(vals_all) if vals_all else 1.0, include_zero=True)
        _draw_y_grid(draw, px0, py0, px1, py1, ymin, ymax, ticks=4, fmt=fmt)

        # Reference deadline/target line
        if ref_line is not None and ymin <= ref_line <= ymax:
            ry = int(round(py1 - ((ref_line - ymin) / (ymax - ymin)) * (py1 - py0)))
            for dx in range(px0, px1, 10):
                draw.line([(dx, ry), (min(dx + 5, px1), ry)], fill=DEADLINE_COLOR, width=2)
            draw.text((px0 + 4, max(py0, ry - 14)), f"Target {ref_line:g}", fill=DEADLINE_COLOR, font=f_lbl)

        # Bars per scenario
        n_scen = max(1, len(sids))
        slot_w = (px1 - px0) / float(n_scen)
        n_ser = len(series)
        for s_idx, sid in enumerate(sids):
            cx = px0 + (s_idx + 0.5) * slot_w
            tw, _ = _text_size(draw, sid, f_lbl)
            draw.text((int(cx - tw / 2), py1 + 8), sid, fill=TEXT_PRIMARY, font=f_lbl)

            m_dict = scenarios[sid]["metrics"]
            bar_area = slot_w * 0.68
            bw = bar_area / float(n_ser)
            bx_start = cx - bar_area / 2.0

            for k_idx, (mkey, _, scol) in enumerate(series):
                if mkey not in m_dict:
                    continue
                st = m_dict[mkey]
                mean_v = st["mean"]
                p95_v = st["p95"]
                by = int(round(py1 - ((mean_v - ymin) / (ymax - ymin)) * (py1 - py0)))
                bx0 = int(round(bx_start + k_idx * bw + 1))
                bx1 = int(round(bx_start + (k_idx + 1) * bw - 1))
                if bx1 <= bx0:
                    bx1 = bx0 + 2
                draw.rectangle([bx0, by, bx1, py1], fill=scol)

                # p95 whisker + cap
                p95y = int(round(py1 - ((p95_v - ymin) / (ymax - ymin)) * (py1 - py0)))
                mx = (bx0 + bx1) // 2
                draw.line([(mx, min(by, p95y)), (mx, p95y)], fill=TEXT_PRIMARY, width=2)
                draw.line([(mx - 4, p95y), (mx + 4, p95y)], fill=TEXT_PRIMARY, width=2)

    img.save(out_path)


def render_timeseries_png(
    all_rows: Sequence[Dict[str, Any]],
    out_path: Path,
    synthetic: bool,
    warmup_sec: float,
) -> None:
    W, H = 1440, 1040
    img = Image.new("RGB", (W, H), BG_COLOR)
    draw = ImageDraw.Draw(img)
    top_y = _draw_header(
        draw,
        W,
        "Ocean Drive KV260 - Synchronized Time-Series Small Multiples",
        f"Shared UTC/relative time axis | Amber shaded intervals = discarded warmup ({warmup_sec:.1f}s) | Single y-axis per strip",
        synthetic,
    )

    if not all_rows:
        img.save(out_path)
        return

    tmin = min(r["t_rel_s"] for r in all_rows)
    tmax = max(r["t_rel_s"] for r in all_rows)
    if tmax <= tmin:
        tmax = tmin + 1.0

    # Identify contiguous scenario spans & warmup spans
    scen_spans: List[Tuple[str, float, float]] = []
    warm_spans: List[Tuple[float, float]] = []
    cur_sid = all_rows[0]["scenario_id"]
    cur_t0 = all_rows[0]["t_rel_s"]
    w_start: Optional[float] = all_rows[0]["t_rel_s"] if all_rows[0].get("is_warmup") else None
    for idx, r in enumerate(all_rows):
        if r["scenario_id"] != cur_sid:
            scen_spans.append((cur_sid, cur_t0, all_rows[idx - 1]["t_rel_s"]))
            cur_sid = r["scenario_id"]
            cur_t0 = r["t_rel_s"]
        is_w = bool(r.get("is_warmup"))
        if is_w and w_start is None:
            w_start = r["t_rel_s"]
        elif not is_w and w_start is not None:
            warm_spans.append((w_start, all_rows[idx - 1]["t_rel_s"]))
            w_start = None
    scen_spans.append((cur_sid, cur_t0, all_rows[-1]["t_rel_s"]))
    if w_start is not None:
        warm_spans.append((w_start, all_rows[-1]["t_rel_s"]))

    strips = [
        ("Frame Time (ms)", [("frame_ms", "frame_ms", PALETTE[0])], FRAME_BUDGET_MS, "{:.1f}"),
        ("SOM Power - INA260 (mW)", [("power_mw", "power_mw", PALETTE[3])], None, "{:.0f}"),
        ("Die Temperature - AMS (C)", [("temp_fpd_c", "PS FPD", PALETTE[1]), ("temp_pl_c", "PL FPGA", PALETTE[2])], None, "{:.1f}"),
        ("ARM Cortex-A53 CPU Load (%)", [("cpu_pct", "cpu_pct", PALETTE[5])], None, "{:.1f}"),
        ("PL Filter Kernel Latency (ms)", [("fpga_ms", "fpga_ms", PALETTE[4])], None, "{:.2f}"),
    ]

    margin_x, bottom_pad = 32, 36
    gap_y = 14
    strip_h = (H - top_y - bottom_pad - (len(strips) - 1) * gap_y) // len(strips)
    px0, px1 = margin_x + 64, W - margin_x - 16

    f_title = _font(13)
    f_lbl = _font(11)

    def x_of(t: float) -> int:
        return int(round(px0 + ((t - tmin) / (tmax - tmin)) * (px1 - px0)))

    for s_idx, (stitle, series, ref_line, fmt) in enumerate(strips):
        y0 = top_y + s_idx * (strip_h + gap_y)
        y1 = y0 + strip_h
        py0, py1 = y0 + 26, y1 - 10
        draw.rectangle([px0, py0, px1, py1], fill=PANEL_BG, outline=PANEL_BORDER, width=1)

        # Scenario bands & labels on top strip
        for sp_idx, (sid, st0, st1) in enumerate(scen_spans):
            sx0, sx1 = x_of(st0), x_of(st1)
            if sp_idx % 2 == 1:
                draw.rectangle([sx0, py0 + 1, sx1, py1 - 1], fill=(241, 245, 249))
            if s_idx == 0 and sx1 - sx0 > 18:
                draw.text((sx0 + 4, py0 + 3), sid, fill=TEXT_MUTED, font=f_lbl)

        # Warmup shading
        for wt0, wt1 in warm_spans:
            wx0, wx1 = x_of(wt0), x_of(wt1)
            if wx1 > wx0:
                draw.rectangle([wx0, py0 + 1, wx1, py1 - 1], fill=WARMUP_TINT)

        draw.text((px0, y0 + 4), stitle, fill=TEXT_PRIMARY, font=f_title)

        vals = [
            r[mkey]
            for r in all_rows
            for mkey, _, _ in series
            if r[mkey] is not None and (mkey not in ("frame_ms", "fpga_ms") or r[mkey] > 0)
        ]
        if ref_line is not None:
            vals.append(ref_line)
        ymin, ymax = _nice_bounds(min(vals) if vals else 0.0, max(vals) if vals else 1.0, include_zero=(s_idx != 2))
        _draw_y_grid(draw, px0, py0, px1, py1, ymin, ymax, ticks=3, fmt=fmt)

        if ref_line is not None and ymin <= ref_line <= ymax:
            ry = int(round(py1 - ((ref_line - ymin) / (ymax - ymin)) * (py1 - py0)))
            for dx in range(px0, px1, 10):
                draw.line([(dx, ry), (min(dx + 5, px1), ry)], fill=DEADLINE_COLOR, width=2)

        for mkey, lname, scol in series:
            pts: List[Tuple[int, int]] = []
            for r in all_rows:
                v = r[mkey]
                if v is None or (mkey in ("frame_ms", "fpga_ms") and v <= 0):
                    if len(pts) >= 2:
                        draw.line(pts, fill=scol, width=2)
                    pts = []
                    continue
                x = x_of(r["t_rel_s"])
                y = int(round(py1 - ((v - ymin) / (ymax - ymin)) * (py1 - py0)))
                pts.append((x, y))
            if len(pts) >= 2:
                draw.line(pts, fill=scol, width=2)

        # Legend for multi-series strips (same unit!)
        if len(series) > 1:
            lx = px1 - 8
            for _, lname, scol in reversed(series):
                tw, _ = _text_size(draw, lname, f_lbl)
                lx -= tw
                draw.text((lx, y0 + 6), lname, fill=TEXT_MUTED, font=f_lbl)
                lx -= 14
                draw.rectangle([lx, y0 + 8, lx + 10, y0 + 18], fill=scol)
                lx -= 10

    # Shared X-axis ticks below bottom strip
    axis_y = top_y + len(strips) * strip_h + (len(strips) - 1) * gap_y - 4
    for i in range(7):
        frac = i / 6.0
        tval = tmin + frac * (tmax - tmin)
        x = x_of(tval)
        lbl = f"{tval:.0f}s"
        tw, _ = _text_size(draw, lbl, f_lbl)
        draw.text((x - tw // 2, axis_y + 8), lbl, fill=TEXT_MUTED, font=f_lbl)
    xlbl = "Relative Time t_rel_s (s)"
    tw, _ = _text_size(draw, xlbl, f_lbl)
    draw.text(((px0 + px1 - tw) // 2, H - 18), xlbl, fill=TEXT_PRIMARY, font=f_lbl)

    img.save(out_path)


def render_frametime_dist_png(
    scenarios: Dict[str, Any],
    out_path: Path,
    synthetic: bool,
    warmup_sec: float,
) -> None:
    W, H = 1440, 620
    img = Image.new("RGB", (W, H), BG_COLOR)
    draw = ImageDraw.Draw(img)
    top_y = _draw_header(
        draw,
        W,
        "Ocean Drive KV260 - Frame Time Distribution & 40 ms Deadline Margin",
        f"Small Multiples per active rendering scenario (min / median / mean / p95 / p99 / max) | Warmup: {warmup_sec:.1f}s",
        synthetic,
    )

    active = [sid for sid in sorted(scenarios.keys()) if "frame_ms" in scenarios[sid]["metrics"]]
    if not active:
        draw.text((40, top_y + 40), "No active rendering frames (frame_ms > 0) present in input.", fill=TEXT_MUTED, font=_font(15))
        img.save(out_path)
        return

    all_min = min(scenarios[sid]["metrics"]["frame_ms"]["min"] for sid in active)
    all_max = max(scenarios[sid]["metrics"]["frame_ms"]["max"] for sid in active)
    ymin = max(0.0, math.floor((min(all_min, FRAME_BUDGET_MS) - 4.0) / 5.0) * 5.0)
    ymax = max(FRAME_BUDGET_MS + 5.0, math.ceil((all_max + 3.0) / 5.0) * 5.0)

    margin_x, margin_b = 72, 48
    gap_x = 18
    pw = (W - margin_x - 28 - (len(active) - 1) * gap_x) // len(active)
    py0, py1 = top_y + 34, H - margin_b

    f_title = _font(14)
    f_lbl = _font(11)

    for idx, sid in enumerate(active):
        x0 = margin_x + idx * (pw + gap_x)
        x1 = x0 + pw
        draw.rectangle([x0, py0, x1, py1], fill=PANEL_BG, outline=PANEL_BORDER, width=1)
        if idx == 0:
            _draw_y_grid(draw, x0, py0, x1, py1, ymin, ymax, ticks=5, fmt="{:.0f} ms")
        else:
            for t in range(6):
                y = int(round(py1 - (t / 5.0) * (py1 - py0)))
                draw.line([(x0, y), (x1, y)], fill=GRID_COLOR, width=1)

        # 40 ms deadline
        ry = int(round(py1 - ((FRAME_BUDGET_MS - ymin) / (ymax - ymin)) * (py1 - py0)))
        for dx in range(x0, x1, 8):
            draw.line([(dx, ry), (min(dx + 4, x1), ry)], fill=DEADLINE_COLOR, width=2)
        if idx == 0:
            draw.text((x0 + 6, ry - 15), "40.0 ms (25 FPS)", fill=DEADLINE_COLOR, font=f_lbl)

        st = scenarios[sid]["metrics"]["frame_ms"]
        miss_pct = scenarios[sid]["derived"].get("deadline_40ms_miss_pct", 0.0)

        def y_of(v: float) -> int:
            return int(round(py1 - ((v - ymin) / (ymax - ymin)) * (py1 - py0)))

        cx = (x0 + x1) // 2
        y_min, y_med, y_mean, y_p95, y_p99, y_max = (
            y_of(st["min"]), y_of(st["median"]), y_of(st["mean"]),
            y_of(st["p95"]), y_of(st["p99"]), y_of(st["max"]),
        )
        # Whisker min..max
        draw.line([(cx, y_max), (cx, y_min)], fill=TEXT_MUTED, width=2)
        draw.line([(cx - 12, y_min), (cx + 12, y_min)], fill=TEXT_MUTED, width=2)
        draw.line([(cx - 12, y_max), (cx + 12, y_max)], fill=TEXT_MUTED, width=2)

        # Median..p95 box, p99 cap
        box_w = max(22, min(48, pw // 3))
        draw.rectangle([cx - box_w // 2, y_p95, cx + box_w // 2, y_med], fill=PALETTE[0], outline=TEXT_PRIMARY, width=1)
        draw.line([(cx - box_w // 2 - 4, y_p99), (cx + box_w // 2 + 4, y_p99)], fill=PALETTE[1], width=3)
        # Mean diamond
        draw.polygon([(cx, y_mean - 5), (cx + 5, y_mean), (cx, y_mean + 5), (cx - 5, y_mean)], fill=(255, 255, 255), outline=TEXT_PRIMARY)

        tw, _ = _text_size(draw, sid, f_title)
        draw.text((cx - tw // 2, top_y + 10), sid, fill=TEXT_PRIMARY, font=f_title)

        info_lines = [
            f"mean: {st['mean']:.2f} ms",
            f"p95 : {st['p95']:.2f} ms",
            f"p99 : {st['p99']:.2f} ms",
            f">40ms: {miss_pct:.1f}%",
        ]
        for li, line in enumerate(info_lines):
            draw.text((x0 + 10, py0 + 8 + li * 14), line, fill=TEXT_MUTED, font=f_lbl)

    draw.text((margin_x, H - 28), "Legend: Blue box = median..p95 | White diamond = mean | Orange bar = p99 | Whiskers = min..max", fill=TEXT_MUTED, font=f_lbl)
    img.save(out_path)


def write_markdown_summary(report: Dict[str, Any], out_path: Path) -> None:
    meta = report["metadata"]
    lines: List[str] = [
        "# Ocean Drive KV260 — Evaluation Summary",
        "",
        f"- **Generated (UTC):** `{report['generated_utc']}`",
        f"- **Input CSV:** `{report['input_csv']}`",
        f"- **Synthetic Replay:** `{meta.get('synthetic', False)}`",
        f"- **Rows Total / Evaluated / Warmup Discarded:** `{report['rows_total']}` / `{report['rows_evaluated']}` / `{report['rows_warmup_discarded']}` (warmup `{report['warmup_sec']}s`, mode `{report['warmup_mode']}`)",
        f"- **PL Clock Reference:** `{report['pl_clk_hz'] / 1e6:.3f} MHz`",
        "",
    ]
    if meta.get("synthetic"):
        lines.extend([
            "> **Note:** `synthetic: true` — this summary was produced from synthetic sample replay data for offline pipeline validation, not measured KV260 board hardware telemetry.",
            "",
        ])

    lines.extend([
        "## Plausibility Assertions",
        "",
        "| Check | Status | Samples | Details |",
        "|---|---|---|---|",
    ])
    for chk in report["plausibility_checks"]:
        lines.append(f"| `{chk['name']}` | **{chk['status']}** | {chk['samples']} | {chk['detail']} |")

    lines.extend([
        "",
        "## Scenario Metrics (Post-Warmup)",
        "",
        "| Scenario | N | Frame ms (mean / median / p95 / p99) | >40ms Miss % | SOM Power mW (mean / p95) | PS FPD C (mean / max) | PL Temp C (mean / max) | CPU % (mean) | PL ms (mean) |",
        "|---|---:|---|---:|---|---|---|---|---|",
    ])

    def fmt_pair(md: Dict[str, Any], key: str, a: str, b: str, dec: int = 2) -> str:
        if key not in md:
            return "—"
        return f"{md[key][a]:.{dec}f} / {md[key][b]:.{dec}f}"

    for sid, sdata in report["scenarios"].items():
        md = sdata["metrics"]
        drv = sdata["derived"]
        fms = (
            f"{md['frame_ms']['mean']:.2f} / {md['frame_ms']['median']:.2f} / {md['frame_ms']['p95']:.2f} / {md['frame_ms']['p99']:.2f}"
            if "frame_ms" in md else "—"
        )
        miss = f"{drv['deadline_40ms_miss_pct']:.1f}%" if "deadline_40ms_miss_pct" in drv else "—"
        pwr = fmt_pair(md, "power_mw", "mean", "p95", 0)
        tfpd = fmt_pair(md, "temp_fpd_c", "mean", "max", 2)
        tpl = fmt_pair(md, "temp_pl_c", "mean", "max", 2)
        cpu = f"{md['cpu_pct']['mean']:.1f}%" if "cpu_pct" in md else "—"
        fpga = f"{md['fpga_ms']['mean']:.3f}" if "fpga_ms" in md else "—"
        lines.append(f"| `{sid}` | {sdata['sample_count']} | {fms} | {miss} | {pwr} | {tfpd} | {tpl} | {cpu} | {fpga} |")

    lines.extend([
        "",
        "## Generated Charts (`docs/assets/`)",
        "",
        "- `eval_scenario_overview.png` — 3×2 Small Multiples across scenarios (single y-axis per panel)",
        "- `eval_timeseries_small_multiples.png` — Synchronized 5-strip time series with warmup shading",
        "- `eval_frametime_distribution.png` — Per-scenario frame time percentiles vs `40.0 ms` budget",
        "",
    ])
    out_path.write_text("\n".join(lines), encoding="utf-8")


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Evaluate KV260 telemetry CSV and render Small Multiples PNGs.")
    p.add_argument("--input", required=True, help="Input CSV file or run directory")
    p.add_argument("--meta", default=None, help="Optional meta.json path")
    p.add_argument("--warmup-sec", type=float, default=5.0, help="Warmup seconds to discard (default: 5.0)")
    p.add_argument("--warmup-mode", choices=("per-run", "global"), default="per-run", help="Warmup discard scope")
    p.add_argument("--pl-clk-hz", type=float, default=None, help="Override PL clock frequency in Hz")
    p.add_argument("--power-tol", type=float, default=0.05, help="Relative tolerance for P ≈ U*I (default: 0.05)")
    p.add_argument("--cycle-tol", type=float, default=0.02, help="Relative tolerance for cycles/clk_hz ≈ ms (default: 0.02)")
    p.add_argument("--assets-dir", default="docs/assets", help="Output PNG directory (default: docs/assets)")
    p.add_argument("--out-dir", default="data/processed", help="Output JSON/Markdown directory (default: data/processed)")
    p.add_argument("--backend", choices=("pil", "auto", "matplotlib"), default="pil", help="Chart backend (default: pil)")
    p.add_argument("--strict", action="store_true", help="Exit non-zero if any plausibility assertion fails")
    return p.parse_args(argv)


def load_raw_frames_dir(input_path: Path, warmup_sec: float) -> Tuple[List[Dict[str, Any]], int, int]:
    """Load per-frame --log-raw-csv files under <input_path>/raw_frames/ if present."""
    if not input_path.is_dir():
        return [], 0, 0
    rf_dir = input_path / "raw_frames"
    if not rf_dir.is_dir():
        return [], 0, 0
    all_raw: List[Dict[str, Any]] = []
    for p in sorted(rf_dir.glob("*.csv")):
        stem = p.stem
        if "_" in stem:
            scen, run_id = stem.split("_", 1)
        else:
            scen, run_id = stem, "run01"
        t0_mono: Optional[float] = None
        with p.open("r", encoding="utf-8", newline="") as fh:
            for idx, row in enumerate(csv.DictReader(fh)):
                if not (row.get("scenario_id") or "").strip():
                    row["scenario_id"] = scen
                if not (row.get("run_id") or "").strip():
                    row["run_id"] = run_id
                if not (row.get("t_rel_s") or "").strip():
                    tm = parse_float(row.get("t_mono_s"))
                    if tm is not None:
                        if t0_mono is None:
                            t0_mono = tm
                        row["t_rel_s"] = f"{tm - t0_mono:.6f}"
                all_raw.append(normalize_row(row, idx))
    if not all_raw:
        return [], 0, 0
    kept, discarded = apply_warmup_filter(all_raw, warmup_sec, "per-run")
    if not kept:
        kept = all_raw
        discarded = []
    return kept, len(kept), len(discarded)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    input_path = Path(args.input)
    csv_path, meta_path = resolve_input_files(input_path, Path(args.meta) if args.meta else None)

    meta: Dict[str, Any] = {}
    if meta_path:
        meta = json.loads(meta_path.read_text(encoding="utf-8"))

    raw_rows: List[Dict[str, Any]] = []
    with csv_path.open("r", encoding="utf-8", newline="") as fh:
        for idx, row in enumerate(csv.DictReader(fh)):
            raw_rows.append(normalize_row(row, idx))

    if not raw_rows:
        print(f"[evaluate] ERROR: No rows in '{csv_path}'", file=sys.stderr)
        return 1

    synthetic = bool(meta.get("synthetic", any(r["synthetic"] for r in raw_rows)))
    meta.setdefault("synthetic", synthetic)

    pl_clk_hz = float(args.pl_clk_hz or meta.get("pl_clk_hz") or DEFAULT_PL_CLK_HZ)

    kept_rows, warmup_rows = apply_warmup_filter(raw_rows, args.warmup_sec, args.warmup_mode)
    if not kept_rows:
        print("[evaluate] WARNING: Warmup discarded all rows; evaluating full dataset instead.", file=sys.stderr)
        kept_rows = raw_rows
        warmup_rows = []

    raw_frame_kept, raw_frame_eval_cnt, raw_frame_warmup_cnt = load_raw_frames_dir(input_path, args.warmup_sec)

    checks = run_plausibility_checks(kept_rows, pl_clk_hz, args.power_tol, args.cycle_tol)
    scenarios = summarize_by_scenario(kept_rows, raw_frame_rows=raw_frame_kept if raw_frame_kept else None)

    assets_dir = Path(args.assets_dir)
    out_dir = Path(args.out_dir)
    assets_dir.mkdir(parents=True, exist_ok=True)
    out_dir.mkdir(parents=True, exist_ok=True)

    # Render charts using pure Pillow (primary) with optional matplotlib info note
    if args.backend == "matplotlib":
        try:
            import matplotlib  # noqa: F401
        except ImportError:
            print("[evaluate] matplotlib not installed; falling back to pure Pillow renderer.", file=sys.stderr)

    chart_overview = assets_dir / "eval_scenario_overview.png"
    chart_ts = assets_dir / "eval_timeseries_small_multiples.png"
    chart_dist = assets_dir / "eval_frametime_distribution.png"

    render_scenario_overview_png(scenarios, chart_overview, synthetic, args.warmup_sec, pl_clk_hz)
    render_timeseries_png(raw_rows, chart_ts, synthetic, args.warmup_sec)
    render_frametime_dist_png(scenarios, chart_dist, synthetic, args.warmup_sec)

    report: Dict[str, Any] = {
        "generated_utc": dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "input_csv": str(csv_path.as_posix()),
        "meta_json": str(meta_path.as_posix()) if meta_path else None,
        "metadata": meta,
        "warmup_sec": args.warmup_sec,
        "warmup_mode": args.warmup_mode,
        "pl_clk_hz": pl_clk_hz,
        "rows_total": len(raw_rows),
        "rows_evaluated": len(kept_rows),
        "rows_warmup_discarded": len(warmup_rows),
        "raw_frames_evaluated": raw_frame_eval_cnt,
        "raw_frames_warmup_discarded": raw_frame_warmup_cnt,
        "plausibility_checks": checks,
        "scenarios": scenarios,
        "charts": [
            str(chart_overview.as_posix()),
            str(chart_ts.as_posix()),
            str(chart_dist.as_posix()),
        ],
    }

    summary_json = out_dir / "summary.json"
    summary_md = out_dir / "summary.md"
    summary_json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    write_markdown_summary(report, summary_md)

    failed = [c for c in checks if c["status"] == "FAIL"]
    print(f"[evaluate] Evaluated {len(kept_rows)}/{len(raw_rows)} rows across {len(scenarios)} scenario(s) (synthetic={synthetic})")
    for c in checks:
        print(f"[evaluate] Check {c['name']}: {c['status']} — {c['detail']}")
    print(f"[evaluate] Wrote {summary_json} & {summary_md}")
    print(f"[evaluate] Charts -> {chart_overview}, {chart_ts}, {chart_dist}")

    if args.strict and failed:
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
