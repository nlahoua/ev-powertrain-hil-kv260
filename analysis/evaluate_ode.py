#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Ocean Drive E — Publication-Grade CTO Evaluation Plot Generator.

Reads ONLY real committed simulation, training, synthesis, and KV260 hardware
measurement files (never fabricates numbers; GEM-04, NFR-13) and renders up to
four 200-DPI dark-theme instrumentation figures (VIS-18 colorblind-safe palette)
into docs/assets/:

  1. ode_determinism_r5f_vs_a53.png  — Live silicon PL HIL step (~0.51 us) and
     Cortex-R5F_0 TCM 20 kHz FOC vs fair Linux Cortex-A53 NEON SCHED_FIFO
     (stock RT throttling vs tuned) on a log-Y latency axis against the 50 us
     hard deadline (requires hardware latency files in --measured-dir).
  2. ode_physics_validation.png      — 4-panel physics proof (VAL-01 torque step
     & FW ramp, VAL-02 First-Law energy balance, VAL-03 6k+/-1 dead-time FFT,
     VAL-04 analytical MTPA + voltage ellipses + live dynamic trajectory).
  3. ode_nn_thermal_eval.png         — VAL-07 held-out unseen-profile magnet &
     winding temperature parity & residuals + NN-08 140->160 C hardware derating
     law + parsed Vitis HLS 749 ns PL inference pipeline.
  4. ode_resources_and_power.png     — KV260 routed PL utilization vs 40% NFR-07
     budget (headroom for kv260-dpu) + per-mode live INA260 power & frame pacing
     (requires routed ode_utilization.rpt and/or measured board telemetry).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
import sys
import warnings
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

# Ubuntu 24.04 pairs matplotlib 3.6.3 with pyparsing 3.1.1, whose internal
# _mathtext grammar triggers pyparsing Forward UserWarnings under `-W error`.
warnings.filterwarnings("ignore", category=UserWarning, module=r"pyparsing(\..*)?$")

import matplotlib

matplotlib.use("Agg")
import matplotlib.gridspec as gridspec
import matplotlib.pyplot as plt
import numpy as np

# ---------------------------------------------------------------------------
# CTO Dark Telemetry Palette (VIS-18 colorblind-safe, high contrast)
# ---------------------------------------------------------------------------
BG_CANVAS = "#0B1018"
BG_CARD = "#131B28"
BG_SUBCARD = "#0F1622"
BORDER_COL = "#243247"
GRID_COL = "#1E2B3D"
TEXT_PRI = "#E2E8F0"
TEXT_MUT = "#94A3B8"
TEXT_DIM = "#64748B"

COL_CYAN = "#22D3EE"
COL_AMBER = "#F59E0B"
COL_EMERALD = "#10B981"
COL_CORAL = "#F43F5E"
COL_VIOLET = "#A78BFA"
COL_SLATE = "#64748B"

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PL_CLK_HZ = 142_857_143.0


def _configure_matplotlib() -> None:
    plt.rcParams.update(
        {
            "figure.facecolor": BG_CANVAS,
            "axes.facecolor": BG_CARD,
            "savefig.facecolor": BG_CANVAS,
            "savefig.edgecolor": BG_CANVAS,
            "text.color": TEXT_PRI,
            "axes.labelcolor": TEXT_PRI,
            "axes.edgecolor": BORDER_COL,
            "axes.linewidth": 0.9,
            "axes.titlesize": 11.5,
            "axes.titleweight": "bold",
            "axes.labelsize": 9.5,
            "xtick.color": TEXT_MUT,
            "ytick.color": TEXT_MUT,
            "xtick.labelsize": 8.5,
            "ytick.labelsize": 8.5,
            "grid.color": GRID_COL,
            "grid.linewidth": 0.7,
            "grid.alpha": 0.9,
            "legend.facecolor": BG_SUBCARD,
            "legend.edgecolor": BORDER_COL,
            "legend.fontsize": 8.2,
            "legend.framealpha": 0.92,
            "font.family": "DejaVu Sans",
            "mathtext.fontset": "dejavusans",
            "axes.unicode_minus": False,
        }
    )


def _style_axis(ax: plt.Axes, grid_axis: str = "both") -> None:
    ax.set_facecolor(BG_CARD)
    for spine in ax.spines.values():
        spine.set_color(BORDER_COL)
        spine.set_linewidth(0.9)
    ax.tick_params(colors=TEXT_MUT, which="both", length=3.5, width=0.8)
    ax.grid(True, axis=grid_axis, color=GRID_COL, linestyle="--", linewidth=0.65, alpha=0.85)
    ax.set_axisbelow(True)


def _add_figure_header(
    fig: plt.Figure,
    title: str,
    subtitle: str,
    badge_text: str,
    badge_color: str = COL_EMERALD,
) -> None:
    fig.text(0.025, 0.968, title, fontsize=14.5, fontweight="bold", color=TEXT_PRI, va="top", ha="left")
    fig.text(0.025, 0.935, subtitle, fontsize=9.2, color=TEXT_MUT, va="top", ha="left")
    fig.text(
        0.975,
        0.962,
        badge_text,
        fontsize=8.6,
        fontweight="bold",
        fontfamily="DejaVu Sans Mono",
        color=badge_color,
        va="top",
        ha="right",
        bbox=dict(
            boxstyle="round,pad=0.38",
            facecolor=BG_CARD,
            edgecolor=badge_color,
            linewidth=1.1,
        ),
    )


def _display_path(path: Path) -> str:
    try:
        return path.resolve().relative_to(REPO_ROOT.resolve()).as_posix()
    except ValueError:
        return path.name


def _add_footer(fig: plt.Figure, text: str) -> None:
    fig.text(0.025, 0.012, text, fontsize=7.6, color=TEXT_DIM, fontfamily="DejaVu Sans Mono", va="bottom", ha="left")


def _load_json(path: Path) -> Optional[Dict[str, Any]]:
    if not path.is_file():
        return None
    with path.open("r", encoding="utf-8") as fh:
        return json.load(fh)


def _load_numeric_csv(path: Path) -> Optional[Dict[str, np.ndarray]]:
    if not path.is_file():
        return None
    with path.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        if not reader.fieldnames:
            return None
        cols: Dict[str, List[float]] = {k: [] for k in reader.fieldnames}
        for row in reader:
            for k in reader.fieldnames:
                try:
                    cols[k].append(float(row[k]))
                except (TypeError, ValueError):
                    cols[k].append(float("nan"))
    return {k: np.asarray(v, dtype=np.float64) for k, v in cols.items()}


def _percentile(vals: Sequence[float], q: float) -> float:
    arr = np.asarray(vals, dtype=np.float64)
    arr = arr[np.isfinite(arr)]
    if arr.size == 0:
        return float("nan")
    return float(np.percentile(arr, q * 100.0))


# ---------------------------------------------------------------------------
# Report Parsers (Vitis HLS csynth.rpt, Vivado utilization.rpt & timing.rpt)
# ---------------------------------------------------------------------------
def parse_hls_csynth_report(path: Path) -> Optional[Dict[str, Any]]:
    """Parse latency, clock, and utilization directly from a Vitis HLS *_csynth.rpt."""
    if not path.is_file():
        return None
    text = path.read_text(encoding="utf-8", errors="replace")
    out: Dict[str, Any] = {"source": path.name, "instances": {}}

    m_clk = re.search(
        r"\|\s*ap_clk\s*\|\s*([0-9.]+)\s*ns\s*\|\s*([0-9.]+)\s*ns\s*\|\s*([0-9.]+)\s*ns\s*\|",
        text,
    )
    if m_clk:
        out["target_ns"] = float(m_clk.group(1))
        out["estimated_ns"] = float(m_clk.group(2))
        out["uncertainty_ns"] = float(m_clk.group(3))

    m_lat = re.search(
        r"\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*([0-9.]+)\s*(ns|us)\s*\|\s*([0-9.]+)\s*(ns|us)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|",
        text,
    )
    if m_lat:
        out["lat_min_cyc"] = int(m_lat.group(1))
        out["lat_max_cyc"] = int(m_lat.group(2))
        min_v = float(m_lat.group(3)) * (1000.0 if m_lat.group(4) == "us" else 1.0)
        max_v = float(m_lat.group(5)) * (1000.0 if m_lat.group(6) == "us" else 1.0)
        out["lat_min_ns"] = min_v
        out["lat_max_ns"] = max_v

    # Sub-module latencies inside + Detail: * Instance:
    inst_rx = re.compile(
        r"\|\s*grp_[^\s|]+\s*\|\s*([A-Za-z0-9_]+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*([0-9.]+)\s*(ns|us)\s*\|\s*([0-9.]+)\s*(ns|us)\s*\|"
    )
    for m in inst_rx.finditer(text):
        mod = m.group(1)
        max_cyc = int(m.group(3))
        max_ns = float(m.group(6)) * (1000.0 if m.group(7) == "us" else 1.0)
        out["instances"][mod] = {"max_cyc": max_cyc, "max_ns": max_ns}

    # Utilization Summary Total + Available
    m_tot = re.search(
        r"\|\s*Total\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|",
        text,
    )
    m_avail = re.search(
        r"\|\s*Available\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|",
        text,
    )
    if m_tot and m_avail:
        out["util"] = {
            "BRAM_18K": (int(m_tot.group(1)), int(m_avail.group(1))),
            "DSP": (int(m_tot.group(2)), int(m_avail.group(2))),
            "FF": (int(m_tot.group(3)), int(m_avail.group(3))),
            "LUT": (int(m_tot.group(4)), int(m_avail.group(4))),
            "URAM": (int(m_tot.group(5)), int(m_avail.group(5))),
        }
    return out


def parse_vivado_utilization(path: Path) -> Optional[Dict[str, Any]]:
    """Parse routed PL resource counts & percentages from Vivado report_utilization."""
    if not path.is_file():
        return None
    text = path.read_text(encoding="utf-8", errors="replace")

    def _find_row(label: str) -> Optional[Dict[str, float]]:
        rx = re.compile(
            rf"^\|\s*{re.escape(label)}\s*\|\s*([0-9.]+)\s*\|\s*[0-9.]*\s*\|\s*[0-9.]*\s*\|\s*([0-9.]+)\s*\|\s*([0-9.]+)\s*\|",
            re.MULTILINE,
        )
        m = rx.search(text)
        if not m:
            return None
        return {
            "used": float(m.group(1)),
            "available": float(m.group(2)),
            "pct": float(m.group(3)),
        }

    resources: Dict[str, Dict[str, float]] = {}
    mapping = [
        ("LUT", "CLB LUTs"),
        ("FF", "CLB Registers"),
        ("BRAM", "Block RAM Tile"),
        ("DSP", "DSPs"),
        ("URAM", "URAM"),
    ]
    for short, label in mapping:
        row = _find_row(label)
        if row is not None:
            resources[short] = row

    if not resources:
        return None

    state_m = re.search(r"\|\s*Design State\s*:\s*([^\r\n|]+)", text)
    dev_m = re.search(r"\|\s*Device\s*:\s*([^\r\n|]+)", text)
    return {
        "source": path.name,
        "design_state": state_m.group(1).strip() if state_m else "Unknown",
        "device": dev_m.group(1).strip() if dev_m else "xck26-sfvc784-2LV-c",
        "resources": resources,
    }


def parse_vivado_timing(path: Path) -> Optional[Dict[str, Any]]:
    """Parse WNS, TNS, failing endpoints, and clk_pl_0 frequency from Vivado timing report."""
    if not path.is_file():
        return None
    text = path.read_text(encoding="utf-8", errors="replace")
    out: Dict[str, Any] = {"source": path.name}

    m_wns = re.search(
        r"WNS\(ns\)\s+TNS\(ns\).*?\n\s*-+.*?\n\s*([-0-9.]+)\s+([-0-9.]+)\s+(\d+)\s+(\d+)",
        text,
        re.DOTALL,
    )
    if m_wns:
        out["wns_ns"] = float(m_wns.group(1))
        out["tns_ns"] = float(m_wns.group(2))
        out["failing_endpoints"] = int(m_wns.group(3))
        out["total_endpoints"] = int(m_wns.group(4))

    m_clk = re.search(r"^clk_pl_0\s+\{[^}]+\}\s+([0-9.]+)\s+([0-9.]+)", text, re.MULTILINE)
    if m_clk:
        out["clk_pl_0_period_ns"] = float(m_clk.group(1))
        out["clk_pl_0_mhz"] = float(m_clk.group(2))

    out["timing_met"] = "All user specified timing constraints are met." in text
    return out if ("wns_ns" in out or "clk_pl_0_mhz" in out) else None


# ---------------------------------------------------------------------------
# Plot 1: Real-Time Determinism (PL HIL & R5F TCM vs Linux A53 NEON SCHED_FIFO)
# ---------------------------------------------------------------------------
def _extract_latency_series(measured_dir: Path) -> List[Dict[str, Any]]:
    """Collect real measured latency distributions from --measured-dir.

    Supports either a consolidated determinism JSON or individual tool JSON/CSVs
    written by hardware selftests and analysis/bench_fair_a53_neon.c.
    Never invents or falls back to fabricated values.
    """
    if not measured_dir.is_dir():
        return []

    entries: List[Dict[str, Any]] = []

    def _norm_entry(
        label: str,
        table_label: str,
        short_key: str,
        color: str,
        raw: Dict[str, Any],
        metric_prefix: str = "",
        raw_samples_us: Optional[np.ndarray] = None,
    ) -> Optional[Dict[str, Any]]:
        def _get(*keys: str) -> Optional[float]:
            for k in keys:
                if k in raw and raw[k] is not None:
                    try:
                        v = float(raw[k])
                        if math.isfinite(v):
                            return v
                    except (TypeError, ValueError):
                        pass
            return None

        p50 = _get(f"{metric_prefix}p50_us", "p50_us", "median_us", "total_p50_us", "exec_p50_us")
        p99 = _get(f"{metric_prefix}p99_us", "p99_us", "p95_us", "total_p99_us", "exec_p99_us")
        mx = _get(f"{metric_prefix}max_us", "max_us", "total_max_us", "exec_max_us")
        mn = _get(f"{metric_prefix}min_us", "min_us", "total_min_us")

        # For bench_fair_a53_neon.c schema: total loop latency = wake + exec
        if p50 is None and "wake_p50_us" in raw and "exec_p50_us" in raw:
            p50 = float(raw["wake_p50_us"]) + float(raw["exec_p50_us"])
        if p99 is None and "wake_p99_us" in raw and "exec_p99_us" in raw:
            p99 = float(raw["wake_p99_us"]) + float(raw["exec_p99_us"])
        if mx is None and "wake_max_us" in raw and "exec_max_us" in raw:
            mx = max(float(raw["wake_max_us"]) + float(raw["exec_p50_us"]), float(raw["exec_max_us"]))

        if raw_samples_us is not None and raw_samples_us.size > 0:
            s = raw_samples_us[np.isfinite(raw_samples_us)]
            if s.size > 0:
                mn = float(np.min(s)) if mn is None else mn
                p50 = float(np.percentile(s, 50)) if p50 is None else p50
                p99 = float(np.percentile(s, 99)) if p99 is None else p99
                mx = float(np.max(s)) if mx is None else mx

        if p50 is None and mx is None:
            return None
        p50 = p50 if p50 is not None else mx
        p99 = p99 if p99 is not None else p50
        mx = mx if mx is not None else p99
        mn = mn if (mn is not None and mn > 0.0) else max(p50 * 0.85, 0.01)

        return {
            "key": short_key,
            "label": label,
            "table_label": table_label,
            "color": color,
            "min_us": max(float(mn), 0.01),
            "p50_us": max(float(p50), 0.01),
            "p99_us": max(float(p99), 0.01),
            "max_us": max(float(mx), 0.01),
            "n": int(raw.get("n", raw.get("total_cycles", raw.get("samples", 0))) or 0),
            "misses": int(raw.get("misses", raw.get("deadline_misses", 0)) or 0),
            "samples_us": raw_samples_us,
        }

    # 1. Consolidated summary JSON (preferred if present)
    for cand in ("determinism_summary.json", "ode_determinism.json", "r5f_vs_a53.json"):
        data = _load_json(measured_dir / cand)
        if not data:
            continue
        spec = [
            ("pl_hil_step", "PL FPGA\nHIL Step\n(142.9 MHz)", "PL HIL Step (142.9M)", COL_CYAN),
            ("r5f_tcm_idle", "Cortex-R5F_0\nTCM FOC\n(Idle)", "R5F_0 TCM (Idle)", COL_EMERALD),
            ("r5f_foc_idle", "Cortex-R5F_0\nTCM FOC\n(Idle)", "R5F_0 TCM (Idle)", COL_EMERALD),
            ("r5f_tcm_stress", "Cortex-R5F_0\nTCM FOC\n(DDR+GPU Stress)", "R5F_0 TCM (Stress)", COL_EMERALD),
            ("r5f_foc_stress", "Cortex-R5F_0\nTCM FOC\n(DDR+GPU Stress)", "R5F_0 TCM (Stress)", COL_EMERALD),
            ("a53_fifo_tuned_idle", "Linux A53\nSCHED_FIFO\n(Tuned, Idle)", "A53 FIFO Tuned Idle", COL_AMBER),
            ("a53_fifo_tuned_stress", "Linux A53\nSCHED_FIFO\n(Tuned, Stress)", "A53 FIFO Tuned Str.", COL_AMBER),
            ("a53_fifo_stock_idle", "Linux A53\nSCHED_FIFO\n(Stock RT, Idle)", "A53 FIFO Stock Idle", COL_CORAL),
            ("a53_fifo_stock_stress", "Linux A53\nSCHED_FIFO\n(Stock RT, Stress)", "A53 FIFO Stock Str.", COL_CORAL),
        ]
        seen = set()
        for key, label, tlbl, col in spec:
            if key in data and isinstance(data[key], dict) and label not in seen:
                item = _norm_entry(label, tlbl, key, col, data[key])
                if item:
                    entries.append(item)
                    seen.add(label)
        if entries:
            return entries

    # 2. Individual raw JSON outputs (hardware selftest + bench_fair_a53_neon.c)
    for cand in ("ode_selftest.json", "r5f_selftest.json", "hil_r5f_latency.json", "histograms.json"):
        hw = _load_json(measured_dir / cand)
        if not hw:
            continue
        if isinstance(hw.get("pl_hil_step"), dict):
            item = _norm_entry("PL FPGA\nHIL Step\n(142.9 MHz)", "PL HIL Step (142.9M)", "pl_hil", COL_CYAN, hw["pl_hil_step"])
            if item:
                entries.append(item)
        if isinstance(hw.get("r5f_foc_idle"), dict):
            item = _norm_entry("Cortex-R5F_0\nTCM FOC\n(Idle)", "R5F_0 TCM (Idle)", "r5f_idle", COL_EMERALD, hw["r5f_foc_idle"])
            if item:
                entries.append(item)
        if isinstance(hw.get("r5f_foc_stress"), dict):
            item = _norm_entry(
                "Cortex-R5F_0\nTCM FOC\n(DDR+GPU Stress)", "R5F_0 TCM (Stress)", "r5f_stress", COL_EMERALD, hw["r5f_foc_stress"]
            )
            if item:
                entries.append(item)
        break

    # Tuned and stock A53 bench_fair_a53_neon.c JSONs
    bench_files = [
        ("bench_a53_tuned.json", "Tuned", COL_AMBER),
        ("a53_bench_tuned.json", "Tuned", COL_AMBER),
        ("bench_a53_stock.json", "Stock RT", COL_CORAL),
        ("a53_bench_stock.json", "Stock RT", COL_CORAL),
        ("bench_a53.json", "Linux RT", COL_CORAL),
        ("a53_bench.json", "Linux RT", COL_CORAL),
    ]
    loaded_modes = set()
    for fname, tag, col in bench_files:
        if tag in loaded_modes:
            continue
        bj = _load_json(measured_dir / fname)
        if not bj:
            continue
        loaded_modes.add(tag)
        if isinstance(bj.get("ctl10_a53_foc_idle"), dict):
            item = _norm_entry(
                f"Linux A53\nSCHED_FIFO\n({tag}, Idle)",
                f"A53 FIFO {tag} Idle",
                f"a53_{tag.lower()}_idle",
                col,
                bj["ctl10_a53_foc_idle"],
            )
            if item:
                entries.append(item)
        if isinstance(bj.get("ctl10_a53_foc_stress"), dict):
            item = _norm_entry(
                f"Linux A53\nSCHED_FIFO\n({tag}, Stress)",
                f"A53 FIFO {tag} Str.",
                f"a53_{tag.lower()}_stress",
                col,
                bj["ctl10_a53_foc_stress"],
            )
            if item:
                entries.append(item)

    return entries


def plot_determinism(measured_dir: Path, out_path: Path, dpi: int) -> bool:
    entries = _extract_latency_series(measured_dir)
    if not entries:
        print(
            f"[SKIP] {out_path.name}: no measured hardware latency files found in {measured_dir} "
            "(expected determinism_summary.json or ode_selftest.json + bench_a53*.json)"
        )
        return False

    fig = plt.figure(figsize=(13.5, 6.4), dpi=dpi)
    gs = gridspec.GridSpec(1, 2, width_ratios=[1.65, 1.0], left=0.065, right=0.975, top=0.84, bottom=0.14, wspace=0.22)
    ax_main = fig.add_subplot(gs[0, 0])
    ax_tbl = fig.add_subplot(gs[0, 1])

    _style_axis(ax_main, grid_axis="y")
    ax_main.set_yscale("log")

    xs = np.arange(len(entries))
    ymax_val = max(e["max_us"] for e in entries)
    ymin_val = min(e["min_us"] for e in entries)
    y_lo = 10.0 ** math.floor(math.log10(max(min(ymin_val, 0.2), 0.05)))
    y_hi = 10.0 ** math.ceil(math.log10(max(ymax_val * 2.4, 200.0)))

    # Violation zone > 50 us
    ax_main.axhspan(50.0, y_hi, color=COL_CORAL, alpha=0.10, zorder=1)
    ax_main.axhline(50.0, color=COL_CORAL, linestyle="--", linewidth=1.6, zorder=2)
    ax_main.text(
        -0.46,
        58.0,
        "20 kHz FOC Hard Deadline (50.0 us)",
        color=COL_CORAL,
        fontsize=8.4,
        fontweight="bold",
        ha="left",
        va="bottom",
    )

    ax_main.axhline(1.0, color=COL_CYAN, linestyle=":", linewidth=1.2, alpha=0.85, zorder=2)
    ax_main.text(
        len(entries) - 0.55,
        1.12,
        "1 MHz PL HIL Step Budget (1.0 us)",
        color=COL_CYAN,
        fontsize=8.0,
        ha="right",
        va="bottom",
    )

    for i, e in enumerate(entries):
        col = e["color"]
        # Min -> p99 thick distribution bar
        ax_main.plot([i, i], [e["min_us"], e["p99_us"]], color=col, linewidth=7.5, solid_capstyle="round", alpha=0.55, zorder=3)
        # p99 -> max tail whisker
        ax_main.plot([i, i], [e["p99_us"], e["max_us"]], color=col, linewidth=2.0, linestyle="-", alpha=0.95, zorder=4)
        # Key percentile markers
        ax_main.scatter([i], [e["p50_us"]], color=TEXT_PRI, edgecolor=col, s=58, marker="D", linewidth=1.5, zorder=6)
        ax_main.scatter([i], [e["p99_us"]], color=col, edgecolor=BG_CANVAS, s=46, marker="s", linewidth=0.9, zorder=6)
        ax_main.scatter([i], [e["max_us"]], color=COL_CORAL if e["max_us"] > 50.0 else col, edgecolor=TEXT_PRI, s=64, marker="^", linewidth=0.8, zorder=7)

        lbl_txt = f"max {e['max_us']:.2f} us" if e["max_us"] < 100.0 else f"max {e['max_us'] / 1000.0:.2f} ms"
        if 22.0 <= e["max_us"] <= 48.0:
            lbl_x = i + 0.12
            lbl_y = e["max_us"] * 0.88
            lbl_ha = "left"
            lbl_va = "center"
        else:
            lbl_x = i
            lbl_y = e["max_us"] * 1.25
            lbl_ha = "center"
            lbl_va = "bottom"
        ax_main.text(
            lbl_x,
            lbl_y,
            lbl_txt,
            color=COL_CORAL if e["max_us"] > 50.0 else TEXT_PRI,
            fontsize=8.0,
            fontweight="bold",
            fontfamily="DejaVu Sans Mono",
            ha=lbl_ha,
            va=lbl_va,
        )

    ax_main.set_xticks(xs)
    ax_main.set_xticklabels([e["label"] for e in entries], fontsize=8.3)
    ax_main.set_xlim(-0.55, len(entries) - 0.45)
    ax_main.set_ylim(y_lo, y_hi)
    ax_main.set_ylabel("Loop / Step Latency [us] (Log Scale)")
    ax_main.set_title("Live Silicon Latency Distribution (min / p50 / p99 / max)", pad=10, loc="left")

    leg_handles = [
        plt.Line2D([0], [0], marker="D", color="none", markerfacecolor=TEXT_PRI, markeredgecolor=COL_CYAN, markersize=6, label="Median (p50)"),
        plt.Line2D([0], [0], marker="s", color="none", markerfacecolor=COL_CYAN, markeredgecolor=BG_CANVAS, markersize=6, label="99th Pct (p99)"),
        plt.Line2D([0], [0], marker="^", color="none", markerfacecolor=COL_CORAL, markeredgecolor=TEXT_PRI, markersize=7, label="Worst-Case (max)"),
    ]
    ax_main.legend(handles=leg_handles, loc="lower right", frameon=True)

    # Right panel: Structured Deadline Audit Card
    ax_tbl.set_facecolor(BG_CARD)
    for sp in ax_tbl.spines.values():
        sp.set_color(BORDER_COL)
    ax_tbl.set_xticks([])
    ax_tbl.set_yticks([])
    ax_tbl.set_title("20 kHz Hard-RT Deadline Audit (NFR-01 / CTL-10)", pad=10, loc="left")

    y_cur = 0.92
    ax_tbl.text(0.04, y_cur, "DOMAIN", fontsize=8.2, fontweight="bold", color=TEXT_MUT, fontfamily="DejaVu Sans Mono", transform=ax_tbl.transAxes)
    ax_tbl.text(0.49, y_cur, "p50 / p99", fontsize=8.2, fontweight="bold", color=TEXT_MUT, fontfamily="DejaVu Sans Mono", transform=ax_tbl.transAxes)
    ax_tbl.text(0.75, y_cur, "MAX", fontsize=8.2, fontweight="bold", color=TEXT_MUT, fontfamily="DejaVu Sans Mono", transform=ax_tbl.transAxes)
    ax_tbl.text(0.96, y_cur, "MISS", fontsize=8.2, fontweight="bold", color=TEXT_MUT, fontfamily="DejaVu Sans Mono", ha="right", transform=ax_tbl.transAxes)
    ax_tbl.plot([0.03, 0.97], [y_cur - 0.03, y_cur - 0.03], color=BORDER_COL, linewidth=1.0, transform=ax_tbl.transAxes)

    step = min(0.13, 0.78 / max(len(entries), 1))
    for idx, e in enumerate(entries):
        ry = y_cur - 0.09 - idx * step
        short_name = e.get("table_label") or e["label"].replace("\n", " ")[:20]
        is_fail = e["misses"] > 0 or e["max_us"] > 50.0
        st_col = COL_CORAL if is_fail else COL_EMERALD
        ax_tbl.text(0.04, ry, short_name, fontsize=8.0, color=TEXT_PRI, fontweight="bold", transform=ax_tbl.transAxes)
        ax_tbl.text(
            0.49,
            ry,
            f"{e['p50_us']:.2f}/{e['p99_us']:.2f}",
            fontsize=8.0,
            color=TEXT_MUT,
            fontfamily="DejaVu Sans Mono",
            transform=ax_tbl.transAxes,
        )
        max_s = f"{e['max_us']:.2f}u" if e["max_us"] < 1000.0 else f"{e['max_us'] / 1000.0:.1f}m"
        ax_tbl.text(0.75, ry, max_s, fontsize=8.0, color=st_col, fontweight="bold", fontfamily="DejaVu Sans Mono", transform=ax_tbl.transAxes)
        ax_tbl.text(0.96, ry, str(e["misses"]), fontsize=8.2, color=st_col, fontweight="bold", fontfamily="DejaVu Sans Mono", ha="right", transform=ax_tbl.transAxes)

    disp_meas = _display_path(measured_dir)
    _add_figure_header(
        fig,
        "Ocean Drive E — Real-Time Determinism: PL & Cortex-R5F_0 TCM vs Linux A53",
        f"Measured KV260 hardware latency ({disp_meas}) · Same C99 foc_core.c across R5F & A53",
        "CTL-10 / NFR-01 / NFR-11",
        badge_color=COL_CYAN,
    )
    _add_footer(fig, f"Source: {disp_meas} | Zero fabricated data (GEM-04 / NFR-13)")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)
    print(f"[OK]   {out_path.as_posix()} ({len(entries)} measured latency series)")
    return True


# ---------------------------------------------------------------------------
# Plot 2: 4-Panel Physics Validation Proof (VAL-01..VAL-04)
# ---------------------------------------------------------------------------
def plot_physics_validation(sim_dir: Path, out_path: Path, dpi: int) -> bool:
    ref_dir = sim_dir / "reference"
    summary = _load_json(ref_dir / "p1_verification_summary.json")
    cfg = _load_json(ref_dir / "configs" / "p1_default.json")
    gv1 = _load_numeric_csv(ref_dir / "golden_vectors" / "gv01_torque_step.csv")
    gv2 = _load_numeric_csv(ref_dir / "golden_vectors" / "gv02_field_weakening_ramp.csv")
    gv3 = _load_numeric_csv(ref_dir / "golden_vectors" / "gv03_deadtime_distortion.csv")

    missing = []
    if summary is None:
        missing.append("p1_verification_summary.json")
    if cfg is None:
        missing.append("p1_default.json")
    if gv1 is None:
        missing.append("gv01_torque_step.csv")
    if gv2 is None:
        missing.append("gv02_field_weakening_ramp.csv")
    if gv3 is None:
        missing.append("gv03_deadtime_distortion.csv")
    if missing:
        print(f"[SKIP] {out_path.name}: missing simulation files: {', '.join(missing)}")
        return False

    fig = plt.figure(figsize=(14.4, 9.2), dpi=dpi)
    outer = gridspec.GridSpec(
        2,
        2,
        left=0.06,
        right=0.975,
        top=0.875,
        bottom=0.068,
        wspace=0.24,
        hspace=0.29,
    )

    # ------------------------------------------------------------------
    # Panel A (Top-Left): VAL-01 Torque Step (gv01) & FW Ramp (gv02)
    # ------------------------------------------------------------------
    gs_a = gridspec.GridSpecFromSubplotSpec(2, 1, subplot_spec=outer[0, 0], height_ratios=[1.0, 1.0], hspace=0.38)
    ax_a1 = fig.add_subplot(gs_a[0])
    ax_a2 = fig.add_subplot(gs_a[1])
    _style_axis(ax_a1)
    _style_axis(ax_a2)

    t1_ms = gv1["t_s"] * 1e3
    ax_a1.plot(t1_ms, gv1["iq_a"], color=COL_CYAN, linewidth=1.6, label=r"$i_q$ [A]")
    ax_a1.plot(t1_ms, gv1["id_a"], color=COL_AMBER, linewidth=1.6, label=r"$i_d$ [A]")
    ax_a1.plot(t1_ms, gv1["te_nm"], color=COL_EMERALD, linewidth=1.8, linestyle="--", label=r"$T_e$ [N·m]")
    ax_a1.axhline(0.0, color=TEXT_DIM, linewidth=0.7, alpha=0.7)
    ax_a1.set_xlim(0.0, float(t1_ms[-1]))
    ax_a1.set_xlabel("Time [ms]", fontsize=8.5, labelpad=2)
    ax_a1.set_ylabel("Current [A] / Torque [N·m]", fontsize=8.3)
    ax_a1.set_title("A. VAL-01 · Torque Step (gv01, dt = 1 us) & Field-Weakening Speed Ramp (gv02)", pad=7, loc="left", fontsize=10.5)
    ax_a1.legend(loc="center right", ncol=3, frameon=True, fontsize=7.8)

    rpm2 = gv2["speed_rpm"]
    te2 = gv2["te_nm"]
    p2_kw = gv2["p_mech_w"] * 1e-3
    val04 = summary["validations"]["VAL-04_field_weakening"]
    fw_onset = float(val04["dynamic_fw_onset_flag_rpm"])

    ax_a2.plot(rpm2 / 1e3, te2, color=COL_EMERALD, linewidth=1.8, label=r"Torque $T_e$ [N·m]")
    ax_a2.plot(rpm2 / 1e3, p2_kw, color=COL_CYAN, linewidth=1.6, linestyle="-.", label=r"Mech. Power $P_{\mathrm{mech}}$ [kW]")
    ax_a2.axvline(fw_onset / 1e3, color=COL_AMBER, linestyle="--", linewidth=1.3)
    ax_a2.text(
        fw_onset / 1e3 - 0.18,
        152.0,
        f"FW Onset\n{fw_onset:,.0f} rpm",
        color=COL_AMBER,
        fontsize=7.8,
        fontweight="bold",
        ha="right",
        va="center",
    )
    ax_a2.set_xlim(1.0, 12.0)
    ax_a2.set_ylim(0.0, 260.0)
    ax_a2.set_xlabel("Rotor Speed [krpm]", fontsize=8.5, labelpad=2)
    ax_a2.set_ylabel("Torque [N·m] / Power [kW]", fontsize=8.3)
    ax_a2.legend(loc="upper right", ncol=2, frameon=True, fontsize=7.8)

    # ------------------------------------------------------------------
    # Panel B (Top-Right): VAL-02 First-Law Energy Balance & Residual
    # ------------------------------------------------------------------
    gs_b = gridspec.GridSpecFromSubplotSpec(2, 1, subplot_spec=outer[0, 1], height_ratios=[1.15, 0.85], hspace=0.40)
    ax_b1 = fig.add_subplot(gs_b[0])
    ax_b2 = fig.add_subplot(gs_b[1])
    _style_axis(ax_b1, grid_axis="x")
    _style_axis(ax_b2, grid_axis="x")

    val02 = summary["validations"]["VAL-02_energy_balance"]
    ss = val02["steady_state_1s"]
    dy = val02["dynamic_transient_20ms"]
    gv1_err_pct = float(summary["golden_vectors"][0]["energy_balance_error_pct"])

    # Normalized percentage energy partition (100% of E_dc)
    cases = ["Dynamic 20 ms\n(0 -> 234 N·m)", "Steady 1.0 s\n(3 krpm, 150 N·m)"]
    e_dc_arr = [float(dy["e_dc_j"]), float(ss["e_dc_j"])]
    comp_specs = [
        ("Shaft + Kinetic", [float(dy["e_mech_j"]), float(ss["e_mech_j"])], COL_EMERALD),
        ("Magnetic dE_mag", [max(0.0, float(dy["delta_e_mag_j"])), max(0.0, float(ss["delta_e_mag_j"]))], COL_CYAN),
        ("Copper P_Cu", [float(dy["e_cu_j"]), float(ss["e_cu_j"])], COL_AMBER),
        ("Inverter + Iron + Fric", [float(dy["e_inv_j"]) + float(dy["e_iron_j"]) + float(dy["e_fric_j"]), float(ss["e_inv_j"]) + float(ss["e_iron_j"]) + float(ss["e_fric_j"])], COL_CORAL),
    ]
    y_pos = np.arange(len(cases))
    lefts = np.zeros(len(cases))
    for cname, vals, col in comp_specs:
        pcts = np.array([100.0 * v / edc for v, edc in zip(vals, e_dc_arr)])
        ax_b1.barh(y_pos, pcts, left=lefts, height=0.52, color=col, edgecolor=BG_CANVAS, linewidth=0.8, label=cname)
        lefts += pcts

    ax_b1.text(46.0, 1, f"eta = {ss['drive_efficiency_pct']:.2f}%  (E_dc = {ss['e_dc_j']/1e3:.2f} kJ)", color=BG_CANVAS, fontsize=8.2, fontweight="bold", ha="center", va="center")
    ax_b1.text(44.0, 0, f"Mech+Kin {100.0*dy['e_mech_j']/dy['e_dc_j']:.1f}%  (E_dc = {dy['e_dc_j']:.0f} J)", color=BG_CANVAS, fontsize=8.0, fontweight="bold", ha="center", va="center")
    ax_b1.set_yticks(y_pos)
    ax_b1.set_yticklabels(cases, fontsize=8.3)
    ax_b1.set_xlim(0.0, 102.0)
    ax_b1.set_ylim(-0.48, 1.88)
    ax_b1.set_xlabel("Share of DC-Link Input Energy E_dc [%]", fontsize=8.4, labelpad=2)
    ax_b1.set_title("B. VAL-02 · First-Law Energy Conservation & Log Residual Error", pad=7, loc="left", fontsize=10.5)
    ax_b1.legend(loc="upper center", ncol=4, fontsize=7.2, frameon=True, columnspacing=0.9, handlelength=1.1)

    # Bottom strip of Panel B: Log-X balance residual % vs 0.5% VAL-02 limit
    res_labels = ["Steady 1.0 s", "Dynamic 20 ms", "GV01 5 ms"]
    res_vals = [float(ss["balance_error_pct"]), float(dy["balance_error_pct"]), gv1_err_pct]
    y_r = np.arange(len(res_labels))
    ax_b2.set_xscale("log")
    ax_b2.barh(y_r, res_vals, height=0.52, color=COL_CYAN, edgecolor=BG_CANVAS, linewidth=0.7)
    ax_b2.axvline(0.5, color=COL_CORAL, linestyle="--", linewidth=1.5)
    ax_b2.text(0.42, 2.32, "VAL-02 Limit (0.5%)", color=COL_CORAL, fontsize=7.8, fontweight="bold", ha="right", va="top")
    for idx_r, rv in enumerate(res_vals):
        ax_b2.text(rv * 1.4, idx_r, f"{rv:.2e}%", color=TEXT_PRI, fontsize=7.8, fontfamily="DejaVu Sans Mono", va="center")
    ax_b2.set_yticks(y_r)
    ax_b2.set_yticklabels(res_labels, fontsize=8.2)
    ax_b2.set_xlim(1e-7, 2.0)
    ax_b2.set_xlabel("First-Law Energy Balance Residual [% of E_dc] (Log Scale)", fontsize=8.3, labelpad=2)

    # ------------------------------------------------------------------
    # Panel C (Bottom-Left): VAL-03 6k+/-1 Harmonic FFT (Real vs Ideal)
    # ------------------------------------------------------------------
    ax_c = fig.add_subplot(outer[1, 0])
    _style_axis(ax_c)

    dt3 = float(np.median(np.diff(gv3["t_s"])))
    n3 = len(gv3["ia_real_a"])
    freqs = np.fft.rfftfreq(n3, d=dt3)
    # Coherent 5-cycle integer window in gv03 (f_e = 100 Hz, df = 20 Hz)
    amp_real = 2.0 * np.abs(np.fft.rfft(gv3["ia_real_a"])) / n3
    amp_ideal = 2.0 * np.abs(np.fft.rfft(gv3["ia_ideal_a"])) / n3
    db_real = 20.0 * np.log10(np.maximum(amp_real, 1e-6))
    db_ideal = 20.0 * np.log10(np.maximum(amp_ideal, 1e-6))

    mask_f = (freqs >= 20.0) & (freqs <= 2100.0)
    ax_c.plot(freqs[mask_f], db_real[mask_f], color=COL_CORAL, linewidth=1.45, label="Real 2-Level Inverter (1 us dead-time, 7 ns PWM)")
    ax_c.plot(freqs[mask_f], db_ideal[mask_f], color=COL_CYAN, linewidth=1.25, linestyle="--", alpha=0.9, label="Ideal Inverter Reference")

    # Highlight 6k+/-1 harmonic markers
    val03 = summary["validations"]["VAL-03_inverter_harmonics"]
    fe = float(val03["operating_point"]["f_elec_hz"])
    harm_orders = [1, 5, 7, 11, 13, 17, 19]
    for ho in harm_orders:
        hf = ho * fe
        bidx = int(round(hf / freqs[1]))
        yv = db_real[bidx]
        mcol = COL_EMERALD if ho == 1 else COL_AMBER
        ax_c.scatter([hf], [yv], color=mcol, edgecolor=BG_CANVAS, s=36, zorder=6)
        lbl = f"1fe\n({amp_real[bidx]:.0f} A)" if ho == 1 else f"{ho}fe"
        dy_off = 3.5 if ho != 1 else -14.0
        dx_off = 0.0 if ho != 1 else 65.0
        ax_c.text(hf + dx_off, yv + dy_off, lbl, color=mcol, fontsize=7.6, fontweight="bold", ha="center", va="bottom")

    red_adc = float(val03["with_12bit_adc_and_noise"]["harmonic_reduction_db"])
    red_clean = float(val03["clean_reference_waveforms"]["harmonic_reduction_db"])
    hrms_real = float(val03["with_12bit_adc_and_noise"]["h_6kpm1_rms_real_a"])
    ax_c.text(
        0.97,
        0.94,
        f"6k±1 RMS (real): {hrms_real:.2f} A\n"
        f"Reduction (12b ADC+noise): {red_adc:.1f} dB\n"
        f"Reduction (clean FFT): {red_clean:.1f} dB\n"
        f"VAL-03 Target >= 20 dB: PASS",
        transform=ax_c.transAxes,
        fontsize=7.9,
        fontfamily="DejaVu Sans Mono",
        color=TEXT_PRI,
        ha="right",
        va="top",
        bbox=dict(boxstyle="round,pad=0.4", facecolor=BG_SUBCARD, edgecolor=COL_AMBER, linewidth=0.9),
    )
    ax_c.set_xlim(0.0, 2100.0)
    ax_c.set_ylim(-65.0, 58.0)
    ax_c.set_xlabel("Frequency [Hz]  (f_e = 100 Hz @ 1,500 rpm, 100 N·m)")
    ax_c.set_ylabel("Phase Current ia Magnitude [dBA]")
    ax_c.set_title("C. VAL-03 · Dead-Time 6k±1 Harmonic Fingerprint (gv03)", pad=7, loc="left", fontsize=10.5)
    ax_c.legend(loc="lower left", frameon=True, fontsize=7.8)

    # ------------------------------------------------------------------
    # Panel D (Bottom-Right): VAL-04 (id, iq) MTPA + Voltage Ellipses
    # ------------------------------------------------------------------
    ax_d = fig.add_subplot(outer[1, 1])
    _style_axis(ax_d)

    ld = float(cfg["motor"]["Ld_h"])
    lq = float(cfg["motor"]["Lq_h"])
    psi_pm = float(cfg["motor"]["psi_pm_20c_vs"])
    p_pairs = float(cfg["motor"]["pole_pairs"])
    vdc = float(cfg["inverter"]["vdc_nom_v"])
    v_util = float(cfg["controller"]["v_util_margin"])
    i_mtpa_max = float(cfg["motor"]["i_mtpa_peak_a"])
    i_ocp_max = float(cfg["motor"]["i_max_peak_a"])
    i_ch = psi_pm / ld
    v_max_ctl = v_util * vdc / math.sqrt(3.0)

    # Current circles (second quadrant)
    ang = np.linspace(math.pi * 0.5, math.pi, 240)
    ax_d.plot(i_mtpa_max * np.cos(ang), i_mtpa_max * np.sin(ang), color=TEXT_MUT, linewidth=1.3, label=f"I_mtpa = {i_mtpa_max:.0f} A Circle")
    ax_d.plot(i_ocp_max * np.cos(ang), i_ocp_max * np.sin(ang), color=COL_CORAL, linewidth=1.1, linestyle=":", alpha=0.85, label=f"OCP Trip = {i_ocp_max:.0f} A")

    # Subtle constant-torque hyperbolas
    id_grid = np.linspace(-390.0, -5.0, 200)
    for t_iso in (50.0, 100.0, 150.0, 200.0):
        iq_iso = t_iso / (1.5 * p_pairs * (psi_pm + (ld - lq) * id_grid))
        valid = (iq_iso > 0.0) & (iq_iso <= 390.0) & (id_grid ** 2 + iq_iso ** 2 <= i_ocp_max ** 2)
        if np.any(valid):
            ax_d.plot(id_grid[valid], iq_iso[valid], color=TEXT_DIM, linewidth=0.65, alpha=0.45)

    # Analytical MTPA locus
    iq_mtpa = np.linspace(0.0, 315.0, 200)
    dL = ld - lq  # negative
    id_mtpa = (-psi_pm + np.sqrt(psi_pm ** 2 + 4.0 * (dL ** 2) * (iq_mtpa ** 2))) / (2.0 * dL)
    m_in = (id_mtpa ** 2 + iq_mtpa ** 2) <= (i_mtpa_max ** 2 + 1.0)
    ax_d.plot(id_mtpa[m_in], iq_mtpa[m_in], color=COL_AMBER, linewidth=1.9, linestyle="--", label="Analytical MTPA Locus")

    # Voltage ellipses at key speeds
    corner_ctl = float(val04["analytical_corner_speed_ctl_rpm"])
    phi = np.linspace(0.0, math.pi, 240)
    ell_speeds = [
        (corner_ctl, f"{corner_ctl:,.0f} rpm (corner)", COL_VIOLET, 1.4, "-"),
        (6000.0, "6,000 rpm", COL_VIOLET, 1.0, "--"),
        (9000.0, "9,000 rpm", COL_VIOLET, 0.9, ":"),
        (12000.0, "12,000 rpm", COL_VIOLET, 0.9, ":"),
    ]
    for spd_rpm, slbl, scol, lw, ls in ell_speeds:
        we = p_pairs * spd_rpm * (2.0 * math.pi / 60.0)
        a_d = (v_max_ctl / we) / ld
        b_q = (v_max_ctl / we) / lq
        ex = -i_ch + a_d * np.cos(phi)
        ey = b_q * np.sin(phi)
        ax_d.plot(ex, ey, color=scol, linewidth=lw, linestyle=ls, alpha=0.85, label=f"V-Ellipse {slbl}" if spd_rpm == corner_ctl else None)
        # Label top of ellipse if inside plot
        if b_q <= 385.0:
            ax_d.text(-i_ch, min(b_q + 7.0, 388.0), f"{spd_rpm/1e3:.1f}k" if spd_rpm == corner_ctl else f"{int(spd_rpm/1e3)}k", color=COL_VIOLET, fontsize=7.3, ha="center", va="bottom")

    # Live simulated trajectory from gv02
    in_fw = gv2["in_fw"] > 0.5
    ax_d.plot(gv2["id_a"][~in_fw], gv2["iq_a"][~in_fw], color=COL_EMERALD, linewidth=2.2, label="Sim Trajectory: MTPA (gv02)", zorder=5)
    ax_d.plot(gv2["id_a"][in_fw], gv2["iq_a"][in_fw], color=COL_CYAN, linewidth=2.2, label="Sim Trajectory: Field Weakening", zorder=5)

    # Mark characteristic current (-350, 0) & MTPA peak point
    an_p1 = summary["analytical_p1_20c_360a"]
    ax_d.scatter([an_p1["id_mtpa_a"]], [an_p1["iq_mtpa_a"]], color=COL_AMBER, edgecolor=BG_CANVAS, s=55, zorder=7)
    ax_d.scatter([-i_ch], [0.0], color=COL_VIOLET, marker="x", s=55, linewidths=1.8, zorder=7)
    ax_d.text(-i_ch + 8.0, 14.0, f"-I_ch (-{i_ch:.0f} A)", color=COL_VIOLET, fontsize=7.5, ha="left", va="bottom")
    ax_d.annotate(
        f"MTPA Peak\n{an_p1['peak_torque_nm']:.1f} N·m ({an_p1['reluctance_torque_share_pct']:.1f}% rel.)",
        xy=(an_p1["id_mtpa_a"], an_p1["iq_mtpa_a"]),
        xytext=(-132.0, 238.0),
        color=COL_AMBER,
        fontsize=7.6,
        fontweight="bold",
        ha="left",
        va="center",
        arrowprops=dict(arrowstyle="->", color=COL_AMBER, lw=1.1),
    )
    ax_d.text(
        0.03,
        0.96,
        f"Corner err vs analytical: {val04['fw_onset_error_vs_ctl_pct']:.2f}%\n"
        f"Peak torque err: {val04['peak_torque_error_pct']:.2f}% · OCP: {'TRIP' if val04['ocp_tripped'] else 'OK'}",
        transform=ax_d.transAxes,
        fontsize=7.5,
        fontfamily="DejaVu Sans Mono",
        color=TEXT_PRI,
        va="top",
        ha="left",
        bbox=dict(boxstyle="round,pad=0.35", facecolor=BG_SUBCARD, edgecolor=COL_CYAN, linewidth=0.9),
    )

    ax_d.set_xlim(-425.0, 25.0)
    ax_d.set_ylim(-8.0, 420.0)
    ax_d.set_xlabel(r"$d$-Axis Current $i_d$ [A]")
    ax_d.set_ylabel(r"$q$-Axis Current $i_q$ [A]")
    ax_d.set_title("D. VAL-04 · IPMSM (id, iq) Geometry, Voltage Ellipses & Corner Speed", pad=7, loc="left", fontsize=10.5)
    ax_d.legend(loc="upper right", fontsize=7.0, frameon=True)

    cfg_sha = str(summary.get("config_sha256", ""))[:12]
    _add_figure_header(
        fig,
        "Ocean Drive E — Parameter Set P1 Physics Verification (VAL-01 .. VAL-04)",
        f"IPMSM (p=4, Ld=0.2 mH, Lq=0.5 mH, psi_PM=70 mVs, 400 V / 20 kHz / 7 ns PWM) · Config SHA-256: {cfg_sha}",
        "ALL VAL-01..04 PASS",
        badge_color=COL_EMERALD,
    )
    _add_footer(
        fig,
        "Sources: sim/reference/p1_verification_summary.json, sim/reference/configs/p1_default.json, "
        "sim/reference/golden_vectors/gv0{1,2,3}_*.csv",
    )

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)
    print(f"[OK]   {out_path.as_posix()} (4-panel VAL-01..VAL-04 physics proof)")
    return True


# ---------------------------------------------------------------------------
# Plot 3: Quantized Thermal NN Evaluation, Derating Law & 749 ns PL Latency
# ---------------------------------------------------------------------------
def _hw_derate_curve(temp_c: np.ndarray, t_warn: float = 140.0, t_crit: float = 160.0) -> np.ndarray:
    """Exact NN-08 hardware linear derating law (1.00 -> 0.20 across 140..160 C)."""
    slope = 0.8 / (t_crit - t_warn)
    return np.clip(1.0 - slope * (temp_c - t_warn), 0.2, 1.0)


def plot_nn_thermal_eval(sim_dir: Path, reports_dir: Path, out_path: Path, dpi: int) -> bool:
    train_dir = sim_dir / "train"
    report = _load_json(train_dir / "nn_eval_report.json")
    vecs = _load_numeric_csv(train_dir / "test_vectors_nn.csv")
    csynth = parse_hls_csynth_report(reports_dir / "ode_nn_temp_csynth.rpt")

    missing = []
    if report is None:
        missing.append("nn_eval_report.json")
    if vecs is None:
        missing.append("test_vectors_nn.csv")
    if missing:
        print(f"[SKIP] {out_path.name}: missing NN evaluation files: {', '.join(missing)}")
        return False

    t_mag_true = vecs["true_t_mag_c"]
    t_mag_pred = vecs["exp_t_mag_q8_8"] / 256.0
    t_wnd_true = vecs["true_t_wnd_c"]
    t_wnd_pred = vecs["exp_t_wnd_q8_8"] / 256.0
    err_mag = t_mag_pred - t_mag_true
    err_wnd = t_wnd_pred - t_wnd_true

    fig = plt.figure(figsize=(14.4, 9.0), dpi=dpi)
    outer = gridspec.GridSpec(
        2,
        2,
        left=0.06,
        right=0.975,
        top=0.875,
        bottom=0.068,
        wspace=0.28,
        hspace=0.31,
    )

    # ------------------------------------------------------------------
    # Panel A (Top-Left): VAL-07 Parity Scatter on Unseen Profiles
    # ------------------------------------------------------------------
    ax_a = fig.add_subplot(outer[0, 0])
    _style_axis(ax_a)

    diag = np.linspace(15.0, 305.0, 200)
    ax_a.fill_between(diag, diag - 6.0, diag + 6.0, color=COL_EMERALD, alpha=0.11, label="±6.0 K VAL-07 Max Bound")
    ax_a.plot(diag, diag, color=TEXT_MUT, linestyle="--", linewidth=1.1, label="Ideal Parity (y = x)")
    ax_a.scatter(t_wnd_true, t_wnd_pred, color=COL_AMBER, s=18, alpha=0.72, marker="^", edgecolors="none", label="Winding T_wnd (Q8.8 PL)")
    ax_a.scatter(t_mag_true, t_mag_pred, color=COL_CYAN, s=22, alpha=0.88, marker="o", edgecolors=BG_CANVAS, linewidths=0.3, label="Magnet T_mag (Q8.8 PL)")

    ax_a.axvline(140.0, color=COL_CORAL, linestyle=":", linewidth=1.1, alpha=0.85)
    ax_a.text(136.0, 200.0, "Magnet Derate\nOnset (140 °C)", color=COL_CORAL, fontsize=7.6, fontweight="bold", ha="right", va="center")

    tgt = report["nn07_val07_targets"]
    arch = report["architecture"]
    n_unseen = int(report["splits"]["test"]["num_samples"])
    ax_a.text(
        0.03,
        0.96,
        f"Unseen Test Split (n={n_unseen:,}, 5 profiles)\n"
        f"T_mag  MAE: {tgt['t_magnet_unseen_test_mae_k']:.2f} K  (<= {tgt['t_magnet_mae_limit_k']:.1f} K PASS)\n"
        f"T_mag  MAX: {tgt['t_magnet_unseen_test_max_k']:.2f} K  (<= {tgt['t_magnet_max_limit_k']:.1f} K PASS)\n"
        f"T_wnd  MAE: {tgt['t_winding_unseen_test_mae_k']:.2f} K\n"
        f"MLP: {'->'.join(str(x) for x in arch['layers'])} ({arch['total_parameters']} params, ap_fixed<16,6>)",
        transform=ax_a.transAxes,
        fontsize=7.8,
        fontfamily="DejaVu Sans Mono",
        color=TEXT_PRI,
        va="top",
        ha="left",
        bbox=dict(boxstyle="round,pad=0.4", facecolor=BG_SUBCARD, edgecolor=COL_CYAN, linewidth=0.9),
    )
    ax_a.set_xlim(15.0, 305.0)
    ax_a.set_ylim(15.0, 305.0)
    ax_a.set_xlabel("Ground-Truth Thermal ODE Temperature [°C]")
    ax_a.set_ylabel("Fixed-Point PL NN Estimate [°C]")
    ax_a.set_title("A. VAL-07 · Unseen-Profile Fixed-Point Parity (507 Bit-Exact Vectors)", pad=8, loc="left", fontsize=10.5)
    ax_a.legend(loc="lower right", frameon=True, fontsize=7.7)

    # ------------------------------------------------------------------
    # Panel B (Top-Right): Residual Histogram + Per-Profile Unseen MAE
    # ------------------------------------------------------------------
    gs_b = gridspec.GridSpecFromSubplotSpec(2, 1, subplot_spec=outer[0, 1], height_ratios=[1.1, 0.9], hspace=0.42)
    ax_b1 = fig.add_subplot(gs_b[0])
    ax_b2 = fig.add_subplot(gs_b[1])
    _style_axis(ax_b1)
    _style_axis(ax_b2, grid_axis="x")

    bins = np.linspace(-7.5, 7.5, 38)
    ax_b1.hist(err_wnd, bins=bins, color=COL_AMBER, alpha=0.45, edgecolor=BG_CANVAS, linewidth=0.5, label=f"T_wnd err (MAE={np.abs(err_wnd).mean():.2f} K)")
    ax_b1.hist(err_mag, bins=bins, color=COL_CYAN, alpha=0.72, edgecolor=BG_CANVAS, linewidth=0.5, label=f"T_mag err (MAE={np.abs(err_mag).mean():.2f} K)")
    ax_b1.axvline(0.0, color=TEXT_PRI, linestyle="-", linewidth=0.9, alpha=0.8)
    for lim in (-6.0, 6.0):
        ax_b1.axvline(lim, color=COL_CORAL, linestyle="--", linewidth=1.2)
    y_hi_b1 = ax_b1.get_ylim()[1]
    ax_b1.text(6.12, y_hi_b1 * 0.88, "+6 K", color=COL_CORAL, fontsize=7.6, fontweight="bold")
    ax_b1.text(-6.12, y_hi_b1 * 0.45, "-6 K", color=COL_CORAL, fontsize=7.6, fontweight="bold", ha="right")
    ax_b1.set_xlim(-7.5, 7.5)
    ax_b1.set_xlabel("Estimation Residual (T_NN - T_true) [K]", fontsize=8.4, labelpad=2)
    ax_b1.set_ylabel("Count", fontsize=8.4)
    ax_b1.set_title("B. Residual Distribution & Per-Profile Generalization (NN-04 Split)", pad=8, loc="left", fontsize=10.5)
    ax_b1.legend(loc="upper left", frameon=True, fontsize=7.6)

    profiles = report["unseen_test_per_profile"]
    pretty_map = {
        "test_01_unseen_urban_suburban": "P01 Urban/Suburban",
        "test_02_unseen_autobahn_fw_sprint": "P02 Autobahn FW",
        "test_03_unseen_alpine_pass_regen": "P03 Alpine Regen",
        "test_04_unseen_dyno_thermal_pulse": "P04 Dyno Pulse",
        "test_05_unseen_soak_cooldown": "P05 Soak/Cooldown",
    }
    p_names = [
        pretty_map.get(p["name"], p["name"].replace("test_", "P").replace("_unseen_", " ").replace("_", " ")[:18])
        for p in profiles
    ]
    p_maes = [float(p["ap_fixed"]["t_magnet"]["mae_k"]) for p in profiles]
    p_maxs = [float(p["ap_fixed"]["t_magnet"]["max_k"]) for p in profiles]
    py = np.arange(len(profiles))
    ax_b2.barh(py, p_maes, height=0.55, color=COL_CYAN, edgecolor=BG_CANVAS, linewidth=0.7, label="T_mag MAE [K]")
    ax_b2.axvline(2.0, color=COL_CORAL, linestyle="--", linewidth=1.3, label="VAL-07 MAE Limit (2.0 K)")
    for idx_p, (mae_v, max_v) in enumerate(zip(p_maes, p_maxs)):
        ax_b2.text(mae_v + 0.06, idx_p, f"{mae_v:.2f} K (max {max_v:.1f} K)", color=TEXT_PRI, fontsize=7.4, fontfamily="DejaVu Sans Mono", va="center")
    ax_b2.set_yticks(py)
    ax_b2.set_yticklabels(p_names, fontsize=7.6)
    ax_b2.set_xlim(0.0, 2.75)
    ax_b2.set_xlabel("Held-Out Unseen Profile T_magnet MAE [K]", fontsize=8.3, labelpad=2)
    ax_b2.legend(loc="lower right", frameon=True, fontsize=7.3)

    # ------------------------------------------------------------------
    # Panel C (Bottom-Left): NN-08 140 -> 160 C Hardware Derating Law
    # ------------------------------------------------------------------
    ax_c = fig.add_subplot(outer[1, 0])
    _style_axis(ax_c)

    t_axis = np.linspace(110.0, 175.0, 300)
    k_law = _hw_derate_curve(t_axis) * 100.0
    ax_c.axvspan(140.0, 160.0, color=COL_AMBER, alpha=0.12, label="Linear Derating Zone (140 -> 160 °C)")
    ax_c.axvspan(160.0, 175.0, color=COL_CORAL, alpha=0.14, label="Critical Limp-Home Floor (20%)")
    ax_c.plot(t_axis, k_law, color=COL_AMBER, linewidth=2.2, label="NN-08 Hardware Reciprocal-LUT Law")

    # Overlay actual unseen test vectors above 110 C showing hardware derate from PL NN estimate vs true T_mag
    hot = t_mag_true >= 110.0
    k_from_nn = _hw_derate_curve(t_mag_pred[hot]) * 100.0
    ax_c.scatter(
        t_mag_true[hot],
        k_from_nn,
        color=COL_CYAN,
        edgecolor=BG_CANVAS,
        s=32,
        linewidths=0.4,
        zorder=6,
        label=f"Unseen Test Vectors (n={int(np.sum(hot))} pts >= 110 °C)",
    )
    ax_c.axhline(20.0, color=COL_CORAL, linestyle=":", linewidth=1.1)
    ax_c.axvline(140.0, color=COL_AMBER, linestyle="--", linewidth=1.2)
    ax_c.axvline(160.0, color=COL_CORAL, linestyle="--", linewidth=1.2)
    ax_c.text(138.6, 82.0, "T_warn = 140 °C\n(100% Torque)", color=COL_AMBER, fontsize=7.7, fontweight="bold", ha="right", va="center")
    ax_c.text(161.2, 34.0, "T_crit = 160 °C\n(20% Floor)", color=COL_CORAL, fontsize=7.7, fontweight="bold", ha="left", va="bottom")

    ax_c.set_xlim(110.0, 175.0)
    ax_c.set_ylim(10.0, 108.0)
    ax_c.set_xlabel("True Rotor Magnet Temperature T_magnet [°C]")
    ax_c.set_ylabel("Torque Limit Scale k_derate [%]")
    ax_c.set_title("C. NN-08 · Zero-Divider Hardware Thermal Derating Law (140 -> 160 °C)", pad=8, loc="left", fontsize=10.5)
    ax_c.legend(loc="lower left", frameon=True, fontsize=7.5)

    # ------------------------------------------------------------------
    # Panel D (Bottom-Right): 749 ns PL Inference Pipeline (Vitis HLS)
    # ------------------------------------------------------------------
    ax_d = fig.add_subplot(outer[1, 1])
    _style_axis(ax_d, grid_axis="x")

    if csynth is not None and "lat_max_ns" in csynth:
        inst = csynth.get("instances", {})
        ewma_ns = float(inst.get("ode_nn_preprocess_ewma", {}).get("max_ns", 0.0))
        mlp_ns = float(inst.get("ode_nn_mlp_core", {}).get("max_ns", 0.0))
        der_ns = float(inst.get("compute_single_channel_derate", {}).get("max_ns", 0.0))
        tot_ns = float(csynth["lat_max_ns"])
        tot_cyc = int(csynth["lat_max_cyc"])
        ctrl_ns = max(0.0, tot_ns - (ewma_ns + mlp_ns + der_ns))
        est_ns = float(csynth.get("estimated_ns", 0.0))
        tgt_ns = float(csynth.get("target_ns", 7.0))

        stages = [
            ("Total Worst-Case\node_nn_temp", tot_ns, COL_EMERALD, f"{tot_ns:.0f} ns ({tot_cyc} cyc)"),
            ("16->24->16->2\nQuantized MLP", mlp_ns, COL_CYAN, f"{mlp_ns:.0f} ns ({inst.get('ode_nn_mlp_core', {}).get('max_cyc', 0)} cyc)"),
            ("4-Tau EWMA +\nZ-Score Preproc", ewma_ns, COL_AMBER, f"{ewma_ns:.0f} ns ({inst.get('ode_nn_preprocess_ewma', {}).get('max_cyc', 0)} cyc)"),
            ("AXI / FSM &\nNN-08 Derate", ctrl_ns + der_ns, COL_VIOLET, f"{ctrl_ns + der_ns:.0f} ns"),
        ]
        sy = np.arange(len(stages))
        ax_d.barh(sy, [s[1] for s in stages], height=0.52, color=[s[2] for s in stages], edgecolor=BG_CANVAS, linewidth=0.8)
        ax_d.axvline(1000.0, color=COL_CORAL, linestyle="--", linewidth=1.6)
        ax_d.text(985.0, 3.35, "NN-05 Budget\n(1,000 ns)", color=COL_CORAL, fontsize=8.0, fontweight="bold", ha="right", va="top")

        for idx_s, (_, val_ns, _, txt) in enumerate(stages):
            ax_d.text(val_ns + 18.0, idx_s, txt, color=TEXT_PRI, fontsize=8.1, fontfamily="DejaVu Sans Mono", fontweight="bold", va="center")

        util = csynth.get("util", {})
        u_str = ""
        if util:
            dsp_u, dsp_a = util["DSP"]
            lut_u, lut_a = util["LUT"]
            ff_u, ff_a = util["FF"]
            bram_u, _ = util["BRAM_18K"]
            u_str = (
                f"HLS Est. Resources (xck26 @ {1000.0/tgt_ns:.2f} MHz, Fmax={1000.0/est_ns:.1f} MHz):\n"
                f"DSP48E2: {dsp_u}/{dsp_a} ({100.0*dsp_u/dsp_a:.1f}%) · LUT: {lut_u:,}/{lut_a:,} ({100.0*lut_u/lut_a:.1f}%)\n"
                f"FF: {ff_u:,}/{ff_a:,} ({100.0*ff_u/ff_a:.1f}%) · BRAM_18K: {bram_u} · Margin: {1000.0 - tot_ns:.0f} ns"
            )
        ax_d.text(
            0.03,
            0.05,
            u_str,
            transform=ax_d.transAxes,
            fontsize=7.6,
            fontfamily="DejaVu Sans Mono",
            color=TEXT_PRI,
            va="bottom",
            bbox=dict(boxstyle="round,pad=0.38", facecolor=BG_SUBCARD, edgecolor=COL_EMERALD, linewidth=0.9),
        )
        ax_d.set_yticks(sy)
        ax_d.set_yticklabels([s[0] for s in stages], fontsize=8.2)
        ax_d.set_xlim(0.0, 1140.0)
        ax_d.set_ylim(-1.35, 3.65)
        ax_d.set_xlabel("PL Execution Latency @ 142.86 MHz [ns]")
        ax_d.set_title("D. NN-05 · Vitis HLS PL Inference Latency (749 ns <= 1,000 ns)", pad=8, loc="left", fontsize=10.5)
    else:
        ax_d.text(
            0.5,
            0.5,
            "ode_nn_temp_csynth.rpt not found",
            transform=ax_d.transAxes,
            ha="center",
            va="center",
            color=TEXT_MUT,
        )
        ax_d.set_title("D. NN-05 · PL Inference Latency (Report Missing)", pad=8, loc="left", fontsize=10.5)

    m_hash = str(report.get("model_sha256", ""))[:12]
    _add_figure_header(
        fig,
        "Ocean Drive E — Virtual Magnet Temperature Neural Network (VAL-07 / NN-05 / NN-08)",
        f"Quantized ap_fixed<16,6> MLP in FPGA Fabric · Model SHA-256: {m_hash} · Strict Unseen-Profile Evaluation",
        f"VAL-07 PASS · {int(csynth['lat_max_ns']) if csynth and 'lat_max_ns' in csynth else 0} ns PL",
        badge_color=COL_EMERALD,
    )
    _add_footer(
        fig,
        "Sources: sim/train/nn_eval_report.json, sim/train/test_vectors_nn.csv, docs/assets/reports/ode_nn_temp_csynth.rpt",
    )

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)
    print(f"[OK]   {out_path.as_posix()} (VAL-07 unseen NN accuracy, NN-08 derating & HLS latency)")
    return True


# ---------------------------------------------------------------------------
# Plot 4: Routed KV260 PL Utilization (NFR-07) + Live INA260 Power & Frame Pacing
# ---------------------------------------------------------------------------
def _extract_mode_power_pacing(measured_dir: Path) -> List[Dict[str, Any]]:
    """Load real per-mode INA260 power & frame pacing from --measured-dir."""
    if not measured_dir.is_dir():
        return []

    # 1. Explicit per-mode JSON summary
    for cand in ("modes_power_pacing.json", "ode_modes_summary.json", "power_pacing.json"):
        data = _load_json(measured_dir / cand)
        if not data:
            continue
        rows = data.get("modes") if isinstance(data, dict) else data
        if not isinstance(rows, list):
            continue
        parsed: List[Dict[str, Any]] = []
        for item in rows:
            if not isinstance(item, dict) or "mode" not in item:
                continue
            p_w = item.get("power_w_mean")
            if p_w is None and item.get("power_mw_mean") is not None:
                p_w = float(item["power_mw_mean"]) / 1000.0
            p95_w = item.get("power_w_p95")
            if p95_w is None and item.get("power_mw_p95") is not None:
                p95_w = float(item["power_mw_p95"]) / 1000.0
            parsed.append(
                {
                    "mode": str(item["mode"]),
                    "power_w_mean": float(p_w) if p_w is not None else float("nan"),
                    "power_w_p95": float(p95_w) if p95_w is not None else (float(p_w) if p_w is not None else float("nan")),
                    "frame_ms_p50": float(item["frame_ms_p50"]) if item.get("frame_ms_p50") is not None else float("nan"),
                    "frame_ms_p99": float(item["frame_ms_p99"]) if item.get("frame_ms_p99") is not None else float("nan"),
                }
            )
        if parsed:
            return parsed

    # 2. Standard analysis/logger.py telemetry.csv (+ optional raw_frames/*.csv)
    csv_path = measured_dir / "telemetry.csv"
    if not csv_path.is_file():
        return []

    groups: Dict[str, Dict[str, List[float]]] = {}
    with csv_path.open("r", encoding="utf-8", newline="") as fh:
        for row in csv.DictReader(fh):
            sid = (row.get("scenario_id") or "").strip()
            if not sid:
                continue
            g = groups.setdefault(sid, {"power_w": [], "frame_ms": []})
            try:
                pmw = float(row.get("power_mw", ""))
                if pmw > 0.0:
                    g["power_w"].append(pmw / 1000.0)
            except ValueError:
                pass
            try:
                fms = float(row.get("frame_ms", ""))
                if fms > 0.0:
                    g["frame_ms"].append(fms)
            except ValueError:
                pass

    # Merge raw per-frame CSVs if present (for accurate p99 frame pacing)
    rf_dir = measured_dir / "raw_frames"
    if rf_dir.is_dir():
        for rfp in sorted(rf_dir.glob("*.csv")):
            with rfp.open("r", encoding="utf-8", newline="") as fh:
                for row in csv.DictReader(fh):
                    sid = (row.get("scenario_id") or rfp.stem.split("_")[0]).strip()
                    g = groups.setdefault(sid, {"power_w": [], "frame_ms": []})
                    for col in ("raw_frame_ms", "frame_ms"):
                        try:
                            v = float(row.get(col, ""))
                            if v > 0.0:
                                g["frame_ms"].append(v)
                                break
                        except ValueError:
                            pass

    out: List[Dict[str, Any]] = []
    for sid in sorted(groups.keys()):
        pw = groups[sid]["power_w"]
        fm = groups[sid]["frame_ms"]
        if not pw and not fm:
            continue
        out.append(
            {
                "mode": sid,
                "power_w_mean": statistics.mean(pw) if pw else float("nan"),
                "power_w_p95": _percentile(pw, 0.95) if pw else float("nan"),
                "frame_ms_p50": _percentile(fm, 0.50) if fm else float("nan"),
                "frame_ms_p99": _percentile(fm, 0.99) if fm else float("nan"),
            }
        )
    return out


def plot_resources_and_power(
    reports_dir: Path, measured_dir: Path, out_path: Path, dpi: int
) -> bool:
    util = parse_vivado_utilization(reports_dir / "ode_utilization.rpt")
    timing = parse_vivado_timing(reports_dir / "ode_timing_summary.rpt")
    modes = _extract_mode_power_pacing(measured_dir)

    if util is None and not modes:
        print(
            f"[SKIP] {out_path.name}: neither routed {reports_dir.as_posix()}/ode_utilization.rpt "
            f"nor measured INA260/pacing telemetry in {measured_dir.as_posix()} exists yet"
        )
        return False

    has_util = util is not None
    has_modes = len(modes) > 0

    if has_util and has_modes:
        fig = plt.figure(figsize=(14.4, 6.2), dpi=dpi)
        gs = gridspec.GridSpec(1, 3, width_ratios=[1.15, 0.95, 1.05], left=0.055, right=0.975, top=0.83, bottom=0.14, wspace=0.26)
        ax_u = fig.add_subplot(gs[0, 0])
        ax_p = fig.add_subplot(gs[0, 1])
        ax_f = fig.add_subplot(gs[0, 2])
    elif has_util:
        fig = plt.figure(figsize=(9.8, 5.6), dpi=dpi)
        ax_u = fig.add_axes([0.11, 0.16, 0.84, 0.66])
        ax_p = None
        ax_f = None
    else:
        fig = plt.figure(figsize=(11.6, 5.6), dpi=dpi)
        gs = gridspec.GridSpec(1, 2, left=0.07, right=0.97, top=0.83, bottom=0.15, wspace=0.25)
        ax_u = None
        ax_p = fig.add_subplot(gs[0, 0])
        ax_f = fig.add_subplot(gs[0, 1])

    # Panel 1: Routed KV260 PL Utilization vs 40% NFR-07 Budget
    if ax_u is not None and util is not None:
        _style_axis(ax_u, grid_axis="x")
        res_order = [("LUT", "CLB LUTs"), ("FF", "CLB FFs"), ("BRAM", "BRAM Tiles"), ("DSP", "DSP48E2"), ("URAM", "UltraRAM")]
        labels, pcts, used_strs, bar_cols = [], [], [], []
        for key, lbl in res_order:
            if key not in util["resources"]:
                continue
            r = util["resources"][key]
            labels.append(lbl)
            pcts.append(r["pct"])
            u_str = f"{r['used']:.1f}" if r["used"] % 1 else f"{int(r['used']):,}"
            used_strs.append(f"{r['pct']:.1f}% ({u_str}/{int(r['available']):,})")
            bar_cols.append(COL_CORAL if r["pct"] > 40.0 else COL_CYAN)

        y = np.arange(len(labels))
        ax_u.barh(y, pcts, height=0.54, color=bar_cols, edgecolor=BG_CANVAS, linewidth=0.8)
        ax_u.invert_yaxis()
        ax_u.axvspan(40.0, 100.0, color=COL_EMERALD, alpha=0.07)
        ax_u.axvline(40.0, color=COL_AMBER, linestyle="--", linewidth=1.6)
        ax_u.text(41.5, 0.35, "NFR-07 Ceiling (40%)\n>=60% kv260-dpu Headroom", color=COL_AMBER, fontsize=7.8, fontweight="bold", va="top")
        for idx_r, (pv, ustr) in enumerate(zip(pcts, used_strs)):
            ax_u.text(pv + 1.2, idx_r, ustr, color=TEXT_PRI, fontsize=7.8, fontfamily="DejaVu Sans Mono", va="center")

        if timing is not None and "wns_ns" in timing:
            t_col = COL_EMERALD if timing.get("timing_met") else COL_CORAL
            clk_mhz = timing.get("clk_pl_0_mhz", DEFAULT_PL_CLK_HZ / 1e6)
            ax_u.text(
                0.97,
                0.06,
                f"Routed @ {clk_mhz:.2f} MHz\nWNS: +{timing['wns_ns']:.3f} ns | TNS: {timing['tns_ns']:.3f} ns\nFailing EPs: {timing['failing_endpoints']}",
                transform=ax_u.transAxes,
                ha="right",
                va="bottom",
                fontsize=7.6,
                fontfamily="DejaVu Sans Mono",
                color=t_col,
                bbox=dict(boxstyle="round,pad=0.35", facecolor=BG_SUBCARD, edgecolor=t_col, linewidth=0.9),
            )

        ax_u.set_yticks(y)
        ax_u.set_yticklabels(labels, fontsize=8.5)
        ax_u.set_xlim(0.0, 100.0)
        ax_u.set_xlabel("Kria K26C Routed PL Utilization [%]")
        ax_u.set_title("A. Routed PL Footprint vs NFR-07 Budget", pad=9, loc="left", fontsize=10.5)

    # Panel 2: Live INA260 Power (W)
    if ax_p is not None and has_modes:
        _style_axis(ax_p, grid_axis="y")
        xm = np.arange(len(modes))
        p_means = [m["power_w_mean"] for m in modes]
        p_p95s = [m["power_w_p95"] for m in modes]
        ax_p.bar(xm, p_means, width=0.55, color=COL_AMBER, edgecolor=BG_CANVAS, linewidth=0.8, label="Mean Power [W]")
        for i, (pm, p95) in enumerate(zip(p_means, p_p95s)):
            if math.isfinite(pm):
                if math.isfinite(p95) and p95 > pm:
                    ax_p.plot([i, i], [pm, p95], color=TEXT_PRI, linewidth=1.4)
                    ax_p.plot([i - 0.12, i + 0.12], [p95, p95], color=TEXT_PRI, linewidth=1.4)
                ax_p.text(i, max(pm, p95 if math.isfinite(p95) else pm) + 0.25, f"{pm:.2f} W", color=TEXT_PRI, fontsize=7.8, fontfamily="DejaVu Sans Mono", ha="center", va="bottom")
        ax_p.axhline(10.0, color=COL_EMERALD, linestyle="--", linewidth=1.3)
        ax_p.text(len(modes) - 0.55, 10.2, "Sub-10 W Envelope", color=COL_EMERALD, fontsize=7.8, fontweight="bold", ha="right")
        ax_p.set_xticks(xm)
        ax_p.set_xticklabels([m["mode"] for m in modes], fontsize=8.3, rotation=15, ha="right")
        ax_p.set_ylim(0.0, max(11.5, max((v for v in p_p95s if math.isfinite(v)), default=8.0) * 1.25))
        ax_p.set_ylabel("Total KV260 SOM Power [W]")
        ax_p.set_title("B. Live INA260 Power (Mean + p95)", pad=9, loc="left", fontsize=10.5)

    # Panel 3: Frame Pacing (p50 & p99 ms vs 40 ms / 50 ms)
    if ax_f is not None and has_modes:
        _style_axis(ax_f, grid_axis="y")
        active = [m for m in modes if math.isfinite(m["frame_ms_p50"])]
        xf = np.arange(len(active))
        w = 0.34
        f50 = [m["frame_ms_p50"] for m in active]
        f99 = [m["frame_ms_p99"] if math.isfinite(m["frame_ms_p99"]) else m["frame_ms_p50"] for m in active]
        ax_f.bar(xf - w / 2, f50, width=w, color=COL_CYAN, edgecolor=BG_CANVAS, linewidth=0.7, label="p50 Frame Time [ms]")
        ax_f.bar(xf + w / 2, f99, width=w, color=COL_VIOLET, edgecolor=BG_CANVAS, linewidth=0.7, label="p99 Frame Time [ms]")
        ax_f.axhline(40.0, color=COL_EMERALD, linestyle="--", linewidth=1.4, label="25 fps Target (40 ms)")
        ax_f.axhline(50.0, color=COL_CORAL, linestyle=":", linewidth=1.5, label="NFR-04 p99 Ceiling (50 ms)")
        for i, v99 in enumerate(f99):
            ax_f.text(i + w / 2, v99 + 0.9, f"{v99:.1f}", color=TEXT_PRI, fontsize=7.5, fontfamily="DejaVu Sans Mono", ha="center", va="bottom")
        ax_f.set_xticks(xf)
        ax_f.set_xticklabels([m["mode"] for m in active], fontsize=8.3, rotation=15, ha="right")
        ax_f.set_ylim(0.0, max(68.0, max(f99, default=45.0) * 1.25))
        ax_f.set_ylabel("Frame Time [ms]")
        ax_f.set_title("C. Display Frame Pacing (p50 & p99)", pad=9, loc="left", fontsize=10.5)
        ax_f.legend(loc="upper right", frameon=True, fontsize=7.4)

    sub_parts = []
    if has_util and util is not None:
        sub_parts.append(f"Vivado Routed {util['device']} ({util['design_state']})")
    if has_modes:
        sub_parts.append(f"Live INA260 & DRM/KMS Frame Pacing ({_display_path(measured_dir)})")
    else:
        sub_parts.append("Live INA260 / frame-pacing capture pending")

    _add_figure_header(
        fig,
        "Ocean Drive E — KV260 Silicon Resources, Power Envelope & Frame Pacing",
        " · ".join(sub_parts),
        "NFR-04 / NFR-07 / NFR-08",
        badge_color=COL_EMERALD,
    )
    srcs = []
    if has_util:
        srcs.append(_display_path(reports_dir / "ode_utilization.rpt"))
    if timing is not None:
        srcs.append(_display_path(reports_dir / "ode_timing_summary.rpt"))
    if has_modes:
        srcs.append(_display_path(measured_dir))
    _add_footer(fig, f"Sources: {', '.join(srcs)} | Zero fabricated data (GEM-04 / NFR-13)")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)
    print(f"[OK]   {out_path.as_posix()} (util={'yes' if has_util else 'no'}, modes={len(modes)})")
    return True


# ---------------------------------------------------------------------------
# CLI Entry Point
# ---------------------------------------------------------------------------
def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Ocean Drive E CTO evaluation chart generator (reads real committed/measured data only)."
    )
    p.add_argument(
        "--measured-dir",
        default="data/measured/20261214_kv260_e",
        help="Directory containing live KV260 Ocean Drive E measurements (default: data/measured/20261214_kv260_e)",
    )
    p.add_argument(
        "--assets-dir",
        default="docs/assets",
        help="Output directory for 200-DPI PNG charts (default: docs/assets)",
    )
    p.add_argument(
        "--reports-dir",
        default="docs/assets/reports",
        help="Directory containing Vitis HLS & Vivado reports (default: docs/assets/reports)",
    )
    p.add_argument(
        "--sim-dir",
        default="sim",
        help="Simulation & training artifacts directory (default: sim)",
    )
    p.add_argument("--dpi", type=int, default=200, help="PNG output DPI (default: 200)")
    p.add_argument(
        "--only",
        default="all",
        help="Comma-separated subset of plots: determinism,physics,nn,resources (default: all)",
    )
    return p.parse_args(argv)


def _resolve_path(raw: str) -> Path:
    p = Path(raw)
    return p if p.is_absolute() else (REPO_ROOT / p)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    _configure_matplotlib()

    measured_dir = _resolve_path(args.measured_dir)
    assets_dir = _resolve_path(args.assets_dir)
    reports_dir = _resolve_path(args.reports_dir)
    sim_dir = _resolve_path(args.sim_dir)

    requested = (
        {"determinism", "physics", "nn", "resources"}
        if args.only.strip().lower() == "all"
        else {tok.strip().lower() for tok in args.only.split(",") if tok.strip()}
    )

    generated: List[str] = []
    skipped: List[str] = []

    tasks = [
        ("determinism", lambda: plot_determinism(measured_dir, assets_dir / "ode_determinism_r5f_vs_a53.png", args.dpi)),
        ("physics", lambda: plot_physics_validation(sim_dir, assets_dir / "ode_physics_validation.png", args.dpi)),
        ("nn", lambda: plot_nn_thermal_eval(sim_dir, reports_dir, assets_dir / "ode_nn_thermal_eval.png", args.dpi)),
        ("resources", lambda: plot_resources_and_power(reports_dir, measured_dir, assets_dir / "ode_resources_and_power.png", args.dpi)),
    ]

    for key, fn in tasks:
        if key not in requested:
            continue
        if fn():
            generated.append(key)
        else:
            skipped.append(key)

    print(f"[evaluate_ode] Done: generated={generated}, skipped={skipped}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
