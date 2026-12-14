#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Ocean Drive E — Formula RGBA/PNG & Anti-Aliased Font Atlas Generator (VIS-17, VIS-18).

Generates:
  1. engine/dash/assets/formula_<slug>.png  (transparent dark-theme rendered LaTeX equations)
  2. engine/dash/assets/formula_<slug>.rgba (8-byte LE uint32 W,H + straight RGBA8888 raw payload
                                             for zero-dependency C99 GLES2 texture loading)
  3. engine/dash/dash_font_atlas.h          (512x256 anti-aliased UTF-8 monospace bitmap font
                                             atlas with ASCII 32..126, German Umlauts, and
                                             scientific symbols, plus solid white texel block)
"""

from __future__ import annotations

import os
import struct
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = Path(__file__).resolve().parents[3]
ASSETS_DIR = REPO_ROOT / "engine" / "dash" / "assets"
FONT_HEADER_PATH = REPO_ROOT / "engine" / "dash" / "dash_font_atlas.h"

# Dark instrumentation colors (VIS-18 Okabe-Ito & slate-obsidian theme)
FG_PRIMARY = "#E2E8F0"
FG_ACCENT = "#38BDF8"
FG_THEORY = "#F59E0B"

# Formula specifications matching docs/ocean-drive-e/formulas/formulas.tex
FORMULAS: list[tuple[str, str, list[tuple[str, str]]]] = [
    (
        "ipmsm_dq",
        "IPMSM dq-Model & Torque",
        [
            (r"$u_d = R_s i_d + L_d \frac{di_d}{dt} - \omega_e L_q i_q$", FG_PRIMARY),
            (r"$u_q = R_s i_q + L_q \frac{di_q}{dt} + \omega_e (L_d i_d + \psi_{\mathrm{PM}})$", FG_PRIMARY),
            (r"$T_e = \frac{3}{2} p \, (\psi_{\mathrm{PM}} i_q + (L_d - L_q) i_d i_q)$", FG_ACCENT),
        ],
    ),
    (
        "mtpa_fw",
        "MTPA & Field-Weakening Ellipse",
        [
            (r"$i_d^{\mathrm{MTPA}} = \frac{\psi_{\mathrm{PM}}}{2(L_q - L_d)} - \sqrt{\frac{\psi_{\mathrm{PM}}^2}{4(L_q - L_d)^2} + i_q^2}$", FG_THEORY),
            (r"$(L_d i_d + \psi_{\mathrm{PM}})^2 + (L_q i_q)^2 \leq (V_{\max}/\omega_e)^2$", FG_ACCENT),
            (r"$i_d^2 + i_q^2 \leq I_{\max}^2, \quad V_{\max} = V_{\mathrm{dc}} / \sqrt{3}$", FG_PRIMARY),
        ],
    ),
    (
        "harmonics",
        "Inverter Dead-Time & 6k±1 Harmonics",
        [
            (r"$\Delta u_{\mathrm{dt}} = \frac{4}{\pi} \frac{t_{\mathrm{dead}}}{T_s} V_{\mathrm{dc}} \sum_{k=0}^{\infty} \frac{\sin((6k \pm 1)\theta_e)}{6k \pm 1}$", FG_PRIMARY),
            (r"$f_{\mathrm{abc}} = (6k \pm 1) f_e, \quad f_{dq} = 6k f_e$", FG_THEORY),
            (r"$\mathrm{THD} = \frac{1}{I_1}\sqrt{\sum_{h=2}^{H} I_h^2}$", FG_ACCENT),
        ],
    ),
    (
        "bode_delay",
        "Current-Loop Bode & 1.5 Ts Delay",
        [
            (r"$G_{\mathrm{ol}}(j\omega) = \frac{\omega_{\mathrm{bw}}}{j\omega} e^{-j\omega(1.5 + N_{\mathrm{ext}}) T_s}$", FG_THEORY),
            (r"$\hat{H}_1(f) = \frac{S_{yu}(f)}{S_{uu}(f)}, \quad \gamma^2(f) = \frac{|S_{yu}|^2}{S_{uu} S_{yy}}$", FG_ACCENT),
            (r"$\varphi_m = 90^\circ - \omega_c (1.5 + N_{\mathrm{ext}}) T_s \cdot \frac{180^\circ}{\pi}$", FG_PRIMARY),
        ],
    ),
    (
        "hfi_lockin",
        "HFI Sensorless Lock-In Demodulation",
        [
            (r"$u_{d,\mathrm{hf}}(t) = V_{\mathrm{hf}} \cos(\omega_{\mathrm{hf}} t)$", FG_PRIMARY),
            (r"$\Delta i_{q,\mathrm{hf}} \propto \frac{V_{\mathrm{hf}}}{\omega_{\mathrm{hf}}} \frac{L_q - L_d}{2 L_d L_q} \sin(2\Delta\theta_e)$", FG_THEORY),
            (r"$\varepsilon_{\mathrm{demod}} = \mathrm{LPF}\{ 2 i_q(t)\sin(\omega_{\mathrm{hf}} t) \} \approx K_{\mathrm{hfi}}\sin(2\Delta\theta_e)$", FG_ACCENT),
        ],
    ),
    (
        "thermal_ode",
        "4-Node Thermal ODE & Derating",
        [
            (r"$C_i \frac{dT_i}{dt} = \lambda_{\mathrm{tl}} \left(P_i + \sum_j G_{ij}(T_j - T_i)\right)$", FG_PRIMARY),
            (r"$R_s(T_w)=R_{s0}[1+\alpha_{\mathrm{Cu}}\Delta T], \quad \psi_{\mathrm{PM}}(T_m)=\psi_0[1+\alpha_{\mathrm{PM}}\Delta T]$", FG_PRIMARY),
            (r"$k_{\mathrm{derate}} = \mathrm{clamp}\left(1 - 0.8 \frac{\hat{T}_m - 140^\circ\mathrm{C}}{20\,\mathrm{K}},\, 0.2,\, 1.0\right)$", FG_THEORY),
        ],
    ),
    (
        "vehicle_acc",
        "Longitudinal Vehicle & ACC PID",
        [
            (r"$m\dot{v} = \frac{\eta i_g}{r_w} T_e - \frac{1}{2}\rho c_w A v^2 - c_{rr} m g \cos\alpha - m g \sin\alpha$", FG_PRIMARY),
            (r"$d_{\mathrm{ref}} = d_0 + h_t v$", FG_ACCENT),
            (r"$a_{\mathrm{ACC}} = K_p e_d + K_i \int e_d \, dt + K_d \dot{e}_d^{\mathrm{filt}}$", FG_THEORY),
        ],
    ),
    (
        "energy_bal",
        "First-Law Energy Balance & Efficiency",
        [
            (r"$P_{\mathrm{dc}} = P_{\mathrm{inv}} + P_{\mathrm{Cu}} + P_{\mathrm{Fe}} + P_{\mathrm{fric}} + P_{\mathrm{shaft}} + \dot{E}_{\mathrm{mag}} + \dot{E}_{\mathrm{kin}}$", FG_PRIMARY),
            (r"$\eta(n, T_e) = \frac{T_e \, \omega_m}{P_{\mathrm{dc}}}, \qquad P_{\mathrm{Cu}} = \frac{3}{2} R_s (i_d^2 + i_q^2)$", FG_ACCENT),
        ],
    ),
]


def render_formula(slug: str, lines: list[tuple[str, str]], out_dir: Path) -> tuple[int, int]:
    """Render a multi-line mathtext formula to transparent PNG and raw .rgba."""
    plt.rcParams.update(
        {
            "mathtext.fontset": "stixsans",
            "font.family": "sans-serif",
            "font.size": 17,
        }
    )

    n_lines = len(lines)
    fig_h = max(1.05, 0.56 * n_lines + 0.18)
    fig_w = 7.2
    dpi = 160

    fig = plt.figure(figsize=(fig_w, fig_h), dpi=dpi)
    fig.patch.set_alpha(0.0)

    for idx, (expr, color) in enumerate(lines):
        y = 1.0 - (idx + 0.5) / n_lines
        fig.text(
            0.02,
            y,
            expr,
            color=color,
            va="center",
            ha="left",
            fontsize=17,
        )

    tmp_png = out_dir / f"formula_{slug}.png"
    fig.savefig(tmp_png, dpi=dpi, transparent=True, bbox_inches="tight", pad_inches=0.08)
    plt.close(fig)

    # Trim excess transparent border cleanly, leaving 6 px padding and even dimensions
    im = Image.open(tmp_png).convert("RGBA")
    bbox = im.getbbox()
    if bbox is not None:
        im = im.crop(bbox)
    pad = 6
    w = im.width + 2 * pad
    h = im.height + 2 * pad
    # Round up to multiple of 4 for clean 32-bit alignment
    w = (w + 3) & ~3
    h = (h + 3) & ~3
    canvas = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    canvas.paste(im, (pad, pad))
    canvas.save(tmp_png)

    rgba_path = out_dir / f"formula_{slug}.rgba"
    raw = canvas.tobytes("raw", "RGBA")
    with open(rgba_path, "wb") as fp:
        fp.write(struct.pack("<II", w, h))
        fp.write(raw)

    return w, h


def build_font_atlas(out_header: Path) -> tuple[int, int, int]:
    """Generate a crisp 512x256 anti-aliased glyph atlas C99 header (dash_font_atlas.h)."""
    mpl_fonts = Path(matplotlib.__file__).resolve().parent / "mpl-data" / "fonts" / "ttf"
    font_path = mpl_fonts / "DejaVuSansMono.ttf"
    if not font_path.exists():
        raise FileNotFoundError(f"Bundled matplotlib font not found: {font_path}")

    atlas_w = 512
    atlas_h = 256
    cols = 16
    rows = 8
    cell_w = atlas_w // cols  # 32
    cell_h = atlas_h // rows  # 32
    font_px = 23

    # Build ordered glyph list: ASCII 32..126 + German Umlauts + scientific symbols
    ascii_chars = [chr(cp) for cp in range(32, 127)]  # 95 glyphs
    extra_chars = list(
        "äöüÄÖÜß"
        "°µΩΔθωψ±²³·×≤≥→←↑↓↔–•φηπγ"
    )  # 7 + 25 = 32 glyphs -> 127 total (cells 0..126; cell 127 reserved for solid white)
    glyphs = ascii_chars + extra_chars
    assert len(glyphs) <= cols * rows - 1, f"Too many glyphs ({len(glyphs)}) for 16x8 atlas"

    font = ImageFont.truetype(str(font_path), font_px)
    ascent, descent = font.getmetrics()
    # Position baseline consistently across all glyphs inside the 32x32 cell with 3px top margin
    baseline_y = 3 + ascent
    if baseline_y + descent > cell_h - 2:
        baseline_y = cell_h - 2 - descent

    img = Image.new("L", (atlas_w, atlas_h), 0)
    draw = ImageDraw.Draw(img)

    # Reference monospace advance from 'M'
    ref_adv = float(font.getlength("M"))
    glyph_meta: list[tuple[int, int, int, int, int, float]] = []

    for idx, ch in enumerate(glyphs):
        col = idx % cols
        row = idx // cols
        cx = col * cell_w
        cy = row * cell_h

        adv = float(font.getlength(ch))
        # Center glyph horizontally in the inner 28 px cell region
        inner_x = cx + int(round((cell_w - min(adv, cell_w - 4)) * 0.5))
        draw.text((inner_x, cy + baseline_y - ascent), ch, fill=255, font=font)

        # Store tight cell region with 1 px padding around the advance width
        pad_x = max(0, inner_x - 2)
        gw = min(cell_w, int(round(adv)) + 4)
        glyph_meta.append((ord(ch), pad_x, cy + 1, gw, cell_h - 2, max(adv, ref_adv * 0.6)))

    arr = np.array(img, dtype=np.float32) / 255.0
    # Mild gamma boost (0.82) for crisp legibility on dark obsidian backgrounds & beamers
    arr = np.power(np.clip(arr, 0.0, 1.0), 0.82)
    alpha_u8 = np.clip(np.round(arr * 255.0), 0, 255).astype(np.uint8)

    # Reserve bottom-right cell (x=504..511, y=248..255) as solid white 8x8 texel block
    alpha_u8[atlas_h - 8 : atlas_h, atlas_w - 8 : atlas_w] = 255

    # Emit clean C99 header
    lines_out: list[str] = []
    lines_out.append("/* SPDX-License-Identifier: MIT */")
    lines_out.append("/* Auto-generated by docs/ocean-drive-e/formulas/build_formulas.py — DO NOT EDIT */")
    lines_out.append("#ifndef ODE_DASH_FONT_ATLAS_H")
    lines_out.append("#define ODE_DASH_FONT_ATLAS_H")
    lines_out.append("")
    lines_out.append("#include <stdint.h>")
    lines_out.append("")
    lines_out.append(f"#define DASH_FONT_ATLAS_W      {atlas_w}u")
    lines_out.append(f"#define DASH_FONT_ATLAS_H      {atlas_h}u")
    lines_out.append(f"#define DASH_FONT_CELL_W       {cell_w}u")
    lines_out.append(f"#define DASH_FONT_CELL_H       {cell_h}u")
    lines_out.append(f"#define DASH_FONT_BASE_PX      {font_px}.0f")
    lines_out.append(f"#define DASH_FONT_MONO_ADV     {ref_adv:.3f}f")
    lines_out.append(f"#define DASH_FONT_GLYPH_COUNT  {len(glyph_meta)}u")
    lines_out.append(f"#define DASH_FONT_WHITE_U      ({atlas_w - 4}.0f / {atlas_w}.0f)")
    lines_out.append(f"#define DASH_FONT_WHITE_V      ({atlas_h - 4}.0f / {atlas_h}.0f)")
    lines_out.append("")
    lines_out.append("typedef struct {")
    lines_out.append("    uint32_t codepoint;")
    lines_out.append("    uint16_t x;")
    lines_out.append("    uint16_t y;")
    lines_out.append("    uint16_t w;")
    lines_out.append("    uint16_t h;")
    lines_out.append("    float    advance;")
    lines_out.append("} DashGlyphInfo;")
    lines_out.append("")
    lines_out.append("static const DashGlyphInfo DASH_FONT_GLYPHS[DASH_FONT_GLYPH_COUNT] = {")
    for cp, gx, gy, gw, gh, adv in glyph_meta:
        lines_out.append(
            f"    {{ 0x{cp:04X}u, {gx:3d}u, {gy:3d}u, {gw:2d}u, {gh:2d}u, {adv:.3f}f }},"
        )
    lines_out.append("};")
    lines_out.append("")
    lines_out.append(
        f"static const uint8_t DASH_FONT_ATLAS_ALPHA[{atlas_w * atlas_h}u] = {{"
    )
    flat = alpha_u8.reshape(-1)
    row_stride = 24
    for i in range(0, len(flat), row_stride):
        chunk = ",".join(f"{int(v)}" for v in flat[i : i + row_stride])
        lines_out.append(f"    {chunk},")
    lines_out.append("};")
    lines_out.append("")
    lines_out.append("#endif /* ODE_DASH_FONT_ATLAS_H */")
    lines_out.append("")

    out_header.parent.mkdir(parents=True, exist_ok=True)
    out_header.write_text("\n".join(lines_out), encoding="utf-8", newline="\n")
    return atlas_w, atlas_h, len(glyph_meta)


def main() -> int:
    ASSETS_DIR.mkdir(parents=True, exist_ok=True)
    print(f"[build_formulas] Output assets dir: {ASSETS_DIR}")

    for slug, title, expr_lines in FORMULAS:
        w, h = render_formula(slug, expr_lines, ASSETS_DIR)
        print(f"  formula_{slug}: {w}x{h} px ({title})")

    aw, ah, nglyphs = build_font_atlas(FONT_HEADER_PATH)
    print(f"  dash_font_atlas.h: {aw}x{ah} px, {nglyphs} UTF-8 glyphs -> {FONT_HEADER_PATH}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
