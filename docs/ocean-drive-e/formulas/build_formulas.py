#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Ocean Drive E — Formula RGBA/PNG & Ultra-Hi-Res 2048x1024 POT Font + AA Sprite Atlas Generator.

Generates:
  1. engine/dash/assets/formula_<slug>.png  (240 DPI transparent dark-theme LaTeX equations)
  2. engine/dash/assets/formula_<slug>.rgba (8-byte LE uint32 W,H + straight RGBA8888 raw payload
                                             for zero-dependency C99 GLES2 texture loading)
  3. engine/dash/dash_font_atlas.h          (2048x1024 POT 2x-supersampled 72px modern sans-serif
                                             font atlas with tabular numerals, proportional text,
                                             131 UTF-8 glyphs, and 64x64 procedural AA UI sprites)
"""

from __future__ import annotations

import math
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

# Frosted-graphite dark instrumentation equation colors (color-blind-safe high-contrast theme)
FG_PRIMARY = "#F5F5F7"
FG_ACCENT = "#2997FF"
FG_THEORY = "#FF9F0A"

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
    """Render a multi-line mathtext formula at 240 DPI to transparent PNG and raw .rgba."""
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
    dpi = 240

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

    # Trim excess transparent border cleanly, leaving 8 px padding and 4-byte aligned dimensions
    im = Image.open(tmp_png).convert("RGBA")
    bbox = im.getbbox()
    if bbox is not None:
        im = im.crop(bbox)
    pad = 8
    w = im.width + 2 * pad
    h = im.height + 2 * pad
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


def _load_ttf_codepoints(ttf_path: Path) -> set[int] | None:
    """Return exact set of Unicode codepoints mapped in a TrueType cmap (prevents .notdef tofu)."""
    try:
        from fontTools.ttLib import TTFont

        with TTFont(str(ttf_path), lazy=True) as tt:
            cmap = tt.getBestCmap()
            if cmap is not None:
                return set(cmap.keys())
    except Exception:
        pass
    return None


def _smoothstep(edge0: float, edge1: float, x: np.ndarray) -> np.ndarray:
    """Standard GLSL smoothstep(edge0, edge1, x) over numpy float array."""
    t = np.clip((x - edge0) / (edge1 - edge0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _supersampled_radial_dist(size_px: int = 64, ss: int = 4) -> np.ndarray:
    """Return (size_px*ss, size_px*ss) Euclidean distance grid from geometric center (size_px/2, size_px/2)."""
    n = size_px * ss
    coords = (np.arange(n, dtype=np.float32) + 0.5) / float(ss)
    cx = 0.5 * float(size_px)
    yy, xx = np.meshgrid(coords - cx, coords - cx, indexing="ij")
    return np.hypot(xx, yy)


def _downsample_box(grid_ss: np.ndarray, ss: int = 4) -> np.ndarray:
    """Box-filter downsample a (H*ss, W*ss) float32 [0..1] array to (H, W) uint8 [0..255]."""
    h = grid_ss.shape[0] // ss
    w = grid_ss.shape[1] // ss
    avg = grid_ss.reshape(h, ss, w, ss).mean(axis=(1, 3))
    return np.clip(np.round(avg * 255.0), 0, 255).astype(np.uint8)


def build_font_atlas(out_header: Path) -> tuple[int, int, int, str]:
    """Generate a 2048x1024 POT 2x-supersampled 72px sans-serif + 64x64 AA UI sprite atlas header."""
    mpl_fonts = Path(matplotlib.__file__).resolve().parent / "mpl-data" / "fonts" / "ttf"

    primary_candidates = [
        Path("C:/Windows/Fonts/seguisb.ttf"),
        Path("C:/Windows/Fonts/segoeuib.ttf"),
        Path("/mnt/c/Windows/Fonts/seguisb.ttf"),
        Path("/mnt/c/Windows/Fonts/segoeuib.ttf"),
        mpl_fonts / "DejaVuSans-Bold.ttf",
        mpl_fonts / "DejaVuSans.ttf",
    ]
    fallback_candidates = [
        mpl_fonts / "DejaVuSans-Bold.ttf",
        mpl_fonts / "DejaVuSans.ttf",
    ]

    primary_path = next((p for p in primary_candidates if p.exists()), None)
    fallback_path = next((p for p in fallback_candidates if p.exists()), None)
    if primary_path is None or fallback_path is None:
        raise FileNotFoundError(f"Required TTF fonts not found (mpl_fonts={mpl_fonts})")

    primary_cmap = _load_ttf_codepoints(primary_path)
    fallback_cmap = _load_ttf_codepoints(fallback_path)

    atlas_w = 2048
    atlas_h = 1024
    cols = 18
    rows = 8
    cell_w = 112  # 18 * 112 = 2016 <= 2048
    cell_h = 128  # 8 * 128 = 1024
    font_px = 72
    ss = 2
    cell_w_ss = cell_w * ss  # 224
    cell_h_ss = cell_h * ss  # 256
    font_px_ss = font_px * ss  # 144

    # 131 glyphs total: ASCII 32..126 (95) + 36 German Umlauts & scientific/UI symbols
    ascii_chars = [chr(cp) for cp in range(32, 127)]  # 95 glyphs
    extra_chars = list("äöüÄÖÜß°µΩΔθωψ±²³·×≤≥→←↑↓↔–•φηπγ∝●▶✓")  # 36 glyphs
    glyphs = ascii_chars + extra_chars
    assert len(glyphs) == 131, f"Expected 131 glyphs, got {len(glyphs)}"
    assert len(glyphs) <= cols * rows - 8, "Atlas must leave bottom-right cells free for UI sprites"

    font_pri_1x = ImageFont.truetype(str(primary_path), font_px)
    font_pri_ss = ImageFont.truetype(str(primary_path), font_px_ss)
    font_fb_1x = ImageFont.truetype(str(fallback_path), font_px)
    font_fb_ss = ImageFont.truetype(str(fallback_path), font_px_ss)

    notdef_pri_bytes = bytes(font_pri_ss.getmask("\ufffe"))

    def select_fonts(ch: str) -> tuple[ImageFont.FreeTypeFont, ImageFont.FreeTypeFont, bool]:
        if ch == " ":
            return font_pri_1x, font_pri_ss, False
        cp = ord(ch)
        in_pri = (cp in primary_cmap) if primary_cmap is not None else (
            bytes(font_pri_ss.getmask(ch)) != notdef_pri_bytes
        )
        if in_pri and font_pri_ss.getmask(ch).getbbox() is not None:
            return font_pri_1x, font_pri_ss, False
        if fallback_cmap is not None and cp not in fallback_cmap:
            raise RuntimeError(f"Glyph {ch!r} (U+{cp:04X}) missing in both primary and fallback fonts")
        if font_fb_ss.getmask(ch).getbbox() is None:
            raise RuntimeError(f"Fallback glyph {ch!r} (U+{cp:04X}) has empty mask")
        return font_fb_1x, font_fb_ss, True

    # Tabular numeral advance so live telemetry numbers never jitter horizontally
    tabular_chars = set("0123456789+-")
    digit_adv = max(float(font_pri_1x.getlength(d)) for d in "0123456789+-")

    # Baseline & pen origin in 2x supersampled cell coordinates (224x256 -> 112x128 1x cell)
    margin_1x = 4
    origin_x_1x = 12
    baseline_ss = 162  # baseline_1x = 81.0 inside 128 px cell height
    crop_top_1x = 8
    crop_h_1x = 104  # y_cell_1x = 8..112 (leaves >=8 px transparent border top & >=16 px bottom)
    x_off_1x = float(origin_x_1x - margin_1x)  # gi->x = cx + 4 -> 8.0 px left bearing margin

    h_bbox_ss = font_pri_ss.getbbox("H", anchor="ls")
    cap_h_ss = float(-h_bbox_ss[1])
    cap_center_1x = 0.5 * (float(baseline_ss) - 0.5 * cap_h_ss)
    y_off_1x = (cap_center_1x - float(crop_top_1x)) - 0.5 * float(font_px)

    atlas_f32 = np.zeros((atlas_h, atlas_w), dtype=np.float32)
    glyph_meta: list[tuple[int, int, int, int, int, float]] = []
    fallback_used: list[str] = []

    for idx, ch in enumerate(glyphs):
        col = idx % cols
        row = idx // cols
        cx = col * cell_w
        cy = row * cell_h

        f1x, fss, used_fb = select_fonts(ch)
        if used_fb:
            fallback_used.append(ch)

        nat_adv_1x = 0.5 * float(fss.getlength(ch))
        if ch in tabular_chars:
            emit_adv = digit_adv
            shift_1x = 0.5 * (digit_adv - nat_adv_1x)
        elif ch == " ":
            emit_adv = max(float(f1x.getlength(" ")), 16.0)
            shift_1x = 0.0
        else:
            # Natural proportional advance + subtle tracking (2.0 px @ 72 px base) for dark-UI legibility
            emit_adv = nat_adv_1x + 2.0
            shift_1x = 1.0

        cell_ss_img = Image.new("L", (cell_w_ss, cell_h_ss), 0)
        if ch != " ":
            draw_ss = ImageDraw.Draw(cell_ss_img)
            draw_x_ss = float(ss) * (float(origin_x_1x) + shift_1x)
            draw_ss.text((draw_x_ss, float(baseline_ss)), ch, fill=255, font=fss, anchor="ls")

        cell_1x_img = cell_ss_img.resize((cell_w, cell_h), resample=Image.Resampling.LANCZOS)
        cell_arr = np.array(cell_1x_img, dtype=np.float32) / 255.0
        # Enforce strict 4 px transparent margin around every 112x128 cell to prevent GL_LINEAR bleed
        cell_arr[:margin_1x, :] = 0.0
        cell_arr[-margin_1x:, :] = 0.0
        cell_arr[:, :margin_1x] = 0.0
        cell_arr[:, -margin_1x:] = 0.0

        if ch != " ":
            max_val = float(np.max(cell_arr))
            if max_val <= 0.10:
                raise RuntimeError(f"Glyph {ch!r} (U+{ord(ch):04X}) failed non-empty raster check!")

        atlas_f32[cy : cy + cell_h, cx : cx + cell_w] = cell_arr

        gx = cx + margin_1x
        gy = cy + crop_top_1x
        gw = min(cell_w - 2 * margin_1x, max(16, int(math.ceil(emit_adv)) + 16))
        gh = crop_h_1x
        glyph_meta.append((ord(ch), gx, gy, gw, gh, emit_adv))

    # Mild gamma boost (0.86) on text glyphs for crisp Retina legibility on frosted dark-graphite glass
    atlas_f32 = np.power(np.clip(atlas_f32, 0.0, 1.0), 0.86)
    alpha_u8 = np.clip(np.round(atlas_f32 * 255.0), 0, 255).astype(np.uint8)

    # =========================================================================
    # Pre-Baked Procedural 4x-Supersampled 64x64 UI Sprites (y=896..1023)
    # Glyph 130 ends at col 4 (x=560) of row 7 (y=896..1023), so x=1780..2047 is 100% free!
    # =========================================================================
    alpha_u8[896:1024, 1780:2048] = 0

    # 1. Solid White 32x32 block at x=1792..1823, y=928..959 (exact center 1808.0, 944.0)
    alpha_u8[928:960, 1792:1824] = 255

    dist64 = _supersampled_radial_dist(size_px=64, ss=4)

    # 2. Smooth Anti-Aliased Filled Circle Disc (64x64) at x=1832..1895, y=912..975
    #    Exact geometric center = (1864.0, 944.0), radius = 28.0 (AA feather centered at r=28.0)
    disc_ss = _smoothstep(28.0 + 0.75, 28.0 - 0.75, dist64)
    alpha_u8[912:976, 1832:1896] = _downsample_box(disc_ss, ss=4)

    # 3. Smooth Anti-Aliased Ring / Annulus (64x64) at x=1904..1967, y=912..975
    #    Exact geometric center = (1936.0, 944.0), outer_r = 28.0, inner_r = 21.0
    ring_outer = _smoothstep(28.0 + 0.75, 28.0 - 0.75, dist64)
    ring_inner = _smoothstep(21.0 - 0.75, 21.0 + 0.75, dist64)
    ring_ss = ring_outer * ring_inner
    alpha_u8[912:976, 1904:1968] = _downsample_box(ring_ss, ss=4)

    # 4. Smooth Gaussian Radial Glow (64x64) at x=1976..2039, y=912..975
    #    Exact geometric center = (2008.0, 944.0), radius = 30.0
    glow_tail = math.exp(-3.2)
    glow_raw = (np.exp(-3.2 * np.square(dist64 / 30.0)) - glow_tail) / (1.0 - glow_tail)
    glow_ss = np.where(dist64 < 30.0, np.clip(glow_raw, 0.0, 1.0), 0.0).astype(np.float32)
    alpha_u8[912:976, 1976:2040] = _downsample_box(glow_ss, ss=4)

    # Emit clean C99 header (pure ASCII comments for strict cross-compiler portability)
    fb_codes = ",".join(f"U+{ord(c):04X}" for c in fallback_used)
    font_label = f"{primary_path.name}" + (
        f" + fallback {fallback_path.name} ({fb_codes})" if fallback_used else ""
    )
    lines_out: list[str] = []
    lines_out.append("/* SPDX-License-Identifier: MIT */")
    lines_out.append("/* Auto-generated by docs/ocean-drive-e/formulas/build_formulas.py — DO NOT EDIT */")
    lines_out.append(f"/* Font source: {font_label} (2048x1024 POT 2x-supersampled 72px + 64x64 AA sprites) */")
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
    lines_out.append(f"#define DASH_FONT_MONO_ADV     {digit_adv:.3f}f")
    lines_out.append(f"#define DASH_FONT_DIGIT_ADV    {digit_adv:.3f}f")
    lines_out.append(f"#define DASH_FONT_X_OFF        {x_off_1x:.3f}f")
    lines_out.append(f"#define DASH_FONT_Y_OFF        {y_off_1x:.3f}f")
    lines_out.append(f"#define DASH_FONT_GLYPH_COUNT  {len(glyph_meta)}u")
    lines_out.append("")
    lines_out.append("/* Pre-baked procedural 64x64 AA UI sprite UV coordinates (POT 2048x1024 GL_LINEAR safe) */")
    lines_out.append("#define DASH_FONT_WHITE_U      (1808.0f / 2048.0f)")
    lines_out.append("#define DASH_FONT_WHITE_V      (944.0f / 1024.0f)")
    lines_out.append("")
    lines_out.append("#define DASH_FONT_DISC_U0      (1836.0f / 2048.0f)")
    lines_out.append("#define DASH_FONT_DISC_V0      (916.0f / 1024.0f)")
    lines_out.append("#define DASH_FONT_DISC_U1      (1892.0f / 2048.0f)")
    lines_out.append("#define DASH_FONT_DISC_V1      (972.0f / 1024.0f)")
    lines_out.append("")
    lines_out.append("#define DASH_FONT_RING_U0      (1908.0f / 2048.0f)")
    lines_out.append("#define DASH_FONT_RING_V0      (916.0f / 1024.0f)")
    lines_out.append("#define DASH_FONT_RING_U1      (1964.0f / 2048.0f)")
    lines_out.append("#define DASH_FONT_RING_V1      (972.0f / 1024.0f)")
    lines_out.append("")
    lines_out.append("#define DASH_FONT_GLOW_U0      (1978.0f / 2048.0f)")
    lines_out.append("#define DASH_FONT_GLOW_V0      (914.0f / 1024.0f)")
    lines_out.append("#define DASH_FONT_GLOW_U1      (2038.0f / 2048.0f)")
    lines_out.append("#define DASH_FONT_GLOW_V1      (974.0f / 1024.0f)")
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
            f"    {{ 0x{cp:04X}u, {gx:4d}u, {gy:3d}u, {gw:3d}u, {gh:3d}u, {adv:.3f}f }},"
        )
    lines_out.append("};")
    lines_out.append("")
    lines_out.append(
        f"static const uint8_t DASH_FONT_ATLAS_ALPHA[{atlas_w * atlas_h}u] = {{"
    )
    flat = alpha_u8.reshape(-1)
    row_stride = 64
    for i in range(0, len(flat), row_stride):
        chunk = ",".join(f"{int(v)}" for v in flat[i : i + row_stride])
        lines_out.append(f"    {chunk},")
    lines_out.append("};")
    lines_out.append("")
    lines_out.append("#endif /* ODE_DASH_FONT_ATLAS_H */")
    lines_out.append("")

    out_header.parent.mkdir(parents=True, exist_ok=True)
    out_header.write_text("\n".join(lines_out), encoding="utf-8", newline="\n")
    return atlas_w, atlas_h, len(glyph_meta), font_label


def main() -> int:
    ASSETS_DIR.mkdir(parents=True, exist_ok=True)
    print(f"[build_formulas] Output assets dir: {ASSETS_DIR}")

    for slug, title, expr_lines in FORMULAS:
        w, h = render_formula(slug, expr_lines, ASSETS_DIR)
        print(f"  formula_{slug}: {w}x{h} px ({title})")

    aw, ah, nglyphs, font_label = build_font_atlas(FONT_HEADER_PATH)
    print(
        f"  dash_font_atlas.h: {aw}x{ah} px, {nglyphs} UTF-8 glyphs [{font_label}] -> {FONT_HEADER_PATH}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
