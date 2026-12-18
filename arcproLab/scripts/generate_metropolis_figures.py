#!/usr/bin/env python3
"""Generate Metropolis LaTeX Beamer (matze/mtheme) styled figures (300 dpi PNG + SVG, pure CPU).

Color palette taken verbatim from `github.com/matze/mtheme` (`beamercolorthememetropolis.dtx`):
  - mDarkTeal   #23373B  (normal text, structure, primary series)
  - mLightBrown #EB811B  (alerted text, title separator, accent series)
  - mLightGreen #14B03D  (example text, positive verification)
  - mDarkBrown  #604C38  (secondary series)
  - canvas      #FAFAFA  (black!2 Beamer frame background)
"""

from __future__ import annotations

import argparse, glob, json, sys
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.gridspec as gridspec
import matplotlib.patches as patches
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from arcproLab.scripts.generate_presentation_figures import (
    load_all_metrics,
    read_tfevents_scalars,
    smooth_binned,
)
from arcproLab.scripts.generate_m010_figures import (
    _load_m010_probe_data,
    _load_nurec_data,
    _load_stage3_bakeoff,
)

# Exact matze/mtheme Metropolis Beamer palette
M = {
    "bg": "#FAFAFA",
    "teal": "#23373B",
    "teal_mid": "#3D5A60",
    "teal_soft": "#E9EFF0",
    "orange": "#EB811B",
    "orange_soft": "#FDF1E5",
    "green": "#14B03D",
    "green_soft": "#E8F7EC",
    "brown": "#604C38",
    "gray": "#7B8A8E",
    "grid": "#DFE5E7",
    "rule": "#B8C4C7",
    "red": "#B8332A",
}


def _save_m(fig: plt.Figure, out_dir: Path, stem: str) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    for ext in ("png", "svg"):
        fig.savefig(out_dir / f"{stem}.{ext}", dpi=300, bbox_inches="tight", pad_inches=0.10, facecolor=M["bg"])
    plt.close(fig)


def _ax_m(ax: plt.Axes) -> None:
    ax.set_facecolor(M["bg"])
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.spines["left"].set_color(M["teal"])
    ax.spines["bottom"].set_color(M["teal"])
    ax.spines["left"].set_linewidth(0.8)
    ax.spines["bottom"].set_linewidth(0.8)
    ax.grid(axis="y", linestyle=":", linewidth=0.7, color=M["rule"], alpha=0.8)
    ax.set_axisbelow(True)


def _box(ax: plt.Axes, x: float, y: float, w: float, h: float, fc: str = "#FFFFFF", ec: str = M["teal"],
         lw: float = 1.1, ls: str = "-", z: int = 2) -> None:
    ax.add_patch(patches.Rectangle((x, y), w, h, facecolor=fc, edgecolor=ec, linewidth=lw, linestyle=ls, zorder=z))


def _t(ax: plt.Axes, x: float, y: float, s: str, sz: float = 9.0, col: str = M["teal"],
       bold: bool = False, ha: str = "center", va: str = "center", z: int = 4, **kw: Any) -> None:
    ax.text(x, y, s, ha=ha, va=va, fontsize=sz, fontweight="bold" if bold else "normal", color=col, zorder=z, **kw)


def plot_arch_metropolis(out_dir: Path) -> None:
    """TikZ-style clean rectangular architecture schematic (zero pastel AI cards)."""
    fig, ax = plt.subplots(figsize=(10.8, 5.6), facecolor=M["bg"])
    ax.set_facecolor(M["bg"])
    ax.set(xlim=(0, 100), ylim=(0, 52))
    ax.axis("off")

    # Top row: Deployed Onboard Pipeline (solid rules)
    _box(ax, 1.5, 21.0, 26.5, 28.5, fc="#FFFFFF", ec=M["teal"], lw=1.3)
    _box(ax, 1.5, 44.5, 26.5, 5.0, fc=M["teal"], ec=M["teal"], lw=1.0, z=3)
    _t(ax, 14.75, 47.0, "Onboard Inputs (Per Car)", 9.6, "#FAFAFA", bold=True)
    for y0, lbl, sub in (
        (36.8, "Front RGB Camera", "224×224, 115° FOV → 32 keypoints"),
        (29.6, "32-Bin Depth Scan", "[-42°, +42°], slope-filtered"),
        (22.4, "Wheel Speed & Intent", "No GPS, maps, or V2V radio"),
    ):
        _box(ax, 3.0, y0, 23.5, 6.0, fc=M["bg"], ec=M["rule"], lw=0.8, z=3)
        _t(ax, 14.75, y0 + 3.9, lbl, 8.8, M["teal"], bold=True)
        _t(ax, 14.75, y0 + 1.6, sub, 7.6, M["gray"])

    _box(ax, 35.0, 21.0, 30.0, 28.5, fc="#FFFFFF", ec=M["orange"], lw=1.5)
    _box(ax, 35.0, 44.5, 30.0, 5.0, fc=M["orange"], ec=M["orange"], lw=1.0, z=3)
    _t(ax, 50.0, 47.0, "Shared Policy Actor (21k Params)", 8.8, "#FFFFFF", bold=True)
    for y0, lbl, sub in (
        (35.0, "Exact L/R Mirror Fusion", "G(I) + flip(G(flip(I)))  →  0.000 bias"),
        (25.2, "Continuous Action Head", "Steering angle + Throttle / Brake"),
    ):
        _box(ax, 37.0, y0, 26.0, 7.6, fc=M["bg"], ec=M["rule"], lw=0.8, z=3)
        _t(ax, 50.0, y0 + 5.1, lbl, 9.0, M["teal"], bold=True)
        _t(ax, 50.0, y0 + 2.1, sub, 7.8, M["gray"])
    _t(ax, 50.0, 22.6, "Identical weights on every robot", 7.8, M["brown"], bold=True)

    _box(ax, 72.0, 21.0, 26.5, 28.5, fc="#FFFFFF", ec=M["teal"], lw=1.3)
    _box(ax, 72.0, 44.5, 26.5, 5.0, fc=M["teal"], ec=M["teal"], lw=1.0, z=3)
    _t(ax, 85.25, 47.0, "Decentralized Fleet", 9.6, "#FAFAFA", bold=True)
    for y0, lbl in ((37.2, "Robot 1  (Independent)"), (30.4, "Robot 2  (Independent)"), (23.6, "Robot 3  (Independent)")):
        _box(ax, 73.8, y0, 22.9, 5.2, fc=M["bg"], ec=M["rule"], lw=0.8, z=3)
        _t(ax, 85.25, y0 + 2.6, lbl, 8.6, M["teal"])

    arr = dict(arrowstyle="-|>", mutation_scale=13, lw=1.6, zorder=5)
    ax.add_patch(patches.FancyArrowPatch((28.2, 35.2), (34.8, 35.2), color=M["teal"], **arr))
    for y_end in (39.8, 33.0, 26.2):
        ax.add_patch(patches.FancyArrowPatch((65.2, 35.2), (71.8, y_end), color=M["teal_mid"], **arr))

    # Bottom dashed block: Training-Only Critic
    _box(ax, 1.5, 1.5, 97.0, 14.0, fc=M["teal_soft"], ec=M["teal"], lw=1.1, ls="--")
    _t(ax, 3.2, 13.0, "Training Only — Centralized Asymmetric Critic (1× RTX 3060, 12 GB)", 9.2, M["teal"], bold=True, ha="left")
    for x0, lbl, sub in (
        (3.2, "48 Parallel Cameras (16×3)", "5.8–6.7 GB VRAM, +0 MB drift"),
        (35.8, "24D Privileged Safety State", "Lane error, headway, TTC, priority"),
        (68.4, "At-Fault Credit Assignment", "Only colliding agent penalized"),
    ):
        _box(ax, x0, 3.0, 28.4, 7.6, fc="#FFFFFF", ec=M["rule"], lw=0.8, z=3)
        _t(ax, x0 + 14.2, 8.3, lbl, 8.7, M["teal"], bold=True)
        _t(ax, x0 + 14.2, 4.9, sub, 7.7, M["gray"])
    ax.add_patch(patches.FancyArrowPatch((50.0, 15.7), (50.0, 20.8), color=M["teal"], linestyle="--", **arr))
    _t(ax, 51.3, 18.2, "Removed at deployment", 8.0, M["teal"], ha="left", style="italic")
    _save_m(fig, out_dir, "fig1_metropolis")


def plot_safety_metropolis(metrics: dict[str, Any], out_dir: Path) -> None:
    """2-panel safety & 3D hill pgfplots-style figure."""
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6.2, 6.0), gridspec_kw={"hspace": 0.46}, facecolor=M["bg"])
    _ax_m(ax1)
    ks, x = [100, 275, 375], np.arange(3)
    rates = [metrics["m007_by_k"][k]["idm_pct"] for k in ks]
    obbs = [metrics["m007_by_k"][k]["obb"] for k in ks]
    ns = [metrics["m007_by_k"][k]["idm_n"] for k in ks]
    bars = ax1.bar(x, rates, width=0.44, color=M["teal"], alpha=0.88, edgecolor=M["teal"], lw=0.8, zorder=3, label="Pass rate (%)")
    for b, r, (p, t) in zip(bars, rates, ns):
        _t(ax1, b.get_x() + b.get_width() / 2, r + 3.0, f"{r:.0f}% ({p}/{t})", 8.4, M["teal"], bold=True, va="bottom")
    ax1.set_xticks(x, ["100k", "275k", "375k"], fontsize=9.0)
    ax1.set(ylabel="Pass Rate (%)", ylim=(0, 124))
    ax1.set_title("Dynamic Car-Following & Collisions (M007)", fontsize=10.5, fontweight="bold", color=M["teal"], pad=8)

    ax1_r = ax1.twinx()
    ax1_r.spines["top"].set_visible(False)
    ax1_r.spines["right"].set_color(M["orange"])
    ax1_r.plot(x, obbs, color=M["orange"], marker="o", markersize=6.8, lw=2.2, zorder=5, label="Collisions")
    for xi, c, (dx, dy) in zip(x, obbs, [(0.08, 0.7), (0.28, 0.45), (0.0, 0.9)]):
        _t(ax1_r, xi + dx, c + dy, f"{c} crashes" if c else "0 crashes", 8.2, M["orange"], bold=True, va="bottom")
    ax1_r.set(ylabel="Collisions", ylim=(-0.8, 11.8))
    ax1_r.tick_params(axis="y", colors=M["orange"])

    _ax_m(ax2)
    m7_h = metrics["m007_by_k"][375]
    h_vals = [75.0, m7_h["hill_pct"], 100.0]
    h_lbl = ["9/12", f"{m7_h['hill_n'][0]}/{m7_h['hill_n'][1]}", "48/48 M008\n24/24 S3"]
    for b, v, lbl in zip(ax2.bar(x, h_vals, width=0.44, color=[M["gray"], M["orange"], M["teal"]], edgecolor="none", zorder=3), h_vals, h_lbl):
        _t(ax2, b.get_x() + b.get_width() / 2, v + 2.8, f"{v:.1f}%\n{lbl}", 8.2, M["teal"], bold=True, va="bottom", linespacing=1.15)
    ax2.set_xticks(x, ["M006 RGB", "M007 Depth", "M008 MARL"], fontsize=9.0)
    ax2.set(ylabel="Hill Pass (%)", ylim=(0, 134))
    ax2.set_title("Steep ±26.7° 3D Hill Traversal (2.5 m Climb)", fontsize=10.5, fontweight="bold", color=M["teal"], pad=8)
    _save_m(fig, out_dir, "fig4_metropolis")


def plot_v2i_metropolis(metrics: dict[str, Any], s3: dict[str, dict[str, Any]], out_dir: Path) -> None:
    """2-panel V2I vs Vision-Only Stage 1 -> Stage 3 pgfplots-style figure."""
    s1 = metrics["s1"]
    c1275, c1375 = s3["agent_1275000.pt"], s3["agent_1375000.pt"]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6.3, 6.0), gridspec_kw={"height_ratios": [1.1, 1.0], "hspace": 0.48}, facecolor=M["bg"])
    _ax_m(ax1)
    cats = ["3D Hills", "V2I 4-Way\n(0 OBB)", "Vision-Only\n(No Signals)"]
    x, w = np.arange(3), 0.25
    v_s1 = [s1["hills_pct"], s1["v2i_4way_pct"], s1["visual_pct"]]
    v_1275 = [c1275["hills_pct"], c1275["v2i_pct"], c1275["vis_pct"]]
    v_1375 = [c1375["hills_pct"], c1375["v2i_pct"], c1375["vis_pct"]]
    b1 = ax1.bar(x - w, v_s1, width=w, color=M["rule"], label="Stage 1 (375k)", zorder=3)
    b2 = ax1.bar(x, v_1275, width=w, color=M["orange"], label="Stage 3 Vision (1275k)", zorder=3)
    b3 = ax1.bar(x + w, v_1375, width=w, color=M["teal"], label="Stage 3 V2I (1375k)", zorder=3)
    for grp, vals, col in ((b1, v_s1, M["gray"]), (b2, v_1275, M["brown"]), (b3, v_1375, M["teal"])):
        for b, v in zip(grp, vals):
            _t(ax1, b.get_x() + b.get_width() / 2, v + 2.2, f"{v:.0f}%", 7.9, col, bold=True, va="bottom")
    ax1.set_xticks(x, cats, fontsize=8.9)
    ax1.set(ylabel="Pass Rate (%)", ylim=(0, 128))
    ax1.legend(loc="upper right", frameon=True, facecolor=M["bg"], edgecolor=M["rule"], fontsize=7.6)
    ax1.set_title("Calibrated 16×3 Bake-Off (Shield-OFF)", fontsize=10.5, fontweight="bold", color=M["teal"], pad=8)

    _ax_m(ax2)
    ck_order = ["agent_700000.pt", "agent_1000000.pt", "agent_1175000.pt", "agent_1250000.pt", "agent_1275000.pt", "agent_1375000.pt"]
    ks = [int(c.split("_")[1].split(".")[0]) // 1000 for c in ck_order]
    xi = np.arange(len(ks))
    ax2.plot(xi, [s3[c]["v2i_pct"] for c in ck_order], color=M["teal"], marker="s", markersize=6.0, lw=2.0, label="V2I 4-Way (0 OBB)")
    ax2.plot(xi, [s3[c]["vis_pct"] for c in ck_order], color=M["orange"], marker="o", markersize=6.0, lw=2.0, label="Vision-Only 4-Way")
    ax2.annotate("100% (48/48)", xy=(5, 100.0), xytext=(3.6, 108.0), fontsize=7.9, fontweight="bold", color=M["teal"],
                 arrowprops=dict(arrowstyle="->", color=M["teal"], lw=1.0))
    ax2.annotate("45.8% (22/48, 6 OBB)", xy=(4, 45.8), xytext=(1.35, 55.0), fontsize=7.9, fontweight="bold", color=M["orange"],
                 arrowprops=dict(arrowstyle="->", color=M["orange"], lw=1.0))
    ax2.set_xticks(xi, [f"{k}k" for k in ks], fontsize=8.8)
    ax2.set(xlabel="Stage 3 Checkpoint", ylabel="Pass Rate (%)", ylim=(0, 122))
    ax2.legend(loc="lower right", frameon=True, facecolor=M["bg"], edgecolor=M["rule"], fontsize=7.6)
    ax2.set_title("Stage 3 Checkpoint Scaling", fontsize=10.5, fontweight="bold", color=M["teal"], pad=8)
    _save_m(fig, out_dir, "fig5_metropolis")


def plot_curves_metropolis(metrics: dict[str, Any], out_dir: Path) -> None:
    """3-panel learning curves & 312-checkpoint symmetry audit in Metropolis palette."""
    fig = plt.figure(figsize=(11.2, 6.2), facecolor=M["bg"])
    outer = gridspec.GridSpec(1, 2, width_ratios=[1.32, 1.0], wspace=0.28)
    ax_l = fig.add_subplot(outer[0])
    rgs = gridspec.GridSpecFromSubplotSpec(2, 1, subplot_spec=outer[1], height_ratios=[1.15, 1.0], hspace=0.52)
    ax_rt, ax_rb = fig.add_subplot(rgs[0]), fig.add_subplot(rgs[1])

    _ax_m(ax_l)
    ax_l.axhline(9000, color=M["gray"], linestyle="--", lw=1.0)
    _t(ax_l, 392, 9160, "Horizon cap (9,000 steps)", 8.0, M["gray"], ha="right", va="bottom")
    hf_hits = sorted(glob.glob(str(ROOT / "logs/ppo_skrl_rollback_clean-baseline_m010_high_fidelity_marl/20261216-141605/*/events.out.tfevents.*")))
    hf_xy = read_tfevents_scalars(Path(hf_hits[-1]), "Episode / Total timesteps (mean)") if hf_hits else (np.empty(0), np.empty(0))

    for label, (xs, ys), col, bw, ls in (
        ("M007 Traffic (Single Ego)", metrics["tb"]["m007"], M["brown"], 12000, "--"),
        ("M008 Stage 1 (24×2 V2I)", metrics["tb"]["m008_s1"], M["teal"], 12000, "-"),
        ("M008 Stage 2 (16×3 Mixed)", metrics["tb"]["m008_s2"], M["gray"], 10000, "-"),
        ("M010 High-Fidelity (16×3 Live)", hf_xy, M["orange"], 10000, "-"),
    ):
        bx, med, q25, q75 = smooth_binned(xs, ys, bw)
        if bx.size:
            ax_l.fill_between(bx / 1000.0, q25, q75, color=col, alpha=0.10, lw=0)
            ax_l.plot(bx / 1000.0, med, color=col, lw=2.1, linestyle=ls, label=label)
    if hf_xy[0].size:
        bx, med, _, _ = smooth_binned(*hf_xy, 10000)
        if bx.size:
            ax_l.scatter([bx[-1] / 1000.0], [med[-1]], color=M["orange"], edgecolor=M["bg"], s=55, zorder=6, lw=1.2)
            ax_l.annotate(f"Live ({hf_xy[0].max() / 1000:.0f}k / 8M)", xy=(bx[-1] / 1000.0, med[-1]), xytext=(248, 1250),
                          fontsize=8.2, fontweight="bold", color=M["orange"],
                          arrowprops=dict(arrowstyle="->", color=M["orange"], lw=1.1))
    ax_l.set(xlabel="Training Steps (thousands)", ylabel="Mean Episode Length", xlim=(0, 398), ylim=(0, 11800))
    ax_l.set_title("Multi-Agent Fleet Survival", fontsize=11.0, fontweight="bold", color=M["teal"], pad=8)
    ax_l.legend(loc="upper center", ncol=2, frameon=True, facecolor=M["bg"], edgecolor=M["rule"], fontsize=7.2)

    _ax_m(ax_rt)
    m5x, m5y = metrics["tb"]["m005"]
    if m5x.size:
        edges = np.arange(0.0, 945000.0, 35000.0)
        pts = [(0.5 * (lo + hi) / 1000.0, float(m5y[(m5x >= lo) & (m5x < hi)].max()) / (180213.0 / 33.0))
               for lo, hi in zip(edges[:-1], edges[1:]) if np.any((m5x >= lo) & (m5x < hi))]
        xs5, laps5 = np.array([p[0] for p in pts]), np.maximum.accumulate([p[1] for p in pts])
        ax_rt.fill_between(xs5, 0, laps5, color=M["teal"], alpha=0.09, lw=0)
        ax_rt.plot(xs5, laps5, color=M["teal"], lw=2.1)
        ax_rt.scatter([xs5[-1]], [laps5[-1]], color=M["teal"], s=45, zorder=6)
        ax_rt.annotate("33.0 zero-reset laps", xy=(xs5[-1], laps5[-1]), xytext=(170, 31.0),
                       fontsize=8.2, fontweight="bold", color=M["teal"],
                       arrowprops=dict(arrowstyle="->", color=M["teal"], lw=1.0))
    ax_rt.set(xlabel="Steps (thousands)", ylabel="Consecutive Laps", xlim=(0, 965), ylim=(0, 39))
    ax_rt.set_title("Single-Car RGB Foundation (M005)", fontsize=10.5, fontweight="bold", color=M["teal"], pad=7)

    _ax_m(ax_rb)
    leg, eq = metrics["legacy_bias"], metrics["equiv_err"]
    n_leg, n_eq = len(leg), len(eq)
    ax_rb.fill_between(np.arange(1, n_leg + 1), 0, leg, color=M["red"], alpha=0.14)
    ax_rb.plot(np.arange(1, n_leg + 1), leg, color=M["red"], lw=1.5)
    ax_rb.axvline(n_leg + 0.5, color=M["teal"], linestyle="--", lw=1.0)
    ax_rb.plot(np.arange(n_leg + 1, n_leg + n_eq + 1), eq, color=M["green"], lw=2.4)
    _t(ax_rb, max(1, n_leg // 2), 0.285, f"Legacy ({n_leg})\nLeft drift", 7.6, M["red"], bold=True, va="top")
    _t(ax_rb, n_leg + 15, 0.14, f"0.000 L/R error across\nall {n_eq} equivariant ckpts", 8.0, M["teal"], bold=True, ha="left")
    ax_rb.set(xlabel="Checkpoint Index", ylabel="L/R Bias / Err", xlim=(1, n_leg + n_eq), ylim=(-0.02, 0.31))
    ax_rb.set_title(f"Mirror Symmetry ({metrics['n_probes']} Probed)", fontsize=10.5, fontweight="bold", color=M["teal"], pad=7)
    _save_m(fig, out_dir, "fig3_metropolis")


def plot_nurec_metropolis(nurec: dict[str, Any], out_dir: Path) -> None:
    """M009 NuRec 3DGS KL-anchored RL curve & audit bars in Metropolis palette."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.0, 5.8), gridspec_kw={"width_ratios": [1.18, 1.0], "wspace": 0.36}, facecolor=M["bg"])
    _ax_m(ax1)
    rx, ry = nurec["rew"]
    lx, ly = nurec["len"]
    kx, ky = nurec["kl"]
    ax1.fill_between(rx / 1000.0, 0, ry, color=M["teal"], alpha=0.09)
    ax1.plot(rx / 1000.0, ry, color=M["teal"], lw=2.2, label="Mean reward (116 → 867)")
    ax1.scatter([rx[-1] / 1000.0], [ry[-1]], color=M["teal"], s=45, zorder=6)
    ax1.set(xlabel="3DGS Training Steps (thousands)", ylabel="Mean Episode Reward", xlim=(0, 6.65), ylim=(0, 1140))
    ax1.set_title("KL-Anchored RL in Synthetic 3DGS (48 Cams)", fontsize=11.0, fontweight="bold", color=M["teal"], pad=9)

    ax1_r = ax1.twinx()
    ax1_r.spines["top"].set_visible(False)
    ax1_r.spines["right"].set_color(M["orange"])
    ax1_r.plot(lx / 1000.0, ly, color=M["orange"], lw=1.9, linestyle="--", label="Episode length (167 → 400)")
    ax1_r.set(ylabel="Mean Episode Length", ylim=(0, 580))
    ax1_r.tick_params(axis="y", colors=M["orange"])
    ax1_r.annotate("7.5× reward (36.5 min)", xy=(rx[-1] / 1000.0, ry[-1] * 0.5), xytext=(3.1, 495),
                   fontsize=8.3, fontweight="bold", color=M["teal"],
                   arrowprops=dict(arrowstyle="->", color=M["teal"], lw=1.1))
    h1, l1 = ax1.get_legend_handles_labels()
    h2, l2 = ax1_r.get_legend_handles_labels()
    ax1.legend(h1 + h2, l1 + l2, loc="upper left", frameon=True, facecolor=M["bg"], edgecolor=M["rule"], fontsize=8.0)
    _t(ax1, 6.45, 55, f"KL loss: {ky[0]:.4f} → {ky[-1]:.4f}  |  Mirror err: 0.000", 7.8, M["gray"], ha="right")

    _ax_m(ax2)
    cats = ["P1 Junction\nMax (m)", "P3 Hill\nAvg (m)", "P3 Hill\nMax (m)"]
    x, w = np.arange(3), 0.26
    v_d = [nurec["zs_dark"]["p1_max"], nurec["zs_dark"]["p3_avg"], nurec["zs_dark"]["p3_max"]]
    v_m = [nurec["zs_match"]["p1_max"], nurec["zs_match"]["p3_avg"], nurec["zs_match"]["p3_max"]]
    v_k = [nurec["kl_ft"]["p1_max"], nurec["kl_ft"]["p3_avg"], nurec["kl_ft"]["p3_max"]]
    b1 = ax2.bar(x - w, v_d, width=w, color=M["rule"], label="Zero-Shot Dark 3DGS", zorder=3)
    b2 = ax2.bar(x, v_m, width=w, color=M["orange"], label="Zero-Shot USD-Match", zorder=3)
    b3 = ax2.bar(x + w, v_k, width=w, color=M["teal"], label="KL-Anchored RL (6.4k)", zorder=3)
    for grp, vals, col in ((b1, v_d, M["gray"]), (b2, v_m, M["brown"]), (b3, v_k, M["teal"])):
        for b, v in zip(grp, vals):
            _t(ax2, b.get_x() + b.get_width() / 2, v + 0.14, f"{v:.2f}", 7.9, col, bold=True, va="bottom")
    for idx, pct in ((0, "2.7×"), (1, "+71%"), (2, "+58%")):
        _t(ax2, idx + w, v_k[idx] + 0.56, pct, 8.1, M["teal"], bold=True)
    ax2.set_xticks(x, cats, fontsize=9.0)
    ax2.set(ylabel="Closed-Loop Progress (m)", ylim=(0, 7.2))
    ax2.legend(loc="upper right", frameon=True, facecolor=M["bg"], edgecolor=M["rule"], fontsize=7.9)
    ax2.set_title("Zero-Shot USD→3DGS vs. KL Fine-Tuning", fontsize=11.0, fontweight="bold", color=M["teal"], pad=9)
    _t(ax2, -0.38, 6.95, f"libnrend.so\n{nurec['kl_ft']['vram_gb']:.2f} GB (+0 MB)", 7.7, M["gray"], ha="left", va="top")
    _save_m(fig, out_dir, "fig6_metropolis")


def plot_indoor_metropolis(m10: dict[str, Any], out_dir: Path) -> None:
    """M010 Indoor DR & KL-anchor anti-drift figure in Metropolis palette."""
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6.5, 6.0), gridspec_kw={"height_ratios": [1.18, 1.0], "hspace": 0.48}, facecolor=M["bg"])
    _ax_m(ax1)
    ux, ud, _ = m10["unanch"]
    kx, kd, _ = m10["kl_hf"]
    ax1.axhspan(-1.82, -0.90, color=M["teal_soft"], alpha=0.85, zorder=1)
    ax1.axhline(-0.90, color=M["teal_mid"], linestyle=":", lw=1.0, zorder=2)
    _t(ax1, 260, -0.85, "Target braking zone (< -0.90)", 7.5, M["teal_mid"], ha="right", va="bottom")

    ax1.plot(ux, ud, color=M["red"], marker="x", markersize=6.0, lw=1.9, linestyle="--", label="Unanchored DR (kl = 0.0)")
    ax1.plot(kx, kd, color=M["teal"], marker="o", markersize=5.5, lw=2.2, label="KL-Anchored Hi-Fi (kl = 0.015)")
    ax1.annotate("Erodes (-0.105)", xy=(ux[-1], ud[-1]), xytext=(140, 0.05), fontsize=8.0, fontweight="bold", color=M["red"],
                 arrowprops=dict(arrowstyle="->", color=M["red"], lw=1.0))
    ax1.annotate(f"Held ({kd[-1]:+.2f} at {int(kx[-1])}k)", xy=(kx[-1], kd[-1]), xytext=(155, -1.68), fontsize=8.0, fontweight="bold", color=M["teal"],
                 arrowprops=dict(arrowstyle="->", color=M["teal"], lw=1.0))
    ax1.set(xlabel="Indoor MARL Steps (thousands)", ylabel="Depth Brake ΔThrottle", xlim=(15, 265), ylim=(-1.82, 0.34))
    ax1.legend(loc="upper left", frameon=True, facecolor=M["bg"], edgecolor=M["rule"], fontsize=7.7)
    ax1.set_title("KL Anchor Prevents Depth-Braking Drift", fontsize=10.5, fontweight="bold", color=M["teal"], pad=8)

    _ax_m(ax2)
    cats = ["Ceiling\nCollapse (%)", "Map Telemetry\nL2 (s7+s10)", "Turn Span\n(×100)"]
    x, w = np.arange(3), 0.34
    usd_s7_s10 = float(m10["usd"]["slot_7_l2"]) + float(m10["usd"]["slot_10_l2"])
    usd_dturn = float(m10["usd"]["delta_turn_steer"]) * 100.0
    kl_dturn = float(m10["kl_hf"][2][-1]) * 100.0
    vb = [56.2, usd_s7_s10, usd_dturn]
    va = [0.0, 0.0, kl_dturn]
    b1 = ax2.bar(x - w / 2, vb, width=w, color=M["orange"], label="USD Champion (1375k)", zorder=3)
    b2 = ax2.bar(x + w / 2, va, width=w, color=M["teal"], label="M010 KL-HiFi (250k)", zorder=3)
    for b, v, s in zip(b1, vb, ["56.2%", f"{usd_s7_s10:.1f}", f"+{usd_dturn/100:.2f}"]):
        _t(ax2, b.get_x() + b.get_width() / 2, v + 1.8, s, 8.1, M["brown"], bold=True, va="bottom")
    for b, v, s in zip(b2, va, ["0.0%", "0.00", f"+{kl_dturn/100:.2f}"]):
        _t(ax2, b.get_x() + b.get_width() / 2, v + 1.8, s, 8.1, M["teal"], bold=True, va="bottom")
    ax2.set_xticks(x, cats, fontsize=8.8)
    ax2.set(ylabel="Value", ylim=(0, 68))
    ax2.legend(loc="upper right", frameon=True, facecolor=M["bg"], edgecolor=M["rule"], fontsize=7.7)
    ax2.set_title("Indoor Sim-to-Real: Before vs. After (CPU Audit)", fontsize=10.5, fontweight="bold", color=M["teal"], pad=8)
    _save_m(fig, out_dir, "fig7_metropolis")


def plot_alpamayo_metropolis(out_dir: Path) -> None:
    """TikZ-style dual-system diagram: Future Alpamayo (System 2) + ARCPro RL (System 1)."""
    fig, ax = plt.subplots(figsize=(10.8, 5.8), facecolor=M["bg"])
    ax.set_facecolor(M["bg"])
    ax.set(xlim=(0, 100), ylim=(0, 62))
    ax.axis("off")

    # Top block: Alpamayo (System 2 Semantic Reasoner)
    _box(ax, 2.0, 39.5, 96.0, 20.5, fc="#FFFFFF", ec=M["teal"], lw=1.4)
    _box(ax, 2.0, 54.6, 96.0, 5.4, fc=M["teal"], ec=M["teal"], lw=1.0, z=3)
    _t(ax, 50.0, 57.3, "Future System 2 — NVIDIA Alpamayo (2B–34B VLA  |  ~5–10 Hz)", 9.4, "#FAFAFA", bold=True)
    for x0, lbl, sub in (
        (4.0, "Cosmos-Reason VLM", "Multi-cam video + prompts\nChain-of-Causation traces"),
        (36.0, "Diffusion Trajectory Expert", "Long-tail edge cases\n~6.4 s plans + meta-actions"),
        (68.0, "Hardware & Role", "RTX PRO 6000 / DRIVE Thor\nSlow semantic planner / teacher"),
    ):
        _box(ax, x0, 41.2, 28.0, 11.4, fc=M["bg"], ec=M["rule"], lw=0.8, z=3)
        _t(ax, x0 + 14.0, 49.4, lbl, 8.7, M["teal"], bold=True)
        _t(ax, x0 + 14.0, 44.5, sub, 7.7, M["gray"], linespacing=1.28)

    # Integration bridges (two clean arrows)
    arr = dict(arrowstyle="-|>", mutation_scale=13, lw=1.7, zorder=5)
    ax.add_patch(patches.FancyArrowPatch((16.0, 39.3), (16.0, 31.8), color=M["orange"], **arr))
    _t(ax, 17.8, 35.6, "Live meta-actions → turn, go & pass tokens", 8.1, M["orange"], bold=True, ha="left")
    ax.add_patch(patches.FancyArrowPatch((86.0, 39.3), (86.0, 31.8), color=M["teal_mid"], linestyle="--", **arr))
    _t(ax, 84.2, 35.6, "Offline teacher distillation", 7.9, M["teal_mid"], ha="right", style="italic")

    # Middle block: ARCPro RL (System 1 Fast Reactive Controller)
    _box(ax, 2.0, 11.2, 96.0, 20.4, fc="#FFFFFF", ec=M["orange"], lw=1.5)
    _box(ax, 2.0, 26.2, 96.0, 5.4, fc=M["orange"], ec=M["orange"], lw=1.0, z=3)
    _t(ax, 50.0, 28.9, "Today's System 1 — ARCPro RL (21k Core Params  |  50 Hz Jetson Orin)", 9.4, "#FFFFFF", bold=True)
    for x0, lbl, sub in (
        (4.0, "Equivariant Vision Control", "ResNet-18 + 32 keypoints\nExact 0.000 L/R symmetry"),
        (36.0, "50 Hz Safety & Fallback", "32-bin slope-filtered depth\nSafe if VLM stalls (>100 ms)"),
        (68.0, "Zero-Rewrite Interface", "Consumes slots 0, 1, 2 directly\n44.8 MB ONNX → Ackermann"),
    ):
        _box(ax, x0, 12.8, 28.0, 11.4, fc=M["bg"], ec=M["rule"], lw=0.8, z=3)
        _t(ax, x0 + 14.0, 21.0, lbl, 8.7, M["teal"], bold=True)
        _t(ax, x0 + 14.0, 16.1, sub, 7.7, M["gray"], linespacing=1.28)

    # Compact bottom comparison strip (clean horizontal rules, booktabs style)
    ax.plot([2.0, 98.0], [8.6, 8.6], color=M["teal"], lw=1.3)
    ax.plot([2.0, 98.0], [1.6, 1.6], color=M["teal"], lw=1.3)
    for x0, head, vals in (
        (18.0, "Parameter Scale", "21k (44.8 MB)  vs.  2B–34B"),
        (50.0, "Loop Rate / Latency", "50 Hz (<20 ms)  vs.  5–10 Hz (~99 ms)"),
        (82.0, "Target Compute", "Jetson Orin  vs.  Thor / RTX 6000"),
    ):
        _t(ax, x0, 6.6, head, 7.8, M["gray"], bold=True)
        _t(ax, x0, 3.6, vals, 8.0, M["teal"], bold=True)
    _save_m(fig, out_dir, "fig8_alpamayo_metropolis")


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate Metropolis Beamer-styled figures.")
    parser.add_argument("--out_dir", type=Path, default=ROOT / "presentation" / "figures")
    args = parser.parse_args()
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 9.5,
        "axes.edgecolor": M["teal"],
        "axes.linewidth": 0.8,
        "axes.labelcolor": M["teal"],
        "xtick.color": M["teal"],
        "ytick.color": M["teal"],
        "figure.facecolor": M["bg"],
        "axes.facecolor": M["bg"],
        "savefig.facecolor": M["bg"],
        "svg.fonttype": "none",
    })
    metrics = load_all_metrics()
    s3 = _load_stage3_bakeoff()
    nurec = _load_nurec_data()
    m10 = _load_m010_probe_data()

    plot_arch_metropolis(args.out_dir)
    plot_safety_metropolis(metrics, args.out_dir)
    plot_v2i_metropolis(metrics, s3, args.out_dir)
    plot_curves_metropolis(metrics, args.out_dir)
    plot_nurec_metropolis(nurec, args.out_dir)
    plot_indoor_metropolis(m10, args.out_dir)
    plot_alpamayo_metropolis(args.out_dir)
    print(f"[MetropolisFigures] Saved 7 Metropolis Beamer PNG + SVG figures to {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
