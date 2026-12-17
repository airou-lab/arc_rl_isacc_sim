#!/usr/bin/env python3
"""Generate updated & M008-Stage-3 / M009-NuRec / M010-Indoor presentation figures (pure CPU)."""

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
    PAL, _card, _save, _style_ax, _txt, load_all_metrics, read_tfevents_scalars, smooth_binned,
)


def _load_stage3_bakeoff() -> dict[str, dict[str, Any]]:
    raw = json.loads((ROOT / "logs" / "m008_stage3_odd_parity_bakeoff.json").read_text(encoding="utf-8"))
    out: dict[str, dict[str, Any]] = {}
    for r in raw["results"]:
        p1, p2 = r["passes"]["pass1_v2i_server"], r["passes"]["pass2_visual_yield"]
        hills = [x for x in r["passes"]["pass3_overtake_and_hill"]["records"] if str(x.get("kind", "")).lower() == "outer_hill"]
        h_hit = sum(bool(x.get("passed")) for x in hills)
        out[Path(r["checkpoint"]).name] = {
            "v2i_pct": 100.0 * p1["passed_records"] / max(1, p1["total_records"]),
            "v2i_n": (int(p1["passed_records"]), int(p1["total_records"])), "v2i_obb": int(p1["inter_car_collisions"]),
            "vis_pct": 100.0 * p2["passed_records"] / max(1, p2["total_records"]),
            "vis_n": (int(p2["passed_records"]), int(p2["total_records"])), "vis_obb": int(p2["inter_car_collisions"]),
            "hills_pct": 100.0 * h_hit / max(1, len(hills)), "hills_n": (int(h_hit), int(len(hills))),
            "vram_gb": float(r["summary"]["peak_vram_mb"]) / 1000.0,
        }
    return out


def _load_nurec_data() -> dict[str, Any]:
    tb_path = Path(sorted(glob.glob(str(ROOT / "logs/ppo_skrl_rollback_clean-baseline_m009_nurec_kl_dark_asphalt/20261215-102855/*/events.out.tfevents.*")))[-1])

    def _audit(fn: str) -> dict[str, float]:
        r = json.loads((ROOT / "logs" / fn).read_text(encoding="utf-8"))["results"][0]
        p1 = r["passes"]["pass1_v2i_server"]["records"]
        p3 = [x for x in r["passes"]["pass3_overtake_and_hill"]["records"] if x.get("kind") == "outer_hill"]
        return {
            "p1_avg": float(np.mean([x.get("progress_m", 0.0) for x in p1])), "p1_max": float(np.max([x.get("progress_m", 0.0) for x in p1])),
            "p3_avg": float(np.mean([x.get("progress_m", 0.0) for x in p3])), "p3_max": float(np.max([x.get("progress_m", 0.0) for x in p3])),
            "vram_gb": float(r["summary"]["peak_vram_mb"]) / 1000.0, "drift_mb": float(r["summary"]["vram_drift_mb"]),
        }

    return {
        "rew": read_tfevents_scalars(tb_path, "Reward / Total reward (mean)"),
        "len": read_tfevents_scalars(tb_path, "Episode / Total timesteps (mean)"),
        "kl": read_tfevents_scalars(tb_path, "Loss / KL anchor"),
        "zs_dark": _audit("m009_nurec_vs_usd_audit.json"),
        "zs_match": _audit("m009_nurec_usd_match_audit.json"),
        "kl_ft": _audit("m009_nurec_kl_finetuned_audit.json"),
    }


def _load_m010_probe_data() -> dict[str, Any]:
    rows = json.loads((ROOT / "logs" / "m010_indoor_probe_comparison.json").read_text(encoding="utf-8"))
    usd = next(r for r in rows if "m008_marl" in r["path"])

    def _series(tag: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        pts = sorted(
            (int(Path(r["checkpoint"]).stem.split("_")[1]) // 1000, float(r["delta_depth_throt"]), float(r["delta_turn_steer"]))
            for r in rows if tag in r["path"]
        )
        arr = np.array(pts, dtype=float)
        return arr[:, 0], arr[:, 1], arr[:, 2]

    return {"usd": usd, "unanch": _series("indoor_sim2real"), "kl_hf": _series("high_fidelity_marl")}


def plot_fig2_updated(metrics: dict[str, Any], s3: dict[str, dict[str, Any]], out_dir: Path) -> None:
    """5-stage visual milestone ladder spanning M005 -> M010."""
    fig, ax = plt.subplots(figsize=(14.4, 6.2))
    ax.set(xlim=(0, 100), ylim=(0, 62))
    ax.axis("off")
    _txt(ax, 50, 59.0, "Capability Progression: Single-Car Vision to Hardened 3-Car Fleet", 15.0, bold=True)
    _txt(ax, 50, 55.6, "Every stage gated by automated headless physics & CPU equivariance audits on 1× RTX 3060 (12 GB)", 10.0, PAL["muted"])
    c1375, c1275 = s3["agent_1375000.pt"], s3["agent_1275000.pt"]
    stages = [
        ("M005 • Vision", "33 Laps", "Zero-Reset RGB", PAL["indigo"], PAL["bg_indigo"], 9.5,
         ["• 5/5 sectors (100%)", "• 180k continuous steps", "• 0.000 L/R mirror err", "• Zero GPS / map coords"]),
        ("M006 • Routing", "24 Routes", "3-Loop Signals", PAL["blue"], PAL["bg_blue"], 13.0,
         ["• L / S / R turn tokens", "• Visual stop-bar dwell", "• Dual-junction V2I", "• 75% initial 3D hills"]),
        ("M007 • Depth", "0/72 Crashes", "32-Bin Scan", PAL["amber"], PAL["bg_orange"], 16.5,
         ["• 100% car-following", "• 95.8% ±26.7° hills", "• 5.72 GB peak VRAM", "• ROS 2 sensor bridge"]),
        ("M008 • MARL S3", f"{c1375['v2i_pct']:.0f}% V2I", "3-Car Fleet (0 OBB)", PAL["green"], PAL["bg_teal"], 20.0,
         [f"• {c1375['v2i_n'][0]}/{c1375['v2i_n'][1]} V2I 4-way", f"• {c1275['vis_pct']:.1f}% vision-only", f"• {c1375['hills_n'][0]}/{c1375['hills_n'][1]} 3D hills", "• 48 cams / 6.7 GB VRAM"]),
        ("M009–M010", "0% Collapse", "3DGS + Jetson", PAL["teal"], "#ECFEFF", 23.5,
         ["• 7.5× NuRec 3DGS RL", "• Slots 7 & 10 = 0.00", "• 44.8 MB Jetson ONNX", "• 0.0 parity / 0.0 leak"]),
    ]
    w, h, xs = 17.6, 28.5, [1.8, 21.5, 41.2, 60.9, 80.6]
    for idx, (x, (hdr, hero, sub, col, bg, y0, bullets)) in enumerate(zip(xs, stages)):
        _card(ax, x, y0, w, h, bg, col, lw=2.0, rad=1.2, z=2)
        _card(ax, x + 0.7, y0 + h - 4.1, w - 1.4, 3.0, col, col, lw=0.4, rad=0.7, z=3)
        _txt(ax, x + w / 2, y0 + h - 2.6, hdr, 8.6, "#FFFFFF", bold=True)
        _card(ax, x + 0.7, y0 + h - 11.4, w - 1.4, 6.0, "#FFFFFF", col, lw=1.1, rad=0.8, z=3)
        _txt(ax, x + w / 2, y0 + h - 7.4, hero, 11.4, col, bold=True)
        _txt(ax, x + w / 2, y0 + h - 9.9, sub, 7.9, PAL["muted"])
        for bi, line in enumerate(bullets):
            _txt(ax, x + 0.9, y0 + 13.0 - bi * 3.15, line, 8.2, ha="left")
        if idx < len(stages) - 1:
            ax.add_patch(patches.FancyArrowPatch((x + w + 0.35, y0 + h * 0.54), (xs[idx + 1] - 0.35, stages[idx + 1][5] + h * 0.44),
                                                 arrowstyle="-|>", mutation_scale=13, lw=2.0, color=PAL["muted"], zorder=5))
    _card(ax, 1.8, 1.8, 96.4, 4.8, PAL["bg_slate"], PAL["border"], lw=1.2, rad=0.8, z=2)
    _txt(ax, 50.0, 4.2, "1× RTX 3060 (12 GB)   •   48 Parallel Cameras   •   0.000 Mirror Error Across All Stages   •   156/156 CPU Tests Passing", 9.3, bold=True)
    _save(fig, out_dir, "fig2_milestone_progression")


def plot_fig3_updated(metrics: dict[str, Any], out_dir: Path) -> None:
    """Updated learning curves adding live M010 High-Fidelity KL-anchored MARL."""
    fig = plt.figure(figsize=(14.2, 6.0))
    outer = gridspec.GridSpec(1, 2, width_ratios=[1.35, 1.0], wspace=0.24)
    ax_l = fig.add_subplot(outer[0])
    rgs = gridspec.GridSpecFromSubplotSpec(2, 1, subplot_spec=outer[1], height_ratios=[1.2, 1.0], hspace=0.50)
    ax_rt, ax_rb = fig.add_subplot(rgs[0]), fig.add_subplot(rgs[1])

    _style_ax(ax_l)
    ax_l.axhline(9000, color=PAL["ink"], linestyle=":", linewidth=1.2, alpha=0.75)
    _txt(ax_l, 392, 9160, "Episode Horizon Cap (9,000 steps = 3 min)", 8.4, PAL["muted"], bold=True, ha="right", va="bottom")

    hf_hits = sorted(glob.glob(str(ROOT / "logs/ppo_skrl_rollback_clean-baseline_m010_high_fidelity_marl/20261216-141605/*/events.out.tfevents.*")))
    hf_xy = read_tfevents_scalars(Path(hf_hits[-1]), "Episode / Total timesteps (mean)") if hf_hits else (np.empty(0), np.empty(0))

    series = [
        ("M007 Dynamic Traffic (Single Ego + Traffic)", metrics["tb"]["m007"], PAL["amber"], 12000, "-"),
        ("M008 Stage 1: 24×2 V2I Fleet (2 Live Cars)", metrics["tb"]["m008_s1"], PAL["green"], 12000, "-"),
        ("M008 Stage 2: 16×3 Mixed V2I + Vision-Only", metrics["tb"]["m008_s2"], PAL["blue"], 10000, "-"),
        ("M010 High-Fidelity: 16×3 Stage 3 + Indoor DR (Live)", hf_xy, PAL["indigo"], 10000, "-"),
    ]
    for label, (xs, ys), col, bw, ls in series:
        bx, med, q25, q75 = smooth_binned(xs, ys, bw)
        if bx.size:
            ax_l.fill_between(bx / 1000.0, q25, q75, color=col, alpha=0.13, linewidth=0)
            ax_l.plot(bx / 1000.0, med, color=col, linewidth=2.3, linestyle=ls, label=label)
    if hf_xy[0].size:
        bx, med, _, _ = smooth_binned(*hf_xy, 10000)
        if bx.size:
            ax_l.scatter([bx[-1] / 1000.0], [med[-1]], color=PAL["indigo"], edgecolor="#FFFFFF", s=65, zorder=6, linewidth=1.4)
            ax_l.annotate(
                f"Live ({hf_xy[0].max() / 1000:.0f}k / 8M)\nRTX 8 spp + KL Anchor",
                xy=(bx[-1] / 1000.0, med[-1]),
                xytext=(248, 1250),
                fontsize=8.3,
                fontweight="bold",
                color="#3730A3",
                bbox=dict(boxstyle="round,pad=0.3", facecolor=PAL["bg_indigo"], edgecolor=PAL["indigo"], lw=1.0),
                arrowprops=dict(arrowstyle="->", color=PAL["indigo"], lw=1.3),
            )
    ax_l.set(xlabel="Training Steps (thousands)", ylabel="Mean Episode Length (steps)", xlim=(0, 398), ylim=(0, 11900))
    ax_l.set_title("Multi-Agent Fleet Survival Across Training Regimes", fontsize=11.8, fontweight="bold", color=PAL["ink"], pad=10)
    ax_l.legend(loc="upper center", ncol=2, frameon=True, facecolor="#FFFFFF", edgecolor=PAL["border"], fontsize=7.6)

    _style_ax(ax_rt)
    m5x, m5y = metrics["tb"]["m005"]
    if m5x.size:
        edges = np.arange(0.0, 945000.0, 35000.0)
        pts = [
            (0.5 * (lo + hi) / 1000.0, float(m5y[(m5x >= lo) & (m5x < hi)].max()) / (180213.0 / 33.0))
            for lo, hi in zip(edges[:-1], edges[1:])
            if np.any((m5x >= lo) & (m5x < hi))
        ]
        xs5, laps5 = np.array([p[0] for p in pts]), np.maximum.accumulate([p[1] for p in pts])
        ax_rt.fill_between(xs5, 0, laps5, color=PAL["indigo"], alpha=0.12, linewidth=0)
        ax_rt.plot(xs5, laps5, color=PAL["indigo"], linewidth=2.4)
        ax_rt.scatter([xs5[-1]], [laps5[-1]], color=PAL["indigo"], edgecolor="#FFFFFF", s=62, zorder=6, linewidth=1.4)
        ax_rt.annotate(
            "33.0 consecutive laps\n(180k steps, zero resets)",
            xy=(xs5[-1], laps5[-1]),
            xytext=(165, 28.5),
            fontsize=8.5,
            fontweight="bold",
            color="#3730A3",
            bbox=dict(boxstyle="round,pad=0.3", facecolor=PAL["bg_indigo"], edgecolor=PAL["indigo"], lw=0.9),
            arrowprops=dict(arrowstyle="->", color=PAL["indigo"], lw=1.3),
        )
    ax_rt.set(xlabel="Training Steps (thousands)", ylabel="Zero-Reset Laps", xlim=(0, 965), ylim=(0, 39))
    ax_rt.set_title("Single-Car Vision Foundation (M005 Endurance)", fontsize=11.0, fontweight="bold", color=PAL["ink"], pad=8)

    _style_ax(ax_rb)
    leg, eq = metrics["legacy_bias"], metrics["equiv_err"]
    n_leg, n_eq = len(leg), len(eq)
    ax_rb.fill_between(np.arange(1, n_leg + 1), 0, leg, color=PAL["red"], alpha=0.18)
    ax_rb.plot(np.arange(1, n_leg + 1), leg, color=PAL["red"], linewidth=1.6)
    ax_rb.axvline(n_leg + 0.5, color=PAL["ink"], linestyle="--", linewidth=1.1)
    ax_rb.plot(np.arange(n_leg + 1, n_leg + n_eq + 1), eq, color=PAL["green"], linewidth=2.8)
    _txt(ax_rb, max(1, n_leg // 2), 0.292, f"Legacy ({n_leg})\nLeft-Drift", 7.9, PAL["red"], bold=True, va="top")
    _txt(
        ax_rb,
        n_leg + 12,
        0.165,
        f"Exact 0.000 L/R error on all {n_eq}+\nequivariant checkpoints (M005→M010)",
        8.2,
        "#065F46",
        bold=True,
        ha="left",
        bbox=dict(boxstyle="round,pad=0.35", facecolor=PAL["bg_teal"], edgecolor=PAL["green"], lw=1.0),
    )
    ax_rb.set(xlabel="Chronological Checkpoint Index", ylabel="L/R Steer Bias / Err", xlim=(1, n_leg + n_eq), ylim=(-0.02, 0.31))
    ax_rb.set_title(f"Mirror Symmetry Guarantee ({metrics['n_probes']} Probed Checkpoints)", fontsize=11.0, fontweight="bold", color=PAL["ink"], pad=8)

    fig.suptitle("Training Progression & Symmetry Guarantees Across Milestones", fontsize=14.6, fontweight="bold", color=PAL["ink"], y=1.01)
    _save(fig, out_dir, "fig3_training_curves")


def plot_fig4_compact(metrics: dict[str, Any], out_dir: Path) -> None:
    """Vertical 2-panel safety + 3D terrain figure designed for video+graph split slide."""
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6.3, 6.2), gridspec_kw={"hspace": 0.48})
    _style_ax(ax1)
    ks, x = [100, 275, 375], np.arange(3)
    rates = [metrics["m007_by_k"][k]["idm_pct"] for k in ks]
    obbs = [metrics["m007_by_k"][k]["obb"] for k in ks]
    ns = [metrics["m007_by_k"][k]["idm_n"] for k in ks]
    for b, r, (p, t) in zip(ax1.bar(x, rates, width=0.45, color=["#60A5FA", "#2563EB", PAL["teal"]], edgecolor="#FFFFFF", lw=1.1, zorder=3, label="Pass Rate (%)"), rates, ns):
        _txt(ax1, b.get_x() + b.get_width() / 2, r + 3.0, f"{r:.0f}% ({p}/{t})", 8.6, bold=True, va="bottom")
    ax1.set_xticks(x, ["100k", "275k", "375k"], fontsize=9.2, fontweight="bold")
    ax1.set(ylabel="Pass Rate (%)", ylim=(0, 126))
    ax1.set_title("Dynamic Car-Following & Collisions (M007)", fontsize=10.8, fontweight="bold", color=PAL["ink"], pad=8)

    ax1_r = ax1.twinx()
    ax1_r.spines["top"].set_visible(False)
    ax1_r.spines["right"].set_color(PAL["red"])
    ax1_r.plot(x, obbs, color=PAL["red"], marker="o", markersize=7.5, lw=2.3, zorder=5, label="Collisions")
    for xi, c, (dx, dy) in zip(x, obbs, [(0.08, 0.7), (0.28, 0.5), (0.0, 0.95)]):
        _txt(ax1_r, xi + dx, c + dy, f"{c} crashes" if c else "0 crashes", 8.2, PAL["red"], bold=True, va="bottom", z=6,
             bbox=dict(boxstyle="round,pad=0.2", facecolor="#FFFFFF", edgecolor=PAL["red"], lw=0.9))
    ax1_r.set(ylabel="Collisions", ylim=(-0.7, 11.8))
    ax1_r.tick_params(axis="y", colors=PAL["red"])

    _style_ax(ax2)
    m7_h = metrics["m007_by_k"][375]
    h_vals = [75.0, m7_h["hill_pct"], 100.0]
    h_lbl = ["9/12 seg", f"{m7_h['hill_n'][0]}/{m7_h['hill_n'][1]}", "48/48 M008\n24/24 S3"]
    for b, v, lbl in zip(ax2.bar(x, h_vals, width=0.45, color=[PAL["indigo"], PAL["amber"], PAL["green"]], edgecolor="#FFFFFF", lw=1.1, zorder=3), h_vals, h_lbl):
        _txt(ax2, b.get_x() + b.get_width() / 2, v + 2.8, f"{v:.1f}%\n{lbl}", 8.3, bold=True, va="bottom", linespacing=1.15)
    ax2.set_xticks(x, ["M006 RGB", "M007 Depth", "M008 3-Car MARL"], fontsize=9.0, fontweight="bold")
    ax2.set(ylabel="3D Hill Pass (%)", ylim=(0, 134))
    ax2.set_title("Steep ±26.7° 3D Hill Traversal (2.5 m Climb, 0 False Stops)", fontsize=10.8, fontweight="bold", color=PAL["ink"], pad=8)
    _save(fig, out_dir, "fig4_safety_compact")


def plot_fig5_updated(metrics: dict[str, Any], s3: dict[str, dict[str, Any]], out_dir: Path) -> None:
    """Updated V2I vs Vision-Only chart incorporating Stage 3 Odd-Parity Breakthrough (compact + full)."""
    s1 = metrics["s1"]
    c1275, c1375 = s3["agent_1275000.pt"], s3["agent_1375000.pt"]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6.5, 6.2), gridspec_kw={"height_ratios": [1.15, 1.0], "hspace": 0.48})
    _style_ax(ax1)
    cats = ["3D Hills", "V2I 4-Way\n(0 OBB)", "Vision-Only\n(No Signals)"]
    x = np.arange(3)
    w = 0.25
    v_s1 = [s1["hills_pct"], s1["v2i_4way_pct"], s1["visual_pct"]]
    v_1275 = [c1275["hills_pct"], c1275["v2i_pct"], c1275["vis_pct"]]
    v_1375 = [c1375["hills_pct"], c1375["v2i_pct"], c1375["vis_pct"]]

    b1 = ax1.bar(x - w, v_s1, width=w, color="#94A3B8", edgecolor="#FFFFFF", lw=1.0, zorder=3, label="Stage 1 (375k)")
    b2 = ax1.bar(x, v_1275, width=w, color=PAL["blue"], edgecolor="#FFFFFF", lw=1.0, zorder=3, label="Stage 3 Vision (1275k)")
    b3 = ax1.bar(x + w, v_1375, width=w, color=PAL["teal"], edgecolor="#FFFFFF", lw=1.0, zorder=3, label="Stage 3 V2I (1375k)")
    for grp, vals, col in ((b1, v_s1, PAL["muted"]), (b2, v_1275, PAL["navy"]), (b3, v_1375, "#0F766E")):
        for b, v in zip(grp, vals):
            _txt(ax1, b.get_x() + b.get_width() / 2, v + 2.2, f"{v:.0f}%", 8.0, col, bold=True, va="bottom")
    ax1.set_xticks(x, cats, fontsize=9.0, fontweight="bold")
    ax1.set(ylabel="Pass Rate (%)", ylim=(0, 128))
    ax1.legend(loc="upper right", ncol=1, frameon=True, facecolor="#FFFFFF", edgecolor=PAL["border"], fontsize=7.6)
    ax1.set_title("16×3 Calibrated Bake-Off: Stage 1 → Stage 3 Breakthrough", fontsize=10.6, fontweight="bold", color=PAL["ink"], pad=8)

    _style_ax(ax2)
    ck_order = ["agent_700000.pt", "agent_1000000.pt", "agent_1175000.pt", "agent_1250000.pt", "agent_1275000.pt", "agent_1375000.pt"]
    ks = [int(c.split("_")[1].split(".")[0]) // 1000 for c in ck_order]
    vis_r = [s3[c]["vis_pct"] for c in ck_order]
    v2i_r = [s3[c]["v2i_pct"] for c in ck_order]
    xi = np.arange(len(ks))
    ax2.plot(xi, v2i_r, color=PAL["teal"], marker="s", markersize=6.5, lw=2.2, label="V2I 4-Way % (0 OBB)")
    ax2.plot(xi, vis_r, color=PAL["blue"], marker="o", markersize=6.5, lw=2.2, label="Vision-Only 4-Way %")
    ax2.fill_between(xi, 0, vis_r, color=PAL["blue"], alpha=0.10)
    ax2.annotate("100% (48/48)\n0 OBB", xy=(5, 100.0), xytext=(3.65, 103.0), fontsize=7.9, fontweight="bold", color="#0F766E",
                 bbox=dict(boxstyle="round,pad=0.22", facecolor=PAL["bg_teal"], edgecolor=PAL["teal"], lw=0.9),
                 arrowprops=dict(arrowstyle="->", color=PAL["teal"], lw=1.1))
    ax2.annotate("45.8% (22/48)\n6 OBB (2× S1)", xy=(4, 45.8), xytext=(1.55, 53.0), fontsize=7.9, fontweight="bold", color=PAL["navy"],
                 bbox=dict(boxstyle="round,pad=0.22", facecolor=PAL["bg_blue"], edgecolor=PAL["blue"], lw=0.9),
                 arrowprops=dict(arrowstyle="->", color=PAL["blue"], lw=1.1))
    ax2.set_xticks(xi, [f"{k}k" for k in ks], fontsize=8.8, fontweight="bold")
    ax2.set(xlabel="Stage 3 Checkpoint", ylabel="Pass Rate (%)", ylim=(0, 122))
    ax2.legend(loc="lower right", frameon=True, facecolor="#FFFFFF", edgecolor=PAL["border"], fontsize=7.6)
    ax2.set_title("Stage 3 Odd-Parity Scaling Across Training Checkpoints", fontsize=10.6, fontweight="bold", color=PAL["ink"], pad=8)
    _save(fig, out_dir, "fig5_v2i_vs_vision_only")


def plot_fig6_nurec(nurec: dict[str, Any], out_dir: Path) -> None:
    """M009 Native RTX NuRec 3DGS KL-Anchored Adaptation & Zero-Shot vs Fine-Tuned Audit."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.8, 5.4), gridspec_kw={"width_ratios": [1.22, 1.0], "wspace": 0.34})
    _style_ax(ax1)
    rx, ry = nurec["rew"]
    lx, ly = nurec["len"]
    kx, ky = nurec["kl"]
    ax1.fill_between(rx / 1000.0, 0, ry, color=PAL["teal"], alpha=0.12)
    ax1.plot(rx / 1000.0, ry, color=PAL["teal"], lw=2.5, label="Mean Episode Reward (116 → 867)")
    ax1.scatter([rx[0] / 1000.0, rx[-1] / 1000.0], [ry[0], ry[-1]], color=PAL["teal"], edgecolor="#FFFFFF", s=60, zorder=6, lw=1.4)
    ax1.set(xlabel="NuRec 3DGS Training Steps (thousands)", ylabel="Mean Episode Reward", xlim=(0, 6.65), ylim=(0, 1180))
    ax1.set_title("KL-Anchored RL Inside Native RTX 3DGS (48 Live Cams)", fontsize=11.6, fontweight="bold", color=PAL["ink"], pad=10)

    ax1_r = ax1.twinx()
    ax1_r.spines["top"].set_visible(False)
    ax1_r.spines["right"].set_color(PAL["indigo"])
    ax1_r.plot(lx / 1000.0, ly, color=PAL["indigo"], lw=2.0, linestyle="--", label="Mean Episode Length (167 → 400)")
    ax1_r.set(ylabel="Mean Episode Length (steps)", ylim=(0, 590))
    ax1_r.tick_params(axis="y", colors=PAL["indigo"])
    ax1_r.annotate(
        "7.5× Reward Jump\nin 36.5 min (6.4k steps)",
        xy=(rx[-1] / 1000.0, ry[-1] * 0.5),
        xytext=(3.2, 505),
        fontsize=8.6,
        fontweight="bold",
        color="#0F766E",
        zorder=10,
        bbox=dict(boxstyle="round,pad=0.32", facecolor=PAL["bg_teal"], edgecolor=PAL["teal"], lw=1.0),
        arrowprops=dict(arrowstyle="->", color=PAL["teal"], lw=1.3),
    )
    h1, l1 = ax1.get_legend_handles_labels()
    h2, l2 = ax1_r.get_legend_handles_labels()
    ax1.legend(h1 + h2, l1 + l2, loc="upper left", frameon=True, facecolor="#FFFFFF", edgecolor=PAL["border"], fontsize=8.2)
    ax1.text(
        0.97, 0.05,
        f"KL Anchor Loss: {ky[0]:.4f} → {ky[-1]:.4f}  •  Mirror Err: 0.000",
        transform=ax1.transAxes, ha="right", va="bottom", fontsize=8.1, fontweight="bold", color=PAL["navy"],
        bbox=dict(boxstyle="round,pad=0.28", facecolor=PAL["bg_blue"], edgecolor=PAL["blue"], lw=0.9),
    )

    _style_ax(ax2)
    cats = ["P1 Junction\nMax Dist (m)", "P3 3D Hill\nAvg Dist (m)", "P3 3D Hill\nMax Dist (m)"]
    x = np.arange(3)
    w = 0.27
    v_d = [nurec["zs_dark"]["p1_max"], nurec["zs_dark"]["p3_avg"], nurec["zs_dark"]["p3_max"]]
    v_m = [nurec["zs_match"]["p1_max"], nurec["zs_match"]["p3_avg"], nurec["zs_match"]["p3_max"]]
    v_k = [nurec["kl_ft"]["p1_max"], nurec["kl_ft"]["p3_avg"], nurec["kl_ft"]["p3_max"]]
    b1 = ax2.bar(x - w, v_d, width=w, color="#94A3B8", edgecolor="#FFFFFF", lw=1.0, zorder=3, label="Zero-Shot Dark 3DGS")
    b2 = ax2.bar(x, v_m, width=w, color=PAL["amber"], edgecolor="#FFFFFF", lw=1.0, zorder=3, label="Zero-Shot USD-Match")
    b3 = ax2.bar(x + w, v_k, width=w, color=PAL["teal"], edgecolor="#FFFFFF", lw=1.0, zorder=3, label="KL-Anchored RL (6.4k)")
    for grp, vals, col in ((b1, v_d, PAL["muted"]), (b2, v_m, "#B45309"), (b3, v_k, "#0F766E")):
        for b, v in zip(grp, vals):
            _txt(ax2, b.get_x() + b.get_width() / 2, v + 0.14, f"{v:.2f}", 7.8, col, bold=True, va="bottom")
    ax2.annotate("+167% (2.7×)", xy=(0 + w, v_k[0] + 0.56), ha="center", fontsize=8.1, fontweight="bold", color="#0F766E")
    ax2.annotate("+71%", xy=(1 + w, v_k[1] + 0.56), ha="center", fontsize=8.1, fontweight="bold", color="#0F766E")
    ax2.annotate("+58%", xy=(2 + w, v_k[2] + 0.56), ha="center", fontsize=8.1, fontweight="bold", color="#0F766E")
    ax2.set_xticks(x, cats, fontsize=9.2, fontweight="bold")
    ax2.set(ylabel="Closed-Loop Progress in 3DGS (m)", ylim=(0, 7.6))
    ax2.legend(loc="upper right", frameon=True, facecolor="#FFFFFF", edgecolor=PAL["border"], fontsize=7.9)
    ax2.set_title("Zero-Shot USD→3DGS vs. KL-Anchored Adaptation", fontsize=11.6, fontweight="bold", color=PAL["ink"], pad=10)
    ax2.text(
        0.02, 0.96,
        f"Native libnrend.so\n{nurec['kl_ft']['vram_gb']:.2f} GB (+{nurec['kl_ft']['drift_mb']:.0f} MB)",
        transform=ax2.transAxes, ha="left", va="top", fontsize=7.9, fontweight="bold", color="#065F46",
        bbox=dict(boxstyle="round,pad=0.3", facecolor=PAL["bg_teal"], edgecolor=PAL["teal"], lw=0.9),
    )

    fig.suptitle("Milestone M009: NVIDIA Omniverse NuRec 3DGS Track Twin & KL-Anchored RL", fontsize=14.4, fontweight="bold", color=PAL["ink"], y=1.02)
    _save(fig, out_dir, "fig6_nurec_adaptation")


def plot_fig7_indoor(m10: dict[str, Any], out_dir: Path) -> None:
    """M010 Indoor Sim-to-Real Hardening & KL-Anchor Anti-Drift Proof (compact for video+graph split)."""
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6.8, 6.2), gridspec_kw={"height_ratios": [1.22, 1.0], "hspace": 0.50})
    _style_ax(ax1)
    ux, ud, _ = m10["unanch"]
    kx, kd, _ = m10["kl_hf"]

    ax1.axhspan(-1.82, -0.90, color=PAL["bg_teal"], alpha=0.75, zorder=1)
    ax1.axhline(-0.90, color=PAL["teal"], linestyle=":", lw=1.2, zorder=2)
    _txt(ax1, 20, -0.95, "Strong Depth-Braking Zone (< -0.90)", 7.7, "#0F766E", bold=True, ha="left", va="top")

    ax1.plot(ux, ud, color=PAL["red"], marker="x", markersize=6.5, lw=2.1, linestyle="--", label="Unanchored Indoor DR (kl = 0.0)")
    ax1.plot(kx, kd, color=PAL["teal"], marker="o", markersize=6.0, lw=2.4, label="KL-Anchored --high_fidelity (kl = 0.015)")

    ax1.annotate("Depth Braking Erodes\n(-0.105 at 225k)", xy=(ux[-1], ud[-1]), xytext=(142, -0.52),
                 fontsize=8.0, fontweight="bold", color=PAL["red"],
                 bbox=dict(boxstyle="round,pad=0.25", facecolor=PAL["bg_red"], edgecolor=PAL["red"], lw=0.9),
                 arrowprops=dict(arrowstyle="->", color=PAL["red"], lw=1.2))
    ax1.annotate(f"Held Strong ({kd[-1]:+.2f})\nthrough {int(kx[-1])}k live", xy=(kx[-1], kd[-1]), xytext=(166, -1.72),
                 fontsize=8.0, fontweight="bold", color="#0F766E",
                 bbox=dict(boxstyle="round,pad=0.25", facecolor=PAL["bg_teal"], edgecolor=PAL["teal"], lw=0.9),
                 arrowprops=dict(arrowstyle="->", color=PAL["teal"], lw=1.2))
    ax1.set(xlabel="Indoor MARL Training Steps (thousands)", ylabel="Depth Brake ΔThrottle", xlim=(15, 265), ylim=(-1.82, 0.34))
    ax1.legend(loc="upper left", frameon=True, facecolor="#FFFFFF", edgecolor=PAL["border"], fontsize=7.8)
    ax1.set_title("KL Anchor Prevents Long-Horizon Depth-Braking Drift", fontsize=10.8, fontweight="bold", color=PAL["ink"], pad=8)

    _style_ax(ax2)
    cats = ["Indoor Ceiling\nCollapse (%)", "Map Telemetry\nL2 (s7+s10)", "Turn Command\nSpan (×100)"]
    x = np.arange(3)
    w = 0.34
    usd_s7_s10 = float(m10["usd"]["slot_7_l2"]) + float(m10["usd"]["slot_10_l2"])
    usd_dturn = float(m10["usd"]["delta_turn_steer"]) * 100.0
    kl_dturn = float(m10["kl_hf"][2][-1]) * 100.0
    v_before = [56.2, usd_s7_s10, usd_dturn]
    v_after = [0.0, 0.0, kl_dturn]
    b1 = ax2.bar(x - w / 2, v_before, width=w, color=PAL["red"], alpha=0.82, edgecolor="#FFFFFF", lw=1.0, zorder=3, label="USD Champion (1375k)")
    b2 = ax2.bar(x + w / 2, v_after, width=w, color=PAL["teal"], edgecolor="#FFFFFF", lw=1.0, zorder=3, label="M010 KL-HiFid (250k)")
    lbl_b = ["56.2%", f"{usd_s7_s10:.1f}", f"+{usd_dturn/100:.2f}"]
    lbl_a = ["0.0%", "0.00", f"+{kl_dturn/100:.2f} (2×)"]
    for b, v, s in zip(b1, v_before, lbl_b):
        _txt(ax2, b.get_x() + b.get_width() / 2, v + 1.8, s, 8.2, PAL["red"], bold=True, va="bottom")
    for b, v, s in zip(b2, v_after, lbl_a):
        _txt(ax2, b.get_x() + b.get_width() / 2, v + 1.8, s, 8.2, "#0F766E", bold=True, va="bottom")
    ax2.set_xticks(x, cats, fontsize=8.8, fontweight="bold")
    ax2.set(ylabel="Metric Value", ylim=(0, 69))
    ax2.legend(loc="upper right", frameon=True, facecolor="#FFFFFF", edgecolor=PAL["border"], fontsize=7.8)
    ax2.set_title("Indoor Sim-to-Real Hardening: Before vs. After (CPU Audit)", fontsize=10.8, fontweight="bold", color=PAL["ink"], pad=8)
    _save(fig, out_dir, "fig7_indoor_hardening")


def plot_fig8_deployment(out_dir: Path) -> None:
    """Visual Deployment & Hardware Closure Pipeline Diagram for Final Slide."""
    meta = json.loads((ROOT / "logs/deploy/arcpro_m010_agent_150k.meta.json").read_text(encoding="utf-8"))
    onnx_mb = float(meta["onnx_bytes"]) / 1e6

    fig, ax = plt.subplots(figsize=(6.8, 5.8))
    ax.set(xlim=(0, 100), ylim=(0, 86))
    ax.axis("off")
    _txt(ax, 50, 82.8, "Deployment & Hardware Closure Pipeline", 12.6, bold=True)

    rows = [
        (62, PAL["teal"], PAL["bg_teal"], "VERIFIED", "1. Jetson Orin ONNX + ROS 2 Stack",
         f"{onnx_mb:.1f} MB opset-{meta['opset_version']}  •  0.0 parity / 0.0 mirror / 0.0 leak\ntrtexec --fp16  →  50 Hz AckermannDriveStamped + E-Stop"),
        (42, PAL["blue"], PAL["bg_blue"], "LIVE NOW", "2. Month-Scale --high_fidelity MARL Bake",
         "16×3 Stage 3 (270k+ / 8M steps)  •  5.8 GB VRAM\nRTX 8 spp + PhysX 24/8 + KL Anchor (0.015) + Indoor DR"),
        (22, PAL["indigo"], PAL["bg_indigo"], "READY", "3. Custom Filmed Indoor 3DGS Twin (M009)",
         "Car-height video → COLMAP / 3DGRUT → --mode auto_level\nSH-3 specular .usdz on flat Z=0 proxy + KL-RL fine-tune"),
        (2, PAL["orange"], PAL["bg_orange"], "READY", "4. Cosmos-Transfer2.5 Distillation (96 GB GPU)",
         "10 m depth-clipped MP4s → ~65 GB VRAM relighting\nOffline equivariant Spatial Softmax keypoint distillation"),
    ]
    for idx, (y0, col, bg, pill, title, body) in enumerate(rows):
        _card(ax, 2.0, y0, 96.0, 15.6, bg, col, lw=1.8, rad=1.4, z=2)
        _card(ax, 76.5, y0 + 10.6, 19.5, 3.6, col, col, lw=0.4, rad=0.9, z=3)
        _txt(ax, 86.25, y0 + 12.4, pill, 7.6, "#FFFFFF", bold=True)
        _txt(ax, 5.0, y0 + 12.2, title, 9.8, col, bold=True, ha="left")
        _txt(ax, 5.0, y0 + 5.2, body, 8.3, PAL["ink"], ha="left", linespacing=1.32)
        if idx < len(rows) - 1:
            ax.add_patch(
                patches.FancyArrowPatch(
                    (50.0, y0 - 0.3), (50.0, y0 - 4.1),
                    arrowstyle="-|>", mutation_scale=12, lw=1.8, color=PAL["muted"], zorder=5,
                )
            )
    _save(fig, out_dir, "fig8_deployment_pipeline")


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate updated & M008-M010 presentation figures.")
    parser.add_argument("--out_dir", type=Path, default=ROOT / "presentation" / "figures")
    args = parser.parse_args()
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 10,
        "axes.edgecolor": PAL["border"],
        "axes.linewidth": 0.9,
        "axes.labelcolor": PAL["ink"],
        "xtick.color": PAL["muted"],
        "ytick.color": PAL["muted"],
        "figure.facecolor": "#FFFFFF",
        "axes.facecolor": "#FFFFFF",
        "savefig.facecolor": "#FFFFFF",
        "svg.fonttype": "none",
    })
    metrics = load_all_metrics()
    s3 = _load_stage3_bakeoff()
    nurec = _load_nurec_data()
    m10 = _load_m010_probe_data()

    plot_fig2_updated(metrics, s3, args.out_dir)
    plot_fig3_updated(metrics, args.out_dir)
    plot_fig4_compact(metrics, args.out_dir)
    plot_fig5_updated(metrics, s3, args.out_dir)
    plot_fig6_nurec(nurec, args.out_dir)
    plot_fig7_indoor(m10, args.out_dir)
    plot_fig8_deployment(args.out_dir)
    print(f"[M010Figures] Saved 7 updated/new PNG + SVG figures to {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
