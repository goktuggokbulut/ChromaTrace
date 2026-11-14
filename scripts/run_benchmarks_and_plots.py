#!/usr/bin/env python3
"""
ChromaTrace Benchmark Visualization & Comparison Panel Generator.
Reads CSV outputs from ChromaTrace's built-in benchmark suites and produces
publication-grade charts and zoomed visual comparison panels.
"""

import csv
import os
import subprocess
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image, ImageDraw, ImageFont

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESULTS_DIR = os.path.join(ROOT_DIR, "results")
BIN_PATH = os.path.join(ROOT_DIR, "build", "chromatrace")


def load_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def plot_aa_convergence():
    rows = load_csv(os.path.join(RESULTS_DIR, "aa_benchmark.csv"))
    samplers = ["uniform", "random", "stratified"]
    labels = {
        "uniform": "Uniform Grid",
        "random": "Random (5-seed avg)",
        "stratified": "Stratified Jittered (5-seed avg)",
    }
    colors = {
        "uniform": "#2b6cb0",
        "random": "#c53030",
        "stratified": "#2f855a",
    }
    markers = {"uniform": "s", "random": "^", "stratified": "o"}

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.5, 4.8), dpi=220)
    fig.patch.set_facecolor("white")

    for s in samplers:
        sub = [r for r in rows if r["sampler"] == s]
        spps = [int(r["spp"]) for r in sub]
        psnrs = [float(r["psnr_db"]) for r in sub]
        mses = [float(r["mse"]) for r in sub]

        ax1.plot(spps, psnrs, marker=markers[s], linewidth=2.4, markersize=7,
                 color=colors[s], label=labels[s])
        ax2.plot(spps, mses, marker=markers[s], linewidth=2.4, markersize=7,
                 color=colors[s], label=labels[s])

        for x, y in zip(spps, psnrs):
            dx, dy = 0, 7
            if s == "stratified":
                dy = -14 if x in (1, 4) else 8
                if x == 4:
                    dx = 16
            elif s == "random":
                dy = 7 if x == 1 else -13
            elif s == "uniform":
                dy = 8 if x in (1, 4) else -13
                if x == 4:
                    dx = -14
            ax1.annotate(f"{y:.1f}", (x, y), textcoords="offset points",
                         xytext=(dx, dy), ha="center", fontsize=8, color=colors[s])

    ax1.set_xscale("log", base=2)
    ax1.set_xticks([1, 4, 16, 64])
    ax1.set_xticklabels(["1", "4", "16", "64"])
    ax1.set_xlabel("Samples Per Pixel (SPP)", fontsize=11, fontweight="bold")
    ax1.set_ylabel("PSNR vs 1024-SPP Ground Truth (dB)", fontsize=11, fontweight="bold")
    ax1.set_title("Anti-Aliasing Reconstruction Quality (Higher is Better)", fontsize=11.5, fontweight="bold")
    ax1.grid(True, linestyle="--", alpha=0.35)
    ax1.legend(frameon=True, fontsize=9.5, loc="lower right")
    ax1.set_ylim(18.5, 49.5)

    ax2.set_xscale("log", base=2)
    ax2.set_yscale("log")
    ax2.set_xticks([1, 4, 16, 64])
    ax2.set_xticklabels(["1", "4", "16", "64"])
    ax2.set_xlabel("Samples Per Pixel (SPP)", fontsize=11, fontweight="bold")
    ax2.set_ylabel("Mean Squared Error (MSE, log scale)", fontsize=11, fontweight="bold")
    ax2.set_title("Error Convergence Rate (Lower is Better)", fontsize=11.5, fontweight="bold")
    ax2.grid(True, which="both", linestyle="--", alpha=0.3)
    ax2.legend(frameon=True, fontsize=9.5, loc="upper right")

    plt.tight_layout()
    out_path = os.path.join(RESULTS_DIR, "aa_convergence_chart.png")
    plt.savefig(out_path, dpi=220, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {out_path}")


def plot_bvh_speedup():
    rows = load_csv(os.path.join(RESULTS_DIR, "bvh_benchmark.csv"))
    tiers = sorted(list({int(r["tier"]) for r in rows}))
    tier_labels = []
    naive_ms, mid_ms, sah_ms = [], [], []
    mid_sp, sah_sp = [], []

    for t in tiers:
        sub = {r["mode"]: r for r in rows if int(r["tier"]) == t}
        tier_labels.append(sub["naive"]["label"])
        naive_ms.append(float(sub["naive"]["render_ms"]))
        mid_ms.append(float(sub["midpoint"]["render_ms"]))
        sah_ms.append(float(sub["sah"]["render_ms"]))
        mid_sp.append(float(sub["midpoint"]["speedup_vs_naive"]))
        sah_sp.append(float(sub["sah"]["speedup_vs_naive"]))

    x = np.arange(len(tiers))
    width = 0.26

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.2, 5.0), dpi=220)
    fig.patch.set_facecolor("white")

    b1 = ax1.bar(x - width, naive_ms, width, label="Naive Brute-Force O(N)", color="#c53030")
    b2 = ax1.bar(x, mid_ms, width, label="Midpoint BVH", color="#2b6cb0")
    b3 = ax1.bar(x + width, sah_ms, width, label="SAH Binned BVH (Stretch)", color="#2f855a")

    ax1.set_yscale("log")
    ax1.set_xticks(x)
    ax1.set_xticklabels(tier_labels, rotation=12, ha="right", fontsize=9.5)
    ax1.set_ylabel("Render Time at 800x600 (ms, log scale)", fontsize=10.5, fontweight="bold")
    ax1.set_title("BVH Render Time Across Mesh Complexity", fontsize=11.5, fontweight="bold")
    ax1.grid(True, axis="y", linestyle="--", alpha=0.35)
    ax1.legend(fontsize=9)

    for bars in (b1, b2, b3):
        for bar in bars:
            h = bar.get_height()
            txt = f"{h/1000:.1f}s" if h >= 1000 else f"{h:.0f}ms"
            ax1.annotate(txt, (bar.get_x() + bar.get_width() / 2, h),
                         textcoords="offset points", xytext=(0, 3),
                         ha="center", va="bottom", fontsize=7.5)

    w2 = 0.34
    s1 = ax2.bar(x - w2 / 2, mid_sp, w2, label="Midpoint BVH Speedup", color="#2b6cb0")
    s2 = ax2.bar(x + w2 / 2, sah_sp, w2, label="SAH Binned BVH Speedup", color="#2f855a")
    ax2.axhline(50.0, color="#d69e2e", linestyle="--", linewidth=1.8, label="Proposal Goal (50x)")

    ax2.set_xticks(x)
    ax2.set_xticklabels(tier_labels, rotation=12, ha="right", fontsize=9.5)
    ax2.set_ylabel("Speedup Over Naive Baseline (x)", fontsize=10.5, fontweight="bold")
    ax2.set_title("Quantifiable BVH Acceleration Speedup", fontsize=11.5, fontweight="bold")
    ax2.grid(True, axis="y", linestyle="--", alpha=0.35)
    ax2.legend(fontsize=9, loc="upper left")

    for bars in (s1, s2):
        for bar in bars:
            h = bar.get_height()
            ax2.annotate(f"{h:.0f}x", (bar.get_x() + bar.get_width() / 2, h),
                         textcoords="offset points", xytext=(0, 3),
                         ha="center", va="bottom", fontsize=8, fontweight="bold")

    plt.tight_layout()
    out_path = os.path.join(RESULTS_DIR, "bvh_speedup_chart.png")
    plt.savefig(out_path, dpi=220, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {out_path}")


def plot_thread_scaling():
    rows = load_csv(os.path.join(RESULTS_DIR, "thread_scaling.csv"))
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.5), dpi=220)
    fig.patch.set_facecolor("white")

    for spp, color, marker in [(1, "#2b6cb0", "s"), (16, "#2f855a", "o")]:
        sub = [r for r in rows if int(r["spp"]) == spp]
        threads = [int(r["threads"]) for r in sub]
        times_s = [float(r["render_ms"]) / 1000.0 for r in sub]
        speedups = [float(r["speedup"]) for r in sub]
        ax1.plot(threads, times_s, marker=marker, linewidth=2.3, color=color, label=f"{spp} SPP (800x600)")
        ax2.plot(threads, speedups, marker=marker, linewidth=2.3, color=color, label=f"{spp} SPP Measured")

    ax2.plot([1, 2, 4, 8], [1, 2, 4, 8], linestyle="--", color="#718096", linewidth=1.6, label="Ideal Linear Scaling")

    ax1.set_xticks([1, 2, 4, 8])
    ax1.set_xlabel("Worker Threads (std::thread)", fontsize=10.5, fontweight="bold")
    ax1.set_ylabel("Render Time (seconds)", fontsize=10.5, fontweight="bold")
    ax1.set_title("Multi-Threaded Render Time (Cornell Box + Bunny)", fontsize=11, fontweight="bold")
    ax1.grid(True, linestyle="--", alpha=0.35)
    ax1.legend(fontsize=9.5)

    ax2.set_xticks([1, 2, 4, 8])
    ax2.set_xlabel("Worker Threads (std::thread)", fontsize=10.5, fontweight="bold")
    ax2.set_ylabel("Parallel Speedup (x)", fontsize=10.5, fontweight="bold")
    ax2.set_title("CPU Parallel Scaling Efficiency", fontsize=11, fontweight="bold")
    ax2.grid(True, linestyle="--", alpha=0.35)
    ax2.legend(fontsize=9.5)

    plt.tight_layout()
    out_path = os.path.join(RESULTS_DIR, "thread_scaling_chart.png")
    plt.savefig(out_path, dpi=220, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {out_path}")


def build_aa_crop_panel():
    """Creates a zoomed 3x4 edge comparison grid across Uniform, Random and Stratified samplers."""
    samplers = [("uniform", "Uniform Grid"), ("random", "Random"), ("stratified", "Stratified Jittered")]
    spps = [1, 4, 16, 64]

    # Crop high-contrast diagonal edge and checkerboard region (120x90 crop zoomed cleanly)
    crop_box = (85, 85, 205, 175)

    fig, axes = plt.subplots(3, 4, figsize=(12.5, 8.2), dpi=200)
    fig.patch.set_facecolor("white")

    rows = load_csv(os.path.join(RESULTS_DIR, "aa_benchmark.csv"))
    psnr_map = {(r["sampler"], int(r["spp"])): float(r["psnr_db"]) for r in rows}

    for r_idx, (s_key, s_title) in enumerate(samplers):
        for c_idx, spp in enumerate(spps):
            img_path = os.path.join(RESULTS_DIR, f"aa_{s_key}_{spp}spp.png")
            im = Image.open(img_path).crop(crop_box)
            ax = axes[r_idx, c_idx]
            ax.imshow(im, interpolation="nearest")
            ax.set_xticks([])
            ax.set_yticks([])
            psnr_val = psnr_map.get((s_key, spp), 0.0)
            ax.set_title(f"{spp} SPP ({psnr_val:.2f} dB)", fontsize=9.5, fontweight="bold")
            if c_idx == 0:
                ax.set_ylabel(s_title, fontsize=10.5, fontweight="bold")

    fig.suptitle("Zoomed Edge Reconstruction Comparison (400x300 Deterministic AA Scene)", fontsize=13, fontweight="bold")
    plt.tight_layout()
    out_path = os.path.join(RESULTS_DIR, "aa_crop_comparison.png")
    plt.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {out_path}")


def build_dof_panel():
    p_pin = os.path.join(RESULTS_DIR, "optics_pinhole_no_dof.png")
    p_dof = os.path.join(RESULTS_DIR, "optics_dof_soft_shadows.png")
    if not (os.path.exists(p_pin) and os.path.exists(p_dof)):
        return

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.0, 4.4), dpi=200)
    fig.patch.set_facecolor("white")
    ax1.imshow(Image.open(p_pin))
    ax1.set_title("Pinhole Camera (Aperture = 0.0) + Area Light Soft Shadows", fontsize=10.5, fontweight="bold")
    ax1.axis("off")

    ax2.imshow(Image.open(p_dof))
    ax2.set_title("Thin-Lens Camera (Aperture = 0.28, Focused on Gold Center Sphere)", fontsize=10.5, fontweight="bold")
    ax2.axis("off")

    plt.tight_layout()
    out_path = os.path.join(RESULTS_DIR, "dof_comparison_panel.png")
    plt.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {out_path}")


if __name__ == "__main__":
    plot_aa_convergence()
    plot_bvh_speedup()
    plot_thread_scaling()
    build_aa_crop_panel()
    build_dof_panel()
