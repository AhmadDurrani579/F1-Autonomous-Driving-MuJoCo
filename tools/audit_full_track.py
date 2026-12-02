#!/usr/bin/env python3
"""Read-only full-lap waypoint curvature audit; no vehicle/control modifications."""
import argparse
import csv
import math
from pathlib import Path

import numpy as np


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def regions(mask, s, merge_gap=2.0):
    indices = np.flatnonzero(mask)
    if len(indices) == 0:
        return []
    groups = [[int(indices[0]), int(indices[0])]]
    for idx in indices[1:]:
        idx = int(idx)
        if s[idx] - s[groups[-1][1]] <= merge_gap + 1e-9:
            groups[-1][1] = idx
        else:
            groups.append([idx, idx])
    return groups


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--track", default="tracks/custom_waypoints_corner_v2.csv")
    parser.add_argument("--out", default="logs/full_track_audit")
    parser.add_argument("--kappa-threshold", type=float, default=0.07)
    parser.add_argument("--gradient-threshold", type=float, default=0.015)
    parser.add_argument("--lateral-accel", type=float, default=5.0)
    args = parser.parse_args()
    if args.kappa_threshold <= 0 or args.gradient_threshold <= 0 or args.lateral_accel <= 0:
        parser.error("Thresholds and lateral acceleration must be positive")
    with open(args.track, newline="") as file:
        rows = list(csv.DictReader(file))
    if len(rows) < 4:
        raise ValueError("Need at least 4 waypoints")
    x = np.array([float(r["x"]) for r in rows])
    y = np.array([float(r["y"]) for r in rows])
    heading = np.array([float(r["heading"]) for r in rows])
    s = np.array([float(r["s"]) for r in rows])
    if not all(np.isfinite(a).all() for a in (x, y, heading, s)) or not np.all(np.diff(s) > 0):
        raise ValueError("Non-finite data or non-monotonic s")
    if abs(s[0]) > 1e-6:
        raise ValueError("Expected s to start at zero")
    closing = math.hypot(x[-1] - x[0], y[-1] - y[0])
    length = s[-1] + closing
    ds_prev = np.r_[length - s[-1], np.diff(s)]
    ds_next = np.r_[np.diff(s), length - s[-1]]
    if np.min(ds_prev) <= 1e-8:
        raise ValueError("Invalid closing segment or waypoint spacing")

    # Same centered-heading-difference estimate used by MPC speed planning.
    curvature = wrap(np.roll(heading, -1) - np.roll(heading, 1)) / (ds_prev + ds_next)
    abs_k = np.abs(curvature)
    gradient = (np.roll(curvature, -1) - np.roll(curvature, 1)) / (ds_prev + ds_next)
    abs_g = np.abs(gradient)
    corner_speed = np.sqrt(args.lateral_accel / np.maximum(abs_k, 1e-9))

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    details = out / "curvature_all_points.csv"
    with details.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["s_m", "curvature_1pm", "abs_curvature_1pm", "curvature_gradient_1pm2", "speed_limit_mps_at_5mps2"])
        for vals in zip(s, curvature, abs_k, gradient, corner_speed):
            writer.writerow([f"{v:.8f}" for v in vals])

    masks = {
        "TIGHT": abs_k >= args.kappa_threshold,
        "RAPID_CHANGE": abs_g >= args.gradient_threshold,
    }
    hotspots = []
    for category, mask in masks.items():
        for i, j in regions(mask, s):
            section = slice(i, j + 1)
            peak_k_index = i + int(np.argmax(abs_k[section]))
            peak_g_index = i + int(np.argmax(abs_g[section]))
            hotspots.append((category, s[i], s[j], s[peak_k_index], abs_k[peak_k_index], abs_g[peak_g_index], float(np.min(corner_speed[section]))))
    summary = out / "hotspot_regions.csv"
    with summary.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["category", "start_s_m", "end_s_m", "peak_curvature_s_m", "peak_abs_curvature_1pm", "peak_abs_gradient_1pm2", "min_planned_corner_speed_mps"])
        writer.writerows(hotspots)

    print(f"Track: {args.track} | {len(s)} points | estimated length {length:.2f} m")
    print(f"Peak |curvature|: {abs_k.max():.5f} 1/m at s={s[abs_k.argmax()]:.2f} m")
    print(f"Peak |gradient|: {abs_g.max():.5f} 1/m² at s={s[abs_g.argmax()]:.2f} m")
    print(f"Thresholds: |k| >= {args.kappa_threshold}, |dk/ds| >= {args.gradient_threshold}")
    print("\nPotential hotspots (top 20 per category, ranked by severity):")
    for category in masks:
        subset = [h for h in hotspots if h[0] == category]
        subset.sort(key=lambda h: h[4] if category == "TIGHT" else h[5], reverse=True)
        print(f"\n{category}: {len(subset)} regions")
        for h in subset[:20]:
            print(f"  s={h[1]:7.2f}–{h[2]:7.2f} m | peak |k|={h[4]:.4f} at {h[3]:.2f} | peak |dk/ds|={h[5]:.4f} | v_curve≈{h[6]:.2f} m/s")
    print(f"\nSaved: {details} and {summary}")
    try:
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(2, 1, figsize=(14, 8), sharex=True)
        axes[0].plot(s, abs_k, linewidth=1)
        axes[0].axhline(args.kappa_threshold, linestyle="--", linewidth=1)
        axes[0].set_ylabel("|curvature| (1/m)")
        axes[1].plot(s, abs_g, linewidth=1)
        axes[1].axhline(args.gradient_threshold, linestyle="--", linewidth=1)
        axes[1].set_ylabel("|dκ/ds| (1/m²)")
        axes[1].set_xlabel("Track distance s (m)")
        fig.tight_layout()
        plot_path = out / "full_track_curvature.png"
        fig.savefig(plot_path, dpi=160)
        plt.close(fig)
        print(f"Saved graph: {plot_path}")
    except ImportError:
        print("matplotlib not installed: CSV files generated; PNG omitted")
    print("NOTE: curvature hotspots are screening flags, not proof of oscillation or track-boundary clearance.")

if __name__ == "__main__":
    main()
