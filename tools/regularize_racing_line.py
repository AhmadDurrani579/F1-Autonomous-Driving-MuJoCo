#!/usr/bin/env python3
"""Bounded local curvature regularisation for a closed F1 racing line.

Does NOT overwrite the input. Uses a periodic cubic spline for geometry;
optimises only waypoint lateral offsets near the observed S-bend.
Requires numpy and scipy.
"""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares
from scipy.spatial import cKDTree


def load(path):
    with path.open(newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows or not {"x", "y", "s"}.issubset(rows[0]):
        raise ValueError("CSV must contain x,y,s columns")
    p = np.array([[float(r["x"]), float(r["y"])] for r in rows])
    s = np.array([float(r["s"]) for r in rows])
    if not np.isfinite(p).all() or not np.isfinite(s).all():
        raise ValueError("Non-finite input")
    if np.hypot(*(p[-1] - p[0])) < 1e-7:
        p, s = p[:-1], s[:-1]
    s = s - s[0]
    if not np.all(np.diff(s) > 0):
        raise ValueError("Arc-length s must be strictly increasing")
    closing = np.linalg.norm(p[-1] - p[0])
    length = s[-1] + closing
    if closing < 1e-6:
        raise ValueError("Invalid closing segment")
    return p, s, length


def splines(p, s, length):
    knots = np.r_[s, length]
    return tuple(CubicSpline(knots, np.r_[p[:, i], p[0, i]], bc_type="periodic") for i in range(2))


def curve_geom(sx, sy, u):
    x, y = sx(u), sy(u)
    dx, dy = sx(u, 1), sy(u, 1)
    ddx, ddy = sx(u, 2), sy(u, 2)
    denom = np.maximum((dx * dx + dy * dy) ** 1.5, 1e-12)
    curvature = (dx * ddy - dy * ddx) / denom
    heading = np.arctan2(dy, dx)
    return np.column_stack([x, y]), heading, curvature, np.hypot(dx, dy)


def sample_polyline(p, spacing=0.05):
    chunks = []
    for a, b in zip(p, np.roll(p, -1, axis=0)):
        n = max(1, int(np.ceil(np.linalg.norm(b-a) / spacing)))
        t = np.arange(n)[:, None] / n
        chunks.append(a + t * (b-a))
    return np.concatenate(chunks)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--input", default="tracks/custom_waypoints.csv")
    ap.add_argument("--output", default="tracks/custom_waypoints_regularized.csv")
    ap.add_argument("--start", type=float, default=155.0, help="Region to assess, metres")
    ap.add_argument("--end", type=float, default=178.0)
    ap.add_argument("--margin", type=float, default=6.0, help="Optimise extra distance each side")
    ap.add_argument("--max-offset", type=float, default=0.10, help="Maximum per-waypoint lateral displacement, metres")
    ap.add_argument("--spacing", type=float, default=0.25, help="Output sampling interval in metres")
    ap.add_argument("--position-weight", type=float, default=0.4, help="Penalty per metre of waypoint displacement")
    ap.add_argument("--max-iterations", type=int, default=120)
    args = ap.parse_args()
    if not (0 < args.start < args.end and args.margin > 0 and 0 < args.max_offset <= 0.5 and args.spacing > 0 and args.position_weight > 0):
        ap.error("Invalid geometric bounds or weights")
    source = Path(args.input).resolve()
    destination = Path(args.output).resolve()
    if source == destination:
        ap.error("Output must not overwrite input")
    p, s, length = load(source)
    if args.end + args.margin >= length:
        ap.error("This script expects a local region away from the closed-track seam")
    baseline_sx, baseline_sy = splines(p, s, length)
    # Tangents from periodic spline, not independent CSV headings.
    vx, vy = baseline_sx(s, 1), baseline_sy(s, 1)
    norm = np.maximum(np.hypot(vx, vy), 1e-10)
    normals = np.column_stack([-vy / norm, vx / norm])
    region = (s >= args.start - args.margin) & (s <= args.end + args.margin)
    idx = np.where(region)[0]
    if len(idx) < 4:
        ap.error("Too few waypoints in adjustment region")
    # Pin endpoints to original line, and taper near the boundaries.
    left = args.start - args.margin
    right = args.end + args.margin
    t = (s[idx] - left) / (right - left)
    envelope = np.sin(np.pi * np.clip(t, 0, 1)) ** 2
    bounds = args.max_offset * np.maximum(envelope, 1e-5)
    bounds[0] = bounds[-1] = 1e-10
    region_u = np.arange(args.start, args.end + 0.001, 0.25)
    # Add a little outside-target coverage to discourage boundary artefacts.
    probe_u = np.arange(left + 1.0, right - 1.0 + .001, 0.25)

    def geometry(offsets):
        candidate = p.copy()
        candidate[idx] += offsets[:, None] * normals[idx]
        sx, sy = splines(candidate, s, length)
        return candidate, sx, sy

    def residual(offsets):
        _, sx, sy = geometry(offsets)
        _, _, k, _ = curve_geom(sx, sy, probe_u)
        # Curvature gradient (1/m^2) over the local region.
        # Scaling balances curvature-change and geometric regularisation.
        return np.r_[100 * np.diff(k) / 0.25, args.position_weight * offsets]

    x0 = np.zeros(len(idx))
    result = least_squares(residual, x0, bounds=(-bounds, bounds),
                           max_nfev=args.max_iterations,
                           ftol=1e-9, xtol=1e-9, gtol=1e-9)
    candidate, sx, sy = geometry(result.x)
    _, _, k_old, _ = curve_geom(baseline_sx, baseline_sy, region_u)
    _, _, k_new, _ = curve_geom(sx, sy, region_u)
    max_old = np.max(np.abs(k_old))
    max_new = np.max(np.abs(k_new))
    variation_old = np.max(np.abs(np.diff(k_old) / 0.25))
    variation_new = np.max(np.abs(np.diff(k_new) / 0.25))

    # Independently parameterise the output by its actual, new arc length.
    dense_u = np.linspace(0, length, max(10000, int(length / 0.04)))
    dense_p, _, _, _ = curve_geom(sx, sy, dense_u)
    arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(dense_p, axis=0), axis=1))]
    new_length = arc[-1]
    output_arc = np.arange(0, new_length, args.spacing)
    output_u = np.interp(output_arc, arc, dense_u)
    output_p, headings, _, _ = curve_geom(sx, sy, output_u)
    # Sampled proximity only; no track boundary information is available.
    original_tree = cKDTree(sample_polyline(p))
    nearest, _ = original_tree.query(output_p)
    max_deviation = float(np.max(nearest))
    max_move = float(np.max(np.linalg.norm(candidate-p, axis=1)))
    print(f"Optimizer status: {result.message}")
    print(f"Optimised original waypoints: {len(idx)} / {len(p)}")
    print(f"Original length: {length:.3f} m")
    print(f"Candidate length: {new_length:.3f} m")
    print(f"Maximum waypoint displacement: {max_move:.4f} m")
    print(f"Maximum sampled deviation from ORIGINAL POLYLINE: {max_deviation:.4f} m")
    print(f"Corner |curvature| max: {max_old:.5f} -> {max_new:.5f} 1/m")
    print(f"Corner |d(curvature)/ds| max: {variation_old:.5f} -> {variation_new:.5f} 1/m^2")
    print(f"Generated waypoints: {len(output_p)}")
    if not result.success:
        raise RuntimeError("Optimiser did not converge. No CSV written")
    if max_deviation > args.max_offset + 0.06:
        raise RuntimeError("Candidate too far from original polyline. No CSV written")
    if variation_new > variation_old * 1.001:
        raise RuntimeError("Corner curvature variation did not improve. No CSV written")
    if max_new > max_old * 1.05:
        raise RuntimeError("Peak corner curvature increased >5%. No CSV written")
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["x", "y", "heading", "s"])
        for xy, heading, dist in zip(output_p, headings, output_arc):
            writer.writerow([f"{xy[0]:.8f}", f"{xy[1]:.8f}", f"{heading:.8f}", f"{dist:.8f}"])
    print("PASS: candidate written to", destination)
    print("NOTE: track-boundary clearance is NOT validated; do not use on the car without checking it")

if __name__ == "__main__":
    main()
