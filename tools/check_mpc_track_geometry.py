import csv
import math
from pathlib import Path

track = Path("tracks/custom_waypoints_regularized.csv")
points = []

with track.open(newline="") as f:
    for row in csv.DictReader(f):
        points.append({
            "x": float(row["x"]),
            "y": float(row["y"]),
            "heading": float(row["heading"]),
            "s": float(row["s"]),
        })

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

print(f"Loaded {len(points)} waypoints")
print("\nProblem corner: s = 267–281 m\n")
print("s(m)    heading_error(deg)   curvature(1/m)")

max_heading_error = 0.0
max_curvature = 0.0

for i in range(1, len(points) - 1):
    prev = points[i - 1]
    p = points[i]
    nxt = points[i + 1]

    ds = nxt["s"] - prev["s"]
    if ds <= 0:
        continue

    chord_heading = math.atan2(
        nxt["y"] - p["y"],
        nxt["x"] - p["x"]
    )

    heading_error = abs(wrap(p["heading"] - chord_heading))

    curvature = abs(
        wrap(nxt["heading"] - prev["heading"]) / ds
    )

    if 267 <= p["s"] <= 281:
        max_heading_error = max(max_heading_error, heading_error)
        max_curvature = max(max_curvature, curvature)

        print(
            f'{p["s"]:7.2f}  '
            f'{math.degrees(heading_error):10.4f}  '
            f'{curvature:12.6f}'
        )

print("\nSummary")
print(f"Maximum heading mismatch: {math.degrees(max_heading_error):.4f} degrees")
print(f"Maximum absolute curvature: {max_curvature:.6f} 1/m")
