
import csv
import math
from pathlib import Path


# ============================================
# Configuration
# ============================================

ROOT = Path.home() / "projects/F1-MuJoCo"

TRACK_DIR = ROOT / "tracks/yas_marina"

SOURCE = TRACK_DIR / "yas_marina_centerline.csv"

OUTPUT = TRACK_DIR / "yas_marina_mpc.csv"


# ============================================
# Read original track
# ============================================

if not SOURCE.exists():
    raise FileNotFoundError(SOURCE)

points = []

with SOURCE.open(newline="") as f:

    reader = csv.DictReader(f)

    required = {
        "x_m",
        "y_m",
        "heading_rad",
        "s_m"
    }

    if not required.issubset(reader.fieldnames or []):
        raise ValueError(
            "Unexpected source CSV columns"
        )

    for row in reader:

        point = (
            float(row["x_m"]),
            float(row["y_m"]),
            float(row["heading_rad"]),
            float(row["s_m"])
        )

        if not all(math.isfinite(v) for v in point):
            raise ValueError(
                "Non-finite waypoint detected"
            )

        points.append(point)


if len(points) < 3:
    raise ValueError("Insufficient waypoints")


# ============================================
# Remove duplicate closing waypoint if present
# ============================================

closing_distance = math.hypot(
    points[-1][0] - points[0][0],
    points[-1][1] - points[0][1]
)

if closing_distance < 1e-6:

    points.pop()

    print("Duplicate closing waypoint removed")


# ============================================
# Normalize cumulative distance
# ============================================

initial_s = points[0][3]

points = [
    (
        x,
        y,
        math.atan2(
            math.sin(heading),
            math.cos(heading)
        ),
        s - initial_s
    )
    for x, y, heading, s in points
]


# ============================================
# Validate closed track geometry
# ============================================

distances = []
heading_errors = []
curvatures = []

count = len(points)

closing_distance = math.hypot(
    points[-1][0] - points[0][0],
    points[-1][1] - points[0][1]
)

track_length = points[-1][3] + closing_distance

for i in range(count):

    j = (i + 1) % count

    x, y, heading, s = points[i]

    nx, ny, next_heading, next_s = points[j]

    distance = math.hypot(
        nx - x,
        ny - y
    )

    if distance < 1e-6:
        raise ValueError(
            f"Degenerate segment: {i}"
        )

    ds = (
        track_length - s
        if j == 0
        else next_s - s
    )

    if ds <= 0:
        raise ValueError(
            f"Non-increasing distance: {i}"
        )

    distances.append(distance)

    chord_heading = math.atan2(
        ny - y,
        nx - x
    )

    heading_error = math.atan2(
        math.sin(heading - chord_heading),
        math.cos(heading - chord_heading)
    )

    heading_errors.append(abs(heading_error))

    delta_heading = math.atan2(
        math.sin(next_heading - heading),
        math.cos(next_heading - heading)
    )

    curvatures.append(
        abs(delta_heading) / ds
    )


# ============================================
# Generate existing MPC-compatible CSV
# ============================================

with OUTPUT.open("w", newline="") as f:

    writer = csv.writer(f)

    writer.writerow([
        "x",
        "y",
        "heading",
        "s"
    ])

    for point in points:

        writer.writerow([
            f"{value:.8f}"
            for value in point
        ])


# ============================================
# Validation report
# ============================================

print()
print("YAS MARINA MPC REFERENCE")
print("=" * 60)

print("Waypoints:", count)

print(
    f"Reference track length: "
    f"{track_length:.6f} m"
)

print(
    f"Geometric track length: "
    f"{sum(distances):.6f} m"
)

print(
    f"Average spacing: "
    f"{sum(distances) / count:.6f} m"
)

print(
    f"Minimum spacing: "
    f"{min(distances):.6f} m"
)

print(
    f"Maximum spacing: "
    f"{max(distances):.6f} m"
)

print(
    f"Closing segment: "
    f"{closing_distance:.6f} m"
)

print(
    f"Maximum heading mismatch: "
    f"{math.degrees(max(heading_errors)):.6f} degrees"
)

print(
    f"Maximum segment curvature: "
    f"{max(curvatures):.6f} rad/m"
)

print()
print("Starting waypoint:")

print(f"X: {points[0][0]:.8f}")
print(f"Y: {points[0][1]:.8f}")
print(f"Heading: {points[0][2]:.8f}")
print(f"S: {points[0][3]:.8f}")

print()
print("Original centreline: PRESERVED")
print("CSV column order: x,y,heading,s")
print("Distance monotonicity: PASSED")
print("Finite values: PASSED")
print("Closed track segments: PASSED")

print()
print("Generated:", OUTPUT)
