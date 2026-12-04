import csv
import math
from pathlib import Path

TRACK = Path(
    "tracks/custom_waypoints_corner_v4_candidate.csv"
)

OUTPUT = Path("benchmarks/speed_profile_analysis")
OUTPUT.mkdir(parents=True, exist_ok=True)

TARGET_SPEED = 40.0
EPS = 1e-6

with TRACK.open() as f:
    rows = list(csv.DictReader(f))

x = [float(r["x"]) for r in rows]
y = [float(r["y"]) for r in rows]
heading = [float(r["heading"]) for r in rows]

# Remove duplicate closing waypoint if present.
if math.hypot(x[-1]-x[0], y[-1]-y[0]) < EPS:
    x.pop()
    y.pop()
    heading.pop()

n = len(x)

def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))

# Closed-circuit segment lengths.
ds = [
    math.hypot(
        x[(i+1) % n] - x[i],
        y[(i+1) % n] - y[i]
    )
    for i in range(n)
]

distance = [0.0]
for i in range(n-1):
    distance.append(distance[-1] + ds[i])

track_length = sum(ds)

# Central-difference curvature estimate.
curvature = []

for i in range(n):
    previous = (i-1) % n
    following = (i+1) % n

    dtheta = wrap_angle(
        heading[following] - heading[previous]
    )

    length = ds[previous] + ds[i]

    curvature.append(dtheta / max(length, EPS))

def generate_profile(accel, brake, lateral):
    # Curvature-dependent maximum velocity.
    limits = [
        min(
            TARGET_SPEED,
            math.sqrt(lateral / max(abs(k), EPS))
        )
        for k in curvature
    ]

    speed = limits.copy()

    # Repeated forward/backward passes to
    # enforce constraints across the closed circuit.
    converged = False

    for iteration in range(100):
        old = speed.copy()

        # Backward braking pass.
        for i in reversed(range(n)):
            j = (i+1) % n

            allowed = math.sqrt(
                speed[j]**2 + 2*brake*ds[i]
            )

            speed[i] = min(speed[i], allowed)

        # Forward acceleration pass.
        for i in range(n):
            j = (i+1) % n

            allowed = math.sqrt(
                speed[i]**2 + 2*accel*ds[i]
            )

            speed[j] = min(speed[j], allowed)

        if max(abs(a-b) for a,b in
               zip(old, speed)) < EPS:
            converged = True
            break

    lap_time = sum(
        2*ds[i] /
        max(speed[i] + speed[(i+1) % n], EPS)
        for i in range(n)
    )

    return speed, limits, lap_time, converged

configs = [
    ("V0_BASELINE", 2.0, 2.0, 6.0),
    ("V1_CURRENT", 3.0, 3.0, 6.0),
    ("V2_LATERAL_8", 3.0, 3.0, 8.0),
    ("V3_LONGITUDINAL_3_5", 3.5, 3.5, 8.0),
    ("V4_LATERAL_10", 3.5, 3.5, 10.0),
    ("V5_LATERAL_12", 3.5, 3.5, 12.0),
]

print("=" * 75)
print("F1 RACING LINE SPEED PROFILE ANALYSIS")
print("=" * 75)

print(f"Waypoints:          {n}")
print(f"Track length:       {track_length:.3f} m")
print(f"Mean spacing:       {track_length/n:.4f} m")
print(f"Closing segment:    {ds[-1]:.4f} m")
print(f"Maximum curvature:  {max(map(abs, curvature)):.6f} 1/m")
print(f"Minimum radius:     {1/max(max(map(abs,curvature)),EPS):.3f} m")
print(f"Requested speed:    {TARGET_SPEED:.1f} m/s")

print()
print(f"{'Configuration':<25} {'Max km/h':>10} "
      f"{'Min km/h':>10} {'Lap(s)':>10}")
print("-" * 60)

profiles = {}

for name, accel, brake, lateral in configs:
    speed, limits, lap, converged = generate_profile(
        accel, brake, lateral
    )

    profiles[name] = speed

    print(
        f"{name:<25} "
        f"{max(speed)*3.6:>10.3f} "
        f"{min(speed)*3.6:>10.3f} "
        f"{lap:>10.3f}"
    )

    if not converged:
        print("WARNING: Profile did not converge.")

with (OUTPUT / "speed_profiles.csv").open("w", newline="") as f:
    writer = csv.writer(f)

    writer.writerow([
        "x", "y", "s", "heading", "curvature",
        *profiles.keys()
    ])

    for i in range(n):
        writer.writerow([
            x[i], y[i], distance[i],
            heading[i], curvature[i],
            *[profiles[name][i] for name in profiles]
        ])

print()
print("CSV saved:", OUTPUT / "speed_profiles.csv")
print("Controller code unchanged.")
print("MuJoCo physics unchanged.")
print("No rebuild required.")
