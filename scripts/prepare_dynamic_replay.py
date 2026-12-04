import csv
from pathlib import Path
import numpy as np

# Change these two filenames if necessary.
STEERING_CSV = "steering_100hz_mpc.csv"
DYNAMICS_CSV = "f1_vehicle_dynamics_100hz.csv"

OUTPUT_CSV = "logs/dynamic_bicycle_replay.csv"

def read(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))

steering = read(STEERING_CSV)
dynamics = read(DYNAMICS_CSV)

ts = np.array([
    float(r["simulation_time_s"])
    for r in steering
])

steering_angle = np.array([
    0.5 * (
        float(r["FL_actual_rad"]) +
        float(r["FR_actual_rad"])
    )
    for r in steering
])

td = np.array([
    float(r["time_s"])
    for r in dynamics
])

if np.any(np.diff(ts) <= 0) or np.any(np.diff(td) <= 0):
    raise RuntimeError("Timestamps must be strictly increasing")

# Only use periods covered by both logs.
valid = (td >= ts[0]) & (td <= ts[-1])

output = []

for i, row in enumerate(dynamics):
    if not valid[i]:
        continue

    t = td[i]

    output.append({
        "time_s": t,
        "vx_mps": float(row["forward_mps"]),
        "vy_mps": float(row["lateral_mps"]),
        "yaw_rate_rad_s": float(row["yaw_rate_rad_s"]),
        "steering_rad": float(
            np.interp(t, ts, steering_angle)
        ),
        "cte_m": float(row["cte_m"])
    })

Path(OUTPUT_CSV).parent.mkdir(
    parents=True, exist_ok=True
)

with open(OUTPUT_CSV, "w", newline="") as f:
    writer = csv.DictWriter(
        f,
        fieldnames=[
            "time_s",
            "vx_mps",
            "vy_mps",
            "yaw_rate_rad_s",
            "steering_rad",
            "cte_m"
        ]
    )
    writer.writeheader()
    writer.writerows(output)

print("DYNAMIC_REPLAY_DATASET_READY")
print("Output:", OUTPUT_CSV)
print("Samples:", len(output))
print("Start:", output[0]["time_s"], "s")
print("End:", output[-1]["time_s"], "s")
