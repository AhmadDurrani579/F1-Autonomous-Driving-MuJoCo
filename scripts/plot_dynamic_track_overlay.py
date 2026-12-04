from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

logs = Path("logs")
outdir = logs / "dynamic_validation_plots"
outdir.mkdir(exist_ok=True)

replay = pd.read_csv(
    logs / "dynamic_bicycle_pose_replay.csv"
)
pred = pd.read_csv(
    logs / "dynamic_track_overlay.csv"
)
mpc = pd.read_csv(
    logs / "mpc_prediction_trajectory.csv"
)

reference = (
    mpc[mpc["step"] == 0]
    .sort_values("solve_time_s")
)

fig, ax = plt.subplots(figsize=(15, 10))

# MPC reference racing line.
ax.plot(
    reference["ref_x_m"],
    reference["ref_y_m"],
    color="gray",
    linestyle=":",
    linewidth=1.3,
    label="MPC reference racing line"
)

# Provisional vehicle trajectory.
ax.plot(
    replay["x_m"],
    replay["y_m"],
    color="#1674c5",
    linewidth=2.3,
    label="Recorded MPC-derived pose"
)

# Rolling dynamic model predictions.
first = True

for _, group in pred.groupby("segment"):
    if len(group) < 2:
        continue

    ax.plot(
        group["pred_x_m"],
        group["pred_y_m"],
        color="#f07828",
        linewidth=1.2,
        alpha=0.75,
        label="Dynamic bicycle (1 s rollout)"
              if first else None
    )
    first = False

ax.set_aspect("equal", adjustable="box")
ax.set_xlabel("World X (m)")
ax.set_ylabel("World Y (m)")
ax.set_title(
    "F1 MuJoCo Track — Dynamic Bicycle Model Predictions"
)
ax.grid(alpha=0.25)
ax.legend()
fig.tight_layout()

filename = outdir / "06_dynamic_track_overlay.png"
fig.savefig(filename, dpi=200)
plt.close(fig)

# Position-error timeline.
pred["position_error_m"] = np.hypot(
    pred["pred_x_m"] - pred["actual_x_m"],
    pred["pred_y_m"] - pred["actual_y_m"]
)

# Compare only prediction endpoints at approximately 1 s.
endpoints = (
    pred.sort_values("time_s")
    .groupby("segment")
    .tail(1)
    .copy()
)

endpoints["elapsed_s"] = (
    endpoints["time_s"] -
    endpoints["start_time_s"]
)
endpoints = endpoints[endpoints["elapsed_s"] >= 0.98]

fig, ax = plt.subplots(figsize=(14, 5))
ax.plot(
    endpoints["time_s"],
    endpoints["position_error_m"],
    linewidth=1.5
)
ax.set(
    title="Dynamic Bicycle — 1-second Position Prediction Error",
    xlabel="Simulation time (s)",
    ylabel="Position error (m)"
)
ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(
    outdir / "07_dynamic_position_error.png",
    dpi=200
)
plt.close(fig)

print("DYNAMIC_TRACK_VISUALIZATION_READY")
print("Full-track graph:", filename)
print("Position error graph:",
      outdir / "07_dynamic_position_error.png")
print("Complete 1-second endpoints:", len(endpoints))

if len(endpoints):
    print("Position RMSE (m):",
          np.sqrt(np.mean(endpoints["position_error_m"] ** 2)))
    print("Maximum position error (m):",
          endpoints["position_error_m"].max())
