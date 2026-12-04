from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

LOGS = Path("logs")
OUT = LOGS / "dynamic_stress"
OUT.mkdir(parents=True, exist_ok=True)

replay = pd.read_csv(LOGS / "dynamic_bicycle_replay.csv")
pred = pd.read_csv(LOGS / "dynamic_full_track_predictions.csv")

# Analyze 1-second predictions.
p = pred[np.isclose(pred["horizon_s"], 1.0)].copy()

if p.empty:
    raise RuntimeError("No 1-second predictions available")

# Match the prediction starting point to the recorded
# driving conditions.
conditions = replay.sort_values("time_s")

p = pd.merge_asof(
    p.sort_values("start_time_s"),
    conditions[[
        "time_s",
        "vx_mps",
        "vy_mps",
        "steering_rad",
        "cte_m"
    ]],
    left_on="start_time_s",
    right_on="time_s",
    direction="nearest",
    tolerance=0.006
)

p = p.dropna(subset=["vx_mps", "steering_rad"])

p["sideslip_deg"] = np.degrees(
    np.arctan2(p["vy_mps"], p["vx_mps"])
)

p["abs_yaw_error"] = p["yaw_error_rad_s"].abs()
p["abs_vy_error"] = p["vy_error_mps"].abs()

# The original C++ validator excludes these conditions.
p["outside_calibration_envelope"] = (
    (p["steering_rad"].abs() > 0.22) |
    (p["sideslip_deg"].abs() > 5.0)
)

# Classification for evaluated samples.
p["driving_condition"] = np.select(
    [
        p["steering_rad"].abs() >= 0.15,
        p["steering_rad"].abs() >= 0.05
    ],
    [
        "Sharp corner",
        "Moderate corner"
    ],
    default="Straight / gentle"
)

print("\nF1 DYNAMIC MODEL STRESS ANALYSIS")
print("=" * 45)

for name, group in p.groupby("driving_condition"):
    print(f"\n{name}")
    print("Samples:", len(group))
    print(
        "Yaw RMSE:",
        np.sqrt(np.mean(group["yaw_error_rad_s"] ** 2))
    )
    print(
        "Lateral velocity RMSE:",
        np.sqrt(np.mean(group["vy_error_mps"] ** 2))
    )

print("\nTop 10 largest yaw-rate errors")
print(
    p.nlargest(10, "abs_yaw_error")[
        [
            "start_time_s",
            "target_time_s",
            "vx_mps",
            "steering_rad",
            "sideslip_deg",
            "yaw_error_rad_s",
            "vy_error_mps"
        ]
    ].to_string(index=False)
)

p.to_csv(OUT / "stress_results.csv", index=False)

# Plot error versus speed.
fig, axes = plt.subplots(1, 2, figsize=(14, 5))

axes[0].scatter(
    p["vx_mps"],
    p["abs_yaw_error"],
    s=12,
    alpha=0.6
)
axes[0].set(
    xlabel="Forward speed (m/s)",
    ylabel="Absolute yaw-rate error (rad/s)",
    title="Yaw prediction error vs speed"
)

axes[1].scatter(
    p["steering_rad"].abs(),
    p["abs_vy_error"],
    s=12,
    alpha=0.6
)
axes[1].set(
    xlabel="Absolute steering angle (rad)",
    ylabel="Absolute lateral velocity error (m/s)",
    title="Lateral prediction error vs steering"
)

for ax in axes:
    ax.grid(alpha=0.3)

fig.tight_layout()
fig.savefig(
    OUT / "01_stress_scatter.png",
    dpi=180
)
plt.close(fig)

# Plot prediction errors over the recording.
fig, axes = plt.subplots(2, 1, figsize=(14, 8), sharex=True)

axes[0].plot(
    p["target_time_s"],
    p["yaw_error_rad_s"],
    linewidth=1.2
)
axes[0].set_ylabel("Yaw-rate error (rad/s)")

axes[1].plot(
    p["target_time_s"],
    p["vy_error_mps"],
    linewidth=1.2
)
axes[1].set_ylabel("Lateral velocity error (m/s)")
axes[1].set_xlabel("Simulation time (s)")

for ax in axes:
    ax.grid(alpha=0.3)

fig.suptitle("Dynamic bicycle model: 1-second prediction errors")
fig.tight_layout()
fig.savefig(
    OUT / "02_stress_timeline.png",
    dpi=180
)
plt.close(fig)

print("\nSTRESS_ANALYSIS_COMPLETE")
print("Results:", OUT)
