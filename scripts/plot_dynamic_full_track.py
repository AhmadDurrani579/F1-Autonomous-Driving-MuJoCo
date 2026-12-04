from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

LOGS = Path("logs")
OUT = LOGS / "dynamic_validation_plots"
OUT.mkdir(parents=True, exist_ok=True)

replay = pd.read_csv(LOGS / "dynamic_bicycle_replay.csv")
pred = pd.read_csv(LOGS / "dynamic_full_track_predictions.csv")

required = [
    "start_time_s", "horizon_s", "target_time_s",
    "actual_vy_mps", "pred_vy_mps",
    "actual_yaw_rad_s", "pred_yaw_rad_s",
    "vy_error_mps", "yaw_error_rad_s"
]
missing = [c for c in required if c not in pred.columns]
if missing:
    raise RuntimeError(f"Missing prediction columns: {missing}")

# Use the 1-second rolling prediction results.
p = pred[np.isclose(pred["horizon_s"], 1.0)].copy()
p = p.sort_values("target_time_s")

if p.empty:
    raise RuntimeError("No 1-second predictions found")

# 1. Yaw-rate comparison
fig, ax = plt.subplots(figsize=(14, 5))
ax.plot(p["target_time_s"], p["actual_yaw_rad_s"],
        label="MuJoCo actual", linewidth=1.8)
ax.plot(p["target_time_s"], p["pred_yaw_rad_s"],
        label="Dynamic bicycle predicted", linewidth=1.2,
        linestyle="--")
ax.set(title="Full-track yaw-rate comparison (1-second predictions)",
       xlabel="Simulation time (s)", ylabel="Yaw rate (rad/s)")
ax.legend()
ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(OUT / "01_yaw_rate_comparison.png", dpi=180)
plt.close(fig)

# 2. Lateral velocity comparison
fig, ax = plt.subplots(figsize=(14, 5))
ax.plot(p["target_time_s"], p["actual_vy_mps"],
        label="MuJoCo actual", linewidth=1.8)
ax.plot(p["target_time_s"], p["pred_vy_mps"],
        label="Dynamic bicycle predicted", linewidth=1.2,
        linestyle="--")
ax.set(title="Full-track lateral velocity comparison (1-second predictions)",
       xlabel="Simulation time (s)", ylabel="Lateral velocity (m/s)")
ax.legend()
ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(OUT / "02_lateral_velocity_comparison.png", dpi=180)
plt.close(fig)

# 3. Prediction errors
fig, axes = plt.subplots(2, 1, figsize=(14, 8), sharex=True)
axes[0].plot(p["target_time_s"], p["yaw_error_rad_s"])
axes[0].set_ylabel("Yaw-rate error (rad/s)")
axes[0].grid(alpha=0.3)

axes[1].plot(p["target_time_s"], p["vy_error_mps"])
axes[1].set_ylabel("Lateral velocity error (m/s)")
axes[1].set_xlabel("Simulation time (s)")
axes[1].grid(alpha=0.3)

fig.suptitle("Dynamic model prediction errors across recorded track")
fig.tight_layout()
fig.savefig(OUT / "03_prediction_errors.png", dpi=180)
plt.close(fig)

# 4. Driving conditions
fig, axes = plt.subplots(3, 1, figsize=(14, 9), sharex=True)

axes[0].plot(replay["time_s"], replay["vx_mps"])
axes[0].set_ylabel("Forward speed (m/s)")

axes[1].plot(replay["time_s"], replay["steering_rad"])
axes[1].axhline(0.22, linestyle=":", color="red")
axes[1].axhline(-0.22, linestyle=":", color="red")
axes[1].set_ylabel("Steering (rad)")

beta = np.degrees(
    np.arctan2(replay["vy_mps"], replay["vx_mps"])
)
axes[2].plot(replay["time_s"], beta)
axes[2].axhline(5, linestyle=":", color="red")
axes[2].axhline(-5, linestyle=":", color="red")
axes[2].set_ylabel("Sideslip (deg)")
axes[2].set_xlabel("Simulation time (s)")

for ax in axes:
    ax.grid(alpha=0.3)

fig.suptitle("Full-track driving conditions and calibration limits")
fig.tight_layout()
fig.savefig(OUT / "04_driving_conditions.png", dpi=180)
plt.close(fig)

# 5. MPC reference path, if available.
mpc_path = LOGS / "mpc_prediction_trajectory.csv"

if mpc_path.exists():
    mpc = pd.read_csv(mpc_path)

    if {"step", "ref_x_m", "ref_y_m"}.issubset(mpc.columns):
        ref = mpc[mpc["step"] == 0].copy()
        ref = ref.dropna(subset=["ref_x_m", "ref_y_m"])

        if not ref.empty:
            fig, ax = plt.subplots(figsize=(10, 8))
            ax.plot(ref["ref_x_m"], ref["ref_y_m"],
                    label="MPC reference path", linewidth=1.5)
            ax.set_aspect("equal", adjustable="box")
            ax.set(title="Recorded MPC reference path (not actual vehicle trajectory)",
                   xlabel="World X (m)", ylabel="World Y (m)")
            ax.grid(alpha=0.3)
            ax.legend()
            fig.tight_layout()
            fig.savefig(OUT / "05_mpc_reference_path.png", dpi=180)
            plt.close(fig)

print("DYNAMIC_FULL_TRACK_GRAPHS_READY")
print("1-second prediction samples:", len(p))
print("Output directory:", OUT)
for file in sorted(OUT.glob("*.png")):
    print(" ", file)
