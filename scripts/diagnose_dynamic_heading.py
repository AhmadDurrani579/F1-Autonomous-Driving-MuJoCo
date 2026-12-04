import numpy as np
import pandas as pd

pose = pd.read_csv("logs/dynamic_bicycle_pose_replay.csv")
pred = pd.read_csv("logs/dynamic_track_overlay.csv")

t = pose["time_s"].to_numpy()
yaw = pose["yaw_rate_rad_s"].to_numpy()
heading = np.unwrap(pose["heading_rad"].to_numpy())

# Integrate measured yaw rate with trapezoidal integration.
integrated = np.zeros(len(t))

integrated[1:] = np.cumsum(
    0.5 * (yaw[1:] + yaw[:-1]) * np.diff(t)
)

# Compare relative heading change over each 1-second rollout.
rows = []

for segment, group in pred.groupby("segment"):
    group = group.sort_values("time_s")

    start = group.iloc[0]
    end = group.iloc[-1]

    if end["time_s"] - start["time_s"] < 0.98:
        continue

    t0 = start["time_s"]
    t1 = end["time_s"]

    h0 = np.interp(t0, t, heading)
    h1 = np.interp(t1, t, heading)

    r0 = np.interp(t0, t, integrated)
    r1 = np.interp(t1, t, integrated)

    pose_change = h1 - h0
    yaw_change = r1 - r0

    model_change = (
        end["pred_heading_rad"] -
        start["pred_heading_rad"]
    )

    rows.append({
        "start_time_s": t0,
        "end_time_s": t1,
        "pose_heading_change_rad": pose_change,
        "measured_yaw_change_rad": yaw_change,
        "model_heading_change_rad": model_change,
        "pose_vs_yaw_error_deg": np.degrees(
            pose_change - yaw_change
        ),
        "model_vs_yaw_error_deg": np.degrees(
            model_change - yaw_change
        ),
    })

result = pd.DataFrame(rows)

def rmse(x):
    return np.sqrt(np.mean(np.asarray(x) ** 2))

print("\nHEADING CONSISTENCY DIAGNOSTICS")
print("=" * 45)
print("Completed segments:", len(result))
print(
    "Pose vs measured yaw RMSE:",
    rmse(result["pose_vs_yaw_error_deg"]),
    "degrees"
)
print(
    "Model vs measured yaw RMSE:",
    rmse(result["model_vs_yaw_error_deg"]),
    "degrees"
)

print("\nWORST POSE-HEADING DISCREPANCIES")
print(
    result.reindex(
        result["pose_vs_yaw_error_deg"]
        .abs()
        .sort_values(ascending=False)
        .index
    ).head(10).to_string(index=False)
)

result.to_csv(
    "logs/dynamic_heading_diagnostics.csv",
    index=False
)
