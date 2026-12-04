import numpy as np
import pandas as pd
from pathlib import Path

logs = Path("logs")

replay = pd.read_csv(logs / "dynamic_bicycle_replay.csv")
mpc = pd.read_csv(logs / "mpc_prediction_trajectory.csv")

pose = (
    mpc[mpc["step"] == 0]
    .sort_values("prediction_time_s")
    .drop_duplicates("prediction_time_s")
)

t_pose = pose["prediction_time_s"].to_numpy()
t_replay = replay["time_s"].to_numpy()

# Only interpolate within measured log coverage.
valid = (
    (t_replay >= t_pose[0]) &
    (t_replay <= t_pose[-1])
)

out = replay.loc[valid].copy()
t = out["time_s"].to_numpy()

out["x_m"] = np.interp(
    t, t_pose, pose["pred_x_m"]
)

out["y_m"] = np.interp(
    t, t_pose, pose["pred_y_m"]
)

# Unwrap heading before interpolation to avoid jumps at +/-pi.
heading = np.unwrap(
    pose["pred_heading_rad"].to_numpy()
)

out["heading_rad"] = np.interp(
    t, t_pose, heading
)

output = logs / "dynamic_bicycle_pose_replay.csv"

out.to_csv(output, index=False)

print("DYNAMIC_POSE_REPLAY_READY")
print("Samples:", len(out))
print("Time range:", out["time_s"].iloc[0],
      "to", out["time_s"].iloc[-1])
print("Output:", output)
print("Pose source: MPC step-0 prediction (PROVISIONAL)")
