import numpy as np
import pandas as pd

p = pd.read_csv("logs/dynamic_track_overlay.csv")

end = (
    p.sort_values("time_s")
     .groupby("segment")
     .tail(1)
     .copy()
)

end["elapsed_s"] = end["time_s"] - end["start_time_s"]
end = end[end["elapsed_s"] >= 0.98].copy()

dx = end["pred_x_m"] - end["actual_x_m"]
dy = end["pred_y_m"] - end["actual_y_m"]

heading = end["actual_heading_rad"]

# Transform world-frame position error into
# vehicle-aligned longitudinal/lateral components.
end["longitudinal_error_m"] = (
    dx * np.cos(heading) +
    dy * np.sin(heading)
)

end["lateral_error_m"] = (
    -dx * np.sin(heading) +
    dy * np.cos(heading)
)

end["position_error_m"] = np.hypot(dx, dy)

def rmse(values):
    return np.sqrt(np.mean(np.square(values)))

print("\nDYNAMIC POSITION ERROR DIAGNOSTICS")
print("=" * 45)
print("Completed rollouts:", len(end))
print("Position RMSE:", rmse(end["position_error_m"]))
print("Longitudinal RMSE:", rmse(end["longitudinal_error_m"]))
print("Lateral RMSE:", rmse(end["lateral_error_m"]))
print("Maximum position error:", end["position_error_m"].max())

print("\nTOP 10 POSITION ERRORS")
print(
    end.nlargest(10, "position_error_m")[
        [
            "start_time_s",
            "time_s",
            "speed_mps",
            "steering_rad",
            "longitudinal_error_m",
            "lateral_error_m",
            "position_error_m"
        ]
    ].to_string(index=False)
)

end.to_csv(
    "logs/dynamic_position_diagnostics.csv",
    index=False
)
