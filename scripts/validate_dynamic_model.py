import csv
import math
import numpy as np

# Change these filenames if necessary.
STEERING_CSV = "steering_100hz_mpc.csv"
DYNAMICS_CSV = "f1_vehicle_dynamics_100hz.csv"

M = 746.0
IZ = 2083.158
LF = 1.804826
LR = 1.795174
L = LF + LR

CF = 389772.37
CR = 265073.09

DT = 0.1

def load(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))

srows = load(STEERING_CSV)
drows = load(DYNAMICS_CSV)

ts = np.array([float(r["simulation_time_s"]) for r in srows])
steer = np.array([
    0.5 * (
        float(r["FL_actual_rad"]) +
        float(r["FR_actual_rad"])
    )
    for r in srows
])

t = np.array([float(r["time_s"]) for r in drows])
vx = np.array([float(r["forward_mps"]) for r in drows])
vy = np.array([float(r["lateral_mps"]) for r in drows])
yaw = np.array([float(r["yaw_rate_rad_s"]) for r in drows])

delta = np.interp(t, ts, steer)

def derivatives(vx, vy, yaw, delta):
    af = delta - math.atan2(vy + LF * yaw, vx)
    ar = -math.atan2(vy - LR * yaw, vx)

    fyf = CF * af
    fyr = CR * ar

    vy_dot = (
        (fyf * math.cos(delta) + fyr) / M
        - yaw * vx
    )

    yaw_dot = (
        LF * fyf * math.cos(delta) - LR * fyr
    ) / IZ

    return vy_dot, yaw_dot

dynamic_vy_errors = []
dynamic_yaw_errors = []
kinematic_yaw_errors = []

for i in range(len(t) - 1):
    if vx[i] < 4.0:
        continue

    target_time = t[i] + DT
    j = np.searchsorted(t, target_time)

    if j >= len(t):
        continue

    if abs(t[j] - target_time) > 0.006:
        continue

    if not (
        5.0 <= t[i] <= 43.0 or
        49.0 <= t[i] <= 87.0
    ):
        continue

    if abs(delta[i]) > 0.22:
        continue

    if abs(math.degrees(math.atan2(vy[i], vx[i]))) > 5.0:
        continue


    # Dynamic model: RK2 with 5 ms substeps.
    # Measured vx and steering are interpolated throughout
    # the 100 ms prediction interval.
    current_vy = vy[i]
    current_yaw = yaw[i]

    steps = 20
    h = (t[j] - t[i]) / steps

    for k in range(steps):
        t0 = t[i] + k * h
        tm = t0 + 0.5 * h

        vx0 = float(np.interp(t0, t, vx))
        vxmid = float(np.interp(tm, t, vx))

        delta0 = float(np.interp(t0, t, delta))
        deltamid = float(np.interp(tm, t, delta))

        k1_vy, k1_yaw = derivatives(
            vx0, current_vy, current_yaw, delta0
        )

        mid_vy = current_vy + 0.5 * h * k1_vy
        mid_yaw = current_yaw + 0.5 * h * k1_yaw

        k2_vy, k2_yaw = derivatives(
            vxmid, mid_vy, mid_yaw, deltamid
        )

        current_vy += h * k2_vy
        current_yaw += h * k2_yaw

    vy_pred = current_vy
    yaw_pred = current_yaw

    # Kinematic bicycle predicts yaw rate directly.
    yaw_kinematic = vx[i] / L * math.tan(delta[i])

    dynamic_vy_errors.append(vy_pred - vy[j])
    dynamic_yaw_errors.append(yaw_pred - yaw[j])
    kinematic_yaw_errors.append(yaw_kinematic - yaw[j])

def rmse(errors):
    return math.sqrt(np.mean(np.square(errors)))

print("\nDYNAMIC MODEL PREDICTION VALIDATION")
print("=" * 45)
print("Samples:", len(dynamic_vy_errors))

print(
    "Dynamic lateral velocity RMSE:",
    round(rmse(dynamic_vy_errors), 5),
    "m/s"
)

print(
    "Dynamic yaw-rate RMSE:",
    round(rmse(dynamic_yaw_errors), 5),
    "rad/s"
)

print(
    "Kinematic yaw-rate RMSE:",
    round(rmse(kinematic_yaw_errors), 5),
    "rad/s"
)
