import mujoco
import numpy as np
from pathlib import Path

MODEL = "models/formula1_custom.xml"
OUTPUT = Path("logs/imu_validation")

OUTPUT.mkdir(parents=True, exist_ok=True)

model = mujoco.MjModel.from_xml_path(MODEL)
data = mujoco.MjData(model)

dt = model.opt.timestep

SAMPLE_RATE = 250
SAMPLE_DT = 1.0 / SAMPLE_RATE
STRIDE = round(SAMPLE_DT / dt)

assert np.isclose(STRIDE * dt, SAMPLE_DT)

site_id = model.site("imu_link").id

accel_adr = model.sensor("imu_accel").adr[0]
gyro_adr = model.sensor("imu_gyro").adr[0]

fl = model.actuator("steering_FL").id
fr = model.actuator("steering_FR").id
rl = model.actuator("rear_drive_RL").id
rr = model.actuator("rear_drive_RR").id

gravity = model.opt.gravity.copy()

timestamps = []
measurements = []
velocities = []
angular_velocities = []
rotations = []
phases = []

print("=" * 65)
print("IMU QUANTITATIVE VALIDATION")
print("=" * 65)

print("Physics frequency:", 1.0 / dt)
print("Target IMU frequency:", SAMPLE_RATE)
print("Sampling interval:", SAMPLE_DT)
print("Physics steps per IMU sample:", STRIDE)

# Initial vehicle settling.
for _ in range(round(2.0 / dt)):
    mujoco.mj_step(model, data)

# Controlled motion sequence.
sequence = [
    ("STATIONARY",  0.0,    0.0, 5.0),
    ("ACCELERATE",  0.0,  140.0, 5.0),
    ("LEFT",        0.1,    0.0, 4.0),
    ("RIGHT",      -0.1,    0.0, 4.0),
    ("BRAKE",       0.0, -140.0, 2.0),
]

for phase, steering, torque, duration in sequence:

    data.ctrl[fl] = steering
    data.ctrl[fr] = steering
    data.ctrl[rl] = torque
    data.ctrl[rr] = torque

    steps = round(duration / dt)

    print(f"Recording {phase}: {duration:.1f} seconds")

    for _ in range(steps):

        # Synchronize sensors and kinematic quantities
        # with the current simulation state.
        mujoco.mj_forward(model, data)

        rotation = data.site_xmat[site_id].reshape(3, 3)

        spatial_velocity = np.zeros(6)

        mujoco.mj_objectVelocity(
            model,
            data,
            mujoco.mjtObj.mjOBJ_SITE,
            site_id,
            spatial_velocity,
            0
        )

        accel = data.sensordata[
            accel_adr:accel_adr + 3
        ]

        gyro = data.sensordata[
            gyro_adr:gyro_adr + 3
        ]

        timestamps.append(data.time)

        measurements.append(
            np.concatenate([accel, gyro])
        )

        velocities.append(
            spatial_velocity[3:].copy()
        )

        angular_velocities.append(
            spatial_velocity[:3].copy()
        )

        rotations.append(rotation.copy())
        phases.append(phase)

        mujoco.mj_step(model, data)

# Convert recorded data into arrays.
t = np.asarray(timestamps)
imu = np.asarray(measurements)
vel = np.asarray(velocities)
omega = np.asarray(angular_velocities)
rot = np.asarray(rotations)
phase = np.asarray(phases)

# Differentiate at the full 500 Hz physics rate.
acc_world = np.gradient(
    vel, dt, axis=0, edge_order=2
)

# World-frame acceleration -> local specific force.
acc_ref = np.einsum(
    "nji,nj->ni",
    rot,
    acc_world - gravity
)

gyro_ref = np.einsum(
    "nji,nj->ni",
    rot,
    omega
)

reference = np.concatenate(
    [acc_ref, gyro_ref], axis=1
)

# Select uniformly spaced 250 Hz measurements.
# Exclude endpoints from numerical differentiation.
indices = np.arange(2, len(t) - 1, STRIDE)

t = t[indices]
imu = imu[indices]
reference = reference[indices]
phase = phase[indices]

error = imu - reference

assert np.isfinite(imu).all()
assert np.isfinite(reference).all()

names = ["Ax", "Ay", "Az", "Gx", "Gy", "Gz"]

np.set_printoptions(
    precision=8,
    suppress=False,
    linewidth=140
)

print("\n" + "=" * 65)
print("SAMPLING VALIDATION")
print("=" * 65)

intervals = np.diff(t)

print("Total samples:", len(t))
print("Mean sampling interval:", intervals.mean())
print("Actual sampling frequency:", 1.0 / intervals.mean())
print("Minimum interval:", intervals.min())
print("Maximum interval:", intervals.max())
print("Interval std:", intervals.std())
print("All finite:", np.isfinite(imu).all())


def report(label, errors):

    bias = errors.mean(axis=0)
    variance = errors.var(axis=0, ddof=1)
    std = errors.std(axis=0, ddof=1)
    rmse = np.sqrt(np.mean(errors ** 2, axis=0))

    covariance = np.cov(errors, rowvar=False)

    print("\n" + "=" * 65)
    print(label)
    print("=" * 65)

    print("Samples:", len(errors))

    print(
        f"{'Axis':<5} {'Bias':>14} "
        f"{'Variance':>14} {'Std Dev':>14} {'RMSE':>14}"
    )

    for i, name in enumerate(names):

        print(
            f"{name:<5} "
            f"{bias[i]:14.6e} "
            f"{variance[i]:14.6e} "
            f"{std[i]:14.6e} "
            f"{rmse[i]:14.6e}"
        )

    print("\nAccelerometer covariance (3x3):")
    print(covariance[:3, :3])

    print("\nGyroscope covariance (3x3):")
    print(covariance[3:, 3:])

    print("\nCombined covariance (6x6):")
    print(covariance)

    filename = label.lower().replace(" ", "_")

    np.savetxt(
        OUTPUT / f"{filename}_covariance.csv",
        covariance,
        delimiter=","
    )


for label, _, _, _ in sequence:

    mask = phase == label

    # Exclude the first 0.5 seconds of each phase
    # from the steady-phase statistics.
    first_time = t[mask][0]
    mask &= t >= first_time + 0.5

    report(label, error[mask])

report("ALL MOTION", error)

# Save the raw measurements, reference and errors.
header = (
    ["timestamp", "phase"]
    + [f"imu_{n}" for n in names]
    + [f"ref_{n}" for n in names]
    + [f"error_{n}" for n in names]
)

import csv

with open(OUTPUT / "imu_validation.csv", "w", newline="") as f:

    writer = csv.writer(f)
    writer.writerow(header)

    for i in range(len(t)):

        writer.writerow(
            [t[i], phase[i]]
            + imu[i].tolist()
            + reference[i].tolist()
            + error[i].tolist()
        )

print("\nOutput directory:", OUTPUT)
print("IMU_QUANTITATIVE_VALIDATION_COMPLETE")
