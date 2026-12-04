import csv
import json
import math
from pathlib import Path

import numpy as np

# ============================================================
# CHANGE ONLY THESE TWO FILENAMES
# ============================================================

STEERING_CSV = "steering_100hz_mpc.csv"
DYNAMICS_CSV = "f1_vehicle_dynamics_100hz.csv"

# ============================================================
# CONFIRMED MUJOCO PHYSICAL PARAMETERS
# ============================================================

MASS = 746.0
YAW_INERTIA = 2083.158
LF = 1.804826
LR = 1.795174

# ============================================================
# CALIBRATION SETTINGS
# ============================================================

MIN_SPEED = 4.0
MAX_SIDESLIP_DEG = 5.0
MAX_STEERING_RAD = 0.22

# 11 samples at approximately 100 Hz.
DERIVATIVE_WINDOW = 11

# First lap for fitting; second lap for checking the fit.
TRAIN_WINDOW = (5.0, 43.0)
VALIDATION_WINDOW = (49.0, 87.0)


def load_csv(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))

    if not rows:
        raise RuntimeError(f"Empty CSV: {path}")

    return rows


def column(rows, name):
    try:
        return np.array(
            [float(r[name]) for r in rows],
            dtype=float
        )
    except KeyError as e:
        raise RuntimeError(
            f"Missing CSV column: {name}"
        ) from e


def smooth_derivative(time, values, window=11):
    """
    Estimate the first derivative using a local linear fit.
    Avoid raw adjacent-sample differentiation noise.
    """

    output = np.full(len(values), np.nan)
    half = window // 2

    for i in range(half, len(values) - half):
        t = time[i-half:i+half+1]
        y = values[i-half:i+half+1]

        if not np.all(np.isfinite(y)):
            continue

        centered = t - t[half]

        # Local least-squares slope.
        A = np.column_stack([
            centered,
            np.ones(len(centered))
        ])

        slope, _ = np.linalg.lstsq(
            A, y, rcond=None
        )[0]

        output[i] = slope

    return output


def rmse(actual, predicted):
    return float(
        np.sqrt(np.mean((actual - predicted) ** 2))
    )


def report(name, mask, X, y, coefficients, scale):
    prediction = X[mask] @ coefficients

    ay_actual = y[mask, 0]
    yaw_actual = y[mask, 1] / scale

    ay_pred = prediction[:, 0]
    yaw_pred = prediction[:, 1] / scale

    print(f"\n{name}")
    print("-" * 45)
    print("Samples:", int(mask.sum()))

    print(
        "Lateral acceleration RMSE:",
        f"{rmse(ay_actual, ay_pred):.4f} m/s²"
    )

    print(
        "Yaw acceleration RMSE:",
        f"{rmse(yaw_actual, yaw_pred):.4f} rad/s²"
    )

    print(
        "Zero-force lateral RMSE:",
        f"{rmse(ay_actual, np.zeros_like(ay_actual)):.4f} m/s²"
    )

    print(
        "Zero-force yaw RMSE:",
        f"{rmse(yaw_actual, np.zeros_like(yaw_actual)):.4f} rad/s²"
    )


def main():
    print("\nF1 DYNAMIC BICYCLE CALIBRATION")
    print("=" * 50)

    steering_rows = load_csv(STEERING_CSV)
    dynamics_rows = load_csv(DYNAMICS_CSV)

    ts = column(steering_rows, "simulation_time_s")
    td = column(dynamics_rows, "time_s")

    if np.any(np.diff(ts) <= 0) or np.any(np.diff(td) <= 0):
        raise RuntimeError(
            "CSV timestamps must be strictly increasing"
        )

    fl = column(steering_rows, "FL_actual_rad")
    fr = column(steering_rows, "FR_actual_rad")

    steer = 0.5 * (fl + fr)

    # Synchronize steering with vehicle measurements.
    delta = np.interp(td, ts, steer)

    # Nearest sample for discrete contact flags.
    indices = np.searchsorted(ts, td)
    indices = np.clip(indices, 1, len(ts)-1)

    left = indices - 1
    use_left = (
        np.abs(td - ts[left])
        <= np.abs(td - ts[indices])
    )
    indices = np.where(use_left, left, indices)

    fl_contacts = column(
        steering_rows,
        "FL_ground_detected_contact_count"
    )[indices]

    fr_contacts = column(
        steering_rows,
        "FR_ground_detected_contact_count"
    )[indices]

    vx = column(dynamics_rows, "forward_mps")
    vy = column(dynamics_rows, "lateral_mps")
    yaw = column(dynamics_rows, "yaw_rate_rad_s")
    beta = column(dynamics_rows, "sideslip_deg")

    # Smoothed derivatives.
    vy_dot = smooth_derivative(
        td, vy, DERIVATIVE_WINDOW
    )
    yaw_dot = smooth_derivative(
        td, yaw, DERIVATIVE_WINDOW
    )

    # Body-frame lateral acceleration:
    # ay = vy_dot + vx * yaw_rate
    ay = vy_dot + vx * yaw

    safe_vx = np.maximum(vx, 0.5)

    # Match the equations in DynamicBicycleModel.cpp.
    alpha_f = delta - np.arctan2(
        vy + LF * yaw,
        safe_vx
    )

    alpha_r = -np.arctan2(
        vy - LR * yaw,
        safe_vx
    )

    # Model:
    #
    # ay = Cf*alpha_f*cos(delta)/m + Cr*alpha_r/m
    #
    # yaw_dot = (
    #     LF*Cf*alpha_f*cos(delta) - LR*Cr*alpha_r
    # ) / Iz

    front = alpha_f * np.cos(delta)
    rear = alpha_r

    # Balance yaw and lateral equations in the fit.
    yaw_scale = YAW_INERTIA / (MASS * LF)

    # Each time sample contributes two equations.
    # Matrix shape: [samples, 2 equations, 2 parameters]
    X = np.empty((len(td), 2, 2))

    X[:, 0, 0] = front / MASS
    X[:, 0, 1] = rear / MASS

    X[:, 1, 0] = yaw_scale * LF * front / YAW_INERTIA
    X[:, 1, 1] = -yaw_scale * LR * rear / YAW_INERTIA

    y = np.column_stack([
        ay,
        yaw_scale * yaw_dot
    ])

    valid = (
        np.isfinite(vx)
        & np.isfinite(vy)
        & np.isfinite(yaw)
        & np.isfinite(delta)
        & np.isfinite(ay)
        & np.isfinite(yaw_dot)
        & (vx >= MIN_SPEED)
        & (np.abs(beta) <= MAX_SIDESLIP_DEG)
        & (np.abs(delta) <= MAX_STEERING_RAD)
        & (fl_contacts > 0)
        & (fr_contacts > 0)
    )

    train = (
        valid
        & (td >= TRAIN_WINDOW[0])
        & (td <= TRAIN_WINDOW[1])
    )

    test = (
        valid
        & (td >= VALIDATION_WINDOW[0])
        & (td <= VALIDATION_WINDOW[1])
    )

    print("Total dynamics samples:", len(td))
    print("Valid samples:", int(valid.sum()))
    print("Training samples:", int(train.sum()))
    print("Validation samples:", int(test.sum()))

    if train.sum() < 100 or test.sum() < 100:
        raise RuntimeError(
            "Insufficient valid samples. "
            "Collect more low-slip driving data."
        )

    # Convert to ordinary least-squares matrix.
    X_train = X[train].reshape(-1, 2)
    y_train = y[train].reshape(-1)

    # Scale parameter columns for numerical conditioning.
    PARAMETER_SCALE = 80000.0
    A = X_train * PARAMETER_SCALE

    condition = np.linalg.cond(A)
    rank = np.linalg.matrix_rank(A)

    if rank < 2 or condition > 1000:
        raise RuntimeError(
            f"Poor parameter identifiability: "
            f"rank={rank}, condition={condition:.2f}. "
            "Collect more varied steering excitation."
        )

    # Robust iterative reweighted least squares (Huber-like).
    weights = np.ones(len(y_train))

    for _ in range(10):
        sqrt_w = np.sqrt(weights)

        scaled_parameters = np.linalg.lstsq(
            A * sqrt_w[:, None],
            y_train * sqrt_w,
            rcond=None
        )[0]

        residual = y_train - A @ scaled_parameters

        median = np.median(residual)
        mad = np.median(np.abs(residual - median))
        robust_sigma = max(1.4826 * mad, 1e-8)

        threshold = 1.345 * robust_sigma

        weights = np.minimum(
            1.0,
            threshold / np.maximum(np.abs(residual), 1e-12)
        )

    cf, cr = scaled_parameters * PARAMETER_SCALE

    print("\nCALIBRATION RESULTS")
    print("=" * 50)
    print(f"Front stiffness Cf = {cf:.2f} N/rad")
    print(f"Rear stiffness  Cr = {cr:.2f} N/rad")
    print(f"Fit matrix condition number = {condition:.2f}")

    if cf <= 0 or cr <= 0:
        print(
            "\nWARNING: Non-positive stiffness estimated. "
            "Do not use these values in the C++ model."
        )

    coefficients = np.array([cf, cr])

    report(
        "TRAINING RESULTS",
        train, X, y, coefficients, yaw_scale
    )

    report(
        "SECOND-LAP VALIDATION",
        test, X, y, coefficients, yaw_scale
    )

    result = {
        "mass_kg": MASS,
        "yaw_inertia_kg_m2": YAW_INERTIA,
        "front_axle_m": LF,
        "rear_axle_m": LR,
        "front_cornering_stiffness_N_rad": float(cf),
        "rear_cornering_stiffness_N_rad": float(cr),
        "train_samples": int(train.sum()),
        "validation_samples": int(test.sum()),
        "matrix_condition_number": float(condition),
        "note": (
            "Preliminary effective stiffness fit. "
            "Not validated for high sideslip or 28 m/s."
        )
    }

    out = Path("logs/dynamic_bicycle_calibration.json")
    out.parent.mkdir(parents=True, exist_ok=True)

    out.write_text(json.dumps(result, indent=2))

    print("\nSaved:", out)
    print("\nCalibration completed.")
    print("Do not integrate into MPC until validated.")


if __name__ == "__main__":
    main()
