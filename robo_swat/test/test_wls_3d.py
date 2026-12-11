"""
Compare quadratic trajectory prediction using 3 and 6 measurements
across three trajectories. Evaluate future extrapolation accuracy
using RMSE and visualize predictions against ground truth.
"""

import numpy as np
import matplotlib.pyplot as plt

rng = np.random.default_rng(7)

PREDICTION_TIME = 0.5


# --------------------------------------------------
# 1. Define the three actual trajectories
# --------------------------------------------------


def get_true_position(trajectory_id, t):

    x = t - 1.0

    if trajectory_id == 0:
        y = x**2

    elif trajectory_id == 1:
        y = -(x**2)

    elif trajectory_id == 2:
        y = x**3

    z = np.zeros_like(x)

    return np.column_stack((x, y, z))


trajectory_names = ["y = x^2", "y = -x^2", "y = x^3"]


# --------------------------------------------------
# 2. Your prediction algorithm
# --------------------------------------------------


def predict_traj(detected_pt, t_future):

    points = np.array(detected_pt)

    X = points[:, 0]
    Y = points[:, 1]
    Z = points[:, 2]
    t = points[:, 3]

    coeff_x = np.polyfit(t, X, 2)
    coeff_y = np.polyfit(t, Y, 2)
    coeff_z = np.polyfit(t, Z, 2)

    X_pred = np.polyval(coeff_x, t_future)
    Y_pred = np.polyval(coeff_y, t_future)
    Z_pred = np.polyval(coeff_z, t_future)

    return np.column_stack((X_pred, Y_pred, Z_pred))


# --------------------------------------------------
# 3. Run experiment
# --------------------------------------------------

fig, axes = plt.subplots(1, 3, figsize=(18, 5))

all_results = []

for i in range(3):

    # Generate 6 random detection timestamps
    candidate_times = np.linspace(0, 2, 101)

    t_six = np.sort(rng.choice(candidate_times, size=6, replace=False))

    # Generate actual detected positions
    detected = get_true_position(i, t_six)

    # Store as [X, Y, Z, timestamp]
    detected_pt = np.column_stack((detected, t_six))

    # Select 3 points from the same 6
    middle_index = rng.choice(np.arange(1, 5))

    indices_three = np.array([0, middle_index, 5])

    detected_three = detected_pt[indices_three]

    detected_six = detected_pt

    # Generate prediction timestamps
    t_future = np.linspace(t_six.min(), t_six.max() + PREDICTION_TIME, 150)

    # Predict using 3 points
    prediction_three = predict_traj(detected_three, t_future)

    # Predict using 6 points
    prediction_six = predict_traj(detected_six, t_future)

    # Ground truth
    actual = get_true_position(i, t_future)

    # Calculate 3D position error
    error_three = np.linalg.norm(prediction_three - actual, axis=1)

    error_six = np.linalg.norm(prediction_six - actual, axis=1)

    # Evaluate future extrapolation only
    future_mask = t_future > t_six.max()

    rmse_three = np.sqrt(np.mean(error_three[future_mask] ** 2))

    rmse_six = np.sqrt(np.mean(error_six[future_mask] ** 2))

    all_results.append((rmse_three, rmse_six))

    # --------------------------------------------------
    # 4. Print results
    # --------------------------------------------------

    print(f"\n{trajectory_names[i]}")
    print("-" * 40)

    print("3-point timestamps:", np.round(detected_three[:, 3], 3))

    print("6-point timestamps:", np.round(detected_six[:, 3], 3))

    print(f"3-point RMSE: {rmse_three:.6f} m")
    print(f"6-point RMSE: {rmse_six:.6f} m")

    # --------------------------------------------------
    # 5. Plot in 2D
    # --------------------------------------------------

    ax = axes[i]

    # Actual trajectory over the full interval
    t_true = np.linspace(0, 2.5, 300)

    true_path = get_true_position(i, t_true)

    ax.plot(true_path[:, 0], true_path[:, 1], color="black", label="Actual trajectory")

    # 3-point prediction
    ax.plot(
        prediction_three[:, 0],
        prediction_three[:, 1],
        "--",
        color="red",
        label="3-point prediction",
    )

    # 6-point prediction
    ax.plot(
        prediction_six[:, 0],
        prediction_six[:, 1],
        "--",
        color="green",
        label="6-point prediction",
    )

    # All 6 measurements
    ax.scatter(
        detected_six[:, 0],
        detected_six[:, 1],
        color="blue",
        label="6 measurements",
        zorder=3,
    )

    # Highlight 3 selected measurements
    ax.scatter(
        detected_three[:, 0],
        detected_three[:, 1],
        color="red",
        marker="x",
        s=100,
        label="3 selected points",
        zorder=4,
    )

    # Mark the end of observed data
    ax.axvline(
        t_six.max() - 1.0, color="gray", linestyle=":", label="Prediction starts"
    )

    ax.set_title(
        f"{trajectory_names[i]}\n"
        f"3-point RMSE: {rmse_three:.4f} m\n"
        f"6-point RMSE: {rmse_six:.4f} m"
    )

    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")

    ax.grid(True)
    ax.axis("equal")
    ax.legend(fontsize=7)


plt.tight_layout()
plt.show()


# --------------------------------------------------
# 6. Overall comparison
# --------------------------------------------------

print("\nOVERALL RESULTS")
print("=" * 40)

for i, (rmse_three, rmse_six) in enumerate(all_results):

    print(f"\n{trajectory_names[i]}")
    print(f"3 points: {rmse_three:.6f} m")
    print(f"6 points: {rmse_six:.6f} m")
