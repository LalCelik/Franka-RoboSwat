"""
Evaluate WLS trajectory prediction under random 3D rotations.

Generate a parabolic ground-truth trajectory, rotate measurements
using random quaternions, fit the trajectory, and compare future
predicted positions against ground truth using position error.
"""

import numpy as np
from scipy.spatial.transform import Rotation
from trajectory_estimators import WLSTrajectoryEstimator

# Reproducible random tests
rng = np.random.default_rng(42)


# Ground-truth trajectory parameters
def ground_truth(t):
    """
    A parabolic trajectory in its original coordinate frame.
    """
    x = 0.5 + 2.0 * t
    y = 0.3 + 0.8 * t
    z = 1.0 + 1.5 * t - 4.9 * t**2

    return np.array([x, y, z])


def random_quaternion():
    """
    Generate a random normalized quaternion.
    scipy returns quaternion in xyzw order.
    """
    q = rng.normal(size=4)
    q /= np.linalg.norm(q)
    return q


def run_test(test_id):
    print(f"\n{'='*55}")
    print(f"TEST {test_id}")
    print(f"{'='*55}")

    # 1. Generate random quaternion
    q = random_quaternion()

    rotation = Rotation.from_quat(q)

    print("Random quaternion (x, y, z, w):")
    print(q)

    # 2. Generate past measurements
    estimator = WLSTrajectoryEstimator(
        window_size=8,
        min_frames=4,
        recency_tau_s=0.10,
    )

    # Eight measurements, ending at t = 0
    past_times = np.linspace(-0.14, 0.0, 8)

    # Apply rotation to the trajectory
    for t in past_times:
        original_point = ground_truth(t)
        rotated_point = rotation.apply(original_point)

        estimator.update(rotated_point, t)

    # 3. Fit plane
    if not estimator.fit_plane():
        print("Plane fitting failed!")
        return

    print("Plane fitting successful!")

    # 4. Predict future trajectory
    prediction = estimator.predict(
        horizon_s=0.20,
        dt_step=0.004,
    )

    if prediction is None:
        print("Prediction failed!")
        return

    # 5. Randomly select three future points
    future_indices = rng.choice(
        np.arange(1, len(prediction.times)),
        size=3,
        replace=False,
    )

    future_indices.sort()

    print("\nSelected trajectory points:")
    print("-" * 55)

    errors = []

    for idx in future_indices:
        t = prediction.times[idx]

        predicted = prediction.positions[idx]

        # Ground truth, transformed by the same quaternion
        expected = rotation.apply(ground_truth(t))

        error = np.linalg.norm(predicted - expected)
        errors.append(error)

        print(f"\nTime: {t:.4f} s")

        print("Predicted:")
        print(predicted)

        print("Ground truth:")
        print(expected)

        print(f"Position error: {error:.6f} m")

    print("\nTest summary:")
    print(f"Mean error: {np.mean(errors):.6f} m")
    print(f"Max error:  {np.max(errors):.6f} m")


# Run three independent quaternion tests
for i in range(1, 4):
    run_test(i)
