import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
RESULTS = BASE / "results"

estimate_file = RESULTS / "state_estimate.txt"
gt_file = RESULTS / "vicon_groundtruth.csv"

# Read OpenVINS: timestamp, quaternion, position
est_data = []
with estimate_file.open() as f:
    for line in f:
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        values = np.fromstring(line, sep=" ")
        if len(values) >= 8:
            est_data.append(values[:8])

est_data = np.asarray(est_data)
est_data = est_data[est_data[:, 0] > 1e9]
est_t = est_data[:, 0]
est_p = est_data[:, 5:8]

# Read Vicon ground truth
gt = pd.read_csv(gt_file)
gt_t = gt["timestamp"].to_numpy()
gt_p = gt[["x", "y", "z"]].to_numpy()

# Match each estimate with its nearest Vicon sample
indices = np.searchsorted(gt_t, est_t)
indices = np.clip(indices, 1, len(gt_t) - 1)

left = indices - 1
right = indices
choose_right = np.abs(gt_t[right] - est_t) < np.abs(gt_t[left] - est_t)
nearest = np.where(choose_right, right, left)

time_error = np.abs(gt_t[nearest] - est_t)
valid = time_error <= 0.02

est_t = est_t[valid]
est_p = est_p[valid]
matched_gt = gt_p[nearest[valid]]
matched_gt_t = gt_t[nearest[valid]]

if len(est_t) < 100:
    raise RuntimeError(
        f"Only {len(est_t)} matched samples. Check timestamps before evaluation."
    )

# Rigid SE(3) alignment: Vicon -> OpenVINS (NO scale adjustment)
source_mean = matched_gt.mean(axis=0)
target_mean = est_p.mean(axis=0)

X = matched_gt - source_mean
Y = est_p - target_mean

U, singular_values, Vt = np.linalg.svd(X.T @ Y)
D = np.eye(3)
D[2, 2] = np.linalg.det(U @ Vt)
R = U @ D @ Vt

aligned_gt = X @ R + target_mean

# Absolute Trajectory Error (position RMSE)
ate_each = np.linalg.norm(est_p - aligned_gt, axis=1)
ate_rmse = np.sqrt(np.mean(ate_each ** 2))
ate_mean = np.mean(ate_each)
ate_median = np.median(ate_each)
ate_max = np.max(ate_each)

# Relative Pose Error: translational component, 1-second interval
rpe_errors = []
rpe_actual_intervals = []

for i in range(len(est_t)):
    target_time = est_t[i] + 1.0
    j = np.searchsorted(est_t, target_time)

    if j >= len(est_t):
        continue

    if abs(est_t[j] - target_time) > 0.05:
        continue

    est_delta = est_p[j] - est_p[i]
    gt_delta = aligned_gt[j] - aligned_gt[i]

    rpe_errors.append(np.linalg.norm(est_delta - gt_delta))
    rpe_actual_intervals.append(est_t[j] - est_t[i])

rpe_errors = np.asarray(rpe_errors)

if len(rpe_errors) == 0:
    raise RuntimeError("No valid 1-second RPE pairs found.")

rpe_rmse = np.sqrt(np.mean(rpe_errors ** 2))
rpe_mean = np.mean(rpe_errors)

# Save matched trajectory
matched = pd.DataFrame({
    "timestamp": est_t,
    "vicon_timestamp": matched_gt_t,
    "estimate_x": est_p[:, 0],
    "estimate_y": est_p[:, 1],
    "estimate_z": est_p[:, 2],
    "aligned_vicon_x": aligned_gt[:, 0],
    "aligned_vicon_y": aligned_gt[:, 1],
    "aligned_vicon_z": aligned_gt[:, 2],
    "ate_position_error_m": ate_each
})
matched.to_csv(RESULTS / "matched_trajectories.csv", index=False)

# Save numerical results
with (RESULTS / "evaluation_metrics.txt").open("w") as f:
    f.write("OpenVINS - Vicon trajectory evaluation\n")
    f.write("Dataset: Vicon Room 1, V1_01_easy\n")
    f.write("Alignment: rigid SE(3), no scale adjustment\n")
    f.write("ATE: translational RMSE after alignment\n")
    f.write("RPE: translational RMSE at approximately 1 second\n\n")
    f.write(f"Matched samples: {len(est_t)}\n")
    f.write(f"Time range: {est_t[0]:.6f} to {est_t[-1]:.6f}\n")
    f.write(f"ATE RMSE: {ate_rmse:.6f} m\n")
    f.write(f"ATE mean: {ate_mean:.6f} m\n")
    f.write(f"ATE median: {ate_median:.6f} m\n")
    f.write(f"ATE maximum: {ate_max:.6f} m\n")
    f.write(f"RPE 1-second RMSE: {rpe_rmse:.6f} m\n")
    f.write(f"RPE 1-second mean: {rpe_mean:.6f} m\n")
    f.write(f"RPE valid pairs: {len(rpe_errors)}\n")

# Plot 1: XY trajectory
plt.figure(figsize=(9, 7))
plt.plot(aligned_gt[:, 0], aligned_gt[:, 1], label="Vicon ground truth")
plt.plot(est_p[:, 0], est_p[:, 1], label="OpenVINS estimate")
plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.title("OpenVINS vs Vicon - XY trajectory")
plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig(RESULTS / "plots/trajectory_xy.png", dpi=180)
plt.close()

# Plot 2: 3D trajectory
fig = plt.figure(figsize=(9, 7))
ax = fig.add_subplot(111, projection="3d")
ax.plot(aligned_gt[:, 0], aligned_gt[:, 1], aligned_gt[:, 2],
        label="Vicon ground truth")
ax.plot(est_p[:, 0], est_p[:, 1], est_p[:, 2],
        label="OpenVINS estimate")
ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")
ax.set_zlabel("Z (m)")
ax.set_title("OpenVINS vs Vicon - 3D trajectory")
ax.legend()
plt.tight_layout()
plt.savefig(RESULTS / "plots/trajectory_3d.png", dpi=180)
plt.close()

# Plot 3: ATE over time
plt.figure(figsize=(10, 5))
plt.plot(est_t - est_t[0], ate_each)
plt.xlabel("Elapsed time (s)")
plt.ylabel("Position error (m)")
plt.title("Absolute Trajectory Error over time")
plt.grid(True)
plt.tight_layout()
plt.savefig(RESULTS / "plots/ate_over_time.png", dpi=180)
plt.close()

print("\nEvaluation completed.")
print(f"Matched samples: {len(est_t)}")
print(f"ATE RMSE: {ate_rmse:.6f} m")
print(f"ATE mean: {ate_mean:.6f} m")
print(f"ATE median: {ate_median:.6f} m")
print(f"ATE maximum: {ate_max:.6f} m")
print(f"RPE 1-second RMSE: {rpe_rmse:.6f} m")
print(f"RPE 1-second mean: {rpe_mean:.6f} m")
print(f"RPE valid pairs: {len(rpe_errors)}")
print("\nSaved metrics:", RESULTS / "evaluation_metrics.txt")
print("Saved plots:", RESULTS / "plots/")
