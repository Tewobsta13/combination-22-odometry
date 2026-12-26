# Combination 22 — Visual Odometry

This repository contains the experimental work for Combination 22 of the Odometry assignment.

The practical implementation reproduces OpenVINS, a visual-inertial state estimation framework, using the Vicon Room 1 benchmark sequence. The assignment also includes research analysis and comparison of OpenVINS and Kimera-VIO.

## 1. Methods Studied

- **OpenVINS:** Visual-inertial estimation using an Extended Kalman Filter.
- **Kimera-VIO:** Visual-inertial odometry using a factor-graph-based approach.

Original implementations:
- https://github.com/rpng/open_vins
- https://github.com/MIT-SPARK/Kimera

## 2. Experimental Environment

| Component | Configuration |
|---|---|
| Operating System | Ubuntu 22.04.5 LTS (WSL2) |
| ROS 2 | Humble |
| Processor | AMD Ryzen 7 5825U |
| Available WSL Memory | 6.7 GiB |
| Python | 3.10.12 |
| Implementation | OpenVINS |
| Dataset | Vicon Room 1 — V1_01_easy |

OpenVINS repository commit:

`69488123ed9362dd44b6f28e7f4680abbff1442b`

## 3. Repository Structure

```text
combination-22-odometry/
├── configs/
│   ├── estimator_config.yaml
│   ├── kalibr_imu_chain.yaml
│   └── kalibr_imucam_chain.yaml
├── scripts/
│   └── evaluate_openvins.py
├── results/
│   ├── evaluation_metrics.txt
│   ├── matched_trajectories.csv
│   ├── state_estimate.txt
│   ├── vicon_groundtruth.csv
│   └── plots/
├── evidence/
├── ros2_visualizer_output_paths.patch
└── README.md
```

## 4. Experimental Procedure

The OpenVINS ROS 2 implementation was launched using the stereo EuRoC configuration.

The Vicon Room 1 — V1_01_easy benchmark sequence was played as a ROS 2 bag.

The estimator generated a state trajectory. Vicon ground-truth poses were extracted separately and matched with the estimated trajectory using timestamps.

The evaluation script performs rigid SE(3) alignment without scale correction and computes:

- Absolute Trajectory Error (ATE)
- One-second Relative Pose Error (RPE)

## 5. Experimental Results

| Metric | Result |
|---|---:|
| Matched samples | 2,783 |
| ATE RMSE | 0.194197 m |
| ATE mean | 0.173339 m |
| ATE median | 0.160683 m |
| ATE maximum | 0.515078 m |
| 1-second RPE RMSE | 0.067245 m |
| 1-second RPE mean | 0.053869 m |
| Valid RPE pairs | 2,745 |

## 6. Trajectory and Error Plots

### ATE over time

![ATE over time](results/plots/ate_over_time.png)

### 3D trajectory

![3D trajectory](results/plots/trajectory_3d.png)

### XY trajectory

![XY trajectory](results/plots/trajectory_xy.png)

## 7. Reproduction

### Requirements

- Ubuntu 22.04
- ROS 2 Humble
- OpenVINS
- Python 3 with NumPy
- Vicon Room 1 benchmark dataset

### Launch OpenVINS

```bash
source /opt/ros/humble/setup.bash
source ~/odometry_ws/install/setup.bash

ros2 launch ov_msckf subscribe.launch.py config:=euroc_mav rviz_enable:=true save_total_state:=true
```

### Play the dataset

In a second terminal:

```bash
source /opt/ros/humble/setup.bash

ros2 bag play ~/odometry_ws/datasets/vicon_room1/V1_01_easy/V1_01_easy_ros2_humble --rate 1.0
```

### Run evaluation

```bash
python3 scripts/evaluate_openvins.py
```

Note: The evaluation script currently uses experiment output paths configured for the original workspace. Those paths may need adjustment when reproducing the experiment elsewhere.

## 8. Notes and Limitations

- The benchmark dataset is not included in this repository.
- The original OpenVINS implementation is maintained by its authors.
- These results are from our own experiment, not the published paper's results.
- RViz screen-recording evidence will be added to the `evidence/` directory.

## 9. References

1. P. Geneva, K. Eckenhoff, W. Lee, Y. Yang, and G. Huang, "OpenVINS: A Research Platform for Visual-Inertial Estimation," IEEE International Conference on Robotics and Automation (ICRA), 2020.

2. A. Rosinol, M. Abate, Y. Chang, and L. Carlone, "Kimera: An Open-Source Library for Real-Time Metric-Semantic Localization and Mapping," IEEE International Conference on Robotics and Automation (ICRA), 2020.

## RViz Experiment Recording

The following video documents the OpenVINS experiment, including the RViz visualization during the Vicon Room 1 `V1_01_easy` sequence.

[Watch the OpenVINS RViz experiment recording](evidence/openvins_rviz_demo.mp4)
