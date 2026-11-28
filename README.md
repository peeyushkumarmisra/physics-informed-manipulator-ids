# Physics-Informed Intrusion Detection for Industrial Manipulators

Detects False Data Injection Attacks (FDIA) on a 7-DOF KUKA LBR iiwa running ROS 2, without being fooled by slow mechanical wear. MSc Robotics dissertation prototype (University of Bristol, 2026).

![Combined experiment: residual, dual EWMA, adaptive threshold and detected attacks](exp_combined.png)

## Problem
A man-in-the-middle on an internal ROS 2 network can subtly bias joint telemetry. Static residual thresholds fail in practice: as joints wear, the normal residual drifts upward, operators widen the threshold, and attacks slip through.

## Approach
- **Physics model:** an Extended Kalman Filter on rigid-body dynamics M(q)q̈ + C(q,q̇)q̇ + G(q), computed with Pinocchio (CRBA + RNEA) from the robot URDF and driven by the commanded torque, so unmodelled effects show up in the residual.
- **Dual-timescale EWMA:** a slow filter (λ = 0.005) tracks friction wear; a fast filter (λ = 0.2) catches sudden injections. An adaptive 3σ envelope is computed after a burn-in period.
- **Context-aware:** a task-context topic switches the payload model (loaded vs unloaded) so pick-and-place does not raise false alarms.
- **Real-time C++:** ROS 2 Jazzy node at 100 Hz with no dynamic heap allocation in the control step.

## Results (Gazebo, 185 s run, elbow joint)
| Metric | Static threshold | This IDS |
|---|---|---|
| False-positive rate during active wear | > 14 % | **0.55 %** |
| Attack onsets detected | – | **5 / 5** |
| Detection latency | – | **20–30 ms (mean 25 ms)** |

Scenario: calibration → nominal tracking → isolated attack → periodic attacks while a custom Gazebo plugin ramps up joint friction.

## Repository layout
| Package | Role |
|---|---|
| `src/context_aware_ids` | C++ IDS node: `robot_model` (Pinocchio), `ekf_estimator`, `dual_ewma`, `ids_node` |
| `src/vulnerable_controller` | Joint controller plus an attacker node that injects FDIA offsets on a schedule (with ground-truth topic) |
| `src/ids_experiments` | Task planner: pick-and-place via ikpy IK with randomised payload mass/inertia |
| `src/custom_gazebo_plugins` | `friction_drift` plugin simulating gradual joint wear |
| `src/ids_bringup` | Launch file and results plotting |
| `src/iiwa_description` | iiwa URDF, ros2_control and Gazebo configs |

## Run
Built and run inside the provided Dev Container (`.devcontainer/`, Ubuntu 24.04 + ROS 2 Jazzy):
```bash
colcon build --symlink-install && source install/setup.bash
./run_exp.sh          # launches the experiment, then plots experiment_data.csv
```

## Limitations and next steps
- Validated in simulation only; Gazebo's `/joint_states` effort field was unreliable, so measured torque feedback was not used.
- A cleaner v2 (controller ported to a C++ `ros2_control` plugin) is in progress.

**Stack:** C++17 · ROS 2 Jazzy · Pinocchio · Eigen · Gazebo · Python · Docker
