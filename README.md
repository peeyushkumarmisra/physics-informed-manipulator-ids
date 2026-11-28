# Physics-Informed Intrusion Detection for Industrial Manipulators

Detects False Data Injection Attacks (FDIA) on a 7-DOF KUKA LBR iiwa running ROS 2, without being fooled by slow mechanical wear. MSc Robotics dissertation (University of Bristol, 2026); this branch holds the submitted v1.0 code.

![Combined experiment: residual, dual EWMA, adaptive threshold and detected attacks](exp_combined.png)

## Problem
A man-in-the-middle on an internal ROS 2 network can subtly bias joint telemetry. Static residual thresholds fail in practice: as joints wear, the normal residual drifts upward, operators widen the threshold, and attacks slip through.

## Approach
- **Physics residual:** a generalised momentum observer on the arm's rigid-body dynamics, with the mass matrix from Pinocchio's CRBA and Coriolis/gravity terms from RNEA, driven by the controller's commanded torque. Anything the model does not explain shows up in the residual.
- **Online parameter tracking:** an Extended Kalman Filter estimates per-joint viscous friction and payload mass; its updates are frozen while the alarm is raised, so an attack is not learned as wear.
- **Dual-timescale EWMA:** a slow filter (λ = 0.005) follows friction wear, a fast filter (λ = 0.2) reacts to sudden injections, and an alarm fires when they separate by more than an adaptive 3σ limit set after a 30 s burn-in.
- **Context-aware:** a task-context topic switches the payload model (loaded vs unloaded) during pick-and-place.
- **ROS 2 C++ node** at 100 Hz, plus a stale-telemetry check that alarms if joint states stop arriving.

## Results (Gazebo, 185 s run, elbow joint)
| Metric | Static threshold | This IDS |
|---|---|---|
| False-positive rate during active wear | > 14 % | **0.55 %** |
| Attack onsets detected | – | **5 / 5** |
| Detection latency | – | **20–30 ms (mean 25 ms)** |

Scenario: calibration → nominal tracking → isolated attack → periodic attacks while a custom Gazebo plugin ramps up joint friction. Raw log: `experiment_data.csv`.

## Repository layout
| Package | Role |
|---|---|
| `src/context_aware_ids` | C++ IDS node: `robot_model` (Pinocchio), `ekf_estimator`, `dual_ewma`, `ids_node` |
| `src/vulnerable_controller` | PD joint controller plus an attacker node that injects FDIA offsets on a schedule (with a ground-truth topic) |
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

## Limitations (v1.0)
- Validated in simulation only, on one joint and one run; Gazebo's `/joint_states` effort field was unreliable, so measured torque was not used.
- Found in a post-submission review: the observer uses C(q,q̇)q̇ where the momentum dynamics need Cᵀ(q,q̇)q̇; the EKF's estimates are not fed back into the observer; and the loop uses dynamically sized Eigen matrices, so it allocates memory every cycle. A rewrite that addresses these is in progress.

**Stack:** C++17 · ROS 2 Jazzy · Pinocchio · Eigen · Gazebo · Python · Docker
