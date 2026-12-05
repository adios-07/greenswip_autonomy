# GreenSwip ROS 2 Autonomy Sprint

Three modules of a ROS 2 autonomy pipeline: **localisation** (A), **camera-based steering with safety stops** (B), and **Nav2 planning with an abortable waypoint mission** (C).

Everything runs on ROS 2 Jazzy using the provided mock nodes and RViz2. No Gazebo or URDF is needed.

## Setup

```bash
sudo apt install ros-jazzy-robot-localization ros-jazzy-nav2-bringup \
                 ros-jazzy-nav2-simple-commander ros-jazzy-rviz2 python3-opencv
source /opt/ros/jazzy/setup.bash    # in every terminal
```

---

## Module A: Localisation and TF

The mock publishes wheel odometry and IMU data. An EKF (`robot_localization`) fuses them into `/odometry/filtered` and the `odom → base_footprint` transform.

```bash
cd module_a
ros2 launch module_a.launch.py          # mock sensors + imu_link TF + EKF + RViz2
ros2 topic hz /odometry/filtered        # second terminal
```

To see the original problem: `python3 mock_sensors.py`, then in another terminal `ros2 run robot_localization ekf_node --ros-args --params-file ekf_buggy.yaml`.

### What was wrong and how it was fixed

| Problem in the provided setup | Fix (`ekf_fixed.yaml`, `module_a.launch.py`) |
|---|---|
| IMU messages use the frame `imu_link`, but nothing published it, so the EKF dropped every IMU message | Static `base_footprint → imu_link` transform in the launch file |
| Odom yaw was fused, but the mock never sets an orientation, so the heading stayed stuck near 0° while the vehicle drove a circle | Odom yaw no longer fused; heading comes from the IMU yaw rate |
| Odom velocities were fused with zero covariance, which means "trust completely" | Only odom x, y (covariance set) and forward speed are fused |
| IMU acceleration with a constant bias was fused, which causes drift | Not fused |
| `sensor_timeout: 0.01` | `0.034`, matching the 30 Hz filter rate |

The mock and the EKF start from the same launch file, so the heading starts in sync.

### Before vs after

| | Before | After |
|---|---|---|
| `ros2 topic hz /odometry/filtered` | 30.000 Hz, std dev 0.00022 s | 30.000 Hz, std dev 0.00019 s |
| Terminal warnings | none printed. The fault appeared on `/diagnostics` as `odometry/filtered topic status: No events recorded` (ERROR) | none |
| TF tree | `imu_link` missing | `odom → base_footprint → {base_link, imu_link}` |
| Heading vs true heading | stuck near 1°, off by up to 171° | follows the circle, within 1° |

Raw measurements are in `module_a/results/`.

**Assumption:** `imu_link` sits at the vehicle origin with no rotation, since the mock gives no mounting position.

---

## Module B: Camera to steering

`vision_control_starter.py` reads `sample_path.mp4` as a camera feed, tracks the green cube and publishes `geometry_msgs/Twist` on `/cmd_vel`.

```bash
cd module_b
python3 vision_control_starter.py
ros2 topic echo /cmd_vel geometry_msgs/msg/Twist                                   # second terminal
ros2 topic pub --once -w 1 /manual_override std_msgs/msg/Bool "{data: true}"       # stop now
ros2 topic pub --once -w 1 /manual_override std_msgs/msg/Bool "{data: false}"      # resume
```

### How it works

- **Tracking:** a colour mask finds the cube, and its horizontal offset from the image centre (−1 to +1) sets the steering.
- **Center deadband:** within ±10 % of centre (32 px), steering is exactly 0, so there is no jitter. Outside it, steering ramps up smoothly to the 0.8 rad/s limit.
- **Damping:** steering is smoothed across frames.
- **Turn speed reduction:** full 0.5 m/s when going straight, down to 30 % of that at the sharpest turn.
- **Manual override:** `/manual_override` True publishes an all-zero `Twist` immediately and keeps the vehicle stopped until False.
- **0.5 s watchdog:** a separate timer stops the vehicle if no camera frame arrives for 0.4 s (worst case 0.45 s), for example when the video ends.
- If the target is lost, or the node is stopped with Ctrl-C, it publishes zero.

### Measured on `/cmd_vel`

| Check | Result |
|---|---|
| Limits | max 0.500 m/s, 0.694 rad/s (limits 0.5 / 0.8) |
| Target centred | steering 0.000, speed 0.500 |
| Sharp turn | steering −0.694, speed 0.196 |
| Jitter | steering never flipped direction (499 messages) |
| Override | zero `Twist` 8.9 ms after True; stayed zero until False |
| Watchdog (video ends) | stopped in 457, 457 and 466 ms (3 runs) |

Raw data is in `module_b/results/`.

---

## Module C: Nav2 and Simple Commander

```bash
cd module_c
ros2 launch module_c.launch.py              # mock Nav2 server + RViz2
python3 nav2_commander_task.py              # second terminal: 3-waypoint mission
ros2 topic pub --once -w 1 /pause_nav std_msgs/msg/Bool "{data: true}"   # third terminal: abort
```

### Nav2 configuration (`nav2_params_snippet.yaml`)

- **Planner: Smac Hybrid-A\*** (`nav2_smac_planner::SmacPlannerHybrid`). It plans car-like paths with `minimum_turning_radius: 1.2` and `motion_model_for_search: DUBIN` (forward only), and never through unknown space (`allow_unknown: false`).
- **Controller: Regulated Pure Pursuit** (`nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`):
  - no spinning in place and no reversing, as fits an Ackermann vehicle
  - lookahead 0.6–1.5 m that grows with speed, for smooth tracking
  - slows down on tight curves, near obstacles and when approaching the goal
- **Footprint:** the exact 0.8 × 0.6 m rectangle `[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]` in both costmaps, replacing `robot_radius: 0.22`.

The file was loaded into the real Nav2 `planner_server` and `controller_server`, and both accepted it (`results/nav2_config_check.log`). The mock server also logs the active planner, controller and footprint at startup.

### Commander (`nav2_commander_task.py`)

- Sends 3 waypoints in the `map` frame with `BasicNavigator.followWaypoints()`.
- Listens to `/pause_nav`. On True it logs a warning, cancels the active task with `cancelTask()`, and reports CANCELED.

### Mock server fix

GreenSwip's updated `mock_nav2_server.py` ran its action callback with `time.sleep()` on a single-threaded executor. While a mission ran, it couldn't process cancel requests or update the footprint, so `/pause_nav` had no effect. Switching to a `MultiThreadedExecutor` (3 lines) fixed both. The launch file also publishes a `map` frame so RViz can display everything.

### Measured

| Check | Before the fix | After the fix |
|---|---|---|
| Abort via `/pause_nav` | ignored; the mission finished | server cancelled within 4 ms of the commander's warning, and the vehicle stopped |
| Footprint updates during the mission | none | 5 per second |
| Full mission | 3 waypoints reached | 3 waypoints reached |

Logs are in `module_c/results/`.

---

## Repository layout

```
module_a/   mock_sensors.py, ekf_buggy.yaml (original), ekf_fixed.yaml, module_a.launch.py, module_a.rviz, results/
module_b/   vision_control_starter.py, sample_path.mp4, results/
module_c/   nav2_params_snippet.yaml, nav2_commander_task.py, mock_nav2_server.py, module_c.launch.py, module_c.rviz, results/
DEBUG_LOG.md   AI-assisted workflow and debugging notes
```

**Assumptions:**
- `base_link` is at the centre of the vehicle's rectangle.
- The starter file `Vision_control_starter.py` is renamed to `vision_control_starter.py`, as named in the brief.
