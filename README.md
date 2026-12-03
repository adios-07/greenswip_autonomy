# GreenSwip ROS 2 Autonomy Sprint

Tested on Ubuntu with ROS 2 Jazzy. No Gazebo or URDF: all sensors, frames and Nav2 responses come from the provided Python mock nodes, shown in RViz2.

Dependencies (apt): `ros-jazzy-robot-localization ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander ros-jazzy-rviz2 python3-opencv`

Every terminal needs `source /opt/ros/jazzy/setup.bash` first.

## Module A: Localization, TF tree and sensor fusion

```bash
cd module_a
ros2 launch module_a.launch.py            # mock sensors + imu_link TF + EKF + RViz2
ros2 launch module_a.launch.py rviz:=false
```

To check it, run these in a second terminal:

```bash
ros2 topic hz /odometry/filtered
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo odom base_footprint
```

To reproduce the buggy baseline:

```bash
python3 mock_sensors.py
ros2 run robot_localization ekf_node --ros-args --params-file ekf_buggy.yaml
```

### What was wrong and the fix

| # | Problem in the provided setup | Fix |
|---|---|---|
| 1 | IMU messages are stamped `imu_link`, but nothing publishes that frame. The EKF can't transform them, so all IMU data is dropped. | `base_footprint -> imu_link` static TF in `module_a.launch.py` |
| 2 | Wheel odom never sets its orientation (quaternion 0,0,0,0), but `odom0_config` fused yaw. The filtered heading stayed at about 1° while the vehicle drove a full circle. | Stop fusing odom yaw. The heading comes from the IMU yaw rate. |
| 3 | Odom twist covariance is all zero, yet vx, vy and vyaw were fused, which tells the filter to trust them completely. | Fuse only odom x, y (covariance is set) and vx |
| 4 | IMU linear accel x was fused: a constant 0.02 m/s² bias with zero covariance, which makes velocity drift. | Not fused |
| 5 | `sensor_timeout: 0.01` | `0.034` (about 1/frequency, the robot_localization default). Note: 0.1 was tried and made the output drop to 20 Hz with 17 ms jitter, because the filter only predicts forward after the timeout. |

Starting the mock and the EKF from one launch file also matters. The mock gives no absolute heading, so the EKF assumes yaw 0 at start. If the mock runs for a few seconds first, the heading keeps that offset (−19° in a test).

### Measurements (before vs after)

Each run sampled the topics for 20–30 s on an isolated `ROS_DOMAIN_ID`. Yaw error is measured against the mock's true heading θ = atan2(x/2, 1 − y/2), using `results/yaw_probe.py`.

| | Before (`ekf_buggy.yaml`) | After (`module_a.launch.py`) |
|---|---|---|
| `ros2 topic hz /odometry/filtered` | average 30.000 Hz, min 0.031 s, max 0.035 s, std dev 0.00022 s | average 30.000 Hz, min 0.033 s, max 0.034 s, std dev 0.00019 s |
| Terminal warnings | none printed (see note) | none |
| TF tree | `odom -> base_footprint -> base_link`; `imu_link` missing | `odom -> base_footprint -> {base_link, imu_link}` |
| Yaw vs true heading | stuck at +1.2°, error up to 171° | constant −0.9°, no drift |
| Largest step per message | 0.034 m | 0.020 m (= 0.4 m/s × 0.05 s odom period) |

Note: on Jazzy, the buggy config printed **nothing** to the terminal. The EKF does not log the dropped IMU messages at the default log level. The only reported symptom was on `/diagnostics`: `ekf_filter_node: odometry/filtered topic status` at ERROR level, "No events recorded", actual frequency 0 Hz. That diagnostic also stays the same after the fix, while `ros2 topic hz` measures a steady 30 Hz. Its cause is not resolved. Raw logs are in `module_a/results/`.

### Assumptions

- `imu_link` is placed at zero offset and zero rotation from `base_footprint`. The mock gives no mounting position. A real robot needs the measured one.
- The provided `mock_sensors.py` is left unchanged and treated as a fixed input. Publishing the real heading from it (`orientation.z = sin(0.1 t)`, `w = cos(0.1 t)`) and fusing odom yaw gave 0.0° error in a test. This was not adopted, because it changes the provided test input.

## Module B: Perception to control

```bash
cd module_b
python3 vision_control_starter.py          # reads sample_path.mp4 from this folder, publishes /cmd_vel
# second terminal
ros2 topic echo /cmd_vel
ros2 topic pub --once -w 1 /manual_override std_msgs/msg/Bool "{data: true}"    # immediate zero Twist
ros2 topic pub --once -w 1 /manual_override std_msgs/msg/Bool "{data: false}"   # resume
```

The node runs once through the 15 s video. When the video ends, the watchdog stops the vehicle.

### How it works

- **Tracking:** an HSV mask isolates the green cube (it is the only green object; checked on all 450 frames). The image moment gives its centroid `cx`. The horizontal error is normalised to [-1, 1]: `err = (cx - w/2) / (w/2)`.
- **Center deadband:** if `|err| <= center_deadband` (0.10, which is 32 px each side at 640 px), `angular.z = 0` and the filter state is reset, so the vehicle drives straight. Outside the deadband, steering ramps from 0 at the deadband edge to `max_angular_vel` at the image edge, so there is no step when the target crosses the edge. Target right of center gives a right turn (negative z).
- **Damping:** an exponential low-pass filter (`steer_smoothing` = 0.3) on `angular.z` removes frame-to-frame jitter.
- **Turn speed reduction:** `linear.x = max_linear_vel * (1 - 0.7 * |angular.z| / max_angular_vel)`. That gives full speed when going straight and 30 % at the hardest turn (`turn_speed_min_ratio`).
- **Limits:** both outputs are clamped to `max_linear_vel` (0.5 m/s) and `max_angular_vel` (0.8 rad/s). Linear speed is never negative.
- **Manual override:** `/manual_override` True publishes an all-zero `Twist` immediately, inside the callback, and every frame after that publishes zero until False arrives.
- **Watchdog:** a separate 20 Hz timer publishes zero `Twist` whenever no frame has arrived for 0.40 s, and keeps repeating it. Worst case: 0.40 s + 0.05 s = 0.45 s, under the 0.5 s limit. It runs on its own timer because when the video ends, the frame callback just returns and publishes nothing.
- **Target lost / Ctrl-C:** the node publishes zero (assumption: stop rather than drive blind).

### Measurements (recorded on /cmd_vel; raw data in `module_b/results/`)

| Check | Result |
|---|---|
| Limits | max \|linear.x\| = 0.500, max \|angular.z\| = 0.694 (limits 0.5 / 0.8) |
| Deadband | target centred (video frames 120–225): `angular.z = 0.000`, `linear.x = 0.500` |
| Turn slowdown | sharp right swing: `angular.z = -0.694`, `linear.x = 0.196` |
| Jitter | 0 sign flips of `angular.z` over 499 messages |
| Override | first message after True arrived 8.9 ms later, all-zero. All 61 messages during the override were zero. Motion resumed after False. |
| Watchdog | last moving command to first zero after the video ended: 457, 457, 466 ms (3 runs). It stays at zero afterwards. |

The first watchdog setting (0.45 s timeout) measured 499 ms. That was too close to the limit, so the timeout was lowered to 0.40 s.

The provided file is `Vision_control_starter.py`. It is renamed here to `vision_control_starter.py` to match the brief.

## Module C: Nav2 and Simple Commander

```bash
cd module_c
ros2 launch module_c.launch.py            # mock Nav2 server + RViz2 (footprint, waypoints, trail)
# second terminal
python3 nav2_commander_task.py            # 3-waypoint mission
# third terminal, during the mission
ros2 topic pub --once -w 1 /pause_nav std_msgs/msg/Bool "{data: true}"
```

`-w 1` makes `ros2 topic pub` wait until a subscriber is connected. Without it, a `--once` message can be sent before discovery finishes, and then it is lost.

### nav2_params_snippet.yaml

All plugin and parameter names were checked against the installed Jazzy libraries. The file was loaded into the real `planner_server` and `controller_server`, and both reached the configured state (`results/nav2_config_check.log`):
`Configured plugin GridBased of type SmacPlannerHybrid ... not allowing unknown traversal ... Using motion model: Dubin`.

- **Global planner:** `nav2_smac_planner::SmacPlannerHybrid` (Hybrid-A*):
  - `minimum_turning_radius: 1.2`
  - `motion_model_for_search: DUBIN`: forward-only car paths. `REEDS_SHEPP` would add reversing.
  - `allow_unknown: false`: never plans through unknown space.
- **Local controller:** `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`:
  - `use_rotate_to_heading: false` and `allow_reversing: false`, because an Ackermann car cannot spin in place.
  - Lookahead 0.6–1.5 m, scaled with speed and kept well above the 0.8 m vehicle length, for smooth tracking. Curvature uses a fixed 0.8 m lookahead.
  - Slows down on curves tighter than 1.5 m radius (`regulated_linear_scaling_min_radius`), near obstacles, and when approaching the goal.
  - RPP has no turning-radius limit of its own. Feasibility comes from the Smac plan it follows.
- **Footprint:** `[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]` in both the local and global costmap. It replaces `robot_radius: 0.22`, a circle smaller than the vehicle.
  - Assumption: `base_link` is at the centre of the rectangle. A rear-axle origin would shift the x values.

### mock_nav2_server.py (written here: the provided file was empty)

- Serves the `follow_waypoints` action (`nav2_msgs/action/FollowWaypoints`), which `BasicNavigator.followWaypoints()` uses.
- Simulates the vehicle at 0.4 m/s, with curvature clamped to 1 / 1.2 m and no reversing.
- Publishes for RViz2:
  - TF `map -> odom -> base_link`
  - the footprint polygon, read from `nav2_params_snippet.yaml` by the launch file
  - numbered waypoint markers: orange = active, green = reached
  - the driven trail
- On cancel, it stops the vehicle where it is and marks the goal canceled.
- It does not run the planner or controller plugins. Those are only checked by loading the YAML, as described above.
- Waypoint orientation is ignored. A waypoint counts as reached within 0.3 m.

### nav2_commander_task.py

- Sends 3 waypoints in the `map` frame, `(3,0) -> (5,2.5) -> (3,5)`, with `followWaypoints()`. Each waypoint lies outside the 1.2 m turning circle of the heading before it.
- The `/pause_nav` subscription is created on the `BasicNavigator` node itself. The callback only sets a flag, because `cancelTask()` spins the node, and spinning again from inside a callback is not allowed. The main loop checks the flag on every `isTaskComplete()` call (at most 0.1 s apart), then logs a warning, calls `cancelTask()`, and reports the CANCELED result.
- It deliberately does **not** call `waitUntilNav2Active()`. That waits for the `amcl` and `bt_navigator` lifecycle nodes, which the mock does not have, so it would block forever.

### Measurements (`module_c/results/`)

| Check | Result |
|---|---|
| Full mission | all 3 waypoints reached in order, commander exit 0 (screenshots `rviz_mid_mission.png`, `rviz_mission_complete.png`) |
| Abort | commander warning `/pause_nav True received: aborting the active navigation task`. The vehicle's last movement came 20 ms after that warning, and the server confirmed the cancel 41 ms after it. Over the next 206 TF messages the pose stayed the same. Result: CANCELED. |
| Turning radius | tightest turn driven: 2.29 m radius (limit 1.2 m). These waypoints never needed the limit. |

The `ros2 topic pub` command itself took about 1 s to start and send. That time is the CLI starting up, not the commander reacting.
