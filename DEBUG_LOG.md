# Debug & Prompt Log

## 1. AI tools and initial prompts

**Tool:** Claude Code (Anthropic, model Claude Opus 5.5), run in the terminal inside this workspace on Ubuntu with ROS 2 Jazzy. It could read files, run shell and ROS 2 commands, and edit files. I reviewed what it ran and changed course when I disagreed.

Prompts that shaped the work, in order:

| Stage | Prompt (as typed) | What came back |
|---|---|---|
| Kick-off | "go through everything here" | A read of the brief and every provided file. It found that `mock_nav2_server.py` is an empty 0-byte file, that the brief's filename doesn't match the provided `Vision_control_starter.py`, and listed suspect bugs in `ekf_buggy.yaml`. |
| Module A | "start with module A; but there is no gazebo involved anywhere here??... so we just need to setup a ros2 ws here and let these nodes run n see what it shows right? (i wanna do it myself)" | It said no workspace was needed just to observe, and gave a terminal-by-terminal plan. I ran the first baseline myself. |
| Module A | "read before_ekf.log urself", then "you do it cleanly this time" | It re-ran the baseline in an isolated `ROS_DOMAIN_ID` with a measurement script. |
| Module A | "now apply the fixes and run the after measurement; what will the fix be btw?" | Fixed config, before/after numbers, and a choice about editing the mock (see mistake 4) |
| Module A | "make the launch file and re-measure", "so check it / finish it" | Launch file, RViz check, repo layout, README |
| Module B | "start module B" | Control law, override, watchdog, measured on `/cmd_vel` |
| Module C | "start module C" | Params file, a stand-in mock Nav2 server (the provided one was empty), the commander, RViz check |
| Module C | "they gave new resources" | Diff of the new pack: only `mock_nav2_server.py` changed. Tested it with the commander, found it blocks itself, applied a 3-line fix after I chose that option. |

I also asked questions to understand what was produced rather than accept it: "how did you get this from just video?", "o ig this was given by them not from our side... what did we solve in module b?", and "is it something we were supposed to do?" (see mistake 4).

## 2. Mistakes and hallucinations from the AI

1. **It predicted a terminal warning that never appeared.** The first review said to expect a TF lookup warning such as "Could not obtain transform from imu_link to base_footprint". The brief also asks for "the exact terminal warning message". In reality, `ekf_node` on Jazzy printed **nothing** with the buggy config: `before_ekf.log` was 0 lines, and so was the node's own log file in `~/.ros/log`. The faults only showed up as:
   - an ERROR on `/diagnostics` ("odometry/filtered topic status", "No events recorded")
   - `imu_link` missing from `view_frames`
   - yaw frozen at about 1° while the vehicle drove a full circle

   I report that in the README and the form instead of inventing a warning line.

2. **A wrong model of `sensor_timeout`.** The AI first said `sensor_timeout: 0.01` makes the filter "time out between messages" and set it to `0.1`. The after measurement then showed the output rate had **dropped from 30 Hz to 20 Hz**, with 17 ms jitter. Its explanation was wrong: robot_localization only predicts forward and publishes once the timeout has passed, so a long timeout ties the output to the 20 Hz sensor rate. The final value is `0.034` (about 1/frequency, the package default), which gives 30.000 Hz. The original `0.01` never actually hurt the rate, so the README calls this a tidy-up, not a major fix.

3. **Measurement hygiene problems from its own process control.**
   - Its first cleanup used a broad `pkill -f`. Afterwards, my own terminals' nodes were no longer running. It reported that it couldn't rule out having stopped them, and switched to killing only processes it had started, matched by `ROS_DOMAIN_ID=77`.
   - Later, a leftover `mock_fixed.py` from an experiment kept running, because the cleanup pattern didn't match its file name. The next launch-file measurement had **two publishers on `/wheel/odom`**, and the filtered pose jumped around the circle's centre (0.36 m steps). The bad numbers were thrown away. Before re-measuring it checked `ros2 topic info /wheel/odom` (publisher count 1).
   - Piping `ros2 topic hz` through `timeout` lost the output to buffering, so the first readings came back empty. It fixed this by writing output to files and using `PYTHONUNBUFFERED=1`.

4. **Scope creep: editing the provided mock.** To remove a −19° yaw offset, the AI proposed (and tested on a copy) changing `mock_sensors.py` to publish a real heading, and recommended that option. I asked whether that was something we were supposed to do. It agreed that the brief treats the mock nodes as fixed inputs, and that the planted bugs are in `ekf_buggy.yaml` plus the missing transform. It then guessed that the offset came from the mock starting about 2 s before the filter, and tested that by starting both from one launch file. The result was a constant −0.9° error with no drift. The final submission leaves the mock unchanged. The README mentions the mock experiment only as a root-cause check.

5. **Watchdog barely passing (Module B).** The first watchdog setting (0.45 s timeout, checked every 0.05 s) measured **499 ms** from the last frame to the first zero `Twist`. That technically passes, but with no margin. The timeout was lowered to 0.40 s. Three runs then measured 457, 457 and 466 ms.

6. **A command that could silently fail.** The first README told me to use `ros2 topic pub --once` for `/manual_override` and `/pause_nav`. `--once` can send before discovery finishes, and then the message is lost. All such commands now use `-w 1` (wait for one subscriber).

7. **The updated `mock_nav2_server.py` from GreenSwip could not be cancelled.** This bug was in the provided file, not AI output, but it is the main runtime error found in Module C. I ran it with the commander and sent `/pause_nav` mid-mission. The commander logged the warning and called `cancelTask()`, but the call waited 4.8 s and the mission finished with SUCCEEDED. A test node also showed that the footprint topic published 0 messages during the mission. The cause: `execute_callback` loops with `time.sleep()` on the default single-threaded executor, so nothing else (cancel requests, the footprint timer) could run until the goal ended. Fix: `MultiThreadedExecutor` plus a `ReentrantCallbackGroup` for the action server, three lines, with nothing else changed. After the fix the server logged the cancel 4 ms after the commander's warning, and the footprint stayed at 5 Hz. The unfixed logs are kept in `module_c/results/unfixed_server/`. I decided to fix the file rather than leave it, because the brief requires a live mid-run abort.

8. **Nav2 traps it avoided.** These are not mistakes the AI made here, but they are the usual AI-generated errors for this task. Each was checked against the installed `nav2_simple_commander` source and rclpy behaviour:
   - `waitUntilNav2Active()`: it waits for `amcl`/`bt_navigator` lifecycle nodes that the mock doesn't run, so it would block forever. Not called.
   - Calling `cancelTask()` inside the `/pause_nav` callback: `cancelTask()` spins the node, and spinning again from inside a callback is not allowed. The callback only sets a flag, and the main loop cancels.
   - rclpy's `ActionServer` **rejects cancel requests by default**. The stand-in mock accepted them explicitly, and GreenSwip's server also sets a `cancel_callback` that accepts.
   - Guessed parameter names. Every RPP and Smac parameter was checked against the strings in the installed Jazzy plugin libraries. The YAML was then loaded into the real `planner_server` and `controller_server`, and both reached the configured state.

## 3. How runtime errors were isolated and fixes verified

- **Isolation:** every automated run used its own `ROS_DOMAIN_ID` (77), separate from my terminals (42). Logs went to files with `RCUTILS_LOGGING_BUFFERED_STREAM=0`. Leftover processes were checked with `ps` after each run.
- **Ground truth for Module A:** the mock drives a known circle, `x = 2 sin(0.2t)`, `y = 2(1 − cos(0.2t))`, so the true heading at any filtered position is `atan2(x/2, 1 − y/2)`. `results/yaw_probe.py` compares the filtered yaw with it and reports the rate and the largest position and yaw step per message. This is how the frozen yaw was found: about 1° filtered against about 154° true, in a sample I took by hand with `tf2_echo`.
- **Same checks before and after:** `ros2 topic hz /odometry/filtered`, `/diagnostics`, `view_frames`, the yaw probe, and the filter's terminal output. The results are in `module_a/results/before` and `module_a/results/after`.
- **Module B:** a recorder node (`results/cmd_recorder.py`) logged every `/cmd_vel` message with timestamps and sent `/manual_override` True and False at fixed times. From that log:
  - limits: max 0.500 m/s and 0.694 rad/s
  - deadband: turn rate 0.000 while the target is centred
  - turn slowdown: 0.196 m/s at a −0.694 rad/s turn
  - jitter: 0 sign flips
  - override: zero `Twist` 8.9 ms after True
  - watchdog: stop latency as above

  A few asserts also checked the control-law functions on their own.
- **Module C:** a test node (`results/watch_and_pause.py`) logged every footprint and pose message and sent `/pause_nav` mid-mission, against GreenSwip's server both before and after the fix. Fixed: last pose update 90 ms after the pause was sent, result CANCELED, footprint at 5 Hz throughout. A full run reached all 3 waypoints. RViz screenshot saved.

## 4. Open issues (not fixed)

- `/diagnostics` keeps reporting `odometry/filtered topic status` at ERROR level ("No events recorded", 0 Hz), both before and after the fix, while `ros2 topic hz` measures a steady 30 Hz. No configuration change affected it. The cause is not found.
- The mock Nav2 server moves the pose in a straight line towards each waypoint and does not run the Smac or RPP plugins. The parameters are only verified by loading the file into the real servers, so the 1.2 m turning radius is never exercised in the demo.
