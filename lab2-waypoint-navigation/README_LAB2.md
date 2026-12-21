# Lab 2 — foyedira

This package completes the Lab 2 TODOs using the odometry callback, velocity limiter and final-orientation function from your corrected Lab 1 implementation. It contains complete source files; do not paste function definitions inside existing functions. The package name is `lab2`; the executable is `foyedira`.

Keep your current working WSL1 serial settings, `/dev/ttyS5` for Windows COM5, and `~/create_wsl1.yaml`.

## 1. What the handout asks you to demonstrate

The original three-page handout is included as `18-799-L_F26_Lab_Exercise_2.pdf`.

1. Start at the centre of a circle of radius **0.6 m**.
2. Drive to the circumference and face along its tangent.
3. Drive one full circle at constant linear velocity, slowing down only on the approach to the point where you joined the circle.
4. Return to the original position and heading.
5. Explain the waypoint flag and your parameter choices.

You first run a comparison circle using ordinary `goto2` goals. Slowing and stopping at those individual goals is expected in that comparison. The final demonstration uses `goto2waypoint` for intermediate points.

## 2. Install only Lab 2

Download `lab2_foyedira.zip` into this Windows folder, retaining that exact ZIP filename:

```text
C:\Users\hp\Documents\Fall 2026\18-799 Robotics Principles and Practice\Labs
```

Stop any running lab movement program with Ctrl+C. The robot driver may remain running. In an Ubuntu terminal:

```bash
LABS_DIR="/mnt/c/Users/hp/Documents/Fall 2026/18-799 Robotics Principles and Practice/Labs"
unzip -p "$LABS_DIR/lab2_foyedira.zip" install_lab2.sh > /tmp/install_lab2_foyedira.sh
bash /tmp/install_lab2_foyedira.sh "$LABS_DIR/lab2_foyedira.zip"
source /opt/ros/noetic/setup.bash
source ~/workspace/ros/devel/setup.bash
```

The installer checks the ZIP, moves the existing `lab2` to a dated directory under `~/ros_lab_backups`, extracts the new `lab2`, and runs `catkin_make`. It leaves Lab 1 and Lab 3 in place. If the build reports an error, resolve it before running a movement test. Backups are outside `src` so catkin does not discover duplicate packages.

Check that ROS finds the right package:

```bash
rospack find lab2
```

Expected directory: `/home/cast_robotics/workspace/ros/src/lab2`.

The installed default input is **stationary**: it only sets the local coordinate frame. Select a movement input explicitly below.

## 3. Connect to the robot — WSL1

You already have a working serial connection. This lab uses it in exactly the same way; no VirtualBox USB attachment is involved.

Connect the robot's serial adapter, check Windows still shows COM5, and power on the Create 2. Use a clear, level floor with room for the 1.2 m diameter centre path plus the robot's body and clearance. Mark the starting centre and forward direction on the floor. Run one movement program at a time.

**Terminal A — driver, leave running:**

```bash
source /opt/ros/noetic/setup.bash
source ~/workspace/ros/devel/setup.bash
unset ROS_IP ROS_HOSTNAME
export ROS_MASTER_URI=http://localhost:11311
roslaunch create_bringup create_2.launch config:="$HOME/create_wsl1.yaml"
```

If this launch is already running successfully, keep it running. Do not start a second driver.

**Terminal B — commands and tests:**

```bash
source /opt/ros/noetic/setup.bash
source ~/workspace/ros/devel/setup.bash
unset ROS_IP ROS_HOSTNAME
export ROS_MASTER_URI=http://localhost:11311
rostopic hz /odom
```

Expect approximately 10 Hz, then Ctrl+C to end this measurement. Message rate alone does not prove that the pose values are fresh; retain the serial settings that fixed your Lab 1 feedback delay.

## 4. Run the tests in order

The example files named below are included in this package. The first line in each file chooses its parameter profile automatically.

### A. Recheck the Lab 1 functions inside Lab 2

```bash
cp ~/workspace/ros/src/lab2/data/examples/02_forward_30cm.txt \
   ~/workspace/ros/src/lab2/data/goToPoseCreateInput.txt
rosrun lab2 foyedira
```

Expected: set the starting pose to `(0,0,0)`, drive approximately 0.30 m forward, then stop near `(0.30,0,0)`. This input uses `parameters.txt`: 0.01 m position tolerance and 0.075 rad final heading tolerance, as in Lab 1. Check the actual floor movement too.

`setpose` changes the coordinates used by the program. It does not move the robot or reset its physical position. For a comparable next trial, place the stopped robot back at your marked centre and heading.

### B. TODO 1: circle using ordinary goals

```bash
cp ~/workspace/ros/src/lab2/data/examples/06_circle_stopping.txt \
   ~/workspace/ros/src/lab2/data/goToPoseCreateInput.txt
rosrun lab2 foyedira
```

Expected sequence:

1. `goto1 0.6 0 1.570796327`: travel 0.6 m along the starting forward axis, stop and face left, along the circle's tangent.
2. Twenty-four `goto2` commands: travel counterclockwise around the circle. Linear and angular motion occur together, but the robot slows, stops and adjusts to the specified heading at each goal.
3. `goto1 0 0 0`: return to the marked centre and restore the original heading.

The circle can look like a sequence of curved segments. This is the comparison required before introducing continuous waypoints.

### C. TODO 4: circle using continuous waypoints

With the robot stopped, return it to the same marked starting centre and heading. Select:

```bash
cp ~/workspace/ros/src/lab2/data/examples/07_circle_waypoints.txt \
   ~/workspace/ros/src/lab2/data/goToPoseCreateInput.txt
rosrun lab2 foyedira
```

Expected sequence:

1. The same `goto1` trip to `(0.6,0)` and tangent heading.
2. Twenty-three `goto2waypoint` commands: accelerate once on entering the circle, then keep the requested linear speed through the intermediate targets while steering.
3. One ordinary `goto2` at `(0.6,0,pi/2)`: slow down as the circle closes, stop and complete the heading adjustment.
4. `goto1 0 0 0`: return to the centre and original heading. This uses Lab 1's stop-and-turn controller, so turns and stops during the return are expected.

**Do not change the last circumference command to `goto2waypoint`.** It is deliberately an ordinary goal so the robot slows and stops there.

Input or parameter changes do not need `catkin_make`. C++ source/header changes do.

## 5. Understand the commands and coordinates

All positions are in metres in the local frame established by `setpose`; angles are in radians. Positive angular velocity turns left/counterclockwise, viewed from above.

| Command | Translation | Heading at arrival | Stops at the target? |
| --- | --- | --- | --- |
| `setpose x y theta` | No physical movement | Defines the local pose | Use while stationary |
| `goto1 x y theta` | Lab 1 divide-and-conquer | Adjusts to `theta` | Yes; also stops for heading corrections en route |
| `goto2 x y theta` | Moves and steers together, slows near the target | Adjusts to `theta` | Yes |
| `goto2waypoint x y theta` | Moves and steers together at cruise speed after initial acceleration | `theta` is read but intentionally unused | No |

The input still has four fields per command, including waypoint `theta`. Those intermediate angles are included for consistency, but using them as stop-and-rotate goals would break continuous motion.

For point `i`, we use `phi = i * 2*pi/24`, then `x = 0.6*cos(phi)` and `y = 0.6*sin(phi)`. Tangent heading is `phi + pi/2`, wrapped to `[-pi, pi]`. Points are 15 degrees apart. More points can make the desired path a closer approximation to a circle, but the acceptance regions and turning response must still permit the robot to reach them.

## 6. The code changes you should be able to explain

### TODO 2: a Boolean flag in three places

`include/lab2/foyedira.h` declares a final `bool waypoint` argument. The definition in `src/foyediraImplementation.cpp` has the same signature. The application calls it with `false` for `goto2` and `true` for `goto2waypoint`.

On each iteration, `goToPoseMIMO1()` processes odometry and computes:

```text
distance_error = sqrt((goal_x-current_x)^2 + (goal_y-current_y)^2)
heading_error  = wrap(atan2(goal_y-current_y, goal_x-current_x) - current_theta)
angular_speed  = limitVelocity(ANGLE_GAIN_MIMO * heading_error,
                               MIN_ANGULAR_VELOCITY, MAX_ANGULAR_VELOCITY)
```

For an ordinary goal, the requested linear speed is the limited value of `POSITION_GAIN_MIMO * distance_error`. Thus it becomes smaller as the robot approaches the goal, until the minimum-speed floor applies; the controller then stops inside the tolerance.

For a waypoint, the requested linear speed is always `MAX_LINEAR_VELOCITY`. Distance decides **when to switch target**, rather than commanding a slowdown.

The shared `mimo_current_speed` variable preserves speed between consecutive waypoint calls. A small increase each 20 Hz control cycle provides about one second of acceleration from rest. Steering is recomputed during that acceleration. Reinitializing a local speed variable at every waypoint would repeat the ramp and produce unwanted surges.

When the robot enters the position tolerance:

- Waypoint: return immediately, retaining the last command and speed. Do not call `stopRobot()` or `rotateToGoalOrientation()`.
- Ordinary goal: stop, rotate to the requested final heading, and stop again.

`stopRobot()` and `setOdometryPose()` reset the shared speed. The original timeout and workspace checks are retained; the new MIMO loop also stops on timeout or shutdown. These checks are not obstacle avoidance.

### TODO 3: recognize the new command

`src/foyediraApplication.cpp` adds an `else if` for `goto2waypoint` and passes `true`. Ordinary `goto2` passes `false`. The existing 20-character command buffer and `%19s` parser accommodate the new command.

### TODOs 1 and 4: choose the trajectory

`data/examples/06_circle_stopping.txt` contains ordinary circle goals. `07_circle_waypoints.txt` contains intermediate waypoints followed by a final ordinary goal. Copy the chosen file to `data/goToPoseCreateInput.txt`; that is the filename the application actually reads.

## 7. Parameters and why these values were chosen

`parameters.txt` retains your Lab 1 settings, including `ANGLE_TOLERANCE_GOING 0.100`. Both circle inputs automatically select the separate `parameters_circle.txt` profile.

These circle values are **starting settings tested with ideal kinematics, not hardware-tuned results**. Use the same profile for the two circle runs so the command change can be compared fairly.

| Parameter | Lab 1 profile | Circle profile | Meaning and effect |
| --- | ---: | ---: | --- |
| `POSITION_TOLERANCE` | 0.01 m | **0.03 m** | Switch target when the robot's centre enters this radius around it. A larger capture region helps a moving robot reach a waypoint without circling back. This applies to **all** targets, including the final return. |
| `ANGLE_TOLERANCE_ORIENTING` | 0.075 rad | 0.075 rad | Final heading acceptance, about 4.3 degrees. A smaller value requires more precise final turns. |
| `ANGLE_TOLERANCE_GOING` | 0.100 rad | 0.100 rad | DQ/goto1 heading threshold, about 5.7 degrees. It does not switch off steering in the MIMO controller. |
| `POSITION_GAIN_DQ` | 0.3 | 0.3 | DQ forward speed per metre of remaining distance, subject to velocity limits. |
| `ANGLE_GAIN_DQ` | 0.3 | 0.3 | DQ angular speed per radian of heading error. |
| `POSITION_GAIN_MIMO` | 0.2 | 0.2 | Ordinary goto2 forward speed per metre of remaining distance. Not used to reduce waypoint cruise speed. |
| `ANGLE_GAIN_MIMO` | 0.5 | **1.5** | Stronger steering to follow the curve at the chosen speed; also used for ordinary goto2 final heading adjustments. Too high may cause oscillation. |
| `MIN_LINEAR_VELOCITY` | 0.015 m/s | 0.015 m/s | Floor for nonzero proportional forward commands. Zero remains zero; the initial acceleration ramp may command smaller values. Retained from Lab 1. |
| `MAX_LINEAR_VELOCITY` | 0.20 m/s | **0.10 m/s** | Forward speed cap, also the waypoint cruise speed. Slower motion makes the initial circle easier to follow. |
| `MIN_ANGULAR_VELOCITY` | 0.09 rad/s | 0.09 rad/s | Floor for nonzero angular commands. It can cause small corrections near zero error. Retained from Lab 1. |
| `MAX_ANGULAR_VELOCITY` | 1.0 rad/s | 1.0 rad/s | Caps the magnitude of turning commands. |

On an ideal circle, speed 0.10 m/s and radius 0.60 m correspond to angular speed `v/r = 0.167 rad/s`. That is a reference calculation, not a fixed angular command: this controller steers toward successive targets using feedback.

The **3 cm tolerance is a target acceptance radius**, not a guarantee that every point of the physical path stays within 3 cm of the ideal circle. Odometry estimates can differ from floor measurements. Final reported position error should be compared with the active 0.03 m tolerance, not Lab 1's 0.01 m tolerance. Final heading tolerance remains 0.075 rad.

If changing parameters, change one value at a time and record both the trajectory and settings. Repeated full spins or missed targets call for checking odometry freshness, speed, steering and capture tolerance before increasing gains.

## 8. Record the two runs for review

In a third Ubuntu terminal, source ROS/workspace and set the same master URI as above. Before the ordinary circle:

```bash
mkdir -p ~/robot_recordings
rosbag record -o "$HOME/robot_recordings/lab2_stopping" /odom /cmd_vel /rosout
```

Run the selected circle in Terminal B. After it finishes, wait a second, then Ctrl+C in the recording terminal so the bag closes. The filename will be `lab2_stopping_` followed by a timestamp and `.bag`, under `/home/cast_robotics/robot_recordings`.

For the waypoint trial, start a new recording with:

```bash
rosbag record -o "$HOME/robot_recordings/lab2_waypoints" /odom /cmd_vel /rosout
```

To save console output while running either trial, replace its `rosrun` line with:

```bash
rosrun lab2 foyedira 2>&1 | tee "$HOME/robot_recordings/lab2_console_$(date +%Y%m%d_%H%M%S).txt"
```

Create `~/robot_recordings` first as shown above. The bag records ROS data; record a video separately to evaluate the physical path. A successful continuous trial should show near-constant positive `linear.x` through intermediate waypoints, variable steering, and slowing/stops at the final circumference goal and return stages.

## 9. What is normal, and what needs review?

Normal: initial drive/turn to the tangent; stop/turns at ordinary goals; one initial acceleration onto the circle; varying steering while keeping constant forward speed; slowing at the final circumference goal; turns while returning to the centre and restoring the starting heading.

Needs review: repeated stops at intermediate waypoints; a new acceleration ramp at every waypoint; repeated full loops around one target; sustained large left-right oscillation; timeouts; or pose values that remain unchanged for long stretches while the robot is moving. Compare the bag, console and floor/video observations before changing several parameters together.

## 10. Validation performed before delivery

The actual C++ implementation was compiled with minimal isolated ROS test doubles, and the application was syntax checked. Ideal differential-drive checks passed for the frame transform, velocity limits, baseline moves, heading wrapping, square, both circle input files and 23 uninterrupted waypoint handoffs. Checks were run with feedback at both 20 Hz and 10 Hz. No zero forward command was published within the intermediate waypoint calls, and cruise speed was maintained at each handoff.

These are offline checks. ROS Noetic is not installed in the preparation environment, so a real `catkin_make`, serial connection and physical circle remain to be verified on your system.
