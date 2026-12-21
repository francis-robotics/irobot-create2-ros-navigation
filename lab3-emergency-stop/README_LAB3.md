# Lab 3 for foyedira

Lab 3 adds a contact-bumper response to the working Lab 1 controller. It uses the **1.2 m square**, without Lab 2's waypoints. All four TODOs are completed in this package. Original comments are retained to identify the handout tasks.

## What the robot must do

When either front **contact** bumper is pressed:

1. Publish zero forward and angular velocity.
2. Reverse at **-0.10 m/s for about 1 second**, with zero angular velocity.
3. Stop again.
4. Clear the handled event and abandon the current goto command.
5. Continue with the next command in the input file.

The reverse distance is approximately 10 cm. It is a timed response, not a measured 10 cm position goal. Contact during a turn causes reverse travel along the robot's current heading, which may differ from the heading at the start of the turn.

After an interrupted square side, the next corner can lie diagonally from the recovery position. Going toward that next corner is expected. The interrupted corner is skipped; the robot is not required to resume that side or trace a perfect square after a collision.

## Install only Lab 3

Save `lab3_foyedira.zip` in:

```text
C:\Users\hp\Documents\Fall 2026\18-799 Robotics Principles and Practice\Labs
```

Stop running lab movement programs. In Ubuntu:

```bash
LABS_DIR="/mnt/c/Users/hp/Documents/Fall 2026/18-799 Robotics Principles and Practice/Labs"
unzip -p "$LABS_DIR/lab3_foyedira.zip" install_lab3.sh > /tmp/install_lab3_foyedira.sh
bash /tmp/install_lab3_foyedira.sh "$LABS_DIR/lab3_foyedira.zip"
source /opt/ros/noetic/setup.bash
source ~/workspace/ros/devel/setup.bash
rospack find lab3
```

The installer checks and stages the ZIP, saves any previous Lab 3 outside catkin's `src` under `~/ros_lab_backups`, replaces only Lab 3, and runs `catkin_make`. Lab 1 and Lab 2 remain in place. ROS should find `/home/cast_robotics/workspace/ros/src/lab3`.

The default input is stationary: a parameter filename and `setpose 0 0 0`. Select a movement input explicitly.

## Connect using your existing WSL1 setup

Keep the current successful serial settings. Your last reported mapping was Windows COM5 to `/dev/ttyS5`, configured in `~/create_wsl1.yaml`.

In every new Ubuntu terminal used for ROS:

```bash
source /opt/ros/noetic/setup.bash
source ~/workspace/ros/devel/setup.bash
unset ROS_IP ROS_HOSTNAME
export ROS_MASTER_URI=http://localhost:11311
```

Leave your working driver running. If it is not running, start it in Terminal A:

```bash
roslaunch create_bringup create_2.launch config:="$HOME/create_wsl1.yaml"
```

No VirtualBox USB attachment is needed in this working WSL1 serial setup. Run one movement node at a time; all three labs publish to `/cmd_vel` and use the node name `foyedira`.

## Test in this order

The handout requires hand tests before an obstacle. If the robot fails to stop, use Ctrl+C in the lab terminal and resolve the behavior before continuing. Leave room behind it for the reversing response.

### 1. Check the contact messages while the robot is stationary

With only the driver running:

```bash
rostopic type /bumper
rosmsg show create_msgs/Bumper
rostopic echo /bumper
```

The topic type should be `create_msgs/Bumper`. Press and release the left and right front bumpers separately. The corresponding `is_left_pressed` or `is_right_pressed` field should become true on contact and false on release. End the echo with Ctrl+C.

The `is_light_*` fields describe proximity/light sensors. They are intentionally **not** the trigger for this lab. Seeing a nearby obstacle through those sensors need not cause this controller to stop before physical contact.

### 2. Recheck the inherited movement

```bash
LAB3_DATA="$HOME/workspace/ros/src/lab3/data"
cp "$LAB3_DATA/examples/02_forward_30cm.txt" "$LAB3_DATA/goToPoseCreateInput.txt"
rosrun lab3 foyedira
```

Expected: approximately 30 cm forward and a stop, using the Lab 1 profile. This test checks the inherited functions; it does not establish that contact recovery works.

### 3. Hand test during an in-place turn

```bash
cp "$LAB3_DATA/examples/03_contact_turn_90deg.txt" "$LAB3_DATA/goToPoseCreateInput.txt"
rosrun lab3 foyedira
```

Press one front bumper while it turns, then release after contact is detected. Expected: stop turning, reverse briefly, stop. The program has only one goto command, so it then ends; it should not resume the 90-degree turn. Repeat for the other bumper.

While the program is actually running, check from another ROS terminal:

```bash
rostopic info /bumper
```

`/foyedira` should appear under subscribers. It will no longer be listed after the lab process exits.

### 4. Hand test during acceleration and forward travel

```bash
cp "$LAB3_DATA/examples/04_contact_forward_dq.txt" "$LAB3_DATA/goToPoseCreateInput.txt"
rosrun lab3 foyedira
```

This requests a 0.6 m move. In one trial press a bumper just after motion begins; in another press during forward travel. Each time, expect stop, reverse and stop, with the current goto abandoned. This single-goal test ends after recovery.

### 5. Demonstrate continuation with the square

```bash
cp "$LAB3_DATA/examples/05_square_dq.txt" "$LAB3_DATA/goToPoseCreateInput.txt"
rosrun lab3 foyedira
```

First press by hand during a side, including an early acceleration. Once those tests work, use an obstacle on a side of the square, as the handout specifies. After recovery, the next goto should begin from the recovery pose. It may turn toward the next corner and cut diagonally across the nominal square.

Repeated bumper messages while it remains physically pressed can trigger another recovery on a subsequent command. The latch preserves a brief event; it does not convert a held contact into a permanently ignored input.

### Optional checks of the other controller

`06_contact_forward_mimo.txt` and `07_contact_turn_mimo.txt` exercise ordinary `goto2`, including its ramp and final turn. `08_square_mimo.txt` uses MIMO for the square. `09_abort_and_next.txt` requests a forward target followed by return to the centre, giving another direct way to observe next-command continuation.

Do not use `goto2waypoint` in Lab 3; its input parser supports `setpose`, `goto1` and ordinary `goto2`.

## Record the trials now and upload them later

The package includes a recorder helper to keep the bag and actual settings together. **It does not start robot movement.** It selects the named input, snapshots the files, then records. It expects the driver to be running and `/bumper` to have the correct message type. Do not use it to change the active input while another lab movement program is running.

In Terminal C, start a recording for the hand-turn test:

```bash
source /opt/ros/noetic/setup.bash
source ~/workspace/ros/devel/setup.bash
bash "$(rospack find lab3)/record_lab3.sh" turn
```

Wait for recording to begin. In Terminal B, after the usual ROS terminal setup:

```bash
RUN_DIR="$(cat "$HOME/robot_recordings/current_lab3_run.txt")"
rosrun lab3 foyedira 2>&1 | tee "$RUN_DIR/console.txt"
```

Complete the hand test. After the robot and program finish, allow a brief stationary tail, then Ctrl+C in Terminal C to close the recorder. In Terminal B:

```bash
rosbag info "$RUN_DIR/run.bag"
explorer.exe "$(wslpath -w "$RUN_DIR")"
```

For another test, repeat the recording command with the appropriate name:

| Recorder name | Input and purpose |
| --- | --- |
| `baseline` | 30 cm move without planned contact |
| `turn` | Hand contact during DQ final orientation |
| `forward` | Hand contact during DQ acceleration or travel |
| `square` | DQ square; hand test, then obstacle test in a separate recording |
| `mimo_forward` | Hand contact during MIMO acceleration/travel |
| `mimo_turn` | Hand contact during MIMO final orientation |
| `mimo_square` | MIMO square |
| `next_goal` | Interrupted forward target followed by centre return |

Each execution creates a unique folder under `/home/cast_robotics/robot_recordings/`, containing:

- `run.bag`: `/odom`, `/cmd_vel`, **`/bumper`**, and `/rosout`.
- `console.txt`: saved by the movement command above.
- `input.txt`, `parameters_used.txt`, and the parameter filename.
- Driver parameters, versions, and source/header snapshots.
- The previous active input before selecting the test.

The raw contact topic is important: it lets us compare contact detection with the first zero command, the reverse interval, the final stop and the next goal. A phone video adds evidence of physical motion. Close the recorder before zipping or uploading its folder. The actual `.bag` is a ROS-message recording, not a video.

## Understand the four TODOs

### TODO 1 adds the message dependency

The header includes `<create_msgs/Bumper.h>`. CMake lists `create_msgs` in `find_package(catkin REQUIRED COMPONENTS ...)`. `package.xml` lists build, exported-build and runtime dependencies. The executable target is uniquely named `lab3_foyedira` inside CMake, with output executable `foyedira`, so it can coexist with Labs 1 and 2.

### TODO 2 receives and latches a contact event

The application creates a bumper subscriber. `bumperMessageReceived()` checks:

```cpp
if (msg.is_left_pressed || msg.is_right_pressed)
    bumper_pressed = true;
```

It does not assign false when a release message arrives. Otherwise a press and release processed in the same callback batch could erase the event before the controller handles it. `emergencyStop()` clears the latch after recovery. Proximity/light sensors do not set it.

### TODO 3 performs the response

If the flag is false, `emergencyStop()` returns false without publishing movement. If it is true, it stops, repeatedly publishes the negative forward command for the selected duration, stops again, clears the flag and returns true.

The reverse loop continues to call `ros::spinOnce()` and `rate.sleep()`. Repeated publishing keeps commands flowing to the driver's command watchdog; publishing one reverse command then sleeping for a second would not maintain motion with a 0.2 s watchdog.

### TODO 4 aborts the whole current goal

Both goto controllers check after processing callbacks in their main loops and inside their acceleration loops. `rotateToGoalOrientation()` also checks while turning. A true return from `emergencyStop()` makes the active function return, so the application can read the next command.

The final-heading helper is called at the end of a goto. Returning from it after recovery leaves only a final zero command in the caller, then that goto returns too. It does not resume the interrupted final turn.

`ros::spinOnce()` is essential: the callback sets the event only when messages are dispatched. A bumper check outside a long ramp would miss events until that ramp finishes. A callback alone does not stop the robot unless the motion code acts on its flag.

## Parameters for study

Lab 3 retains the working Lab 1 profile, including `ANGLE_TOLERANCE_GOING 0.100`. It does not import Lab 2's circle gains or 3 cm tolerance.

| Parameter | Normal profile | Hand-test profile | Meaning |
| --- | ---: | ---: | --- |
| `POSITION_TOLERANCE` | 0.01 m | 0.01 m | Accept a positional target within this Euclidean distance. |
| `ANGLE_TOLERANCE_ORIENTING` | 0.075 rad | 0.075 rad | Final heading / DQ orienting tolerance, about 4.3 degrees. |
| `ANGLE_TOLERANCE_GOING` | 0.100 rad | 0.100 rad | DQ heading threshold during travel, about 5.7 degrees. |
| `POSITION_GAIN_DQ` | 0.3 | 0.3 | DQ distance-to-forward-speed gain. |
| `ANGLE_GAIN_DQ` | 0.3 | 0.3 | DQ heading-to-angular-speed gain. |
| `POSITION_GAIN_MIMO` | 0.2 | 0.2 | Ordinary MIMO distance-to-forward-speed gain. |
| `ANGLE_GAIN_MIMO` | 0.5 | 0.5 | MIMO steering and final-orientation gain. |
| `MIN_LINEAR_VELOCITY` | 0.015 m/s | 0.015 m/s | Nonzero proportional-speed floor; zero stays zero. |
| `MAX_LINEAR_VELOCITY` | 0.20 m/s | 0.10 m/s | Ordinary forward-speed cap. |
| `MIN_ANGULAR_VELOCITY` | 0.09 rad/s | 0.09 rad/s | Nonzero turn-speed floor. |
| `MAX_ANGULAR_VELOCITY` | 1.0 rad/s | 0.50 rad/s | Angular-speed magnitude cap. |

The hand tests choose `parameters_hand_test.txt` on their first input line, lowering only the two maximum speeds. The baseline and square use `parameters.txt`. The active profile is printed at program startup. These supplied values are not a fresh measurement of your hardware's minimum usable speeds.

The recovery uses two separate constants in `include/lab3/foyedira.h`:

```cpp
constexpr float BUMPER_REVERSE_SPEED_MPS = -0.10f;
constexpr float BUMPER_REVERSE_DURATION_S = 1.0f;
```

Nominal reverse displacement along the robot's forward axis is `-0.10 * 1.0 = -0.10 m`. These constants are published directly by the recovery loop; editing the ordinary forward-speed cap does not change them. Changing a constant in the header requires rebuilding. Editing a text-file setting or selecting another input only requires restarting the lab program.

## What has and has not been verified

Offline checks compile the actual C++ against isolated ROS test doubles. They check baseline motion, latching, ignored light-only readings, left/right/simultaneous contact during DQ and MIMO ramps, travel, initial turns and final turns, the order of stop/reverse/stop, goal abortion, next-goal continuation and shutdown during reverse. Pose feedback is checked at 10 Hz and 20 Hz in an ideal differential-drive model.

These checks do not substitute for your `catkin_make`, real topic/serial behavior, physical stopping distance or collision trial. The extra one-second odometry-arrival guard stops the exercise when odometry messages cease. It cannot detect old wheel measurements repeatedly republished in fresh messages and does not monitor loss of the bumper stream. Retain the serial settings that resolved Lab 1's delay and verify the bumper topic before the motion tests.

## Practice questions

1. **Why use OR?** Either front contact must trigger the response; AND would require both simultaneously.
2. **Why latch?** A short press must survive a later release until the control loop handles it.
3. **Why not reverse inside the callback?** The callback records the event; keeping recovery in the controller makes the order and goal-abort decision explicit.
4. **Where are checks needed?** In both goto loops, both ramps, and the final-heading helper; DQ's initial orientation is in its main loop.
5. **Why does the function return true?** It reports that the current goal was interrupted; callers must return rather than continue driving toward it.
6. **Why publish reverse repeatedly?** The driver's command watchdog needs continuing commands, and callbacks/shutdown need to remain responsive.
7. **Why is reverse only approximately 10 cm?** It is controlled by time and requested speed; acceleration, wheel slip and timing affect displacement.
8. **Why can the square look diagonal after contact?** The interrupted target is abandoned; the next absolute target is approached from the recovery position.
9. **Does the light bumper count?** Not in this exercise. Only `is_left_pressed` and `is_right_pressed` trigger it.
10. **Is this a general obstacle-avoidance planner or a hardware emergency-stop system?** No. It is the course's contact-triggered software stop-and-reverse behavior.

## Source material

The original `18-799-L_F26_Lab_Exercise_3.pdf` is included. Sections 2-4 define the TODOs, test order and demonstration. The message API is referenced by the course at https://index.ros.org/p/create_msgs/#noetic. Use your installed `rosmsg show create_msgs/Bumper` to inspect the exact ROS 1 message definition. Recording syntax follows ROS Noetic rosbag.
