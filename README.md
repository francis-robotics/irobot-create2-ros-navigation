# iRobot Create 2: ROS-Based Mobile Robot Navigation and Safety

A collection of three robotics lab projects implementing odometry-based navigation, waypoint following, and contact-triggered emergency stopping on the **iRobot Create 2** mobile robot.

The projects were implemented in C++ using ROS 1 and tested on the physical iRobot Create 2 platform.

## Overview

This repository documents the development of a mobile robot navigation system across three progressive laboratory exercises.

The work covers robot localization using odometry, feedback-based motion control, trajectory and waypoint navigation, and reactive safety behaviour using bumper sensors.

### Lab 1 - Odometry and Go-to-Pose Navigation

Implemented the foundational navigation functionality for the iRobot Create 2.

Key components:
- Odometry feedback using ROS `nav_msgs/Odometry`.
- Conversion of robot pose from the odometry frame into a selected world reference frame.
- Angular normalization and heading estimation.
- Minimum and maximum velocity constraints.
- Final orientation correction.
- Feedback-based go-to-pose control using:
  - Divide-and-conquer control.
  - MIMO control.

The application includes a square navigation trajectory with a side length of 1.2 metres.

### Lab 2 - Trajectory and Waypoint Navigation

Extended the Lab 1 navigation framework to support trajectory following and navigation through multiple waypoints.

Key components:
- Circular trajectory tracking.
- Waypoint-based navigation.
- Extension of the MIMO controller to handle intermediate waypoints.
- Maintaining motion through intermediate waypoints while adjusting behaviour near the final destination.

The supplied test configurations include circular trajectories and waypoint navigation scenarios.

### Lab 3 - Bumper-Based Emergency Stop and Recovery

Extended the navigation system with contact detection and emergency-stop behaviour.

Key components:
- Subscription to the robot's bumper sensor topic.
- Detection of bumper activation.
- Emergency stopping during navigation.
- Reverse movement following contact detection.
- Interruption of the current navigation goal when a bumper event occurs.
- Safety checks during both translational movement and final orientation correction.

This exercise introduces reactive safety behaviour into the mobile robot navigation system.

## Technologies

- C++
- ROS 1
- Catkin
- iRobot Create 2
- ROS topics and message handling
- Odometry and coordinate transformations
- Feedback control
- Differential-drive mobile robotics

## Repository Structure

```text
irobot-create2-ros-navigation/
│
├── README.md
│
├── lab1-odometry-navigation/
│   ├── include/
│   ├── src/
│   ├── data/
│   ├── CMakeLists.txt
│   └── package.xml
│
├── lab2-waypoint-navigation/
│   ├── include/
│   ├── src/
│   ├── data/
│   ├── CMakeLists.txt
│   └── package.xml
│
└── lab3-emergency-stop/
    ├── include/
    ├── src/
    ├── data/
    ├── CMakeLists.txt
    └── package.xml
```

## Software Requirements

- ROS 1
- Catkin build system
- C++11-compatible compiler
- iRobot Create 2 ROS driver and bringup packages
- `geometry_msgs`
- `nav_msgs`
- `roscpp`
- `roslib`
- `create_msgs` (required for Lab 3)

The original development environment used a ROS 1 workflow. The exact ROS distribution and dependency versions should be matched to the original lab environment.

## Building and Running

Place the three packages in the `src` directory of a Catkin workspace.

Build the workspace:

```bash
cd ~/workspace/ros
catkin_make
source devel/setup.bash
```

For each lab, start the Create 2 bringup in one terminal:

```bash
roslaunch create_bringup create_2.launch
```

Run the corresponding application in another terminal:

**Lab 1**
```bash
rosrun lab1 foyedira
```

**Lab 2**
```bash
rosrun lab2 foyedira
```

**Lab 3**
```bash
rosrun lab3 foyedira
```

The robot should be connected and the appropriate ROS driver configured before running the applications.

## Testing and Demonstration

All three laboratory exercises were run on the physical iRobot Create 2 in the robotics laboratory.

Demonstration videos and additional test evidence may be added to this section.

## Acknowledgements

This work was completed as part of the Robotics Principles and Practice coursework at Carnegie Mellon University Africa.

The repository includes student implementations developed within the provided course framework. Course-provided components and supporting materials remain subject to their respective ownership and distribution terms.

## Limitations

- The navigation system uses odometry-based localization.
- The work focuses on controlled laboratory navigation rather than general-purpose autonomous navigation.
- The bumper-based emergency-stop behaviour is a reactive safety mechanism, not a complete collision-avoidance system.
- The software has not been independently validated across different ROS distributions or robot configurations.
