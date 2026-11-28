# Autonomous Mobile Robot | ROS 2

An autonomous mobile robot project developed using ROS 2 Jazzy and Gazebo Harmonic.

The goal is to build a differential-drive robot capable of mapping, autonomous navigation, and computer vision-based object detection.

## Project Goals

- Differential-drive mobile robot
- Gazebo Harmonic simulation
- 2D LiDAR-based environment perception
- SLAM with SLAM Toolbox
- Autonomous navigation with Nav2
- Object detection with YOLO
- Multi-object tracking with ByteTrack
- Perception-based robot behaviors

## Technology Stack

- ROS 2 Jazzy
- Gazebo Harmonic
- Python and C++
- URDF and Xacro
- SLAM Toolbox
- Navigation2
- OpenCV and YOLO
- ByteTrack
- Git and GitHub

## Current Progress

- [x] ROS 2 workspace initialized
- [x] Differential-drive robot model created
- [x] Robot description package created
- [x] Gazebo simulation world configured
- [x] Robot spawned successfully in Gazebo
- [x] LiDAR sensor added
- [ ] Reliable odometry and TF integration
- [ ] SLAM and mapping
- [ ] Autonomous navigation
- [ ] Object detection
- [ ] Multi-object tracking
- [ ] Perception-based navigation

## Project Structure

    robot_ws/
    ├── src/
    │   ├── robot_bringup/
    │   │   ├── launch/
    │   │   └── worlds/
    │   └── robot_description/
    │       ├── launch/
    │       └── urdf/
    ├── .gitignore
    └── README.md

## Environment

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- WSL2

## Project Status

This project is under active development. Features will be added and documented as they are implemented and tested.
