# RISC-V Based Drone Controller Design for Distributed Formation

## Project Overview

This project focuses on the development of a RISC-V-based drone controller for distributed multi-drone formation control.

The formation control algorithms are developed using C++ and evaluated through ROS 2 and Gazebo simulation.

## Objectives

- Develop distributed drone formation control algorithms.
- Implement leader-follower formation control.
- Maintain desired relative positions between multiple drones.
- Analyse formation tracking errors.
- Explore integration with a RISC-V-based controller.

## Technologies Used

- C++
- ROS 2 Jazzy Jalisco
- Gazebo Harmonic
- Ubuntu 24.04 LTS
- RISC-V RV32I
- Verilog HDL
- Visual Studio Code

## Formation Control Features

- Leader-follower architecture
- Proportional control
- Proportional-derivative control
- Velocity estimation
- Feedforward control
- Straight-line trajectory
- Square trajectory
- Circular trajectory
- Zigzag and custom trajectories
- Manual keyboard control

## Simulation Architecture

The simulation consists of three drones:

- Leader
- Follower 1
- Follower 2

The followers calculate their desired positions and apply formation control algorithms to maintain the required formation while tracking the leader.

## Project Status

Academic minor project under development.

Formation control algorithms are evaluated in simulation. RISC-V hardware integration is a separate project workstream.

## Author

Kethavath Balaji

B.Tech – Electronics and Communication Engineering