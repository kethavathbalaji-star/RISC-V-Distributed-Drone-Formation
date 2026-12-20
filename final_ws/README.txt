FINAL PART-B: RISC-V BASED DRONE CONTROLLER DESIGN FOR DISTRIBUTED FORMATION
Scope: high-level Gazebo Harmonic / ROS 2 Jazzy kinematic simulation.

1. Close any earlier Gazebo simulation for best VM performance.
2. Build: bash ~/drone_formation/final_ws/build.sh
3. Run:   bash ~/drone_formation/final_ws/run_demo.sh
4. Watch the three models. Use the mouse to zoom out so the 10 m travel is visible.
   Blue = leader, green = follower1, orange = follower2.
   At 0-6 s, followers converge to offsets (-2,+1.5,0) and (-2,-1.5,0) m.
   At 6-26 s, leader travels +X at 0.5 m/s.
   At 26-34 s, leader stops and formation holds.
5. Open a second terminal while the simulation is running:
      source /opt/ros/jazzy/setup.bash
      ros2 node list
      ros2 topic echo /formation_final/leader_state --once
   The three independent processes are formation_leader, formation_follower1,
   and formation_follower2. Followers receive the leader state over ROS 2,
   read only their own model pose from Gazebo and calculate their own command.
6. At completion, the terminal prints a report directory under final_ws/results/.
   Look at performance_summary.txt, formation_results.svg, and the CSV files.
   Open the SVG in a browser or image viewer. Screenshots are taken manually.
7. Press Ctrl+C to close the demonstration after capturing screenshots.

C++ source: src/formation_final/src/final_controller.cpp
Reusable controller law: src/formation_final/include/formation_final/control.hpp
Build file: src/formation_final/CMakeLists.txt
Manifest: src/formation_final/package.xml
World: src/formation_final/worlds/formation_demo.sdf

Controller:
  e = pL + offset - pFollower
  e_dot = vL - vFollower
  vCommand = limit(vL + 0.9*e + 0.12*e_dot, 1.5 m/s)
  pCommand = pFollower + vCommand * sample_time
Sample interval: nominally 0.1 s (10 Hz, wall clock).
Both followers get measured leader position and filtered measured velocity over
ROS 2. Their own pose is read from Gazebo and the velocity is estimated by
finite differences with smoothing. Gazebo UserCommands applies each updated
model pose. If observations become stale, pose commands are suspended.
This is a leader-follower distributed controller with a shared leader reference;
not a fully decentralized consensus controller or a physical flight controller.

Use results from the actual run; do not present the unit-test results as Gazebo
validation. Demo pass criteria appear in performance_summary.txt.
Actual performance is dependent on VM load, service response, and feedback rate.
If the new simulation cannot run, summarize the earlier already-tested trial:
  python3 ~/drone_formation/final_ws/summarize_previous.py

The computation in control.hpp can later be ported to a supported fixed-point
RV32I firmware implementation. This package is not compiled for RV32I hardware
and is not direct Gazebo-Verilog co-simulation. Physical flight, collision
avoidance, motor dynamics, sensor/communication faults, and RTL/PPA are outside
this simulation's scope. Do not use this program on a real drone.
