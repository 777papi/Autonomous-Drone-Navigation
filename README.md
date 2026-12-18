# Autonomous Drone Navigation using PX4 and ROS2

A* path planning algorithm integrated with PX4 SITL and ROS2 Humble
for autonomous drone navigation in Gazebo simulation.

## Team
- Ashlesh Kalloor (PES1UG23EC061)
- M Ashutosh Rao (PES1UG23EC063)
- Aashish Venkatakrishnan (PES1UG23EC006)

## Stack
- Ubuntu 22.04
- ROS2 Humble
- PX4 SITL + Gazebo Classic
- Micro XRCE-DDS Agent
- Python 3.10

## How to Run
Run these commands in separate terminals:

1. `cd ~/PX4-Autopilot && make px4_sitl gazebo-classic_iris`
2. `MicroXRCEAgent udp4 -p 8888`
3. `ros2 run drone_planner drone_planner`