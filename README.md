# ROS2 Frontier Exploration Node

A lightweight **frontier-based autonomous exploration node** for ROS2.  
This node detects **frontiers (boundaries between explored and unexplored space)** in an occupancy grid map and automatically sends navigation goals to the Nav2 stack.

The implementation is intentionally simple and modular so that it can be easily understood, modified, and extended for robotics projects and research.

The system was tested using **TurtleBot4 Lite simulation** with **Gazebo, RViz, SLAM, and Nav2**.

---

## Overview
 
This node implements a **frontier exploration strategy**, where the robot navigates to the boundary between known and unknown regions of the map.

## How to run this node. 

1. Clone this repo into your workspace. 
2. build using colcon
3. source setup.bash
4. run the following script : ros2 run autonomous_exploration explorer_node


