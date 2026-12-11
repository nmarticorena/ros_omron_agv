# OMRON ROS Robot driver

[![QUT Centre for Robotics Open Source](https://github.com/qcr/qcr.github.io/raw/master/misc/badge.svg)](https://qcr.github.io)

The OMRON LD-60 is a capable platform out of the box but has no ROS support. Fortunatelyt he LD-60 s still really a Pioneer at heart and there is significant resources in the public domain which can interface to the platform. 

This does not replace Mobile Planner. Mobile Planner is still used for map creation and robot configuration. *Note: Mobile planner will run inside Wine on Ubuntu 18.04

This driver currently assumes you have a user (which can be set via Mobile Planner) with no password. 

<img src="./docs/omron_robot.jpg" alt="LD-60 Robot" style="zoom:33%;" />

## Required Parameters

 **Host IP**: String     e.g. 172.168.1.1

 **Host Port**: String     e.g. 7272

 **User**: String  e.g. omron



## ROS 2 interfaces

### Published

* `/laser` and `/laser_low` publish point clouds in the `map` frame.
* `/map` and `/map_metadata` publish the map downloaded from the AGV with transient-local durability.
* `/tf` publishes `map → base_link`, and `/odom` publishes the matching pose and velocity. The driver uses interpolated pose telemetry when available.
* `/robot_status` publishes battery, docking, and navigation status. `batterypercentage` retains the legacy AGV convention, which can report voltage or state of charge depending on the controller. `battery_voltage` and `current_draw` carry the AGV's battery pack readings, or NaN when the AGV does not report them.

### Actions

* `/move_base` uses `omron_agv/action/MoveBase` to send a map-frame goal to the AGV's onboard navigation, report feedback, and stop on cancellation.

### Services

* `/dock` uses `omron_agv/srv/DockRequest`. The result reports whether the request was sent. Docking progress is available on `/robot_status`.

### Subscribed

* `/cmd_vel` accepts forward speed in m/s and yaw rate in rad/s. Zero commands and the watchdog stop manual driving.
* `/move_base_simple/goal` accepts a map-frame goal from RViz2.
* `/initialpose` forwards a map-frame pose to the AGV's localization system.
* `/omron/say` (`std_msgs/String`) speaks the text through the AGV's speaker.
* `/omron/set_volume` (`std_msgs/Int32`) sets the AGV's speaker volume.



## Getting Started

On the robot, run `pixi run --locked omron` in its ROS environment. The launch arguments `host`, `port`, and `user` configure the AGV connection.

On the PC, run `pixi run --locked omron-rviz` in the Zenoh client environment. The layout includes the map, both lasers, TF, and the pose and goal tools.
