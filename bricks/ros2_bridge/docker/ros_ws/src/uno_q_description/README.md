# UNO Q Robot Description

## Model source

Original SolidWorks URDF and STL geometry.

All mesh coordinates use meters.

The original CAD geometry and joint origins are preserved.
Only package resource URIs have been renamed.

## Geometry

CAD wheel separation: 0.15056 m
CAD axle height: 0.03316983169 m

Calibrated controller wheel separation: 0.1535 m
Controller wheel diameter: 0.065 m

CAD geometry and calibrated kinematics are independent.

## TF ownership

- odom -> base_footprint: uno_q_base_node
- base_footprint -> base_link: robot_state_publisher
- Wheel joints: robot_state_publisher and /joint_states
- caster_link: fixed
- laser_link: fixed
- imu_link: provisional fixed transform

IMU installation pose and LiDAR scan direction must
be verified on the physical robot.

## Visualization

Foxglove Bridge serves package:// mesh resources.

This package does not require RViz2 or Gazebo.

The model is intended for visualization and TF.
Collision and inertia models are not calibrated.
