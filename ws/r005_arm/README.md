# r005_arm — URDF converted from SolidWorks STEP

- urdf/r005_arm.urdf : 7 links (base_link, link1-6), 6 revolute joints
- meshes/*.stl       : one STL per link, in link frame, metres, Z-up

Joints (zero pose = pose in the exported STEP, arm upright):
| joint  | parent -> child   | axis   | limit (placeholder) |
| joint1 | base_link -> link1 | z (yaw)   | ±170° |
| joint2 | link1 -> link2     | -y (pitch)| ±120° |
| joint3 | link2 -> link3     | -y (pitch)| ±120° |
| joint4 | link3 -> link4     | z (roll)  | ±180° |
| joint5 | link4 -> link5     | -y (pitch)| ±120° |
| joint6 | link5 -> link6     | z (roll)  | ±180° |

Mass/inertia computed exactly from CAD solids with density 2700 kg/m^3 (aluminium).
If parts are 3D printed, scale every <mass> and <inertia> by (your density / 2700),
e.g. PLA 100% infill ≈ 1240 → ×0.46.

Quick test:  pip install yourdfpy && yourdfpy urdf/r005_arm.urdf   (or check_urdf / RViz / PyBullet)
ROS 2: copy this folder into ~/ros2_ws/src/, then
  colcon build --packages-select r005_arm && source install/setup.bash
  ros2 launch r005_arm display.launch.py   # RViz + joint slider GUI
