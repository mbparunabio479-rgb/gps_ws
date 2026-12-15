# CAC Rover STEP-to-RViz visualization package

This package contains a single-mesh, visualization-only URDF generated from `FINAL_CAC_ROVER.step`.
The STEP file imported as a compound with 98 solids. The overall bounding box is approximately 636.66 x 719.50 x 312.64 STEP units; the mesh is scaled by 0.001 in URDF on the assumption that STEP units are millimetres.

## Install on Ubuntu 24.04 / ROS 2 Jazzy

Copy `cac_rover_description` into `~/cac_rover_ws/src/`, then run:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install ros-jazzy-robot-state-publisher ros-jazzy-rviz2
cd ~/cac_rover_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch cac_rover_description display.launch.py
```

This is a first visualization pass. The model is one fixed link, so individual wheels cannot rotate. If the model appears too large/small, verify the source STEP unit convention before changing the `scale` in `urdf/cac_rover.urdf`.
