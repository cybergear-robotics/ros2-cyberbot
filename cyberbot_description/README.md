# CyberBot ROS 2 Description Package

ROS 2 description package for Cyberbot. It contains the robot's SDF model and
mesh assets, ROS launch files and description helper nodes.

The model is exported from Onshape with
[`onshape-to-robot`](https://onshape-to-robot.readthedocs.io/).

## Updating URDF and MJCF

```bash
onshape-to-robot mjcf
onshape-to-robot urdf
```

## Use the description

After building and sourcing the ROS 2 workspace, launch the robot description:

```bash
ros2 launch cyberbot_description description.launch.py
```
