# dexarm_description

This package contains the DexArm URDF, meshes, and ROS 2 controller configuration. The MoveIt planning configuration and demo launch live in `dexarm_moveit_config`.

## Installation
    mkdir -p ~/ros2_ws/src
    cd ~/ros2_ws/src
    git clone https://github.com/mounteverset/dexarm_description.git
    sudo apt update
    rosdep install --from-paths src --ignore-src -r -y

    cd ~/ros2_ws
    colcon build

    source ~/ros2_ws/install/setup.bash

## MoveIt 2 demo (ROS 2 Jazzy)

After building and sourcing the workspace:

```bash
ros2 launch dexarm_moveit_config moveit_demo.launch.py
```

Choose the `arm` planning group in RViz, set a goal, and use **Plan & Execute**. Add `rviz:=false` for headless use. The demo runs in `/dexarm_mock` on mock hardware and never opens a serial port.

## File Structure

The package is organized as follows:

- `urdf/` contains the arm and tool Xacro files. `urdf/STL/` contains the visual and collision meshes.
- `config/` contains the hardware mapping, initial joint positions, and ROS controller settings.
- `launch/` contains the standalone controller launch files.

## License

This package is licensed under the [BSD-3-Clause License](LICENSE). Please see the LICENSE file for more details.


