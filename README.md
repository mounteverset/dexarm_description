# dexarm_description

This package contains the URDF model, meshes, and associated configuration files for the DexArm robotic manipulator. It provides a detailed representation of the robot's physical and visual characteristics, enabling simulation and visualization within the ROS2 framework.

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
ros2 launch dexarm_description moveit_demo.launch.py
```

Choose the `arm` planning group in RViz, set a goal, and use **Plan & Execute**. Add `rviz:=false` for headless use. The demo runs in `/dexarm_mock` on mock hardware and never opens a serial port.

## File Structure

The package is organized as follows:

- **urdf/**: Contains the Xacro files defining the robot's URDF model.
- **meshes/**: Holds the 3D models (in formats like STL or DAE) used for visualization and collision detection.
- **launch/**: Includes launch files for starting various configurations of the robot in simulation or visualization tools.
- **config/**: Stores configuration files, such as joint limits or physical parameters.
- **package.xml** and **CMakeLists.txt**: Standard ROS2 package files containing metadata and build instructions.

## License

This package is licensed under the [BSD-3-Clause License](LICENSE). Please see the LICENSE file for more details.


