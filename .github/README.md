# SHRIMP | BlueROV with the Newton gripper

This branch runs the FAV BlueROV in Gazebo with an articulated Blue Robotics Newton R3. The gripper sits on the starboard crossbar beside the lower tube and points 10° down and 10° inward.

[Launch options](#launch-options) · [Physical parameters and sources](../fav/models/newton/README.md) · [Trim results](../fav/models/newton/README.md#free-water-results)

![Two synchronized views of the trimmed vehicle opening and closing the gripper at zero thrust](../docs/newton/media/trimmed-jaw-cycle.gif)

*The jaws complete a 13.5 mm piston stroke in still water. Both cameras stayed fixed. The vehicle had no supports or thruster commands. The right view is a crop of the front camera.*

## Run the simulation

Use ROS 2 Jazzy and Gazebo Harmonic with the FAV dependencies installed. The controller requires [hippo_msgs](https://github.com/HippoCampusRobotics/hippo_msgs/blob/main/msg/NewtonGripperCommand.msg) and the Gazebo Python modules for Transport 13 and Messages 10. The tested versions were Gazebo Sim 8.15.0, [hippo_sim 1.0.5](https://github.com/HippoCampusRobotics/hippo_sim/tree/1.0.5) and [hippo_gz_plugins 1.0.3](https://github.com/HippoCampusRobotics/hippo_gz_plugins/tree/1.0.3). Run these commands from the repository root in Bash.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths fav scenario_msgs keyboard_control --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
ros2 launch fav simulation.launch.py vehicle_name:=bluerov00
```

**The vehicle name is required.** In another terminal at the repository root, source the workspace and open the jaws.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic pub --once /bluerov00/gripper_command hippo_msgs/msg/NewtonGripperCommand '{action: 1}'
```

On `gripper_command`, use `{action: 2}` to close and `{action: 0}` to stop and hold. The default interface has no joint feedback. The [command guide](../fav/models/newton/README.md#command-and-feedback) explains how to opt into simulation-only position control and feedback.

## Launch options

| Task | Command after sourcing the workspace |
| --- | --- |
| Simulation-only position targets and feedback | `ros2 launch fav simulation.launch.py vehicle_name:=bluerov00 enable_elevated_gripper:=true` |
| Standard pool with automatic trim | `ros2 launch fav simulation.launch.py vehicle_name:=bluerov00` |
| Wall AprilTags and range sensor | `ros2 launch fav simulation_with_tags.launch.py vehicle_name:=bluerov00` |
| Headless simulation | `ros2 launch fav simulation.launch.py vehicle_name:=bluerov00 start_gui:=false` |
| Newton with corrected buoyancy and unchanged ballast | `ros2 launch fav simulation.launch.py vehicle_name:=bluerov00 newton_ballast:=off` |
| Stock BlueROV without the gripper | `ros2 launch fav simulation.launch.py vehicle_name:=bluerov00 use_gripper:=false` |

The [standard launch](../fav/launch/simulation.launch.py) and [tagged launch](../fav/launch/simulation_with_tags.launch.py) start Gazebo and call the same [vehicle spawner](../fav/launch/spawn_bluerov_with_gripper.launch.py). Use the spawner alone only when Gazebo is already running. A different vehicle name changes the ROS namespace in every command above.

### What the simulation demonstrates

A free release from 2 m settled at 2.066 m after 26 s. Over the final six seconds, downward drift averaged **0.115 mm/s**. During a reference cycle on the earlier ROS service interface, peak absolute pitch was **0.755°** and peak absolute roll was **0.260°**. These measurements apply to the stock angled mount and the simulated ballast preset. Grasp forces, payload handling and hardware trim still need physical validation.

Run `python3 fav/test/test_newton_interface.py` to check the interface gate. Run `python3 fav/test/test_newton_trim.py` to check the installed launch configuration, buoyancy and mass properties. See the [model guide](../fav/models/newton/README.md) for the calculation, additional GIFs, test conditions and custom mount settings.
