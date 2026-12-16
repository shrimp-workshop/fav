# Newton R3 physical model

[Run FAV](../../../.github/README.md) · [Buoyancy](#buoyancy) · [Ballast](#ballast) · [Free-water results](#free-water-results) · [Tests](#tests)

The simulation combines an eight-thruster BlueROV with a Newton gripper on the forward starboard crossbar. The tables separate manufacturer data, upstream simulation settings and engineering estimates. All positions use a right-handed frame with **x forward, y port and z up**. Code uses metres, kilograms, seconds and radians.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch fav simulation.launch.py vehicle_name:=bluerov00
```

## Geometry and actuation

| Quantity | Value | Basis |
| --- | ---: | --- |
| Mass in air, including cable | 524 g | [Blue Robotics product specifications][spec] |
| Apparent weight in water, including cable | 267 g equivalent | [Blue Robotics product specifications][spec] |
| Piston travel | 13.5 mm | [Manufacturer travel][spec] and [controller][controller] |
| Full travel time | 1.6 s | [Nominal open or close time][spec] |
| Nominal jaw opening | 62 mm | [Manufacturer specification][spec]. The test measures piston travel and joint angles. |
| Cap position in `base_link` | (225, −52, −83) mm | [SHRIMP mount selection][macro] |
| Mount roll, pitch, yaw | (0°, 10°, 10°) | [SHRIMP mount selection][macro]. Positive pitch points down and positive yaw turns inward from starboard. |
| Nominal tool frame | 70 mm ahead of the cap | [Fixed TCP frame][macro]. The grasp centre depends on the object. |

![The supported Newton opens, holds and closes, seen from the side of the lower tube](../../../docs/newton/media/jaw-closeup.gif)

*This close-up checks articulation on a supported test rig. The free-water test below uses no supports.*

The [controller][controller] moves the commanded piston position by up to 8.4375 mm/s. For stroke `s` in metres, each jaw target is `atan2(s − 0.00013, 0.020) − atan2(−0.00013, 0.020)`. The nominal pin offset and slot geometry come from the [R3 assembly][cad]. The axes have opposite signs, so the same command opens both jaws. Gazebo drives the jaws and piston separately.

| Simulation setting | Value | Where it is set |
| --- | --- | --- |
| Jaw travel and rate limit | 0 to 0.59577 rad, 0.43 rad/s | [Joint and controller definitions][macro] |
| Jaw effort limit and viscous damping | 2 N·m, 0.01 N·m·s/rad | [Joint definitions][macro] |
| Piston effort limit and damping | 30 N, 0.1 N·s/m | [Joint definitions][macro] |
| Piston controller | P 3000, I 100, D 24, integral clamp ±2 | [Gazebo position controller][macro] |

These are simulation settings. The contact geometry, friction, stall response and grasp force have not been validated against hardware.

### Command and feedback

The default ROS interface subscribes to `/<vehicle>/gripper_command` with the existing [hippo_msgs/msg/NewtonGripperCommand](https://github.com/HippoCampusRobotics/hippo_msgs/blob/main/msg/NewtonGripperCommand.msg). The controller starts closed. An action sets the direction until the travel limit or a subsequent valid command. A single message is enough. There is no inactivity timeout.

| `action` | Constant | Effect in FAV |
| ---: | --- | --- |
| 0 | `ACTION_NONE` | Stop at the current commanded position |
| 1 | `ACTION_OPEN` | Drive toward full travel |
| 2 | `ACTION_CLOSE` | Drive toward zero travel |

```bash
ros2 topic pub --once /bluerov00/gripper_command hippo_msgs/msg/NewtonGripperCommand '{action: 1}'
ros2 topic pub --once /bluerov00/gripper_command hippo_msgs/msg/NewtonGripperCommand '{action: 0}'
ros2 topic pub --once /bluerov00/gripper_command hippo_msgs/msg/NewtonGripperCommand '{action: 2}'
```

Unknown actions leave the current target unchanged. The controller accepts the header and processes commands in arrival order. The former Trigger services, raw PWM input and Float64 position command have been removed. The mount and nominal TCP transforms remain available in the default configuration.

#### Simulation-only position control

To enable the additional subscriber, launch the simulation with the explicit startup flag. The default is `false`. Enabling requires `use_sim_time:=true`, which FAV sets by default. You cannot switch modes through a runtime parameter change. Restart the launch to switch modes.

```bash
ros2 launch fav simulation.launch.py vehicle_name:=bluerov00 enable_elevated_gripper:=true
```

In another sourced terminal, request half travel and inspect the simulated joint positions.

```bash
ros2 topic pub --once /bluerov00/elevated_gripper_command scenario_msgs/msg/ElevatedNewtonGripperCommand '{target_opening: 0.5}'
ros2 topic echo /bluerov00/gripper/joint_states --once
```

| Additional endpoint under `/<vehicle>/` | Type | Meaning |
| --- | --- | --- |
| `elevated_gripper_command` | [scenario_msgs/msg/ElevatedNewtonGripperCommand](../../../scenario_msgs/msg/ElevatedNewtonGripperCommand.msg) | `target_opening` is normalized piston travel. 0 closes, 0.5 requests 6.75 mm and 1 opens fully. |
| `gripper/commanded_opening` | `std_msgs/msg/Float64` | Commanded fraction of full stroke |
| `gripper/joint_states` | `sensor_msgs/msg/JointState` | Gazebo joint positions. Jaw angles are radians and pusher travel is metres. |

The HIPPO command stays active in elevated mode. The last valid command received on either input sets the target. Invalid or nonfinite position requests are ignored. Only elevated mode exposes the moving jaw transforms and simulated readings on ROS. No motor current or grasp detection is modeled.

The flag controls the ROS interface. Gazebo's own transport remains available to the simulator and test observers. A participant with direct access to Gazebo can still read simulator state.

## Mass and inertia

The public [Newton R3 STEP assembly][cad] is the source for four meshes. The [exporter][exporter] groups its 24 solids, transforms CAD millimetres to ROS metres, and scales the volume inertia tensor of each rigid part to its assigned mass. The [mesh manifest][manifest] records the source SHA-256, solid indices, centres of mass, full inertia tensors and output hashes.

| Part | Assigned mass | How the value was obtained |
| --- | ---: | --- |
| Body and lumped cable | 402.143 g | Remaining mass after subtracting the jaws and pusher from 524 g |
| Left jaw | 39.286 g | CAD volume at an assumed density of 2700 kg/m³ |
| Right jaw | 32.571 g | Same density applied to the other jaw |
| Pusher | 50.000 g | Assumed assembly mass |

The centre of mass of the closed assembly is approximately (168.73, −62.03, −72.85) mm in `base_link`. The collars and feet are visual approximations with no added mass or collision surfaces. The cable does not flex in the model.

### Hull and water

| Parameter | Value in the tested setup | Source |
| --- | --- | --- |
| Base mass before trim | 11 kg | [BlueROV parameters, hippo_sim 1.0.5][params] |
| Diagonal inertia before trim | (0.15, 0.15, 0.20) kg·m² | [BlueROV parameters][params] |
| Rotors | 8 × 0.00001 kg | [Thruster layout][layout] and [T200 model][rotor] |
| Hull buoyancy origin | (0, 0, 5) mm | [BlueROV parameters][params] |
| Hull compensation before trim | 1.001 | [Hull plugin configuration][hull] and [parameters][params] |
| Linear damping on each axis | 7 N·s/m | [Parameters][params] and [damping implementation][hydro] |
| Angular damping on each axis | 0.3 N·m·s/rad | [Parameters][params] and [damping implementation][hydro] |
| Linear and angular added mass | Zero on all axes | [BlueROV parameters][params] |

The model retains the stock hull damping. It has no separate measured gripper drag or added mass. A good static balance does not establish accuracy during manoeuvres.

## Buoyancy

The [HIPPO buoyancy plugin][lift] multiplies the mass of its target link by a compensation factor and 9.81. Gazebo normally combines fixed links. Merging the Newton body into the hull would therefore increase lift at the hull. The [gripper macro][macro] preserves the rigid mount joint and attaches a second buoyancy plugin to the gripper body.

1. The [published weights][spec] give a displaced mass of **0.524 − 0.267 = 0.257 kg** including the cable. The fully submerged force is **0.257 × 9.81 = 2.521 N upward**.
2. The gripper plugin acts on the 0.402142551 kg body and represents the entire assembly. Its compensation factor is `0.257 / 0.402142551 ≈ 0.639077`. The moving links receive no duplicate lift.
3. At an assumed freshwater density of 1000 kg/m³, 257 cm³ of displaced volume is required. The STEP solids account for 115.41 cm³. We place the remaining 141.59 cm³ at the barrel midpoint, 97.731 mm behind the cap. This gives an **estimated** centre of displacement 76.05 mm behind the cap, or (151.25, −65.03, −69.76) mm in `base_link`. It stays fixed as the jaws move.

The calculation uses the published apparent weight. The water density at the manufacturer's measurement, the submerged cable routing and the exact pressure housing displacement remain uncertain.

## Ballast

[Blue Robotics recommends adjusting frame weights][install] after fitting the gripper. The FAV hull has one combined mass, so the [trim helper][trim] models signed changes at four assumed locations. These positions and masses are specific to this simulation.

| Position | x, y, z in mm | Mass change |
| --- | --- | ---: |
| Forward starboard | (150, −180, −104) | −187.5 g |
| Forward port | (150, 180, −104) | −100.0 g |
| Aft starboard | (−150, −180, −104) | +21.5 g |
| Aft port | (−150, 180, −104) | +21.5 g |
| **Net change** | | **−244.5 g** |

### Why remove 244.5 g?

In the tested world gravity was 9.80 m/s². The [HIPPO plugin][lift] uses 9.81 m/s² for lift. The original hull already has a small positive buoyancy margin.

```text
Loaded mass before trim = 11 + 8 × 0.00001 + 0.524 = 11.52408 kg
Fully submerged lift    = (11 × 1.001 + 0.257) × 9.81 = 110.53908 N
Required mass reduction = 11.52408 − 110.53908 / 9.80 = 0.244582 kg
```

Balancing the forward and starboard moments gives an equivalent removal point at x = 202.4 mm and y = −64.5 mm. Removing weight at the front and moving some of it aft achieves that moment with positions inside the assumed ballast layout. The rounded prescription leaves a 10.7555 kg hull. The helper moves its centre of mass, updates the full inertia tensor using the parallel-axis theorem and rescales hull compensation to `11.011 / 10.7555` to preserve displacement.

### Change the configuration

- `newton_ballast:=auto` applies the preset for the standard mount. `newton_ballast:=off` keeps separate gripper buoyancy with the original hull mass.
- `gripper_mount_xyz` takes three metres and `gripper_mount_rpy` takes three radians. Supplying either disables automatic ballast. Recheck clearance, collar alignment and trim for a new pose.
- Explicit ballast changes replace the preset. Each row contains signed kilograms followed by x, y and z in metres. The example below moves 100 g aft on the starboard side.
- A complete `robot_description` override passes through unchanged. Expanding [the Xacro](bluerov_with_newton.xacro) directly includes separate lift. The [launcher][launch] applies ballast after expansion.

```bash
ros2 launch fav simulation.launch.py vehicle_name:=bluerov00 \
  newton_ballast:="-0.1 0.15 -0.18 -0.104,0.1 -0.15 -0.18 -0.104"
```

## Free-water results

Both vehicles started level at 2 m in still water. There were no thruster commands, supports or floor contacts. The table uses mean angles and a linear fit to depth from 20 s to the last sample near 26 s. Positive pitch points the nose down. Positive roll lowers the starboard side.

| Configuration | Pitch | Roll | Vertical speed | Final depth |
| --- | ---: | ---: | ---: | ---: |
| Bare BlueROV | 0.00° | 0.00° | 31.02 mm/s up | 1.304 m |
| Original merged gripper body | 41.29° | 18.83° | 138.44 mm/s down | 5.434 m |
| Separate gripper buoyancy, unchanged ballast | 32.75° | 11.82° | 342.41 mm/s down | 10.398 m |
| **Current automatic trim** | **−0.083°** | **0.026°** | **0.115 mm/s down** | **2.066 m** |

The separate lift calculation removed the excess hull buoyancy. The interim vehicle sank faster even as its pitch improved. After the ballast adjustment, the vehicle descended 6.6 cm in total, mostly during startup. The steady drift figure describes the final six seconds.

![The current trimmed BlueROV cycles the gripper without thruster input](../../../docs/newton/media/trimmed-jaw-cycle.gif)

*Current preset. The recording starts 12 seconds after release, following 3.10 seconds of measured stability. A reference test using the earlier ROS service interface measured a peak pitch of 0.755°, peak roll of 0.260° and 1.22 mm of depth variation over ten seconds. Released at 8° pitch and 5° roll, the vehicle recovered to within ±2° on both axes in 1.07 seconds.*

<details>
<summary>View the original failure before the buoyancy and ballast corrections</summary>

![The bare vehicle rises while the original gripper model pitches down and sinks](../../../docs/newton/media/original-release.gif)

*Historical model. The two fixed cameras use different depth origins. The grid spacing is 25 cm. This recording shows steady descent before the corrections. Turning ballast off today still keeps the separate gripper buoyancy.*

</details>

## Tests

Run from the repository root after building and sourcing the workspace. The [trim tests](../../test/test_newton_trim.py) exercise the installed launcher, mass properties, exported SDF buoyancy links, manual pose overrides and disabled-gripper path.

```bash
python3 fav/test/test_newton_interface.py
python3 fav/test/test_newton_trim.py
```

The [supported smoke test](../../test/newton_gazebo_smoke.py) checks joint actuation with temporary stands and retaining clips. It needs NumPy, OpenCV, FFmpeg and the Gazebo Harmonic Python modules `gz.transport13` and `gz.msgs10`. Give each run a fresh output directory outside the checkout.

```bash
python3 fav/test/newton_gazebo_smoke.py --output "$(mktemp -d)"
python3 fav/test/newton_gazebo_smoke.py --enable-elevated-gripper --output "$(mktemp -d)"
```

The first run checks for absent elevated subscribers and feedback, then sends a probe that must leave the gripper closed. The second explicitly enables the position subscriber and verifies the half-stroke reading. Both runs measure joints directly over Gazebo transport.

The smoke test waits for three continuous simulation seconds below 2 mm/s translation and 0.01 rad/s rotation, with less than 3 mm position variation. Its fixtures and cameras belong only to the test. The dedicated free-water recordings above use separate fixed cameras. All GIFs preserve elapsed simulation time at 10 frames/s.

**Known issue.** With `hippo_sim` 1.0.5 the [Gazebo launcher][gzlaunch] can report a `Shutdown` event-handler exception on exit. Both standard and tagged headless runs finished their measurements before this message.

## CAD provenance

Blue Robotics supplies the [Newton R3 public assembly][cad]. The four STL files are derived from that assembly. The [manifest][manifest] pins the STEP SHA-256. To regenerate the meshes, use `cadquery-ocp==8.0.1.1.0`, NumPy and `trimesh` in a separate environment and run the [exporter][exporter] against the extracted STEP file.

```bash
python3 fav/tools/export_newton_meshes.py /path/to/assembly.step \
  /path/to/output/meshes --scratch /path/to/scratch
```

[spec]: https://bluerobotics.com/store/thrusters/grippers/newton-gripper-asm-r2-rp/
[cad]: https://cad.bluerobotics.com/NEWTON-GRIPPER-ASM-R3-PUBLIC.zip
[install]: https://bluerobotics.com/learn/newton-subsea-gripper-installation/
[params]: https://github.com/HippoCampusRobotics/hippo_sim/blob/1.0.5/models/bluerov/urdf/bluerov_params.xacro
[hull]: https://github.com/HippoCampusRobotics/hippo_sim/blob/1.0.5/models/bluerov/urdf/bluerov_macro.xacro
[layout]: https://github.com/HippoCampusRobotics/hippo_sim/blob/1.0.5/models/bluerov/urdf/bluerov_thrusters.xacro
[rotor]: https://github.com/HippoCampusRobotics/hippo_sim/blob/1.0.5/models/thruster/urdf/t200_params.xacro
[lift]: https://github.com/HippoCampusRobotics/hippo_gz_plugins/blob/1.0.3/src/buoyancy/buoyancy_private.cpp
[hydro]: https://github.com/HippoCampusRobotics/hippo_gz_plugins/blob/1.0.3/src/hydrodynamics/hydrodynamics.cpp
[gzlaunch]: https://github.com/HippoCampusRobotics/hippo_sim/blob/1.0.5/launch/start_gazebo.launch.py
[macro]: newton_macro.xacro
[controller]: ../../nodes/newton_gripper_controller.py
[trim]: ../../tools/fav_newton_trim.py
[launch]: ../../launch/spawn_bluerov_with_gripper.launch.py
[exporter]: ../../tools/export_newton_meshes.py
[manifest]: meshes/provenance.json
