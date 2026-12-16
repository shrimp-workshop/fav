"""Compose the Newton gripper with the existing FAV / hippo_sim BlueROV."""
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
from fav_newton_trim import configure_ballast


def spawn(context):
    def value(name, default):
        return LaunchConfiguration(name, default=default).perform(context)
    vehicle = value('vehicle_name', 'bluerov00')
    enabled = value('use_gripper', 'true').lower() in ('true', '1')
    mappings = {
        'vehicle_name': vehicle,
        'use_gripper': 'true' if enabled else 'false',
        **{name: value(name, 'false') for name in (
            'use_vertical_camera', 'use_front_camera', 'use_range_sensor', 'use_acoustic_modem')},
    }
    # Omit unset arguments so the simulation and TF use the same Xacro defaults.
    for key in ('gripper_mount_xyz', 'gripper_mount_rpy'):
        override = value(key, '').strip()
        if override:
            mappings[key] = override
    model_dir = get_package_share_path('fav') / 'models/newton'
    # Xacro fills defaults into mappings. Detect explicit overrides before expansion.
    custom_pose = 'gripper_mount_xyz' in mappings or 'gripper_mount_rpy' in mappings

    # 1. Expand bluerov_with_newton.xacro into a URDF string in memory.
    # A caller who supplies a complete URDF bypasses both Xacro and trim.
    override = value('robot_description', '')
    description = override or xacro.process_file(
        str(model_dir / 'bluerov_with_newton.xacro'), mappings=mappings.copy()).toxml()

    # 2. Trim the hull in the generated URDF. The gripper links already
    # carry their own mass and inertia from Xacro.
    if enabled and not override:
        description = configure_ballast(
            description, vehicle, value('newton_ballast', 'auto'),
            custom_pose=custom_pose,
        )

    # 3. Pass the resulting XML to the HIPPO spawner as robot_description.
    # The source Xacro files stay unchanged.
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(get_package_share_path('hippo_sim') / 'launch/spawn_bluerov.launch.py')),
        launch_arguments={'robot_description': description, 'vehicle_name': vehicle,
                          'use_sim_time': value('use_sim_time', 'true')}.items(),
    )]
    if enabled:
        sim_time = value('use_sim_time', 'true').lower() in ('true', '1')
        elevated = value('enable_elevated_gripper', 'false') == 'true'
        if elevated and not sim_time:
            raise ValueError('enable_elevated_gripper requires use_sim_time:=true')
        clock = {'use_sim_time': sim_time}
        actions.append(Node(
            package='fav', executable='newton_gripper_controller.py', namespace=vehicle,
            parameters=[{**clock, 'enable_elevated_gripper': elevated}], output='screen'))
        # This second description supplies TF frames only. Gazebo uses the URDF above.
        frames = xacro.process_file(
            str(model_dir / 'newton_tf.xacro'), mappings=mappings.copy()).toxml()
        if elevated:
            states = '/' + vehicle + '/gripper/joint_states'
            actions.extend([
                Node(package='ros_gz_bridge', executable='parameter_bridge',
                     name='gripper_bridge', namespace=vehicle,
                     arguments=[states + '@sensor_msgs/msg/JointState[gz.msgs.Model'],
                     parameters=[clock], output='screen'),
                Node(package='robot_state_publisher', executable='robot_state_publisher',
                     name='gripper_state_publisher', namespace=vehicle,
                     parameters=[clock, {'robot_description': ParameterValue(frames, value_type=str)}],
                     remappings=[('joint_states', states)], output='screen'),
            ])
        else:
            # Keep the fixed mount and TCP available without publishing moving
            # joint transforms or subscribing to simulated joint measurements.
            for joint in ET.fromstring(frames).findall("joint[@type='fixed']"):
                origin = joint.find('origin')
                xyz = origin.get('xyz', '0 0 0').split()
                rpy = origin.get('rpy', '0 0 0').split()
                args = [arg for axis, val in zip(
                    ('x', 'y', 'z', 'roll', 'pitch', 'yaw'), xyz + rpy)
                        for arg in ('--' + axis, val)]
                actions.append(Node(
                    package='tf2_ros', executable='static_transform_publisher',
                    name='gripper_' + joint.get('name').split('/')[-1] + '_tf',
                    namespace=vehicle, parameters=[clock],
                    arguments=args + ['--frame-id', joint.find('parent').get('link'),
                                      '--child-frame-id', joint.find('child').get('link')]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_description', default_value='', description='Optional complete vehicle URDF override.'),
        DeclareLaunchArgument('use_gripper', default_value='true', description='Attach the Newton gripper to the FAV BlueROV.'),
        DeclareLaunchArgument('gripper_mount_xyz', default_value='', description='Gripper cap origin in the vehicle frame, metres.'),
        DeclareLaunchArgument('gripper_mount_rpy', default_value='', description='Gripper mounting roll, pitch and yaw, radians.'),
        DeclareLaunchArgument(
            'newton_ballast', default_value='auto',
            description='Auto for the stock mount, off for no trim, or comma-separated changes in kg x y z.'),
        DeclareLaunchArgument(
            'enable_elevated_gripper', default_value='false', choices=['false', 'true'],
            description='Enable simulation-only opening targets and joint feedback. Requires simulation time.'),
        OpaqueFunction(function=spawn),
    ])
