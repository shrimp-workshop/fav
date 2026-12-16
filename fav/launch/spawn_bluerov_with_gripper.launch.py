"""Compose the Newton gripper with the existing FAV / hippo_sim BlueROV."""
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
    override = value('robot_description', '')
    description = override or xacro.process_file(
        str(model_dir / 'bluerov_with_newton.xacro'), mappings=mappings.copy()).toxml()
    if enabled and not override:
        description = configure_ballast(
            description, vehicle, value('newton_ballast', 'auto'),
            custom_pose=custom_pose,
        )
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(get_package_share_path('hippo_sim') / 'launch/spawn_bluerov.launch.py')),
        launch_arguments={'robot_description': description, 'vehicle_name': vehicle,
                          'use_sim_time': value('use_sim_time', 'true')}.items(),
    )]
    if enabled:
        prefix = '/' + vehicle + '/gripper/'
        clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time', default='true'), value_type=bool)}
        actions.extend([
            Node(package='fav', executable='newton_gripper_controller.py', namespace=vehicle, parameters=[clock], output='screen'),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='gripper_bridge', namespace=vehicle,
                 arguments=[
                     prefix + 'jaw_target@std_msgs/msg/Float64]gz.msgs.Double',
                     prefix + 'pusher_target@std_msgs/msg/Float64]gz.msgs.Double',
                     prefix + 'joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                 ], parameters=[clock], output='screen'),
            Node(package='robot_state_publisher', executable='robot_state_publisher', name='gripper_state_publisher', namespace=vehicle,
                 parameters=[clock, {'robot_description': ParameterValue(
                     xacro.process_file(str(model_dir / 'newton_tf.xacro'), mappings=mappings.copy()).toxml(), value_type=str)}],
                 remappings=[('joint_states', prefix + 'joint_states')], output='screen'),
        ])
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
        OpaqueFunction(function=spawn),
    ])
