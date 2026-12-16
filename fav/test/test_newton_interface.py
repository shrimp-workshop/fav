"""Verify the Newton ROS interface and opt-in gate without launching Gazebo."""
import importlib.util
import os
from pathlib import Path
import unittest

from ament_index_python.packages import get_package_prefix, get_package_share_path
from hippo_msgs.msg import NewtonGripperCommand
from launch import LaunchContext
import rclpy
from rclpy.parameter import Parameter
from scenario_msgs.msg import ElevatedNewtonGripperCommand


def module(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


controller = module(Path(get_package_prefix('fav')) / 'lib/fav/newton_gripper_controller.py')
launch = module(get_package_share_path('fav') / 'launch/spawn_bluerov_with_gripper.launch.py')


class GripperInterface(unittest.TestCase):
    def setUp(self):
        os.environ['GZ_PARTITION'] = 'newton_test_' + str(os.getpid())
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        os.environ['ROS_DOMAIN_ID'] = str(150 + os.getpid() % 70)

    def start(self, *settings):
        args = ['--ros-args', '-r', '__ns:=/test_rov']
        for setting in settings:
            args.extend(['-p', setting])
        rclpy.init(args=args)
        self.addCleanup(rclpy.shutdown)
        node = controller.NewtonGripper()
        self.addCleanup(node.destroy_node)
        return node

    def test_default_and_actions(self):
        node = self.start('use_sim_time:=true')
        self.assertIsNone(node.opening_pub)
        topics = {sub.topic_name for sub in node.subscriptions}
        self.assertIn('/test_rov/gripper_command', topics)
        self.assertFalse(any('elevated' in topic for topic in topics))
        result = node.set_parameters([Parameter('enable_elevated_gripper', value=True)])
        self.assertFalse(result[0].successful)
        for action, target in [(NewtonGripperCommand.ACTION_OPEN, 1.0),
                               (NewtonGripperCommand.ACTION_NONE, 0.37),
                               (77, 0.37), (NewtonGripperCommand.ACTION_CLOSE, 0.0)]:
            node.fraction = 0.37
            node.command(NewtonGripperCommand(action=action))
            self.assertEqual(node.target, target)

    def test_opt_in(self):
        node = self.start('use_sim_time:=true', 'enable_elevated_gripper:=true')
        topics = {sub.topic_name for sub in node.subscriptions}
        self.assertIn('/test_rov/gripper_command', topics)
        self.assertIn('/test_rov/elevated_gripper_command', topics)
        self.assertIsNotNone(node.opening_pub)
        result = node.set_parameters([Parameter('use_sim_time', value=False)])
        self.assertFalse(result[0].successful)
        self.assertTrue(node.get_parameter('use_sim_time').value)
        for opening in [0.42, -0.5, 1.1, float('nan'), float('inf')]:
            node.position(ElevatedNewtonGripperCommand(target_opening=opening))
            self.assertEqual(node.target, 0.42)
        node.command(NewtonGripperCommand(action=NewtonGripperCommand.ACTION_CLOSE))
        self.assertEqual(node.target, 0.0)

    def test_wall_clock_rejected(self):
        with self.assertRaisesRegex(ValueError, 'use_sim_time'):
            self.start('enable_elevated_gripper:=true')
        context = LaunchContext()
        context.launch_configurations.update({'enable_elevated_gripper': 'true',
                                               'use_sim_time': 'false'})
        with self.assertRaisesRegex(ValueError, 'use_sim_time'):
            launch.spawn(context)

    def test_vehicle_without_gripper(self):
        context = LaunchContext()
        context.launch_configurations.update({'enable_elevated_gripper': 'true',
                                               'use_gripper': 'false'})
        self.assertEqual(len(launch.spawn(context)), 1)


if __name__ == '__main__':
    unittest.main()
