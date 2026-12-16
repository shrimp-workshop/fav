#!/usr/bin/env python3
"""Drive a Gazebo Newton from the HIPPO action topic."""
import math

import rclpy
from gz.msgs10.double_pb2 import Double
from gz.transport13 import Node as Transport
from hippo_msgs.msg import NewtonGripperCommand
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from std_msgs.msg import Float64

TRAVEL = 0.0135
CYCLE_TIME = 1.6


def jaw_angle(extension):
    """Pin-slot geometry from manufacturer CAD, with extension in metres."""
    return math.atan2(extension - 0.00013, 0.020) - math.atan2(-0.00013, 0.020)


class NewtonGripper(Node):
    def __init__(self):
        super().__init__('gripper')
        elevated = self.declare_parameter(
            'enable_elevated_gripper', False,
            ParameterDescriptor(read_only=True, description='Allow simulation-only position control at startup.'),
        ).value
        if elevated and not self.get_parameter('use_sim_time').value:
            raise ValueError('Elevated gripper commands require use_sim_time=true')

        self.fraction = 0.0
        self.target = 0.0
        self.previous_time = self.get_clock().now()
        # The actuator channels are internal to Gazebo. A ROS bridge on these
        # topics would let ROS clients bypass the public command interface.
        self.transport = Transport()
        prefix = self.get_namespace().rstrip('/') + '/gripper/'
        self.jaws = self.transport.advertise(prefix + 'jaw_target', Double)
        self.pusher = self.transport.advertise(prefix + 'pusher_target', Double)
        self.create_subscription(NewtonGripperCommand, 'gripper_command', self.command, 1)
        self.opening_pub = None
        if elevated:
            from scenario_msgs.msg import ElevatedNewtonGripperCommand

            self.add_on_set_parameters_callback(self.require_sim_time)
            self.create_subscription(
                ElevatedNewtonGripperCommand, 'elevated_gripper_command', self.position, 1)
            self.opening_pub = self.create_publisher(Float64, '~/commanded_opening', 1)
            self.get_logger().info('Simulation-only position control enabled')
        self.create_timer(0.02, self.update)

    @staticmethod
    def require_sim_time(parameters):
        for param in parameters:
            if param.name == 'use_sim_time' and param.value is not True:
                return SetParametersResult(successful=False, reason='Elevated mode requires simulation time')
        return SetParametersResult(successful=True)

    def command(self, msg):
        if msg.action == NewtonGripperCommand.ACTION_OPEN:
            self.target = 1.0
        elif msg.action == NewtonGripperCommand.ACTION_CLOSE:
            self.target = 0.0
        elif msg.action == NewtonGripperCommand.ACTION_NONE:
            self.target = self.fraction
        else:
            self.get_logger().warning('Ignored unknown Newton action', throttle_duration_sec=2.0)

    def position(self, msg):
        if not math.isfinite(msg.target_opening) or not 0.0 <= msg.target_opening <= 1.0:
            self.get_logger().warning('Ignored invalid gripper opening', throttle_duration_sec=2.0)
            return
        self.target = msg.target_opening

    def update(self):
        now = self.get_clock().now()
        dt = (now - self.previous_time).nanoseconds * 1e-9
        self.previous_time = now
        if dt < 0:
            self.fraction = self.target = 0.0
        elif dt > 0:
            step = min(dt, 0.1) / CYCLE_TIME
            self.fraction += max(-step, min(step, self.target - self.fraction))
        self.fraction = max(0.0, min(1.0, self.fraction))
        extension = self.fraction * TRAVEL
        self.jaws.publish(Double(data=jaw_angle(extension)))
        self.pusher.publish(Double(data=extension))
        if self.opening_pub is not None:
            self.opening_pub.publish(Float64(data=self.fraction))


def main():
    rclpy.init()
    node = NewtonGripper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
