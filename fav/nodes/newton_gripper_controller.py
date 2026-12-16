#!/usr/bin/env python3
"""Newton open/stop/close control for the FAV Gazebo model."""
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Int32
from std_srvs.srv import Trigger

TRAVEL = 0.0135
CYCLE_TIME = 1.6

def jaw_angle(extension):
    """Pin-slot geometry from manufacturer CAD, with extension in metres."""
    return math.atan2(extension - 0.00013, 0.020) - math.atan2(-0.00013, 0.020)

class NewtonGripper(Node):
    def __init__(self):
        super().__init__('gripper')
        self.fraction = 0.0
        self.target = 0.0
        self.previous_time = self.get_clock().now()
        self.jaw_pub = self.create_publisher(Float64, '~/jaw_target', 10)
        self.pusher_pub = self.create_publisher(Float64, '~/pusher_target', 10)
        self.opening_pub = self.create_publisher(Float64, '~/commanded_opening', 10)
        self.create_subscription(Float64, '~/command', self.command, 10)
        self.create_subscription(Int32, '~/pwm', self.pwm, 10)
        self.create_service(Trigger, '~/open', self.open)
        self.create_service(Trigger, '~/close', self.close)
        self.create_service(Trigger, '~/stop', self.stop)
        self.create_timer(0.02, self.update)
        self.get_logger().info('Newton gripper ready: open, close, stop services; normalized command [0,1]; PWM 1100-1900.')

    def command(self, msg):
        if not math.isfinite(msg.data) or not 0.0 <= msg.data <= 1.0:
            self.get_logger().warning('Ignored opening outside [0,1].')
            return
        self.target = msg.data

    def pwm(self, msg):
        if not 1100 <= msg.data <= 1900:
            self.get_logger().warning('Ignored PWM outside [1100,1900].')
            return
        if msg.data > 1530:
            self.target = 1.0
        elif msg.data < 1470:
            self.target = 0.0
        else:
            self.target = self.fraction

    def open(self, request, response):
        self.target = 1.0
        response.success = True
        response.message = 'Opening.'
        return response

    def close(self, request, response):
        self.target = 0.0
        response.success = True
        response.message = 'Closing.'
        return response

    def stop(self, request, response):
        self.target = self.fraction
        response.success = True
        response.message = 'Holding current opening.'
        return response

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
        self.jaw_pub.publish(Float64(data=jaw_angle(extension)))
        self.pusher_pub.publish(Float64(data=extension))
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
