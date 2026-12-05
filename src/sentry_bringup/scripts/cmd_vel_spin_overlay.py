#!/usr/bin/env python3
#
# CMD_VEL SPIN OVERLAY
# ====================
# Lets you spin the chassis in place (e.g. "beyblade") while nav2 is still
# driving the robot toward its goal. Nav2's omni pursuit controller always
# publishes angular.z = 0.0, so this node takes nav2's linear x/y, overrides
# angular.z with the latest /spin_cmd value, and republishes the result.
#
# TOPIC FLOW
# ----------
#   nav2  →  /cmd_vel_nav  →  [this node]  →  /cmd_vel  →  rest of the stack
#                  /spin_cmd (std_msgs/Float64)  ↗
#
# To spin from the terminal:
#   ros2 topic pub /spin_cmd std_msgs/msg/Float64 "{data: 2.0}" -r 10
#
# Stop spinning with:
#   ros2 topic pub /spin_cmd std_msgs/msg/Float64 "{data: 0.0}" -r 10

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64


class CmdVelSpinOverlay(Node):
    def __init__(self):
        super().__init__('cmd_vel_spin_overlay')

        self.declare_parameter('input_topic', '/cmd_vel_nav')
        self.declare_parameter('output_topic', '/cmd_vel')
        self.declare_parameter('spin_topic', '/spin_cmd')

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        spin_topic = self.get_parameter('spin_topic').value

        self.spin_rate = 0.0

        self.pub = self.create_publisher(Twist, out_topic, 10)
        self.create_subscription(Twist, in_topic, self._cmd_vel_cb, 10)
        self.create_subscription(Float64, spin_topic, self._spin_cb, 10)

    def _spin_cb(self, msg: Float64):
        self.spin_rate = msg.data

    def _cmd_vel_cb(self, msg: Twist):
        out = Twist()
        out.linear = msg.linear
        out.angular.x = msg.angular.x
        out.angular.y = msg.angular.y
        out.angular.z = self.spin_rate
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelSpinOverlay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
