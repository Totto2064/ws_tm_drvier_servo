#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import TwistStamped


class JoyToVelTwist(Node):
    def __init__(self):
        super().__init__('joy_to_vel_twist')

        self.declare_parameter('command_frame', 'flange')
        self.declare_parameter('velocity_cmd_topic', '/tm_driver/velocity_cmd')
        self.declare_parameter('axis_linear_x', 0)
        self.declare_parameter('axis_linear_y', 1)
        self.declare_parameter('axis_linear_z_up', 5)
        self.declare_parameter('axis_linear_z_down', 2)
        self.declare_parameter('axis_angular_x', 4)
        self.declare_parameter('axis_angular_y', 3)
        self.declare_parameter('axis_angular_z', -1)
        self.declare_parameter('button_angular_z_pos', 5)
        self.declare_parameter('button_angular_z_neg', 4)
        self.declare_parameter('linear_scale', 0.10)
        self.declare_parameter('angular_scale', 0.30)
        self.declare_parameter('publish_rate', 30.0)
        self.declare_parameter('deadzone', 0.05)

        self.command_frame = self.get_parameter('command_frame').value
        velocity_cmd_topic = self.get_parameter('velocity_cmd_topic').value
        self.axis_linear_x = self.get_parameter('axis_linear_x').value
        self.axis_linear_y = self.get_parameter('axis_linear_y').value
        self.axis_linear_z_up = self.get_parameter('axis_linear_z_up').value
        self.axis_linear_z_down = self.get_parameter('axis_linear_z_down').value
        self.axis_angular_x = self.get_parameter('axis_angular_x').value
        self.axis_angular_y = self.get_parameter('axis_angular_y').value
        self.axis_angular_z = self.get_parameter('axis_angular_z').value
        self.button_angular_z_pos = self.get_parameter('button_angular_z_pos').value
        self.button_angular_z_neg = self.get_parameter('button_angular_z_neg').value
        self.linear_scale = self.get_parameter('linear_scale').value
        self.angular_scale = self.get_parameter('angular_scale').value
        publish_rate = self.get_parameter('publish_rate').value
        self.deadzone = self.get_parameter('deadzone').value

        self.joy_msg = None

        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_callback, 10)
        self.twist_pub = self.create_publisher(TwistStamped, velocity_cmd_topic, 10)
        self.timer = self.create_timer(1.0 / publish_rate, self.publish_twist)

        self.get_logger().info(
            f'JoyToVelTwist started (publish {publish_rate:.1f} Hz -> {velocity_cmd_topic})'
        )

    def joy_callback(self, msg: Joy):
        self.joy_msg = msg

    def _apply_deadzone(self, value: float) -> float:
        if abs(value) < self.deadzone:
            return 0.0
        return value

    def _axis_value(self, axes, index: int) -> float:
        if index < 0 or index >= len(axes):
            return 0.0
        return self._apply_deadzone(axes[index])

    def _compute_twist(self) -> TwistStamped:
        twist = TwistStamped()
        twist.header.stamp = self.get_clock().now().to_msg()
        twist.header.frame_id = self.command_frame

        if self.joy_msg is None:
            return twist

        axes = self.joy_msg.axes
        buttons = self.joy_msg.buttons

        twist.twist.linear.x = self._axis_value(axes, self.axis_linear_x) * self.linear_scale
        twist.twist.linear.y = self._axis_value(axes, self.axis_linear_y) * self.linear_scale

        z_up = 0.0
        z_down = 0.0
        if 0 <= self.axis_linear_z_up < len(axes):
            z_up = (1.0 - axes[self.axis_linear_z_up]) / 2.0
        if 0 <= self.axis_linear_z_down < len(axes):
            z_down = (1.0 - axes[self.axis_linear_z_down]) / 2.0
        twist.twist.linear.z = self._apply_deadzone(z_up - z_down) * self.linear_scale

        if self.axis_angular_x >= 0:
            twist.twist.angular.x = self._axis_value(axes, self.axis_angular_x) * self.angular_scale
        if self.axis_angular_y >= 0:
            twist.twist.angular.y = self._axis_value(axes, self.axis_angular_y) * self.angular_scale
        if self.axis_angular_z >= 0:
            twist.twist.angular.z = self._axis_value(axes, self.axis_angular_z) * self.angular_scale

        if self.button_angular_z_pos >= 0 and self.button_angular_z_neg >= 0:
            z_rot = 0.0
            if self.button_angular_z_pos < len(buttons) and buttons[self.button_angular_z_pos]:
                z_rot += 1.0
            if self.button_angular_z_neg < len(buttons) and buttons[self.button_angular_z_neg]:
                z_rot -= 1.0
            twist.twist.angular.z = z_rot * self.angular_scale

        return twist

    def publish_twist(self):
        self.twist_pub.publish(self._compute_twist())


def main(args=None):
    rclpy.init(args=args)
    node = JoyToVelTwist()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
