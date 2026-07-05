#!/usr/bin/env python3
import math
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from tm_msgs.srv import SendScript, SetEvent


class VelJogState(Enum):
    IDLE = auto()
    ACTIVE = auto()


class JoyToVelJog(Node):
    def __init__(self):
        super().__init__('joy_to_vel_jog')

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
        self.declare_parameter('send_rate', 10.0)
        self.declare_parameter('deadzone', 0.05)
        self.declare_parameter('timeout_zero_vel_sec', 0.2)
        self.declare_parameter('timeout_stop_sec', 0.5)
        self.declare_parameter('command_timeout_sec', 0.15)
        self.declare_parameter('send_script_service', '/send_script')
        self.declare_parameter('enable_emergency_stop', False)
        self.declare_parameter('button_emergency_stop', 6)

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
        send_rate = self.get_parameter('send_rate').value
        self.deadzone = self.get_parameter('deadzone').value
        self.timeout_zero_vel_sec = self.get_parameter('timeout_zero_vel_sec').value
        self.timeout_stop_sec = self.get_parameter('timeout_stop_sec').value
        self.command_timeout_sec = self.get_parameter('command_timeout_sec').value
        send_script_service = self.get_parameter('send_script_service').value
        self.enable_emergency_stop = self.get_parameter('enable_emergency_stop').value
        self.button_emergency_stop = self.get_parameter('button_emergency_stop').value

        self.state = VelJogState.IDLE
        self.joy_msg = None
        self.pending_future = None
        self.last_nonzero_time = None
        self.emergency_stop_sent = False

        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_callback, 10)
        self.send_script_client = self.create_client(SendScript, send_script_service)
        self.set_event_client = self.create_client(SetEvent, '/set_event')
        self.timer = self.create_timer(1.0 / send_rate, self.send_velocity_command)

        self.get_logger().info('JoyToVelJog node started')

    def joy_callback(self, msg: Joy):
        self.joy_msg = msg

        if not self.enable_emergency_stop or self.joy_msg is None:
            return

        buttons = self.joy_msg.buttons
        if (self.button_emergency_stop >= 0
                and self.button_emergency_stop < len(buttons)
                and buttons[self.button_emergency_stop]
                and not self.emergency_stop_sent):
            self.emergency_stop_sent = True
            self._call_set_event_stop()

    def _apply_deadzone(self, value: float) -> float:
        if abs(value) < self.deadzone:
            return 0.0
        return value

    def _compute_velocities(self):
        """Return linear [m/s] and angular [rad/s] from current joy input."""
        linear = [0.0, 0.0, 0.0]
        angular = [0.0, 0.0, 0.0]

        if self.joy_msg is None:
            return linear, angular

        axes = self.joy_msg.axes
        buttons = self.joy_msg.buttons

        def axis_value(index):
            if index < 0 or index >= len(axes):
                return 0.0
            return self._apply_deadzone(axes[index])

        linear[0] = axis_value(self.axis_linear_x) * self.linear_scale
        linear[1] = axis_value(self.axis_linear_y) * self.linear_scale

        z_up = 0.0
        z_down = 0.0
        if 0 <= self.axis_linear_z_up < len(axes):
            z_up = (1.0 - axes[self.axis_linear_z_up]) / 2.0
        if 0 <= self.axis_linear_z_down < len(axes):
            z_down = (1.0 - axes[self.axis_linear_z_down]) / 2.0
        linear[2] = self._apply_deadzone(z_up - z_down) * self.linear_scale

        if self.axis_angular_x >= 0:
            angular[0] = axis_value(self.axis_angular_x) * self.angular_scale
        if self.axis_angular_y >= 0:
            angular[1] = axis_value(self.axis_angular_y) * self.angular_scale
        if self.axis_angular_z >= 0:
            angular[2] = axis_value(self.axis_angular_z) * self.angular_scale

        if self.button_angular_z_pos >= 0 and self.button_angular_z_neg >= 0:
            z_rot = 0.0
            if self.button_angular_z_pos < len(buttons) and buttons[self.button_angular_z_pos]:
                z_rot += 1.0
            if self.button_angular_z_neg < len(buttons) and buttons[self.button_angular_z_neg]:
                z_rot -= 1.0
            angular[2] = z_rot * self.angular_scale

        return linear, angular

    def _has_motion(self, linear, angular) -> bool:
        threshold = self.deadzone * min(self.linear_scale, self.angular_scale)
        for v in linear + angular:
            if abs(v) > threshold:
                return True
        return False

    @staticmethod
    def _to_script_velocities(linear, angular):
        """Convert m/s and rad/s to mm/s and deg/s for TM script."""
        vx_mm = linear[0] * 1000.0
        vy_mm = linear[1] * 1000.0
        vz_mm = linear[2] * 1000.0
        wx_deg = angular[0] * 180.0 / math.pi
        wy_deg = angular[1] * 180.0 / math.pi
        wz_deg = angular[2] * 180.0 / math.pi
        return vx_mm, vy_mm, vz_mm, wx_deg, wy_deg, wz_deg

    def _make_continue_vline_script(self) -> str:
        t0_ms = int(1000.0 * self.timeout_zero_vel_sec)
        t1_ms = int(1000.0 * self.timeout_stop_sec)
        return f'ContinueVLine({t0_ms},{t1_ms})'

    def _make_set_continue_vline_script(self, linear, angular) -> str:
        vx_mm, vy_mm, vz_mm, wx_deg, wy_deg, wz_deg = self._to_script_velocities(
            linear, angular
        )
        return (
            f'SetContinueVLine({vx_mm:.4f},{vy_mm:.4f},{vz_mm:.4f},'
            f'{wx_deg:.4f},{wy_deg:.4f},{wz_deg:.4f})'
        )

    def _service_busy(self) -> bool:
        return self.pending_future is not None and not self.pending_future.done()

    def _send_script(self, script: str, label: str = ''):
        if not self.send_script_client.service_is_ready():
            self.get_logger().warn('send_script service not ready', throttle_duration_sec=5.0)
            return

        if self._service_busy():
            return

        req = SendScript.Request()
        req.id = 'vel'
        req.script = script
        self.pending_future = self.send_script_client.call_async(req)
        self.pending_future.add_done_callback(
            lambda future: self._on_send_script_done(future, label)
        )

    def _on_send_script_done(self, future, label: str):
        try:
            result = future.result()
            if not result.ok:
                self.get_logger().warn(f'send_script returned ok=false ({label})')
        except Exception as e:
            self.get_logger().error(f'send_script exception ({label}): {e}')

    def _call_set_event_stop(self):
        if not self.set_event_client.service_is_ready():
            self.get_logger().error('set_event service not ready for emergency stop')
            return

        req = SetEvent.Request()
        req.func = SetEvent.Request.STOP
        req.arg0 = 0
        req.arg1 = 0
        future = self.set_event_client.call_async(req)
        future.add_done_callback(self._on_emergency_stop_done)
        self._stop_vel_mode()

    def _on_emergency_stop_done(self, future):
        try:
            result = future.result()
            if result.ok:
                self.get_logger().warn('Emergency STOP sent via set_event')
            else:
                self.get_logger().error('Emergency STOP via set_event failed')
        except Exception as e:
            self.get_logger().error(f'Emergency STOP exception: {e}')

    def _stop_vel_mode(self):
        self.state = VelJogState.IDLE
        self.last_nonzero_time = None
        self._send_script('StopContinueVmode()', 'stop')

    def send_velocity_command(self):
        linear, angular = self._compute_velocities()
        now = self.get_clock().now()
        has_motion = self._has_motion(linear, angular)

        if has_motion:
            self.last_nonzero_time = now
            self.emergency_stop_sent = False

            if self.state == VelJogState.IDLE:
                self.state = VelJogState.ACTIVE
                self._send_script(self._make_continue_vline_script(), 'start')
            else:
                self._send_script(
                    self._make_set_continue_vline_script(linear, angular), 'vel'
                )
            return

        if self.state == VelJogState.ACTIVE:
            if self.last_nonzero_time is not None:
                elapsed = (now - self.last_nonzero_time).nanoseconds * 1e-9
                if elapsed >= self.command_timeout_sec:
                    self._stop_vel_mode()
                    return

            self._send_script(
                self._make_set_continue_vline_script(linear, angular), 'zero_vel'
            )

    def destroy_node(self):
        self._stop_vel_mode()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = JoyToVelJog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
