#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import WrenchStamped


class WrenchInputPub(Node):
    """Minimal test publisher for /quad/control/wrench (WrenchStamped).

    This node is intended to validate the pipeline:
      ROS WrenchStamped -> wrench_smoke_test (gz transport EntityWrench) -> Gazebo motion.

    It publishes a constant upward force by default, with optional sine modulation.
    """

    def __init__(self) -> None:
        super().__init__("wrench_input_pub")

        self.declare_parameter("topic", "/quad/control/wrench")
        self.declare_parameter("rate", 50.0)
        self.declare_parameter("frame_id", "")

        self.declare_parameter("force_x", 0.0)
        self.declare_parameter("force_y", 0.0)
        self.declare_parameter("force_z", 8.0)

        self.declare_parameter("torque_x", 0.0)
        self.declare_parameter("torque_y", 0.0)
        self.declare_parameter("torque_z", 0.0)

        self.declare_parameter("sine", False)
        self.declare_parameter("sine_freq", 0.5)
        self.declare_parameter("sine_amp", 2.0)

        self._topic = str(self.get_parameter("topic").value)
        self._frame_id = str(self.get_parameter("frame_id").value)

        rate = float(self.get_parameter("rate").value)
        self._period = 1.0 / max(rate, 1e-3)

        self._fx0 = float(self.get_parameter("force_x").value)
        self._fy0 = float(self.get_parameter("force_y").value)
        self._fz0 = float(self.get_parameter("force_z").value)

        self._tx0 = float(self.get_parameter("torque_x").value)
        self._ty0 = float(self.get_parameter("torque_y").value)
        self._tz0 = float(self.get_parameter("torque_z").value)

        self._sine = bool(self.get_parameter("sine").value)
        self._sine_freq = float(self.get_parameter("sine_freq").value)
        self._sine_amp = float(self.get_parameter("sine_amp").value)

        self._pub = self.create_publisher(WrenchStamped, self._topic, 10)

        self._t0 = self.get_clock().now()
        self.create_timer(self._period, self._on_timer)

        self.get_logger().info(
            "Publishing WrenchStamped on %s (rate=%.1fHz, force_z=%.3fN, sine=%s)"
            % (self._topic, rate, self._fz0, str(self._sine))
        )

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        t = (now - self._t0).nanoseconds * 1e-9

        fx, fy, fz = self._fx0, self._fy0, self._fz0
        if self._sine:
            fz = fz + self._sine_amp * math.sin(2.0 * math.pi * self._sine_freq * t)

        msg = WrenchStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self._frame_id

        msg.wrench.force.x = float(fx)
        msg.wrench.force.y = float(fy)
        msg.wrench.force.z = float(fz)

        msg.wrench.torque.x = float(self._tx0)
        msg.wrench.torque.y = float(self._ty0)
        msg.wrench.torque.z = float(self._tz0)

        self._pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = WrenchInputPub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # When launched via ros2 launch, rclpy may already be shutting down.
        # Avoid throwing on a double-shutdown.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
