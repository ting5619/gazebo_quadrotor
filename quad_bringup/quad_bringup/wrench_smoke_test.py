#!/usr/bin/env python3

import math
import shlex
import subprocess

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Wrench
from geometry_msgs.msg import WrenchStamped


class WrenchSmokeTest(Node):
    """Periodically publish/forward a wrench to test ApplyLinkWrench in Gazebo."""

    def __init__(self) -> None:
        super().__init__("wrench_smoke_test")

        # NOTE:
        # ApplyLinkWrench (gz-sim 8.x) subscribes to:
        #   /world/<world>/wrench
        #   /world/<world>/wrench/persistent
        # with message type gz.msgs.EntityWrench.
        #
        # Critical: EntityWrench needs a target entity id.
        self.declare_parameter("topic", "/world/empty/wrench/persistent")
        self.declare_parameter("entity_id", 11)
        self.declare_parameter("use_gz_transport", False)

        # If true, subscribe to a ROS wrench topic (from your controller) and
        # forward that wrench to Gazebo via gz-transport EntityWrench.
        self.declare_parameter("use_ros_input", False)
        self.declare_parameter("ros_input_topic", "/quad/control/wrench")
        self.declare_parameter("hold_last_input", True)

        self.declare_parameter("start_delay", 3.0)
        self.declare_parameter("rate", 50.0)

        # Default to conservative values; large wrenches can destabilize ODE.
        self.declare_parameter("force_x", 0.0)
        self.declare_parameter("force_y", 0.0)
        self.declare_parameter("force_z", 6.0)

        self.declare_parameter("torque_x", 0.0)
        self.declare_parameter("torque_y", 0.0)
        self.declare_parameter("torque_z", 0.0)

        self.declare_parameter("sine", False)
        self.declare_parameter("sine_freq", 0.5)
        self.declare_parameter("sine_amp", 2.0)

        # Optional safety clamp for forwarded ROS input and generated wrenches.
        self.declare_parameter("clamp.enable", True)
        self.declare_parameter("clamp.force", 20.0)  # N per-axis
        self.declare_parameter("clamp.torque", 2.0)  # N*m per-axis

        self._topic = self.get_parameter("topic").get_parameter_value().string_value
        self._entity_id = int(self.get_parameter("entity_id").value)
        self._use_gz_transport = bool(self.get_parameter("use_gz_transport").value)

        self._use_ros_input = bool(self.get_parameter("use_ros_input").value)
        self._ros_input_topic = str(self.get_parameter("ros_input_topic").value)
        self._hold_last_input = bool(self.get_parameter("hold_last_input").value)

        self._last_ros_wrench: WrenchStamped | None = None

        self._pub = None
        # Legacy mode: publish geometry_msgs/Wrench to a ROS topic (only useful
        # if a bridge is configured and supports the mapping).
        if (not self._use_gz_transport) and (not self._use_ros_input):
            self._pub = self.create_publisher(Wrench, self._topic, 10)

        if self._use_ros_input:
            self.create_subscription(WrenchStamped, self._ros_input_topic, self._on_ros_wrench, 10)

        self._t0 = self.get_clock().now()
        self._started = False
        self._gz_pub_count = 0
        self._ros_input_msg_count = 0

        rate = float(self.get_parameter("rate").value)
        period = 1.0 / max(rate, 1e-3)
        self.create_timer(period, self._on_timer)

        self.get_logger().info(
            "Publishing wrench to %s (entity_id=%d, use_gz_transport=%s, use_ros_input=%s, start_delay=%.2fs, rate=%.1fHz)"
            % (
                self._topic,
                self._entity_id,
                str(self._use_gz_transport),
                str(self._use_ros_input),
                float(self.get_parameter("start_delay").value),
                rate,
            )
        )

        if self._use_ros_input:
            self.get_logger().info(
                "Subscribing ROS wrench input on %s and forwarding to GZ via gz-transport."
                % self._ros_input_topic
            )

    def _on_ros_wrench(self, msg: WrenchStamped) -> None:
        self._last_ros_wrench = msg
        self._ros_input_msg_count += 1
        # Print a small heartbeat for the first few messages so it's obvious
        # whether the controller is actually publishing.
        if self._ros_input_msg_count <= 5:
            fz = float(msg.wrench.force.z)
            self.get_logger().info(f"ROS input received #{self._ros_input_msg_count}: force.z={fz}")

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        t = (now - self._t0).nanoseconds * 1e-9

        start_delay = float(self.get_parameter("start_delay").value)
        if (not self._started) and t >= start_delay:
            self._started = True
            self.get_logger().info("Start publishing wrench now.")

        if not self._started:
            return

        # Preferred closed-loop: Controller publishes wrench in ROS, we forward
        # it to Gazebo (EntityWrench) via gz-transport.
        if self._use_ros_input:
            if self._last_ros_wrench is None:
                # No input yet, wait.
                return

            if not self._hold_last_input:
                # Publish only when a fresh ROS message arrives. (Simpler option
                # is hold_last_input=True which republishes at timer rate.)
                msg = self._last_ros_wrench
                self._last_ros_wrench = None
            else:
                msg = self._last_ros_wrench

            fx = float(msg.wrench.force.x)
            fy = float(msg.wrench.force.y)
            fz = float(msg.wrench.force.z)
            tx = float(msg.wrench.torque.x)
            ty = float(msg.wrench.torque.y)
            tz = float(msg.wrench.torque.z)

            fx, fy, fz, tx, ty, tz = self._apply_clamp(fx, fy, fz, tx, ty, tz)
            self._publish_via_gz_transport_values(fx, fy, fz, tx, ty, tz)
            return

        # Mode A (recommended): publish via gz-transport. This bypasses
        # ros_gz_bridge mapping quirks for EntityWrench.entity.
        if self._use_gz_transport:
            self._publish_via_gz_transport(t, start_delay)
            return

        # Mode B: publish as ROS Wrench and rely on ros_gz_bridge.
        # Kept for backward compatibility / debugging.
        if self._pub is None:
            return

        w = Wrench()
    # NOTE: geometry_msgs/Wrench has no header. The ROS->GZ bridging path is
    # not relied upon in this workspace (we use gz transport for EntityWrench).

        fx = float(self.get_parameter("force_x").value)
        fy = float(self.get_parameter("force_y").value)
        fz = float(self.get_parameter("force_z").value)

        sine = bool(self.get_parameter("sine").value)
        if sine:
            f = float(self.get_parameter("sine_freq").value)
            a = float(self.get_parameter("sine_amp").value)
            fz = fz + a * math.sin(2.0 * math.pi * f * (t - start_delay))

        w.force.x = fx
        w.force.y = fy
        w.force.z = fz

        w.torque.x = float(self.get_parameter("torque_x").value)
        w.torque.y = float(self.get_parameter("torque_y").value)
        w.torque.z = float(self.get_parameter("torque_z").value)

        self._pub.publish(w)

    def _publish_via_gz_transport(self, t: float, start_delay: float) -> None:
        fx = float(self.get_parameter("force_x").value)
        fy = float(self.get_parameter("force_y").value)
        fz = float(self.get_parameter("force_z").value)

        sine = bool(self.get_parameter("sine").value)
        if sine:
            f = float(self.get_parameter("sine_freq").value)
            a = float(self.get_parameter("sine_amp").value)
            fz = fz + a * math.sin(2.0 * math.pi * f * (t - start_delay))

        tx = float(self.get_parameter("torque_x").value)
        ty = float(self.get_parameter("torque_y").value)
        tz = float(self.get_parameter("torque_z").value)

        fx, fy, fz, tx, ty, tz = self._apply_clamp(fx, fy, fz, tx, ty, tz)
        self._publish_via_gz_transport_values(fx, fy, fz, tx, ty, tz)

    def _apply_clamp(
        self,
        fx: float,
        fy: float,
        fz: float,
        tx: float,
        ty: float,
        tz: float,
    ) -> tuple[float, float, float, float, float, float]:
        if not bool(self.get_parameter("clamp.enable").value):
            return fx, fy, fz, tx, ty, tz

        fmax = float(self.get_parameter("clamp.force").value)
        tmax = float(self.get_parameter("clamp.torque").value)

        def clamp(v: float, m: float) -> float:
            if v > m:
                return m
            if v < -m:
                return -m
            return v

        return (
            clamp(fx, fmax),
            clamp(fy, fmax),
            clamp(fz, fmax),
            clamp(tx, tmax),
            clamp(ty, tmax),
            clamp(tz, tmax),
        )

    def _publish_via_gz_transport_values(
        self,
        fx: float,
        fy: float,
        fz: float,
        tx: float,
        ty: float,
        tz: float,
    ) -> None:

        payload = (
            f"entity {{ id: {self._entity_id} }} "
            f"wrench {{ force {{ x: {fx} y: {fy} z: {fz} }} torque {{ x: {tx} y: {ty} z: {tz} }} }}"
        )

        # Keep the exact CLI shape consistent with the command proven to work manually:
        #   gz topic -t /world/empty/wrench/persistent -m gz.msgs.EntityWrench -p '<payload>'
        cmd = ["gz", "topic", "-t", self._topic, "-m", "gz.msgs.EntityWrench", "-p", payload]

        # Log the exact command for the first few publishes to ease debugging (PATH, quoting, etc.).
        # After that, stay quiet.
        if self._gz_pub_count < 5:
            try:
                self.get_logger().info(f"gz topic cmd: {shlex.join(cmd)}")
            except Exception:
                self.get_logger().info(f"gz topic cmd: {cmd}")

        proc = subprocess.run(cmd, check=False, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        if self._gz_pub_count < 5 and proc.returncode != 0:
            stderr = (proc.stderr or "").strip()
            if stderr:
                self.get_logger().warn(f"gz topic failed (rc={proc.returncode}): {stderr}")
            else:
                self.get_logger().warn(f"gz topic failed (rc={proc.returncode})")

        self._gz_pub_count += 1


def main() -> None:
    rclpy.init()
    node = WrenchSmokeTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            # launch may already have shut down the context
            pass


if __name__ == "__main__":
    main()
