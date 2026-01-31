#!/usr/bin/env python3

from __future__ import annotations

import time
from typing import Optional

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage


class WrenchVerify(Node):
    """Verify the sim responds to wrench by checking odom Z change.

    Contract:
      - Input: /quad/odom (nav_msgs/Odometry)
      - Output: logs showing initial z, latest z, dz, vz, and PASS/FAIL

    Parameters:
      - odom_topic (string): default /quad/odom
      - wait_topic_timeout (double): seconds to wait for /quad/odom to appear
      - sample_duration (double): seconds to sample odom after first message
      - min_dz (double): pass threshold for |dz|
      - min_vz (double): pass threshold for |vz|
    """

    def __init__(self) -> None:
        super().__init__("wrench_verify")

        # Verify modes:
        # - odom: subscribe nav_msgs/Odometry (legacy)
        # - pose_tf: subscribe tf2_msgs/TFMessage bridged from gz.msgs.Pose_V
        self.declare_parameter("mode", "pose_tf")

        self.declare_parameter("odom_topic", "/quad/odom")
        self.declare_parameter("pose_topic", "/world/empty/pose/info")
        # In pose_tf mode, we try to find a transform for this frame. By default we
        # target the link name used in Gazebo (from earlier inspection).
        self.declare_parameter("target_frame", "base_link_virtual_link")
        self.declare_parameter("dump_frames", False)
        self.declare_parameter("dump_frames_count", 60)

        self.declare_parameter("wait_topic_timeout", 15.0)
        self.declare_parameter("sample_duration", 6.0)
        self.declare_parameter("min_dz", 0.02)
        self.declare_parameter("min_vz", 0.02)

        self._mode = str(self.get_parameter("mode").value)
        self._odom_topic = str(self.get_parameter("odom_topic").value)
        self._pose_topic = str(self.get_parameter("pose_topic").value)
        self._target_frame = str(self.get_parameter("target_frame").value)
        self._dump_frames = bool(self.get_parameter("dump_frames").value)
        self._dump_frames_count = int(self.get_parameter("dump_frames_count").value)

        self._t_start = time.monotonic()

        self._first_z: Optional[float] = None
        self._latest_z: Optional[float] = None
        self._latest_vz: Optional[float] = None
        self._first_wall: Optional[float] = None

        self._prev_z: Optional[float] = None
        self._prev_wall: Optional[float] = None
        self._frames_dumped = 0

        if self._mode == "odom":
            self._sub = self.create_subscription(Odometry, self._odom_topic, self._on_odom, 10)
            self.get_logger().info(
                f"Mode=odom. Waiting for odom on {self._odom_topic} (timeout={self.get_parameter('wait_topic_timeout').value}s)"
            )
        else:
            self._sub = self.create_subscription(TFMessage, self._pose_topic, self._on_pose_tf, 10)
            self.get_logger().info(
                f"Mode=pose_tf. Waiting for pose TF on {self._pose_topic} (target_frame={self._target_frame}, timeout={self.get_parameter('wait_topic_timeout').value}s)"
            )

        self.create_timer(0.5, self._tick)

    def _on_odom(self, msg: Odometry) -> None:
        z = float(msg.pose.pose.position.z)
        vz = float(msg.twist.twist.linear.z)
        now = time.monotonic()

        if self._first_z is None:
            self._first_z = z
            self._first_wall = now
            self.get_logger().info(f"First odom received: z0={z:.4f}, vz0={vz:.4f}")

        self._latest_z = z
        self._latest_vz = vz

    def _on_pose_tf(self, msg: TFMessage) -> None:
        # The Pose_V -> TFMessage bridge typically maps each pose to a transform.
        # We try to find the transform whose child_frame_id matches target_frame.
        now = time.monotonic()

        if self._dump_frames and self._frames_dumped < self._dump_frames_count:
            for t in msg.transforms:
                self.get_logger().info(
                    f"pose_tf frame: parent='{t.header.frame_id}' child='{t.child_frame_id}'"
                )
                self._frames_dumped += 1
                if self._frames_dumped >= self._dump_frames_count:
                    break

        # In Jazzy + ros_gz_bridge, Pose_V->TFMessage may come with empty frame ids.
        # So we support two strategies:
        #  1) If any transform has child_frame_id matching target_frame, use it.
        #  2) Otherwise, fall back to the first transform (and optionally the max-z
        #     across all transforms) as a coarse motion indicator.
        z: Optional[float] = None
        for t in msg.transforms:
            if t.child_frame_id == self._target_frame:
                z = float(t.transform.translation.z)
                break

        if z is None:
            if len(msg.transforms) == 0:
                return
            # Coarse fallback: use the largest z magnitude in this message.
            z = max(float(t.transform.translation.z) for t in msg.transforms)

        # Estimate vz from finite difference (wall time). We don't rely on sim time
        # here, just need a non-zero indicator of motion.
        vz = 0.0
        if self._prev_z is not None and self._prev_wall is not None:
            dt = now - self._prev_wall
            if dt > 1e-6:
                vz = (z - self._prev_z) / dt

        self._prev_z = z
        self._prev_wall = now

        if self._first_z is None:
            self._first_z = z
            self._first_wall = now
            self.get_logger().info(f"First pose received: z0={z:.4f}, vz0={vz:.4f}")

        self._latest_z = z
        self._latest_vz = vz

    def _tick(self) -> None:
        now = time.monotonic()
        wait_timeout = float(self.get_parameter("wait_topic_timeout").value)
        sample_duration = float(self.get_parameter("sample_duration").value)

        if self._first_z is None:
            if now - self._t_start > wait_timeout:
                src = self._odom_topic if self._mode == "odom" else self._pose_topic
                self.get_logger().error(
                    f"FAIL: no messages on {src} after {wait_timeout:.1f}s. "
                    "This usually means the bridge or the source publisher isn't running."
                )
                # Keep running so user can inspect topics.
            return

        assert self._first_wall is not None
        if now - self._first_wall < sample_duration:
            return

        first_z = float(self._first_z)
        latest_z = float(self._latest_z if self._latest_z is not None else first_z)
        latest_vz = float(self._latest_vz if self._latest_vz is not None else 0.0)

        dz = latest_z - first_z
        min_dz = float(self.get_parameter("min_dz").value)
        min_vz = float(self.get_parameter("min_vz").value)

        ok = (abs(dz) >= min_dz) or (abs(latest_vz) >= min_vz)
        status = "PASS" if ok else "FAIL"

        self.get_logger().info(
            f"{status}: z0={first_z:.4f} z={latest_z:.4f} dz={dz:.4f} vz={latest_vz:.4f} "
            f"(thresholds: min_dz={min_dz}, min_vz={min_vz})"
        )

        if not ok:
            self.get_logger().error(
                "No significant Z response detected. Next checks: (1) ApplyLinkWrench link_name matches actual link name "
                "in Gazebo, (2) the model is not constrained/grounded, (3) wrench magnitude is sufficient, "
                "(4) odom is tracking the base link you expect."
            )

        # Stop after reporting once.
        raise SystemExit(0)


def main() -> None:
    rclpy.init()
    node = WrenchVerify()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
