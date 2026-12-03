"""Depth projection and the final velocity gate before the motor driver."""

import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Bool, Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from .core import blocking_point_index, depth_array, project_depth, safe_nav_turn, scan_samples, transform_points


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class Safety(Node):
    def __init__(self):
        super().__init__("argus_safety")
        for name, value in {
            "base_frame": "base_link", "sensor_timeout": 0.5, "command_timeout": 0.35,
            "mode_timeout": 0.5, "require_bumpers": True, "max_forward": 0.57,
            "max_reverse": 0.26, "max_turn": 1.35, "half_length": 0.32, "half_width": 0.265,
            "diagnostics": "",
            "slow_nav_turns": False,
        }.items():
            self.declare_parameter(name, value)
        self.base = self.param("base_frame")
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(Twist, "/cmd_vel", 10)
        self.cloud = self.create_publisher(PointCloud2, "/argus/depth/obstacles", qos_profile_sensor_data)
        self.reason_pub = self.create_publisher(String, "/argus/safety_reason", latched)
        self.previous_reason = None
        self.diagnostic_file = None
        self.last_diagnostic = -math.inf
        self.scan_sample = None
        self.odom = self.plan = None
        self.block = None
        if directory := self.param("diagnostics"):
            try:
                self.diagnostic_file = (Path(directory) / "safety.jsonl").open("a", encoding="utf-8")
            except OSError as error:
                self.get_logger().error(f"Cannot open safety diagnostics: {error}")
            else:
                self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
                self.create_subscription(NavPath, "/plan", self.on_plan, 10)
        self.info = {}
        self.points = {}
        self.bumpers = {}
        self.commands = {}
        self.mode = "idle", -math.inf
        self.create_subscription(String, "/argus/mode", self.set_mode, latched)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        for side in ("front", "rear"):
            self.create_subscription(CameraInfo, f"/argus/{side}/camera_info",
                                     lambda msg, key=side: self.info.update({key: msg}), qos_profile_sensor_data)
            self.create_subscription(Image, f"/argus/{side}/depth",
                                     lambda msg, key=side: self.on_depth(key, msg), qos_profile_sensor_data)
            self.create_subscription(Bool, f"/argus/{side}/bumper",
                                     lambda msg, key=side: self.bumpers.update({key: (msg.data, time.monotonic())}), 10)
        for name in ("nav", "manual"):
            self.create_subscription(Twist, f"/cmd_vel_{name}",
                                     lambda msg, key=name: self.commands.update({key: (msg, time.monotonic())}), 10)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.04, self.tick, clock=self.steady)

    def param(self, name):
        return self.get_parameter(name).value

    def to_base(self, values, frame):
        if not frame:
            return None
        if frame == self.base:
            return values
        try:
            # The scan and camera mounts are rigid relative to base_link.
            transform = self.tf.lookup_transform(self.base, frame, Time()).transform
        except TransformException:
            return None
        return transform_points(values, transform)

    def on_scan(self, msg):
        if not msg.ranges or not msg.angle_increment or np.all(np.isnan(msg.ranges)):
            return
        indices, points = scan_samples(msg)
        result = self.to_base(points, msg.header.frame_id)
        if result is not None:
            self.points["lidar"] = result, time.monotonic()
            self.scan_sample = msg, indices

    def on_odom(self, msg):
        pose = msg.pose.pose
        self.odom = {
            "stamp_ns": stamp_ns(msg.header), "frame": msg.header.frame_id,
            "position": [pose.position.x, pose.position.y],
            "orientation_z_w": [pose.orientation.z, pose.orientation.w],
            "velocity": [msg.twist.twist.linear.x, msg.twist.twist.angular.z],
        }

    def on_plan(self, msg):
        self.plan = {
            "stamp_ns": stamp_ns(msg.header), "frame": msg.header.frame_id,
            "xy": [[p.pose.position.x, p.pose.position.y] for p in msg.poses],
        }

    def on_depth(self, side, msg):
        info = self.info.get(side)
        if info is None or info.header.frame_id != msg.header.frame_id or (info.width, info.height) != (msg.width, msg.height):
            return
        try:
            depth = depth_array(msg)
            if not np.any(depth > .04):
                return
            optical = project_depth(depth, info.k, 2 if msg.width >= 80 else 1)
        except (KeyError, ValueError, TypeError):
            return
        base = self.to_base(optical, msg.header.frame_id)
        if base is None:
            return
        valid = (base[:, 2] >= 0.028) & (base[:, 2] <= 0.48)
        self.points[side] = base[valid], time.monotonic()
        current = [p for s in ("front", "rear") if (p := self.fresh(self.points, s, "sensor_timeout")) is not None]
        if current:
            header = Header(frame_id=self.base, stamp=msg.header.stamp)
            self.cloud.publish(create_cloud_xyz32(header, np.concatenate(current).astype(np.float32)))

    def set_mode(self, msg):
        if msg.data != self.mode[0]:
            self.commands.clear()
        self.mode = msg.data, time.monotonic()
        if msg.data in {"idle", "alarm"}:
            self.output.publish(Twist())

    def fresh(self, table, name, timeout):
        value = table.get(name)
        if value is not None and time.monotonic() - value[1] <= self.param(timeout):
            return value[0]
        return None

    def limit(self):
        mode, stamp = self.mode
        if time.monotonic() - stamp > self.param("mode_timeout"):
            return Twist(), "mission watchdog"
        if mode in {"patrol", "replay", "follow"}:
            source = "nav"
        elif mode in {"manual", "teaching"}:
            source = "manual"
        else:
            return Twist(), mode
        command = self.fresh(self.commands, source, "command_timeout")
        if command is None:
            return Twist(), f"waiting for {source} command"
        linear, angular = command.linear.x, command.angular.z
        if not math.isfinite(linear) or not math.isfinite(angular):
            return Twist(), "invalid velocity"
        linear = min(self.param("max_forward"), max(-self.param("max_reverse"), linear))
        angular = min(self.param("max_turn"), max(-self.param("max_turn"), angular))
        if abs(linear) < 0.015 and abs(angular) < 0.03:
            return Twist(), "holding"
        side = "front" if linear > 0 else "rear"
        sides = ("front", "rear") if abs(angular) > 0.25 or abs(linear) < 0.045 else (side,)
        for bumper in sides:
            state = self.fresh(self.bumpers, bumper, "sensor_timeout")
            if state or (state is None and self.param("require_bumpers")):
                return Twist(), f"{bumper} bumper" if state else f"waiting for {bumper} bumper"
        clouds = {sensor: self.fresh(self.points, sensor, "sensor_timeout") for sensor in ("lidar", *sides)}
        half_length, half_width = self.param("half_length"), self.param("half_width")
        for sensor, points in clouds.items():
            if points is None:
                return Twist(), f"waiting for {sensor}"
            row = blocking_point_index(points, linear, angular, half_length, half_width)
            if row is not None:
                point = points[row]
                self.block = sensor, row, point, linear, angular
                safe_linear, safe_angular = 0., 0.
                if (source == "nav" and linear >= .045 and abs(angular) > .25
                        and self.param("slow_nav_turns") and all(cloud is not None for cloud in clouds.values())):
                    safe_linear, safe_angular = safe_nav_turn(
                        clouds.values(), linear, angular, half_length, half_width)
                action = "limited" if safe_angular else "blocked"
                x, y, z = point
                self.get_logger().warning(
                    f"{action} by {sensor}: {self.base} point ({x:.3f}, {y:.3f}, {z:.3f}) m, "
                    f"bearing {math.degrees(math.atan2(y, x)):.1f} deg, "
                    f"v={linear:.3f} m/s, w={angular:.3f} rad/s",
                    throttle_duration_sec=2.0,
                )
                output = Twist()
                output.linear.x, output.angular.z = safe_linear, safe_angular
                return output, f"nav limited by {sensor}" if safe_angular else f"blocked by {sensor}"
        output = Twist()
        output.linear.x, output.angular.z = linear, angular
        return output, source

    def tick(self):
        self.block = None
        velocity, reason = self.limit()
        self.output.publish(velocity)
        changed = reason != self.previous_reason
        if changed:
            self.previous_reason = reason
            self.reason_pub.publish(String(data=reason))
        if self.diagnostic_file is not None:
            now = time.monotonic()
            if changed or now - self.last_diagnostic >= 1.0:
                self.record_diagnostics(now, velocity, reason)

    def record_diagnostics(self, now, velocity, reason):
        self.last_diagnostic = now
        entry = {
            "time_ns": time.time_ns(), "ros_time_ns": self.get_clock().now().nanoseconds,
            "mode": self.mode[0], "reason": reason, "base_frame": self.base,
            "cmd_vel": [velocity.linear.x, velocity.angular.z], "odom": self.odom, "plan": self.plan,
        }
        for source, topic in (("nav", "cmd_vel_nav"), ("manual", "cmd_vel_manual")):
            if source in self.commands:
                command, received = self.commands[source]
                values = (command.linear.x, command.angular.z)
                entry[topic] = {
                    "velocity": [value if math.isfinite(value) else None for value in values],
                    "age_s": now - received,
                }
        if self.block is not None:
            sensor, row, point, linear, angular = self.block
            entry["block"] = {"sensor": sensor, "point_base_m": point.tolist(),
                              "tested_velocity": [linear, angular]}
            if sensor == "lidar":
                scan, indices = self.scan_sample
                beam = int(indices[row])
                entry["scan"] = {
                    "stamp_ns": stamp_ns(scan.header), "frame": scan.header.frame_id,
                    "blocking_beam": beam, "blocking_range_m": scan.ranges[beam],
                    "blocking_angle_rad": scan.angle_min + beam * scan.angle_increment,
                    "angle_min_rad": scan.angle_min, "angle_increment_rad": scan.angle_increment,
                    "range_min_m": scan.range_min, "range_max_m": scan.range_max,
                    "ranges_m": [value if math.isfinite(value) else None for value in scan.ranges],
                }
        try:
            self.diagnostic_file.write(json.dumps(entry, separators=(",", ":")) + "\n")
            self.diagnostic_file.flush()
        except OSError as error:
            self.get_logger().error(f"Cannot write safety diagnostics: {error}")
            self.close_diagnostics()

    def close_diagnostics(self):
        if self.diagnostic_file is not None:
            try:
                self.diagnostic_file.close()
            except OSError as error:
                self.get_logger().error(f"Cannot close safety diagnostics: {error}")
            self.diagnostic_file = None


def main():
    rclpy.init()
    node = Safety()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.output.publish(Twist())
        node.close_diagnostics()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
