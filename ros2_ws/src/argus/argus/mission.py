"""Mission commands and Nav2 goals, shared by simulation and hardware."""

import json
import math
import time
from pathlib import Path
from uuid import uuid4

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3DArray

from .core import (EDITOR_CHECKPOINT_RADIUS, AlarmWatch, Waypoint, append_pose, decode_poses, follow_goal, in_zone,
                   load_route, save_route, transform_points, yaw_of)

class Navigator:
    """One live goal at a time, including a goal whose acceptance is still pending."""

    def __init__(self, client):
        self.client = client
        self.sequence = 0
        self.desired = None
        self.in_flight = None
        self.acceptance = self.handle = self.result = None
        self.cancel_sent = False
        self.retry_cancel_at = 0.
        self.error_code = 0

    def set(self, point):
        self.sequence += 1
        self.desired = self.sequence, point

    def cancel(self):
        self.desired = None

    def _finished(self, success, error_code=0):
        matching = self.desired == self.in_flight
        self.in_flight = self.acceptance = self.handle = self.result = None
        self.cancel_sent = False
        if matching:
            self.desired = None
            self.error_code = error_code
            return success
        return None

    def tick(self, frame, stamp):
        if self.acceptance is not None and self.acceptance.done():
            try:
                self.handle = self.acceptance.result()
            except Exception:
                return self._finished(False)
            self.acceptance = None
            if not self.handle.accepted:
                return self._finished(False)
            self.result = self.handle.get_result_async()
        if self.result is not None and self.result.done():
            try:
                result = self.result.result()
                success = result.status == GoalStatus.STATUS_SUCCEEDED
            except Exception:
                return self._finished(False)
            return self._finished(success, getattr(getattr(result, "result", None), "error_code", 0))
        if self.handle is not None and self.desired != self.in_flight:
            if not self.cancel_sent and time.monotonic() >= self.retry_cancel_at:
                self.cancel_sent = True
                future = self.handle.cancel_goal_async()
                goal = self.in_flight
                future.add_done_callback(lambda response: self._cancel_response(response, goal))
        elif self.in_flight is None and self.desired and self.client.server_is_ready():
            self.in_flight = self.desired
            goal = NavigateToPose.Goal()
            goal.pose = self.pose_message(frame, stamp, self.desired[1])
            self.acceptance = self.client.send_goal_async(goal)
        return None

    def _cancel_response(self, future, goal):
        if goal != self.in_flight:
            return
        try:
            accepted = bool(future.result().goals_canceling)
        except Exception:
            accepted = False
        if not accepted:
            self.cancel_sent = False
            self.retry_cancel_at = time.monotonic() + 0.5

    @staticmethod
    def pose_message(frame, stamp, point):
        msg = PoseStamped()
        msg.header.frame_id = frame
        msg.header.stamp = stamp
        msg.pose.position.x, msg.pose.position.y = float(point.x), float(point.y)
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(point.yaw / 2), math.cos(point.yaw / 2)
        return msg


class Mission(Node):
    def __init__(self):
        from visualization_msgs.msg import MarkerArray

        super().__init__("argus_mission")
        parameters = {
            "map_frame": "map",
            "base_frame": "base_link",
            "auto_start": False,
            "patrol_configured": False,
            "waypoints": [0., 0., 0.],
            "waypoint_names": [""],
            "restricted_zones": [4.45, -2.37, 6.80, 2.40],
            "zone_monitoring": False,
            "scene_editor": False,
            "route_file": "~/.local/share/argus/route.json",
            "follow_enabled": False,
            "follow_standoff": 1.15,
            "follow_timeout": 0.8,
            "min_person_score": 0.60,
        }
        for name, default in parameters.items():
            self.declare_parameter(name, default)
        self.frame = self.param("map_frame")
        self.base = self.param("base_frame")
        self.scene_editor = self.param("scene_editor")
        self.route = decode_poses(self.param("waypoints"))
        names = self.param("waypoint_names")
        self.route_names = [names[i] if i < len(names) and names[i] else f"waypoint_{i + 1}"
                            for i in range(len(self.route))]
        zones = self.param("restricted_zones")
        if len(zones) % 4 or any(not math.isfinite(x) for x in zones):
            raise ValueError("restricted_zones must be [xmin, ymin, xmax, ymax, ...]")
        self.zones = [zones[i:i + 4] for i in range(0, len(zones), 4)]
        self.taught = []
        self.replay = []
        self.index = 0
        self.retry_after = 0.
        self.state = "patrol" if self.param("auto_start") and self.param("patrol_configured") and self.route else "idle"
        self.resume = "idle"
        self.alarm_acknowledged = False
        self.last_people_receive = -math.inf
        self.zone_occupied = False
        self.declare_parameter("robot_id", "argus")
        self.run_id = uuid4().hex
        self.alarm_counter = 0
        self.watch = AlarmWatch(clear_time=.24) if self.scene_editor else AlarmWatch()
        self.last_detection_stamp = None
        self.target = None
        self.target_time = -math.inf
        self.follow_update = 0.
        self.follow_point = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.navigator = Navigator(ActionClient(self, NavigateToPose, "navigate_to_pose"))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mode_pub = self.create_publisher(String, "/argus/mode", latched)
        self.alarm_pub = self.create_publisher(Bool, "/argus/alarm", latched)
        self.events = self.create_publisher(String, "/argus/events", 10)
        self.status = self.create_publisher(String, "/argus/command_result", 10)
        self.markers = self.create_publisher(
            MarkerArray, "/argus/waypoints", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, "/argus/command", self.command, 10)
        self.create_subscription(Detection3DArray, "/argus/people", self.people, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/argus/follow_target", self.follow_target, 10)
        self.capture = self.create_client(Trigger, "/argus/capture")
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self.tick, clock=self.steady)
        self.publish_waypoints()
        self.publish_state()

    def publish_waypoints(self):
        from visualization_msgs.msg import Marker, MarkerArray

        markers = MarkerArray()
        if self.param("patrol_configured"):
            for index, (point, name) in enumerate(zip(self.route, self.route_names)):
                mark = Marker()
                mark.header.frame_id = self.frame
                mark.ns = "warehouse_route"
                mark.id = index
                mark.type = Marker.TEXT_VIEW_FACING
                mark.action = Marker.ADD
                mark.pose.position.x, mark.pose.position.y = float(point.x), float(point.y)
                mark.pose.position.z, mark.pose.orientation.w = .2, 1.
                mark.scale.z = .24
                mark.color.r, mark.color.g, mark.color.b, mark.color.a = 1., .82, .25, 1.
                mark.text = f"{index + 1}  {name}"
                markers.markers.append(mark)
        self.markers.publish(markers)

    def param(self, name):
        return self.get_parameter(name).value

    def publish_state(self):
        self.mode_pub.publish(String(data=self.state))
        self.alarm_pub.publish(Bool(data=self.state == "alarm"))

    def reply(self, command, accepted, detail):
        self.status.publish(String(data=json.dumps({"command": command, "accepted": accepted, "detail": detail})))
        self.get_logger().info(f"{command}: {detail}")

    def change(self, state):
        self.navigator.cancel()
        self.follow_point = None
        self.retry_after = 0.
        self.state = state
        self.publish_state()

    def command(self, message):
        text = message.data.strip()
        command = text.lower()
        if self.scene_editor and text.partition(" ")[0] == "sim.route":
            return self.start_scene_route(text.partition(" ")[2])
        if command == "stop":
            if self.state == "alarm":
                self.resume = "idle"
                self.navigator.cancel()
            else:
                self.change("idle")
            return self.reply(command, True, "Motion stopped")
        if command == "capture":
            if not self.capture.service_is_ready():
                return self.reply(command, False, "Sensor capture service unavailable")
            future = self.capture.call_async(Trigger.Request())
            future.add_done_callback(lambda result: self.capture_result(command, result))
            return
        if command == "alarm.ack":
            if self.state != "alarm":
                return self.reply(command, False, "There is no active alarm")
            self.alarm_acknowledged = True
            if self.scene_editor:
                if self.resume_scene_alarm():
                    return
                return self.reply(command, True, "Will replan once the camera confirms the area is clear")
            return self.reply(command, True, "Alarm acknowledged; motion remains blocked")
        if command == "alarm.resume":
            if self.state != "alarm" or not self.alarm_acknowledged:
                return self.reply(command, False, "Acknowledge the active alarm first")
            if (self.zone_occupied or not self.watch.armed or
                    time.monotonic() - self.last_people_receive > self.watch.max_gap):
                return self.reply(command, False, "Wait for the restricted zone to clear")
            self.change(self.resume)
            return self.reply(command, True, "Motion permitted; sensor checks remain active")
        if self.state == "alarm":
            return self.reply(command, False, "Acknowledge the alarm first")
        if command == "patrol.start":
            if not self.route or not self.param("patrol_configured"):
                return self.reply(command, False, "No patrol waypoints configured")
            self.index = 0
            self.change("patrol")
        elif command == "manual":
            self.change("manual")
        elif command == "route.start":
            if self.robot_pose() is None:
                return self.reply(command, False, "Map pose unavailable")
            self.taught = []
            self.change("teaching")
        elif command == "route.save":
            if self.state != "teaching":
                return self.reply(command, False, "Start teaching a route first")
            pose = self.robot_pose()
            if pose is not None:
                append_pose(self.taught, pose, distance=0.08)
            if len(self.taught) < 2:
                return self.reply(command, False, "Drive the robot to record at least two poses")
            try:
                save_route(Path(self.param("route_file")).expanduser(), self.frame, self.taught)
            except (OSError, ValueError) as error:
                return self.reply(command, False, str(error))
            self.change("idle")
        elif command == "route.replay":
            try:
                route = load_route(Path(self.param("route_file")).expanduser(), self.frame)
            except (OSError, ValueError, TypeError, KeyError) as error:
                return self.reply(command, False, str(error))
            if len(route) < 2:
                return self.reply(command, False, "Recorded route must contain at least two poses")
            self.replay, self.index = route, 0
            self.change("replay")
        elif command == "follow.start":
            if not self.param("follow_enabled"):
                return self.reply(command, False, "Following is disabled in this profile")
            if self.fresh_target() is None:
                return self.reply(command, False, "No recent selected target")
            self.change("follow")
        else:
            return self.reply(command, False, "Unknown command")
        self.reply(command, True, self.state)

    def start_scene_route(self, payload):
        if self.state not in {"idle", "manual"}:
            return self.reply("sim.route", False, "Stop Argus before starting a new route")
        try:
            values = json.loads(payload)
            if not isinstance(values, list) or not 3 <= len(values) <= 384:
                raise ValueError
            route = decode_poses(values)
        except (ValueError, TypeError, OverflowError):
            return self.reply("sim.route", False, "Invalid route points")
        self.replay, self.index = route, 0
        self.change("replay")
        self.reply("sim.route", True, f"Driving through {len(route)} route points")

    def resume_scene_alarm(self):
        if (self.state != "alarm" or not self.alarm_acknowledged or self.zone_occupied or
                not self.watch.armed or time.monotonic() - self.last_people_receive > self.watch.max_gap):
            return False
        self.change(self.resume)
        self.reply("alarm.ack", True, "Area clear, replanning to the current route point")
        return True

    def capture_result(self, command, future):
        try:
            result = future.result()
            self.reply(command, result.success, result.message)
        except Exception as error:
            self.reply(command, False, str(error))

    def map_points(self, points, frame, stamp):
        if not frame:
            return None
        if frame == self.frame:
            return points
        if stamp and (stamp.sec or stamp.nanosec):
            requested = Time.from_msg(stamp, clock_type=self.get_clock().clock_type)
        else:
            requested = Time(clock_type=self.get_clock().clock_type)
        try:
            transform = self.tf.lookup_transform(self.frame, frame, requested)
        except TransformException:
            # Across DDS topics, the image can arrive just before same-step odometry/TF.
            if not requested.nanoseconds:
                return None
            try:
                transform = self.tf.lookup_transform(self.frame, frame, Time())
            except TransformException:
                return None
            last = transform.header.stamp
            last_ns = last.sec * 10**9 + last.nanosec
            if last_ns and abs(requested.nanoseconds - last_ns) > 200_000_000:
                return None
        return transform_points(points, transform.transform)

    def robot_pose(self):
        try:
            tf = self.tf.lookup_transform(self.frame, self.base, Time())
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return Waypoint(t.x, t.y, yaw_of(q))

    def follow_target(self, message):
        p = message.pose.position
        point = np.array([[p.x, p.y, p.z]])
        if not np.isfinite(point).all():
            return
        stamp = message.header.stamp
        if stamp.sec or stamp.nanosec:
            age = self.get_clock().now().nanoseconds - (stamp.sec * 10**9 + stamp.nanosec)
            if age < -250_000_000 or age > self.param("follow_timeout") * 10**9:
                return
        transformed = self.map_points(point, message.header.frame_id, stamp)
        if transformed is not None:
            self.target = Waypoint(*transformed[0, :2])
            self.target_time = time.monotonic()

    def fresh_target(self):
        return self.target if time.monotonic() - self.target_time <= self.param("follow_timeout") else None

    def people(self, msg):
        if not self.param("zone_monitoring"):
            return
        stamp = msg.header.stamp
        ns = stamp.sec * 10**9 + stamp.nanosec
        if ns and ns == self.last_detection_stamp:
            return
        self.last_detection_stamp = ns
        now = time.monotonic()
        suspects = []
        for d in msg.detections:
            relevant = [r.hypothesis for r in d.results if r.hypothesis.score >= self.param("min_person_score")]
            if any(r.class_id == "authorized_person" for r in relevant):
                continue
            if not any(r.class_id in {"person", "restricted_person"} for r in relevant):
                continue
            p = d.bbox.center.position
            if all(math.isfinite(v) for v in (p.x, p.y, p.z)):
                suspects.append((d.id, [p.x, p.y, p.z], d.header.frame_id))
        if not suspects:
            self.last_people_receive = now
            self.zone_occupied = False
            self.watch.observe(None, now)
            return
        mapped = self.map_points(np.array([p for _, p, _ in suspects]), msg.header.frame_id, stamp)
        if mapped is None:
            return
        matches = [(i or "person", p, camera) for (i, _, camera), p in zip(suspects, mapped)
                   if self.scene_editor or in_zone(p[0], p[1], self.zones)]
        match = next((m for m in matches if m[0] == self.watch.last_id), matches[0] if matches else None)
        self.last_people_receive = now
        self.zone_occupied = match is not None
        triggered = self.watch.observe(match[0] if match else None, now)
        if triggered and self.state != "alarm":
            self.resume = self.state if self.state in {"patrol", "replay"} else "idle"
            self.alarm_acknowledged = False
            self.change("alarm")
            self.alarm_counter += 1
            self.events.publish(String(data=json.dumps({
                "kind": "person_in_restricted_zone", "event": self.alarm_counter, "stamp_ns": ns,
                "event_id": f"{self.param('robot_id')}/{self.run_id}/{self.alarm_counter}",
                "robot_id": self.param("robot_id"), "camera_frame": match[2],
                "camera_id": match[2].removeprefix("rgb_").removesuffix("_optical_frame"),
                "person": match[0], "frame": self.frame, "x": float(match[1][0]), "y": float(match[1][1]),
            })))
            detail = "person detected" if self.scene_editor else "person in restricted zone"
            self.get_logger().warning(f"Alarm {self.alarm_counter}: {detail}")

    def tick(self):
        self.publish_state()
        if self.scene_editor:
            self.resume_scene_alarm()
        now = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        result = self.navigator.tick(self.frame, stamp)
        if self.state == "follow" and result is False:
            self.follow_point = None
        if self.state == "teaching":
            pose = self.robot_pose()
            if pose is not None:
                append_pose(self.taught, pose)
        elif self.state in {"patrol", "replay"}:
            goals = self.route if self.state == "patrol" else self.replay
            name = self.route_names[self.index] if self.state == "patrol" else f"replay_{self.index + 1}"
            editor_replay = self.scene_editor and self.state == "replay"
            pose = self.robot_pose() if editor_replay or self.navigator.desired is None else None
            entered_checkpoint = (editor_replay and pose is not None
                                  and pose.distance(goals[self.index]) <= EDITOR_CHECKPOINT_RADIUS)
            if entered_checkpoint:
                self.navigator.cancel()
                result = True
            if editor_replay and result is True and not entered_checkpoint:
                result = False
            if result is True:
                self.reply("navigation.reached", True, name)
                self.index += 1
                if self.index == len(goals) and self.state == "replay":
                    self.change("idle")
                    return
                self.index %= len(goals)
            elif result is False:
                retry_delay = .5 if self.scene_editor else 2.
                self.retry_after = now + retry_delay
                self.reply("navigation.retry", False,
                           f"{name}: retrying in {retry_delay:g} s (Nav2 code {self.navigator.error_code})")
            if self.navigator.desired is None and now >= self.retry_after and pose is not None:
                self.navigator.set(goals[self.index])
        elif self.state == "follow" and now >= self.follow_update:
            self.follow_update = now + 0.33
            target, robot = self.fresh_target(), self.robot_pose()
            if target is None or robot is None or not self.param("follow_enabled"):
                self.change("idle")
                self.reply("follow.stop", True, "Selected target or robot pose lost")
                return
            point = follow_goal(robot, target, self.param("follow_standoff"))
            if point is None:
                self.navigator.cancel()
                self.follow_point = None
            elif self.follow_point is None or point.distance(self.follow_point) > 0.30:
                self.follow_point = point
                self.navigator.set(point)


def main():
    rclpy.init()
    node = Mission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
