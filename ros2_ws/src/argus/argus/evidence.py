"""Show RGB views and save ROS sensor snapshots and event records."""

import csv
import json
import math
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from uuid import uuid4

import cv2
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .core import depth_array


def bgr_image(msg):
    formats = {"bgr8": (3, None), "rgb8": (3, cv2.COLOR_RGB2BGR), "bgra8": (4, cv2.COLOR_BGRA2BGR),
               "rgba8": (4, cv2.COLOR_RGBA2BGR), "mono8": (1, cv2.COLOR_GRAY2BGR)}
    channels, conversion = formats[msg.encoding]
    if msg.step < msg.width * channels:
        raise ValueError("RGB image row is shorter than the frame width")
    shape = (msg.height, msg.width, channels)
    view = np.ndarray(shape, dtype=np.uint8, buffer=bytes(msg.data), strides=(msg.step, channels, 1))
    if conversion is None:
        return np.ascontiguousarray(view)
    return cv2.cvtColor(view, conversion)


class Evidence(Node):
    fps = 6.25
    clip_frames = 375

    def __init__(self):
        super().__init__("argus_evidence")
        self.declare_parameter("directory", "~/.local/share/argus/recordings")
        self.declare_parameter("record_patrol", False)
        root = Path(self.get_parameter("directory").value).expanduser()
        self.directory = root / (datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid4().hex[:6])
        self.directory.mkdir(parents=True)
        self.recording = self.get_parameter("record_patrol").value
        self.segment_no = 0
        self.segment = None
        self.segment_frames = 0
        self.clips = {}
        self.history = deque(maxlen=20)
        self.last_frame_time = -math.inf
        self.last_photo = self.last_scan = None
        self.depths = {}
        self.snapshots = 0
        self.alert_image = self.create_publisher(CompressedImage, "/argus/alert_image", 10)
        self.alert_frame = self.create_publisher(
            Image, "/argus/alert_frame", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.camera_frames = {}
        self.pending_events = []
        self.mosaic = self.create_publisher(Image, "/argus/rgb/mosaic", qos_profile_sensor_data)
        for side in ("front", "left", "rear", "right"):
            self.create_subscription(Image, f"/argus/rgb/{side}/image",
                                     lambda msg, key=side: self.on_camera(key, msg), qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/argus/scan_raw", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_filtered_scan, qos_profile_sensor_data)
        self.raw_seen_at = -math.inf
        for side in ("front", "rear"):
            self.create_subscription(Image, f"/argus/{side}/depth",
                                     lambda msg, key=side: self.depths.update({key: msg}), qos_profile_sensor_data)
        self.create_subscription(String, "/argus/events", self.on_event, 10)
        self.create_service(Trigger, "/argus/capture", self.snapshot)
        self.create_service(Trigger, "/argus/toggle_recording", self.toggle)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1., self.expire, clock=self.steady)
        self.get_logger().info(f"Recordings: {self.directory}")

    def on_scan(self, msg):
        self.last_scan = msg
        self.raw_seen_at = time.monotonic()

    def on_filtered_scan(self, msg):
        if time.monotonic() - self.raw_seen_at > .5:
            self.last_scan = msg

    def open_video(self, file, frame):
        rows, cols = frame.shape[:2]
        writer = cv2.VideoWriter(str(self.directory / file), cv2.VideoWriter_fourcc(*"MJPG"), self.fps, (cols, rows))
        if not writer.isOpened():
            writer.release()
            self.get_logger().error(f"Cannot open {file} for recording")
            return None
        return writer

    def finish_segment(self):
        if self.segment is not None:
            self.segment.release()
        self.segment = None
        self.segment_frames = 0

    def on_camera(self, side, msg):
        stamp = msg.header.stamp
        frames = self.camera_frames.setdefault(msg.header.frame_id, deque(maxlen=32))
        frames.append((stamp.sec * 10**9 + stamp.nanosec, msg))
        if side == "front":
            self.on_rgb(msg)
        views = []
        for direction in ("front", "left", "rear", "right"):
            queue = self.camera_frames.get(f"rgb_{direction}_optical_frame")
            if not queue or queue[-1][0] != frames[-1][0]:
                return
            try:
                view = bgr_image(queue[-1][1]).copy()
            except ValueError:
                return
            cv2.rectangle(view, (0, 0), (110, 30), (0, 0, 0), -1)
            cv2.putText(view, direction.upper(), (8, 22), cv2.FONT_HERSHEY_SIMPLEX,
                        .65, (255, 255, 255), 2)
            views.append(view)
        grid = np.vstack((np.hstack(views[:2]), np.hstack(views[2:])))
        height, width = grid.shape[:2]
        self.mosaic.publish(Image(header=msg.header, encoding="bgr8", width=width, height=height,
                                  step=width * 3, data=grid.tobytes()))

    def on_rgb(self, msg):
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        sample = stamp_ns * 1e-9 if stamp_ns else self.get_clock().now().nanoseconds * 1e-9
        if sample < self.last_frame_time - .5:
            self.finish_segment()
            self.close_clips()
            self.history.clear()
            self.last_frame_time = -math.inf
        if sample - self.last_frame_time < 1. / self.fps - .002:
            return
        try:
            frame = bgr_image(msg)
        except (KeyError, ValueError, TypeError, cv2.error):
            return
        if self.last_photo is not None and self.last_photo[1].shape != frame.shape:
            self.finish_segment()
            self.close_clips()
            self.history.clear()
        self.last_frame_time = sample
        self.last_photo = msg.header, frame
        self.history.append((sample, frame))
        if self.recording:
            if self.segment is None:
                self.segment_no += 1
                self.segment = self.open_video(f"patrol_{self.segment_no:03d}.avi", frame)
                if self.segment is None:
                    self.recording = False
            if self.segment is not None:
                self.segment.write(frame)
                self.segment_frames += 1
                if self.segment_frames >= self.clip_frames:
                    self.finish_segment()
        for event, (writer, until, _) in list(self.clips.items()):
            writer.write(frame)
            if sample >= until:
                writer.release()
                del self.clips[event]

    def expire(self):
        pending, self.pending_events = self.pending_events, []
        for msg, deadline in pending:
            self.on_event(msg, deadline)
        for event, (writer, _, wall_deadline) in list(self.clips.items()):
            if time.monotonic() >= wall_deadline:
                writer.release()
                del self.clips[event]

    def close_clips(self):
        for writer, _, _ in self.clips.values():
            writer.release()
        self.clips.clear()

    def on_event(self, msg, deadline=None):
        try:
            data = json.loads(msg.data)
            if data["kind"] != "person_in_restricted_zone":
                return
            event = int(data["event"])
            if event < 1:
                return
            stamp_ns = int(data["stamp_ns"])
            x, y = float(data["x"]), float(data["y"])
        except (ValueError, TypeError, KeyError):
            return
        # A mission restart may reuse an event number.
        incident = f"alert_{event:03d}_{uuid4().hex[:6]}"
        jpg_name = avi_name = ""
        camera = data.get("camera_frame")
        photo = self.last_photo if not camera else None
        if camera:
            frames = self.camera_frames.get(camera, ())
            sample = next((frame for stamp, frame in reversed(frames) if stamp == stamp_ns), None)
            if sample is None:
                deadline = deadline if deadline is not None else time.monotonic() + 2.
                if time.monotonic() < deadline:
                    self.pending_events.append((msg, deadline))
                    return
                self.get_logger().warning(f"Camera sample missing for event {event}: {camera}, {stamp_ns}")
            else:
                try:
                    photo = sample.header, bgr_image(sample)
                except ValueError as error:
                    self.get_logger().warning(str(error))
        if photo:
            header, frame = photo
            ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 91])
            if ok:
                jpg_name = f"{incident}.jpg"
                payload = encoded.tobytes()
                (self.directory / jpg_name).write_bytes(payload)
                self.alert_image.publish(CompressedImage(header=header, format="jpeg", data=payload))
                if camera:
                    height, width = frame.shape[:2]
                    self.alert_frame.publish(Image(header=header, encoding="bgr8", width=width, height=height,
                                                   step=width * 3, data=frame.tobytes()))
            requested = f"{incident}.avi"
            writer = self.open_video(requested, frame) if not camera or data.get("camera_id") == "front" else None
            if writer is not None:
                avi_name = requested
                event_time = stamp_ns * 1e-9 if stamp_ns else self.last_frame_time
                for sample, preceding in self.history:
                    if sample >= event_time - 3.:
                        writer.write(preceding)
                self.clips[incident] = writer, max(event_time, self.last_frame_time) + 4., time.monotonic() + 20.
        log = self.directory / "events.csv"
        new = not log.exists()
        with log.open("a", encoding="utf-8", newline="") as stream:
            output = csv.writer(stream)
            if new:
                output.writerow(("event", "stamp_ns", "person", "frame", "x", "y", "image", "video",
                                 "robot_id", "camera_id", "event_id"))
            output.writerow((event, stamp_ns, data.get("person", ""), data.get("frame", ""), x, y, jpg_name, avi_name,
                             data.get("robot_id", ""), data.get("camera_id", ""), data.get("event_id", "")))
        self.get_logger().warning(f"Patrol alert {event}: ({x:.2f}, {y:.2f}); {self.directory / jpg_name}")

    def snapshot(self, _, response):
        if self.last_scan is None or self.last_photo is None or not {"front", "rear"} <= self.depths.keys():
            response.message = "Waiting for scan, both depth images and RGB"
            return response
        try:
            images = {key: depth_array(msg) for key, msg in self.depths.items()}
        except (KeyError, ValueError, TypeError) as error:
            response.message = f"Cannot decode depth images: {error}"
            return response
        self.snapshots += 1
        index = f"{self.snapshots:03d}"
        scan = self.last_scan
        with (self.directory / f"lidar_{index}.csv").open("w", newline="", encoding="utf-8") as stream:
            output = csv.writer(stream)
            output.writerow(("index", "angle_deg", "distance_m"))
            for i, value in enumerate(scan.ranges):
                output.writerow((i, f"{math.degrees(scan.angle_min + i * scan.angle_increment):.4f}",
                                 f"{value:.5f}" if math.isfinite(value) else ""))
        for side, data in images.items():
            with (self.directory / f"{side}_{index}.csv").open("w", newline="", encoding="utf-8") as stream:
                csv.writer(stream).writerows([f"{v:.4f}" if math.isfinite(v) else "" for v in row] for row in data)
        photo_path = self.directory / f"panorama_{index}.jpg"
        response.success = bool(cv2.imwrite(str(photo_path), self.last_photo[1]))
        response.message = str(self.directory) if response.success else "CSV saved, could not write RGB frame"
        return response

    def toggle(self, _, response):
        self.recording = not self.recording
        if not self.recording:
            self.finish_segment()
        response.success = True
        response.message = "Recording on" if self.recording else "Recording off"
        return response


def main():
    rclpy.init()
    node = Evidence()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish_segment()
        node.close_clips()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
