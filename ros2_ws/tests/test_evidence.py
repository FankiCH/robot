"""Exercise decoding, recording and alert publication with OpenCV."""

import csv
import importlib
import json
import math
import sys
import tempfile
import unittest
from collections import deque
from pathlib import Path
from types import ModuleType, SimpleNamespace as Obj
from unittest.mock import patch

import cv2
import numpy as np

from test_navigator import ros_imports


class EvidenceTests(unittest.TestCase):
    def test_side_alert_uses_matching_frame_instead_of_latest_front(self):
        sensors = ModuleType("sensor_msgs.msg")
        sensors.CompressedImage = sensors.Image = sensors.LaserScan = Obj
        with patch.dict(sys.modules, ros_imports() | {"sensor_msgs.msg": sensors}):
            cls = importlib.import_module("argus.evidence").Evidence
        with tempfile.TemporaryDirectory() as tmp:
            node = object.__new__(cls)
            node.directory = Path(tmp)
            node.camera_frames, node.pending_events, node.clips = {}, [], {}
            node.last_photo = None
            messages = []
            node.alert_image = Obj(publish=messages.append)
            node.alert_frame = Obj(publish=lambda _: None)
            node.get_logger = lambda: Obj(warning=lambda _: None)
            event = Obj(data=json.dumps({"kind": "person_in_restricted_zone", "event": 1,
                                         "stamp_ns": 10**9, "robot_id": "argus", "camera_id": "left",
                                         "camera_frame": "rgb_left_optical_frame", "x": 5., "y": 0.}))
            node.on_event(event)
            self.assertEqual(len(node.pending_events), 1)
            frame = np.zeros((2, 2, 4), dtype=np.uint8)
            msg = Obj(header=Obj(stamp=Obj(sec=1, nanosec=0), frame_id="rgb_left_optical_frame"),
                      encoding="bgra8", width=2, height=2, step=8, data=frame.tobytes())
            node.on_camera("left", msg)
            node.expire()
            self.assertEqual(len(messages), 1)
            self.assertEqual(messages[0].header.frame_id, "rgb_left_optical_frame")
            with (Path(tmp) / "events.csv").open(newline="", encoding="utf-8") as log:
                row, = csv.DictReader(log)
            self.assertEqual((row["robot_id"], row["camera_id"]), ("argus", "left"))

    def test_alarm_writes_jpeg_and_video_before_and_after_event(self):
        sensors = ModuleType("sensor_msgs.msg")
        sensors.CompressedImage = sensors.Image = sensors.LaserScan = Obj
        with patch.dict(sys.modules, ros_imports() | {"sensor_msgs.msg": sensors}):
            cls = importlib.import_module("argus.evidence").Evidence
        with tempfile.TemporaryDirectory() as tmp:
            node = object.__new__(cls)
            node.directory = Path(tmp)
            node.recording, node.segment, node.segment_frames = False, None, 0
            node.clips, node.history = {}, deque(maxlen=20)
            node.last_frame_time, node.last_photo = -math.inf, None
            messages = []
            node.alert_image = Obj(publish=messages.append)
            node.get_logger = lambda: Obj(warning=lambda _: None, error=lambda msg: self.fail(msg))
            frame = np.zeros((64, 256, 4), dtype=np.uint8)
            frame[..., 3] = 255
            for index in range(46):
                ns = index * 160_000_000
                frame[..., 2] = index * 5
                msg = Obj(header=Obj(stamp=Obj(sec=ns // 10**9, nanosec=ns % 10**9), frame_id="rgb_link"),
                          encoding="bgra8", width=256, height=64, step=1024, data=frame.tobytes())
                if index:
                    node.on_rgb(msg)
                if index == 20:
                    node.on_event(Obj(data=json.dumps({"kind": "person_in_restricted_zone", "event": 1,
                                                      "stamp_ns": ns, "person": "17", "frame": "map",
                                                      "x": 5.3, "y": 1.2})))
            self.assertFalse(node.clips)
            self.assertEqual(len(messages), 1)
            self.assertEqual(messages[0].data[:2], b"\xff\xd8")
            with (Path(tmp) / "events.csv").open(newline="", encoding="utf-8") as log:
                alert, = csv.DictReader(log)
            self.assertEqual(alert["person"], "17")
            self.assertTrue((Path(tmp) / alert["image"]).is_file())
            video = cv2.VideoCapture(str(Path(tmp) / alert["video"]))
            try:
                self.assertTrue(video.isOpened())
                self.assertEqual(int(video.get(cv2.CAP_PROP_FRAME_COUNT)), 44)
                self.assertAlmostEqual(video.get(cv2.CAP_PROP_FPS), 6.25)
                self.assertTrue(video.read()[0])
            finally:
                video.release()
