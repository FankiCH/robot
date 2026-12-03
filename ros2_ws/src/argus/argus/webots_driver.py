"""Simulator I/O. Mission and collision decisions run outside Webots in ROS 2."""

import json
import math
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseWithCovarianceStamped, Quaternion, TransformStamped, Twist
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

from .core import Waypoint, WheelOdometry, angle_difference, webots_scan_without_seam_artifacts
from .minimap import Minimap
from .scene_editor import SceneEditor


def time_message(seconds):
    ns = round(seconds * 1e9)
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)


def image_message(stamp, frame, width, height, encoding, data):
    return Image(header=Header(stamp=stamp, frame_id=frame), width=width, height=height,
                 encoding=encoding, is_bigendian=0, step=len(data) // height, data=data)


def velocity(linear=0., angular=0.):
    message = Twist()
    message.linear.x, message.angular.z = float(linear), float(angular)
    return message


CAMERA_MOUNTS = {
    "front": (-.227, 0., 0.), "left": (-.272, .045, math.pi / 2),
    "rear": (-.317, 0., math.pi), "right": (-.272, -.045, -math.pi / 2),
}


class EditorLocalization:
    """Activate the map server and AMCL, tolerating lost lifecycle responses."""

    def __init__(self, node):
        self.node = node
        self.nodes = ("map_server", "amcl")
        self.clients = [
            (node.create_client(GetState, f"/{name}/get_state"),
             node.create_client(ChangeState, f"/{name}/change_state"))
            for name in self.nodes
        ]
        self.index = 0
        self.future = None
        self.querying = True
        self.deadline = 0.

    def step(self):
        if self.index == len(self.clients):
            return
        state_client, transition_client = self.clients[self.index]
        now = time.monotonic()
        if self.future is not None:
            if not self.future.done():
                if now >= self.deadline:
                    self.future.cancel()
                    self.future = None
                    self.node.get_logger().warning(f"Rechecking {self.nodes[self.index]} after a lifecycle timeout")
                return
            future, self.future = self.future, None
            try:
                response = future.result()
            except Exception:
                return
            if self.querying:
                state = response.current_state.id
                if state == State.PRIMARY_STATE_ACTIVE:
                    self.node.get_logger().info(f"{self.nodes[self.index]} is active")
                    self.index += 1
                    return
                transition = {
                    State.PRIMARY_STATE_UNCONFIGURED: Transition.TRANSITION_CONFIGURE,
                    State.PRIMARY_STATE_INACTIVE: Transition.TRANSITION_ACTIVATE,
                }.get(state)
                if transition is not None and transition_client.service_is_ready():
                    self.future = transition_client.call_async(
                        ChangeState.Request(transition=Transition(id=transition)))
                    self.querying, self.deadline = False, now + 2.0
                return
        if state_client.service_is_ready():
            self.future = state_client.call_async(GetState.Request())
            self.querying, self.deadline = True, now + 2.0


class ArgusDriver:
    radius = 0.10
    track = 0.464

    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.scene = properties.get("scene", "patrol")
        self.demo = properties.get("demo", "true").lower() == "true"
        editing = properties.get("editor", "false").lower() == "true"
        self.sound = properties.get("sound", "")
        self.camera_height = float(properties.get("camera_height", "1.15"))
        self.step_ms = int(self.robot.getBasicTimeStep())
        self.devices = {name: self.robot.getDevice(name) for name in (
            "left_motor", "right_motor", "left_encoder", "right_encoder", "imu",
            "lidar_2d", "tof_front", "tof_rear", *(f"rgb_{side}" for side in CAMERA_MOUNTS), "status_beacon",
            "alarm_speaker", "sensor_panel", "front_bumper", "rear_bumper")}
        self.keyboard = self.robot.getKeyboard()
        self.keyboard.enable(self.step_ms)
        for name in ("left_motor", "right_motor"):
            self.devices[name].setPosition(math.inf)
            self.devices[name].setVelocity(0.)
        for name in ("left_encoder", "right_encoder", "imu", "front_bumper", "rear_bumper"):
            self.devices[name].enable(self.step_ms)
        for name in ("tof_front", "tof_rear"):
            self.devices[name].enable(self.step_ms * 4)
        self.lidar_ready_tick = None
        self.pending_route = None
        self.nav_startup = None
        self.nav_ready = False
        if not editing:
            self.devices["lidar_2d"].enable(self.step_ms * 4)
            self.lidar_ready_tick = 4
        for side in CAMERA_MOUNTS:
            camera = self.devices[f"rgb_{side}"]
            camera.enable(self.step_ms * 5)
            camera.recognitionEnable(self.step_ms * 5)

        if not rclpy.ok():
            rclpy.init(args=[])
        self.node = rclpy.create_node("argus_webots_io")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.clock = self.node.create_publisher(Clock, "/clock", QoSProfile(depth=1))
        self.odom = self.node.create_publisher(Odometry, "/odom", 10)
        self.imu = self.node.create_publisher(Imu, "/imu/data", qos_profile_sensor_data)
        self.joints = self.node.create_publisher(JointState, "/joint_states", 10)
        self.tf = TransformBroadcaster(self.node)
        self.scan = {topic: self.node.create_publisher(LaserScan, topic, qos_profile_sensor_data)
                     for topic in ("/scan", "/argus/scan_raw")}
        self.depth_pubs = {s: self.node.create_publisher(Image, f"/argus/{s}/depth", qos_profile_sensor_data)
                           for s in ("front", "rear")}
        self.info = {s: self.node.create_publisher(CameraInfo, f"/argus/{s}/camera_info", qos_profile_sensor_data)
                     for s in ("front", "rear")}
        self.rgb = {side: self.node.create_publisher(Image, f"/argus/rgb/{side}/image", qos_profile_sensor_data)
                    for side in CAMERA_MOUNTS}
        self.rgb_info = {side: self.node.create_publisher(CameraInfo, f"/argus/rgb/{side}/camera_info",
                                                         qos_profile_sensor_data) for side in CAMERA_MOUNTS}
        self.people = self.node.create_publisher(Detection3DArray, "/argus/people", qos_profile_sensor_data)
        self.bumpers = {s: self.node.create_publisher(Bool, f"/argus/{s}/bumper", 10) for s in ("front", "rear")}
        self.manual = self.node.create_publisher(Twist, "/cmd_vel_manual", 10)
        self.commands = self.node.create_publisher(String, "/argus/command", 10)
        self.editor = None
        self.minimap = None
        if editing:
            self.localization = EditorLocalization(self.node)
            self.nav_manager = self.node.create_client(
                ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes")
            self.editor = SceneEditor(self.robot, self.step_ms, self.start_editor_route)
            self.minimap = Minimap(self.robot.getDevice("patrol_minimap"))
            self.node.create_subscription(String, "/argus/command_result", self.editor_feedback, 10)
            self.node.create_subscription(OccupancyGrid, "/map", self.minimap.set_map, latched)
            self.node.create_subscription(
                OccupancyGrid, "/global_costmap/costmap",
                lambda msg: self.minimap.set_costmap(msg, self.robot.getTime()), latched)
            self.node.create_subscription(Path, "/plan", self.minimap.set_plan, 10)
            self.node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.minimap.set_pose, latched)
        self.node.create_subscription(Twist, "/cmd_vel", self.set_velocity, 10)
        self.node.create_subscription(Bool, "/argus/alarm", self.set_alarm, latched)
        self.node.create_subscription(String, "/argus/mode", self.set_mode, latched)
        self.node.create_subscription(String, "/argus/safety_reason",
                                      lambda msg: setattr(self, "safety_reason", msg.data), latched)
        for key, name in (("blocker", "blocker_service"), ("intruder", "intruder_service")):
            self.node.create_service(SetBool, f"/argus/sim/{key}", getattr(self, name))
        self.capture_video = self.node.create_client(Trigger, "/argus/toggle_recording")
        self.wheel_odom = WheelOdometry(self.radius, self.track)
        self.first_yaw = None
        self.tick_no = 0
        self.last_time = 0.
        self.target_velocity = (0., 0.)
        self.command_time = -math.inf
        self.alarm = self.blocked = self.intruder = False
        self.mode, self.safety_reason = "idle", "starting"
        self.block_scheduled = self.intruder_scheduled = False
        self.actor_time = 0.
        self.last_keys = set()
        self.exercise_start = None
        self.exercise_yaw = self.exercise_turn = 0.
        self.lane = 0
        self.depth_images = {}
        self.raw_scan = None
        self.bumped = {"front": False, "rear": False}

    def cmd(self, command):
        self.commands.publish(String(data=command))

    def enable_lidar(self):
        if self.lidar_ready_tick is None:
            self.devices["lidar_2d"].enable(self.step_ms * 4)
            self.lidar_ready_tick = self.tick_no + 4

    def disable_lidar(self):
        if self.lidar_ready_tick is not None:
            self.devices["lidar_2d"].disable()
            self.lidar_ready_tick = None
            self.raw_scan = None

    def start_editor_route(self, command):
        self.pending_route = command
        self.enable_lidar()
        self.editor.status("Waiting for the first lidar scan")

    def dispatch_editor_route(self):
        if self.nav_startup is not None:
            return
        if self.nav_ready:
            self.cmd(self.pending_route)
            self.pending_route = None
        elif self.minimap.robot is None:
            self.editor.status("Waiting for localization after the first scan")
        elif self.nav_manager.service_is_ready():
            request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)
            self.nav_startup = self.nav_manager.call_async(request)
            self.nav_startup.add_done_callback(self.finish_nav_startup)
            self.editor.status("Starting Nav2")

    def finish_nav_startup(self, future):
        self.nav_startup = None
        try:
            self.nav_ready = future.result().success
        except Exception as error:
            self.node.get_logger().error(f"Nav2 startup service failed: {error}")
        if not self.nav_ready:
            self.pending_route = None
            self.editor.status("Nav2 failed to start. Restart the demo and check the log.")
            self.node.get_logger().error("Navigation lifecycle startup did not complete")
        if self.pending_route is None and self.mode == "idle":
            self.disable_lidar()

    def editor_feedback(self, msg):
        result = json.loads(msg.data)
        if result["command"] == "sim.route" and not result["accepted"] and self.mode == "idle":
            self.disable_lidar()
        if result["command"] in {"sim.route", "navigation.reached", "navigation.retry"}:
            self.minimap.plan = ()
        if result["command"] in {"sim.route", "alarm.ack", "navigation.reached", "navigation.retry"}:
            self.editor.status(result["detail"])

    def set_velocity(self, msg):
        linear, angular = msg.linear.x, msg.angular.z
        if math.isfinite(linear) and math.isfinite(angular):
            self.target_velocity = (max(-0.26, min(0.57, linear)), max(-1.35, min(1.35, angular)))
            self.command_time = time.monotonic()

    def set_alarm(self, msg):
        if bool(msg.data) != self.alarm:
            self.target_velocity = (0., 0.)
            self.command_time = -math.inf
        speaker = self.devices["alarm_speaker"]
        if msg.data and not self.alarm and self.sound:
            speaker.playSound(speaker, speaker, self.sound, 0.65, 1., 0., False)
        elif self.alarm and not msg.data:
            speaker.stop()
        self.alarm = msg.data

    def set_mode(self, msg):
        manual_modes = {"manual", "teaching"}
        if self.mode in manual_modes and msg.data not in manual_modes:
            self.exercise_start = None
        if self.editor is not None:
            if self.mode in {"replay", "patrol"} and msg.data not in {"replay", "patrol"}:
                self.minimap.plan = ()
            if msg.data in manual_modes:
                self.enable_lidar()
            elif msg.data == "idle" and self.mode != "idle":
                self.pending_route = None
                self.disable_lidar()
        self.mode = msg.data

    def set_node(self, name, xyz):
        node = self.robot.getFromDef(name)
        if node is None:
            return False
        node.getField("translation").setSFVec3f(list(xyz))
        return True

    def set_blocker(self, active):
        location = {"patrol": (-1.25, -3.80, .46), "lidar": (-1.1, -1.4, .45),
                    "depth": (-.64, -.43, .06)}[self.scene]
        changed = self.set_node("AISLE_BLOCK", location if active else (-18., -18., .46))
        self.blocked = active if changed else self.blocked
        self.block_scheduled = True
        return changed

    def set_intruder(self, active):
        changed = self.set_node("INTRUDER", (5.75, 1.45, 0.) if active else (-20., -20., 0.))
        if changed:
            self.intruder, self.actor_time = active, self.robot.getTime()
        self.intruder_scheduled = True
        return changed

    def blocker_service(self, request, response):
        response.success = self.set_blocker(request.data)
        response.message = "Updated blocker" if response.success else "No blocker in this world"
        return response

    def intruder_service(self, request, response):
        response.success = self.set_intruder(request.data)
        response.message = "Updated visitor" if response.success else "No visitor in this world"
        return response

    def scenario(self, now):
        if self.scene != "patrol":
            return
        if self.demo and now >= 5.5 and not self.block_scheduled:
            self.set_blocker(True)
        if self.demo and now >= 28. and not self.intruder_scheduled:
            self.set_intruder(True)
        if self.intruder:
            self.set_node("INTRUDER", (5.75, max(-1.92, 1.45 - (now - self.actor_time) * 0.37), 0.))

    def set_lane(self, lane):
        robot = self.robot.getSelf()
        y = lane * 1.63
        robot.getField("translation").setSFVec3f([0., y, .004])
        robot.getField("rotation").setSFRotation([0., 0., 1., 0.])
        robot.resetPhysics()
        self.wheel_odom = WheelOdometry(self.radius, self.track, pose=Waypoint(0., y))
        self.first_yaw = None
        self.lane = lane
        self.command_time = -math.inf
        self.exercise_start = None

    def keyboard_step(self, now):
        aliases = dict(zip(map(ord, "ФЬПШИСЕМЯЧТ"), map(ord, "AMGIBCTVZXN")))
        keys = set()
        key = self.keyboard.getKey()
        while key != -1:
            code = key & 0xffff
            keys.add(aliases.get(code, code))
            key = self.keyboard.getKey()
        pressed = keys - self.last_keys
        arrows = {self.keyboard.UP, self.keyboard.DOWN, self.keyboard.LEFT, self.keyboard.RIGHT}
        if ord(" ") in pressed:
            self.exercise_start = None
            if self.pending_route is not None:
                self.pending_route = None
                if self.mode == "idle" and self.nav_startup is None:
                    self.disable_lidar()
            self.cmd("stop")
            self.command_time = -math.inf
        elif pressed & arrows or ord("M") in pressed:
            self.exercise_start = None
            if self.mode not in {"teaching", "manual"}:
                self.cmd("manual")
        for key, command in (("A", "patrol.start"), ("C", "alarm.ack"), ("R", "alarm.resume"), ("T", "capture")):
            if ord(key) in pressed and (key != "A" or self.scene == "patrol"):
                self.cmd(command)
        if self.editor is not None:
            self.editor.step(pressed, self.mode)
        elif ord("B") in pressed:
            self.set_blocker(not self.blocked)
        if self.editor is None and ord("I") in pressed:
            self.set_intruder(not self.intruder)
        if ord("V") in pressed and self.capture_video.service_is_ready():
            self.capture_video.call_async(Trigger.Request())
        for index, lane in enumerate((0, 1, -1), start=1):
            if self.scene == "depth" and ord(str(index)) in pressed:
                self.set_lane(lane)
                self.cmd("manual")
        if ord("G") in pressed and self.scene != "patrol" and not self.alarm:
            if self.scene == "depth":
                self.set_lane(self.lane)
            self.exercise_start = now
            self.exercise_turn = 0.
            self.exercise_yaw = self.wheel_odom.pose.yaw
            self.cmd("manual")
        if keys & arrows or self.last_keys & arrows:
            v = .40 * (self.keyboard.UP in keys) - .26 * (self.keyboard.DOWN in keys)
            w = .97 * (self.keyboard.LEFT in keys) - .97 * (self.keyboard.RIGHT in keys)
            self.manual.publish(velocity(v, w) if ord(" ") not in keys else velocity())
        elif self.exercise_start is not None:
            self.exercise(now)
        self.last_keys = keys

    def exercise(self, now):
        elapsed = now - self.exercise_start
        command = velocity()
        if self.scene == "lidar":
            yaw = self.wheel_odom.pose.yaw
            self.exercise_turn += abs(angle_difference(yaw, self.exercise_yaw))
            self.exercise_yaw = yaw
            if elapsed < 11.5 and self.exercise_turn < math.tau:
                command = velocity(0., .72)
            else:
                self.exercise_start = None
        elif .25 < elapsed < 5.25:
            command = velocity(.28)
        elif 5.25 <= elapsed < 13.25:
            command = velocity(-.23)
        elif elapsed >= 13.25:
            self.exercise_start = None
        self.manual.publish(command)

    def drive(self):
        linear, angular = self.target_velocity
        moving_toward_contact = ((linear >= 0 and self.bumped["front"]) or
                                 (linear <= 0 and self.bumped["rear"]))
        if time.monotonic() - self.command_time > .3 or self.alarm or moving_toward_contact:
            linear, angular = 0., 0.
        self.devices["left_motor"].setVelocity((linear - angular * self.track / 2.) / self.radius)
        self.devices["right_motor"].setVelocity((linear + angular * self.track / 2.) / self.radius)
        beacon = (3 if (self.tick_no // 12) % 2 else 0) if self.alarm else (
            2 if any(self.bumped.values()) or self.safety_reason.startswith("blocked") else 1)
        self.devices["status_beacon"].set(beacon)

    def publish_odometry(self, stamp):
        d = self.devices
        left, right = d["left_encoder"].getValue(), d["right_encoder"].getValue()
        roll, pitch, yaw = d["imu"].getRollPitchYaw()
        if not all(math.isfinite(v) for v in (left, right, roll, pitch, yaw)):
            return
        if self.first_yaw is None:
            self.first_yaw = yaw
        distance, rotation = self.wheel_odom.update(left, right, angle_difference(yaw, self.first_yaw))
        pose = self.wheel_odom.pose
        orientation = Quaternion(z=math.sin(pose.yaw * .5), w=math.cos(pose.yaw * .5))
        dt = self.step_ms * .001
        msg = Odometry(header=Header(stamp=stamp, frame_id="odom"), child_frame_id="base_link")
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose.x, pose.y
        msg.pose.pose.orientation = orientation
        msg.twist.twist = velocity(distance / dt, rotation / dt)
        for i, value in enumerate((.02, .02, 1e3, 1e3, 1e3, .03)):
            msg.pose.covariance[i * 7] = value
            msg.twist.covariance[i * 7] = value
        self.odom.publish(msg)
        transform = TransformStamped(header=msg.header, child_frame_id=msg.child_frame_id)
        transform.transform.translation.x, transform.transform.translation.y = pose.x, pose.y
        transform.transform.rotation = orientation
        self.tf.sendTransform(transform)
        self.joints.publish(JointState(header=Header(stamp=stamp), name=["left_wheel_joint", "right_wheel_joint"],
                                       position=[left, right]))
        quat = list(d["imu"].getQuaternion())
        if len(quat) == 4 and all(math.isfinite(q) for q in quat):
            imu = Imu(header=Header(stamp=stamp, frame_id="imu_link"), orientation=Quaternion(**dict(zip("xyzw", quat))))
            imu.orientation_covariance[0] = imu.orientation_covariance[4] = imu.orientation_covariance[8] = .0025
            imu.angular_velocity_covariance[0] = imu.linear_acceleration_covariance[0] = -1.
            self.imu.publish(imu)

    def publish_lidar(self, stamp):
        if self.lidar_ready_tick is None or self.tick_no < self.lidar_ready_tick:
            return
        lidar = self.devices["lidar_2d"]
        raw = lidar.getRangeImage()[::-1]
        ranges = np.asarray(raw)
        minimum, maximum = lidar.getMinRange(), lidar.getMaxRange()
        if not np.any(np.isposinf(ranges) | ((ranges >= minimum) & (ranges <= maximum))):
            return
        self.raw_scan = ranges
        step = math.tau / len(raw)
        msg = LaserScan(header=Header(stamp=stamp, frame_id="lidar_link"),
                        angle_min=-math.pi + step / 2., angle_max=math.pi - step / 2., angle_increment=step,
                        scan_time=self.step_ms * .004, time_increment=0.,
                        range_min=minimum, range_max=maximum, ranges=raw)
        self.scan["/argus/scan_raw"].publish(msg)
        filtered = webots_scan_without_seam_artifacts(raw)
        msg.ranges = [math.inf if abs(msg.angle_min + i * step) > math.pi - .043 else r
                      for i, r in enumerate(filtered)]
        self.scan["/scan"].publish(msg)
        if self.pending_route is not None:
            self.dispatch_editor_route()

    def publish_range(self, stamp):
        self.publish_lidar(stamp)
        for side in ("front", "rear"):
            sensor = self.devices[f"tof_{side}"]
            width, height = sensor.getWidth(), sensor.getHeight()
            frame = f"{side}_optical_frame"
            f = width / (2. * math.tan(sensor.getFov() / 2.))
            cx, cy = (width - 1) / 2., (height - 1) / 2.
            header = Header(stamp=stamp, frame_id=frame)
            info = CameraInfo(header=header, width=width, height=height, distortion_model="plumb_bob",
                              d=[0.] * 5, k=[f, 0., cx, 0., f, cy, 0., 0., 1.],
                              r=[1., 0., 0., 0., 1., 0., 0., 0., 1.],
                              p=[f, 0., cx, 0., 0., f, cy, 0., 0., 0., 1., 0.])
            depth = np.asarray(sensor.getRangeImage(), dtype="<f4").reshape(height, width)
            self.depth_images[side] = depth
            self.info[side].publish(info)
            self.depth_pubs[side].publish(image_message(stamp, frame, width, height, "32FC1", depth.tobytes()))

    def publish_camera(self, stamp):
        message = Detection3DArray(header=Header(stamp=stamp, frame_id="base_link"))
        seen = set()
        for side, (offset_x, offset_y, yaw) in CAMERA_MOUNTS.items():
            camera = self.devices[f"rgb_{side}"]
            image = camera.getImage()
            if not image:
                continue
            width, height = camera.getWidth(), camera.getHeight()
            frame = f"rgb_{side}_optical_frame"
            optical_header = Header(stamp=stamp, frame_id=frame)
            f = width / (2 * math.tan(camera.getFov() / 2))
            cx, cy = (width - 1) / 2., (height - 1) / 2.
            self.rgb[side].publish(image_message(stamp, frame, width, height, "bgra8", image))
            self.rgb_info[side].publish(CameraInfo(
                header=optical_header, width=width, height=height, distortion_model="plumb_bob",
                d=[0.] * 5, k=[f, 0., cx, 0., f, cy, 0., 0., 1.],
                r=[1., 0., 0., 0., 1., 0., 0., 0., 1.],
                p=[f, 0., cx, 0., 0., f, cy, 0., 0., 0., 1., 0.]))
            for obj in camera.getRecognitionObjects():
                model = obj.getModel()
                if model not in {"restricted_person", "authorized_worker"} or obj.getSizeOnImage()[1] < 8:
                    continue
                detection = Detection3D(header=optical_header, id=str(obj.getId()))
                point = detection.bbox.center.position
                x, y, z = obj.getPosition()
                point.x = offset_x + math.cos(yaw) * x - math.sin(yaw) * y
                point.y = offset_y + math.sin(yaw) * x + math.cos(yaw) * y
                point.z = z + self.camera_height
                if detection.id in seen:
                    continue
                seen.add(detection.id)
                detection.bbox.center.orientation.w = 1.
                result = ObjectHypothesisWithPose()
                result.hypothesis.class_id = "authorized_person" if model == "authorized_worker" else "restricted_person"
                result.hypothesis.score = 1.
                result.pose.pose = detection.bbox.center
                detection.results.append(result)
                message.detections.append(detection)
        self.people.publish(message)

    def panel(self):
        panel = self.devices["sensor_panel"]
        panel.setColor(0x10202b)
        panel.fillRectangle(0, 0, 416, 230)
        panel.setFont("Arial", 12, True)
        panel.setColor(0x77ebcc)
        panel.drawText(f"ARGUS  /  ROS 2     {self.mode.upper()}", 12, 8)
        panel.setColor(0xdce9ee)
        for x, label in ((12, "LIDAR 360"), (155, "FRONT 100x100"), (286, "REAR 8x8")):
            panel.drawText(label, x, 32)
        panel.setColor(0x253e4a)
        panel.fillRectangle(12, 50, 124, 100)
        panel.setColor(0x52dcc1)
        if self.raw_scan is not None:
            raw = self.raw_scan[::3]
            theta = -math.pi + (np.arange(len(raw)) * 3 + .5) * math.tau / len(self.raw_scan)
            valid = np.isfinite(raw) & (raw > .3) & (raw < 4.)
            for x, y in zip(-raw[valid] * np.sin(theta[valid]), -raw[valid] * np.cos(theta[valid])):
                panel.drawPixel(74 + int(x * 12), 100 + int(y * 12))
        else:
            panel.drawText("Waiting for scan", 17, 54)
        panel.fillRectangle(71, 97, 7, 7)
        for x, side, reach in ((155, "front", 3.), (286, "rear", 1.5)):
            data = self.depth_images[side]
            indexes = (np.arange(100) * data.shape[0] // 100)
            normalized = np.clip(data[indexes[:, None], indexes] / reach, 0., 1.)
            normalized = np.where(np.isfinite(normalized), normalized, 1.)
            color = np.stack((20 + 200 * (1 - normalized)**2,
                              35 + 125 * np.sin(normalized * math.pi),
                              50 + 130 * np.sin(normalized * math.pi)), axis=-1).astype(np.uint8)
            image = panel.imageNew(color.tobytes(), panel.RGB, 100, 100)
            panel.imagePaste(image, x, 50, False)
            panel.imageDelete(image)
        panel.setColor(0xffc566 if not self.alarm else 0xff6e4a)
        panel.drawText(self.safety_reason.upper()[:44], 12, 160)
        panel.setColor(0x8ba6b5)
        panel.drawText("Arrows drive   Space stop   T export   V record", 12, 190)
        if self.editor is not None:
            keys = "Enter drive   Z person   X box   C resume"
        elif self.scene == "patrol":
            keys = "A patrol  C acknowledge  B blocker  I visitor"
        else:
            keys = "G exercise   1 / 2 / 3 depth lanes"
        panel.drawText(keys, 12, 208)

    def step(self):
        for _ in range(4):
            rclpy.spin_once(self.node, timeout_sec=0.)
        now = self.robot.getTime()
        if now < self.last_time:
            self.wheel_odom = WheelOdometry(self.radius, self.track)
            self.first_yaw, self.command_time = None, -math.inf
            self.block_scheduled = self.intruder_scheduled = False
        self.last_time = now
        self.tick_no += 1
        stamp = time_message(now)
        self.clock.publish(Clock(clock=stamp))
        self.publish_odometry(stamp)
        for side in self.bumpers:
            self.bumped[side] = self.devices[f"{side}_bumper"].getValue() > 0
            if self.tick_no % 2 == 0:
                self.bumpers[side].publish(Bool(data=self.bumped[side]))
        if self.tick_no % 4 == 0:
            self.publish_range(stamp)
        if self.tick_no % 5 == 0:
            self.publish_camera(stamp)
        if self.tick_no % 8 == 0:
            self.panel()
            if self.minimap is not None:
                self.localization.step()
                route = [self.editor.origin, *self.editor.points] if self.editor.points else []
                self.minimap.draw(route, now, self.mode in {"replay", "patrol"})
        self.scenario(now)
        self.keyboard_step(now)
        self.drive()

    def stop(self):
        for name in ("left_motor", "right_motor"):
            self.devices[name].setVelocity(0.)
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
