"""Exercise the ROS adapter against real Webots devices without a ROS installation."""

import math
import os
import sys
from copy import deepcopy
from pathlib import Path
from types import ModuleType, SimpleNamespace as Obj

import numpy as np


def message_type(**defaults):
    return lambda **fields: Obj(**(deepcopy(defaults) | fields))


def stub(name, **exports):
    parent, _, _ = name.rpartition(".")
    if parent and parent not in sys.modules:
        stub(parent)
    module = ModuleType(name)
    module.__dict__.update(exports)
    sys.modules[name] = module


class ProbeNode:
    def __init__(self):
        self.messages = {}

    def create_publisher(self, _, topic, *args):
        return Obj(publish=lambda msg: self.messages.update({topic: deepcopy(msg)}))

    def create_subscription(self, *args):
        pass

    def create_service(self, *args):
        pass

    def create_client(self, *args):
        return Obj(service_is_ready=lambda: False)

    def destroy_node(self):
        pass


vector = Obj(x=0., y=0., z=0.)
orientation = Obj(x=0., y=0., z=0., w=0.)
pose = Obj(position=vector, orientation=orientation)
twist = Obj(linear=vector, angular=vector)
stub("rclpy", ok=lambda: True, create_node=lambda _: ProbeNode(), spin_once=lambda *a, **k: None,
     shutdown=lambda: None)
stub("rclpy.qos", DurabilityPolicy=Obj(TRANSIENT_LOCAL=1), QoSProfile=message_type(),
     qos_profile_sensor_data=None)
stub("builtin_interfaces.msg", Time=message_type(sec=0, nanosec=0))
stub("geometry_msgs.msg", Quaternion=message_type(**vars(orientation)), Twist=message_type(**vars(twist)),
     TransformStamped=message_type(transform=Obj(translation=vector, rotation=orientation)))
stub("nav_msgs.msg", Odometry=message_type(pose=Obj(pose=pose, covariance=[0.] * 36),
                                         twist=Obj(twist=twist, covariance=[0.] * 36)))
stub("rosgraph_msgs.msg", Clock=message_type())
stub("sensor_msgs.msg", **{name: message_type() for name in ("CameraInfo", "Image", "JointState", "LaserScan")},
     Imu=message_type(orientation_covariance=[0.] * 9, angular_velocity_covariance=[0.] * 9,
                      linear_acceleration_covariance=[0.] * 9))
stub("std_msgs.msg", Bool=message_type(), Header=message_type(), String=message_type())
stub("std_srvs.srv", SetBool=Obj(), Trigger=Obj())
stub("tf2_ros", TransformBroadcaster=lambda _: Obj(sendTransform=lambda _: None))
stub("vision_msgs.msg", Detection3D=message_type(bbox=Obj(center=pose), results=[]),
     Detection3DArray=message_type(detections=[]), ObjectHypothesisWithPose=message_type(hypothesis=Obj(), pose=Obj()))

sys.path.insert(0, str(Path(os.environ["ARGUS_SOURCE"])))

from argus.core import depth_array, hazard, project_depth
from argus.webots_driver import ArgusDriver, velocity
from controller import Supervisor


def side_hits(driver, side):
    messages = driver.node.messages
    image = messages[f"/argus/{side}/depth"]
    calibration = messages[f"/argus/{side}/camera_info"]
    r, d, f = project_depth(depth_array(image), calibration.k, 2 if image.width >= 100 else 1).T
    front = side == "front"
    pitch, height, sign = (.32, .249, 1) if front else (.35, .207, -1)
    x = sign * (.329 + f * math.cos(pitch) - d * math.sin(pitch))
    y = -sign * r
    z = height - f * math.sin(pitch) - d * math.cos(pitch)
    return np.column_stack((x, y, z))[(z >= .028) & (z <= .48)]


def main():
    robot = Supervisor()
    driver = ArgusDriver()
    front = rear = visitor = False
    streams = {side: [] for side in ("front", "left", "rear", "right")}
    try:
        driver.init(Obj(robot=robot), {"demo": "false", "scene": "depth"})
        while robot.step(driver.step_ms) != -1:
            now = robot.getTime()
            v = 0. if now < .22 else .28 if now < 5.2 else -.23
            if now >= .22:
                if hazard(side_hits(driver, "front" if v > 0 else "rear"), v, 0., .32, .265):
                    front |= v > 0
                    rear |= v < 0
                    v = 0.
            driver.set_velocity(velocity(v))
            driver.step()
            pubs = driver.node.messages
            if driver.tick_no % 5 == 0:
                for side, samples in streams.items():
                    image = pubs.get(f"/argus/rgb/{side}/image")
                    if image is None:
                        continue
                    info = pubs[f"/argus/rgb/{side}/camera_info"]
                    assert (image.width, image.height, image.encoding) == (480, 270, "bgra8")
                    assert image.header.frame_id == info.header.frame_id == f"rgb_{side}_optical_frame"
                    assert image.header.stamp == info.header.stamp
                    stamp = image.header.stamp
                    samples.append(stamp.sec + stamp.nanosec * 1e-9)
                visitor |= any(d.bbox.center.position.x < -1.0 and d.header.frame_id == "rgb_rear_optical_frame"
                               for d in pubs["/argus/people"].detections)
            if now >= 13.6:
                rgb = pubs["/argus/rgb/front/image"]
                dims = [(pubs[f"/argus/{s}/depth"].width, pubs[f"/argus/{s}/depth"].height)
                        for s in ("front", "rear")]
                scan = pubs["/scan"]
                x = driver.wheel_odom.pose.x
                assert (rgb.width, rgb.height, rgb.encoding) == (480, 270, "bgra8")
                assert dims == [(100, 100), (8, 8)] and len(scan.ranges) == 720
                assert front and rear and visitor, (front, rear, visitor)
                assert not any(driver.bumped.values()) and -.80 < x < -.35, x
                driver.command_time = -math.inf
                driver.drive()
                assert driver.devices["left_motor"].getVelocity() == 0
                rates = {side: round((len(s) - 1) / (s[-1] - s[0]), 3) for side, s in streams.items()}
                assert all(12.4 <= rate <= 12.6 for rate in rates.values()), rates
                aperture = len(scan.ranges) * scan.angle_increment
                print(f"ARGUS WEBOTS IO PASS: lidar=720 aperture={math.degrees(aperture):.1f} deg, "
                      f"depth={dims}, RGB=4x480x270, rates={rates} Hz sim, rear person, "
                      f"front/rear stop, odom x={x:.3f}, watchdog stop", flush=True)
                robot.simulationQuit(0)
                robot.step(driver.step_ms)
                return
    except Exception:
        import traceback
        traceback.print_exc()
        robot.simulationQuit(2)
        robot.step(int(robot.getBasicTimeStep()))
        raise


if __name__ == "__main__":
    main()
