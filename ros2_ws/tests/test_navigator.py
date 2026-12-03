"""Regression checks for late Nav2 goal acceptance and cancellation."""

import importlib
import math
import sys
import time
import unittest
from types import ModuleType, SimpleNamespace as Obj
from unittest.mock import patch

from test_core import WS


def ros_imports():
    position = lambda: Obj(x=0., y=0.)

    def pose():
        return Obj(header=Obj(), pose=Obj(position=position(), orientation=Obj()))

    specs = {
        "rclpy": {},
        "rclpy.action": {"ActionClient": object},
        "rclpy.clock": {"Clock": object, "ClockType": object},
        "rclpy.node": {"Node": object},
        "rclpy.qos": {name: object for name in ("QoSProfile", "DurabilityPolicy", "qos_profile_sensor_data")},
        "rclpy.time": {"Time": object},
        "action_msgs.msg": {"GoalStatus": Obj(STATUS_SUCCEEDED=4)},
        "geometry_msgs.msg": {"PoseStamped": pose},
        "nav2_msgs.action": {"NavigateToPose": Obj(Goal=Obj)},
        "std_msgs.msg": {"Bool": object, "String": object},
        "std_srvs.srv": {"Trigger": object},
        "tf2_ros": {name: object for name in ("Buffer", "TransformException", "TransformListener")},
        "vision_msgs.msg": {"Detection3DArray": object},
    }
    modules = {}
    for name, exports in specs.items():
        modules[name] = ModuleType(name)
        vars(modules[name]).update(exports)
    return modules


class Future:
    def __init__(self):
        self.completed = False
        self.outcome = None
        self.callbacks = []

    def resolve(self, value):
        self.outcome, self.completed = value, True
        for callback in self.callbacks:
            callback(self)

    def done(self):
        return self.completed

    def result(self):
        return self.outcome

    def add_done_callback(self, callback):
        self.callbacks.append(callback)


class NavClient:
    def __init__(self):
        self.goals = []

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal):
        self.goals.append((goal, Future()))
        return self.goals[-1][1]


class NavigatorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sys.path.insert(0, str(WS / "src" / "argus"))
        with patch.dict(sys.modules, ros_imports()):
            cls.mission = importlib.import_module("argus.mission")

    def setUp(self):
        self.client = NavClient()
        self.nav = self.mission.Navigator(self.client)

    def accepted(self, number=-1):
        result, cancel = Future(), Future()
        self.client.goals[number][1].resolve(
            Obj(accepted=True, get_result_async=lambda: result, cancel_goal_async=lambda: cancel))
        return result, cancel

    def tick(self):
        return self.nav.tick("map", Obj(sec=1))

    def test_stop_cancels_late_accepted_goal(self):
        self.nav.set(self.mission.Waypoint(2., 3., math.pi))
        self.tick()
        self.nav.cancel()
        self.assertIsNone(self.tick())
        result, cancel = self.accepted()
        self.tick()
        self.assertTrue(cancel.callbacks)
        cancel.resolve(Obj(goals_canceling=[1]))
        result.resolve(Obj(status=5))
        self.assertIsNone(self.tick())
        self.assertEqual(len(self.client.goals), 1)

    def test_follow_retarget_only_replaces_goal_after_cancellation(self):
        self.nav.set(self.mission.Waypoint(1., 0.))
        self.tick()
        old, cancel = self.accepted()
        self.tick()
        self.nav.set(self.mission.Waypoint(3., 1.))
        self.tick()
        self.assertTrue(cancel.callbacks)
        self.assertEqual(len(self.client.goals), 1)
        old.resolve(Obj(status=5))
        self.assertIsNone(self.tick())
        self.tick()
        self.assertEqual(self.client.goals[1][0].pose.pose.position.x, 3.)
        second, _ = self.accepted()
        self.tick()
        second.resolve(Obj(status=4))
        self.assertIs(self.tick(), True)

    def test_scene_route_survives_alarm_and_resumes_current_point(self):
        mission = self.mission.Mission.__new__(self.mission.Mission)
        mission.scene_editor = True
        mission.state = "idle"
        mission.navigator = self.nav
        mission.publish_state = lambda: None
        mission.reply = lambda command, accepted, detail: accepted
        mission.command(Obj(data="sim.route [1, 0, 0, 2, 0, 0]"))
        self.assertEqual(mission.state, "replay")
        self.assertEqual([point.x for point in mission.replay], [1, 2])
        mission.index = 1
        mission.resume = "replay"
        mission.change("alarm")
        mission.watch = Obj(armed=False, max_gap=.7)
        mission.last_people_receive = time.monotonic()
        mission.zone_occupied = True
        mission.command(Obj(data="alarm.ack"))
        self.assertEqual(mission.state, "alarm")
        mission.zone_occupied = False
        mission.watch.armed = True
        self.assertTrue(mission.resume_scene_alarm())
        self.assertEqual((mission.state, mission.index), ("replay", 1))

    def test_editor_retries_same_checkpoint_until_entering_its_area(self):
        mission = self.mission.Mission.__new__(self.mission.Mission)
        mission.scene_editor, mission.state = True, "replay"
        mission.frame = "map"
        point = self.mission.Waypoint
        mission.replay = [point(2., 2.), point(0., 2.)]
        mission.index, mission.retry_after = 0, 0.
        nav = Obj(desired=None, error_code=105, tick=lambda *_: False)
        nav.set = lambda goal: setattr(nav, "desired", (1, goal))
        nav.cancel = lambda: setattr(nav, "desired", None)
        mission.navigator = nav
        mission.robot_pose = lambda: point(2., 0.)
        mission.publish_state = lambda: None
        mission.resume_scene_alarm = lambda: False
        mission.reply = lambda *_: None
        mission.get_clock = lambda: Obj(now=lambda: Obj(to_msg=lambda: Obj(sec=1)))
        mission.tick()
        self.assertIsNone(nav.desired)
        self.assertEqual(mission.index, 0)
        mission.retry_after = 0.
        nav.tick = lambda *_: None
        mission.tick()
        self.assertEqual(nav.desired[1], mission.replay[0])
        self.assertEqual(mission.index, 0)
        mission.robot_pose = lambda: point(2.49, 2., math.pi)
        nav.tick = lambda *_: None
        mission.tick()
        self.assertEqual(mission.index, 1)
        self.assertEqual(nav.desired[1], mission.replay[1])


if __name__ == "__main__":
    unittest.main()
