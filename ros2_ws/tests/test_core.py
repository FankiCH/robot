import math
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import numpy as np

WS = Path(__file__).resolve().parents[1]
PROJECT = WS.parent
sys.path.insert(0, str(WS / "src" / "argus"))

from argus.core import (AlarmWatch, Waypoint, WheelOdometry, append_pose, decode_poses, depth_array,
                        follow_goal, hazard, in_zone, load_route, project_depth, save_route,
                        safe_nav_turn, scan_points, transform_points, voice_command,
                        webots_scan_without_seam_artifacts)
from argus.sim_assets import SCENES, stage_simulation
from argus.scene_editor import route_segment, route_values
from argus.minimap import Minimap


class CoreTests(unittest.TestCase):
    def test_voice_requires_wake_word_and_exact_command(self):
        self.assertEqual(voice_command("Аргус, начни патрулировать!"), "patrol.start")
        self.assertEqual(voice_command("АРГУС, запомни маршрут."), "route.start")
        self.assertEqual(voice_command("Аргус, следуй за человеком"), "follow.start")
        self.assertEqual(voice_command("Стоп!"), "stop")
        self.assertIsNone(voice_command("Начни патрулировать"))
        self.assertIsNone(voice_command("Аргус, не начинай патрулировать"))

    def test_follow_standoff(self):
        self.assertIsNone(follow_goal(Waypoint(0, 0), Waypoint(0, 1), 1.15))
        goal = follow_goal(Waypoint(0, 0), Waypoint(0, 3), 1.15)
        self.assertAlmostEqual(goal.y, 1.85)
        self.assertAlmostEqual(goal.yaw, math.pi / 2)

    def test_route_round_trip_and_frame(self):
        route = []
        append_pose(route, Waypoint(0, 0))
        append_pose(route, Waypoint(.06, 0))
        append_pose(route, Waypoint(.40, 0))
        append_pose(route, Waypoint(.40, 0, .80))
        self.assertEqual(len(route), 3)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "route.json"
            save_route(path, "map", route)
            self.assertEqual(load_route(path, "map"), route)
            with self.assertRaises(ValueError):
                load_route(path, "odom")
            save_route(path, "map", route[:2])
            self.assertEqual(load_route(path, "map"), route[:2])
        with self.assertRaises(ValueError):
            decode_poses([math.nan, 0, 0])

    def test_alarm_confirmation_and_rearm(self):
        watch = AlarmWatch()
        self.assertFalse(watch.observe("a", 0.0))
        self.assertFalse(watch.observe("a", .1))
        self.assertFalse(watch.observe("b", .2))
        self.assertFalse(watch.observe("b", .3))
        self.assertTrue(watch.observe("b", .4))
        self.assertFalse(watch.observe("b", .5))
        self.assertFalse(watch.observe(None, 2.0))
        self.assertFalse(watch.observe("a", 2.1))
        self.assertFalse(watch.observe("a", 2.2))
        self.assertTrue(watch.observe("a", 2.3))
        self.assertTrue(in_zone(5.6, -2.3, [[4.45, -2.37, 6.80, 2.4]]))
        self.assertFalse(in_zone(4.1, -2.3, [[4.45, -2.37, 6.80, 2.4]]))

    def test_16bit_padded_and_big_endian_depth(self):
        raw = np.array([[1000, 2000, 0], [3000, 4000, 0]], dtype=">u2").tobytes()
        msg = SimpleNamespace(width=2, height=2, step=6, is_bigendian=1, encoding="16UC1", data=raw)
        depth = depth_array(msg)
        np.testing.assert_allclose(depth, [[1., 2.], [3., 4.]])
        points = project_depth(depth, [2, 0, 0, 0, 2, 0, 0, 0, 1])
        np.testing.assert_allclose(points[3], [2., 2., 4.])

    def test_scan_transform_and_motion_guard(self):
        scan = SimpleNamespace(ranges=[1, math.inf, 2], angle_min=-math.pi / 2, angle_increment=math.pi / 2,
                               range_min=.1, range_max=12.)
        np.testing.assert_allclose(scan_points(scan), [[0, -1, 0], [0, 2, 0]], atol=1e-7)
        t = SimpleNamespace(translation=SimpleNamespace(x=1., y=2., z=0.),
                            rotation=SimpleNamespace(x=0., y=0., z=math.sqrt(.5), w=math.sqrt(.5)))
        np.testing.assert_allclose(transform_points(np.array([[1., 0., 0.]]), t), [[1., 3., 0.]], atol=1e-7)
        self.assertTrue(hazard(np.array([[.53, .1, .06]]), .28, 0., .32, .265))
        self.assertFalse(hazard(np.array([[.53, .1, .06]]), -.23, 0., .32, .265))
        self.assertTrue(hazard(np.array([[-.49, .1, .06]]), -.23, 0., .32, .265))
        self.assertTrue(hazard(np.array([[-.29, .28, .06]]), 0., .5, .32, .265))

    def test_slow_turn_checks_commanded_footprint(self):
        ahead = np.array([[.39, 0., .36]])
        self.assertFalse(hazard(ahead, 0., -.048, .32, .265))
        self.assertTrue(hazard(ahead, .20, 0., .32, .265))
        self.assertTrue(hazard(np.array([[.33, 0., .36]]), 0., -.048, .32, .265))

        corner = np.array([[.30, -.31, .36]])
        self.assertTrue(hazard(corner, 0., -.5, .32, .265))
        self.assertFalse(hazard(corner, 0., .5, .32, .265))

        self.assertTrue(hazard(np.array([[.344, 0., .36]]), .04, 0., .32, .265))

    def test_nav_turn_slows_only_if_every_sensor_allows_it(self):
        scan = np.array([[.718, -.316, .363]])
        self.assertTrue(hazard(scan, .50, .909, .32, .265))
        self.assertEqual(safe_nav_turn([scan], .50, .909, .32, .265), (.375, .909 * .75))
        obstacle_ahead = np.array([[.35, 0., .1]])
        self.assertEqual(safe_nav_turn([scan, obstacle_ahead], .50, .909, .32, .265), (0., .45))
        depth = np.array([[.33, 0., .1]])
        self.assertEqual(safe_nav_turn([scan, depth], .50, .909, .32, .265), (0., 0.))

    def test_webots_filters_only_isolated_near_returns_at_sector_joins(self):
        raw = [2.] * 720
        raw[90], raw[630] = .261, .149
        raw[629], raw[631] = 1.492, 4.252
        raw[180] = .16
        raw[269:272] = [.18, .18, .19]
        filtered = webots_scan_without_seam_artifacts(raw)
        self.assertTrue(math.isnan(filtered[90]))
        self.assertTrue(math.isnan(filtered[630]))
        self.assertEqual(raw[630], .149)
        self.assertEqual(filtered[180], .16)
        self.assertEqual(filtered[269:272], [.18, .18, .19])
        self.assertEqual(filtered[629], 1.492)

    def test_odometry_wraps_imu_angle(self):
        odom = WheelOdometry(.1, .464, pose=Waypoint(1., 0., 3.13))
        odom.update(0., 0., 3.13)
        distance, rotation = odom.update(1., 1., -3.13)
        self.assertAlmostEqual(distance, .1)
        self.assertLess(abs(rotation), .03)
        self.assertAlmostEqual(odom.pose.x, .9, places=3)

    def test_all_worlds_stage_with_drivers_and_existing_props(self):
        package = WS / "src" / "argus"
        with tempfile.TemporaryDirectory() as root:
            installed = Path(root)
            for name in ("worlds", "protos", "assets"):
                (installed / name).mkdir()
                for original in (PROJECT / name).glob("*"):
                    if original.is_file():
                        (installed / name / original.name).write_bytes(original.read_bytes())
            (installed / "urdf").mkdir()
            (installed / "urdf" / "argus.urdf").write_bytes((package / "urdf" / "argus.urdf").read_bytes())
            for scene in SCENES:
                with tempfile.TemporaryDirectory() as tmp:
                    scene_path, driver_urdf = stage_simulation(installed, Path(tmp), scene, True)
                    text = scene_path.read_text(encoding="utf-8")
                    self.assertEqual(text.count('controller "<extern>"'), 1)
                    self.assertNotIn('controller "warehouse_patrol"', text)
                    self.assertTrue((scene_path.parent / "../protos/PatrolRobot.proto").is_file())
                    data = ET.parse(driver_urdf).getroot()
                    self.assertEqual(data.findtext("webots/plugin/scene"), scene)
                    self.assertEqual(data.find("webots/plugin").get("type"), "argus.webots_driver.ArgusDriver")
            with tempfile.TemporaryDirectory() as tmp:
                stage = Path(tmp)
                scene_path, driver_urdf = stage_simulation(installed, stage, "patrol", False, editor=True)
                text = scene_path.read_text(encoding="utf-8")
                self.assertNotIn("DEF AISLE_BLOCK", text)
                self.assertNotIn("DEF INTRUDER", text)
                self.assertIn('IMPORTABLE EXTERNPROTO "../protos/PatrolPerson.proto"', text)
                self.assertIn("size 1.5768 0.688 0.29", text)
                self.assertIn("patrol_minimap", (stage / "protos" / "PatrolRobot.proto").read_text())
                self.assertIn("Argus:patrol_minimap;1", (scene_path.parent / f".{scene_path.stem}.wbproj").read_text())
                self.assertEqual(ET.parse(driver_urdf).getroot().findtext("webots/plugin/editor"), "true")
                pixels = (stage / "editor.pgm").read_bytes().split(b"\n", 3)[-1]
                grid = np.frombuffer(pixels, dtype=np.uint8).reshape((240, 328))
                self.assertEqual(grid[152, 106], 0)  # rack center
                self.assertEqual(grid[152, 135], 254)  # aisle between racks

    def test_editor_route_is_ordered_and_drawn_without_collision_objects(self):
        points = [(1., 0.), (1., 2.)]
        self.assertEqual(route_values((0., 0.), points), [1., 0., 0., 1., 2., math.pi / 2])
        first = route_segment((0., 0.), points[0])
        second = route_segment(*points)
        self.assertIn("size 1 0.045 0.012", first)
        self.assertIn("size 2 0.045 0.012", second)
        self.assertNotIn("boundingObject", first + second)

    def test_minimap_draws_whole_grid_and_keeps_active_plan(self):
        display = SimpleNamespace(getWidth=lambda: 320, getHeight=lambda: 252)
        minimap = Minimap(display)
        cells = np.zeros((4, 8), dtype=np.int8)
        cells[0, 0] = cells[-1, -1] = 100
        minimap.static = (0., 0., 1.), cells
        minimap.plan = [(0., 2.), (8., 2.)]
        route = [(0., 1.), (8., 1.)]
        image = minimap.render(route, 10.1, True)
        self.assertEqual(image[45, 315].tolist(), [51, 125, 221])
        self.assertEqual(image[185, 5].tolist(), [51, 125, 221])
        self.assertEqual(image[156, 100].tolist(), [85, 235, 113])
        self.assertEqual(image[116, 100].tolist(), [255, 155, 44])
        self.assertEqual(minimap.render(route, 12., True)[116, 100].tolist(), [255, 155, 44])
        self.assertEqual(minimap.render(route, 12., False)[116, 100].tolist(), [21, 33, 43])
        info = SimpleNamespace(width=8, height=4, resolution=1.,
                               origin=SimpleNamespace(position=SimpleNamespace(x=0., y=0.)))
        costs = np.zeros_like(cells)
        costs[2, 4] = 100
        minimap.set_costmap(SimpleNamespace(info=info, data=costs.ravel()), 12.)
        minimap.set_costmap(SimpleNamespace(info=info, data=np.zeros(32)), 12.2)
        self.assertEqual(minimap.render([], 12.3, False)[96, 180].tolist(), [145, 153, 165])
        self.assertEqual(minimap.render([], 13.1, False)[96, 180].tolist(), [21, 33, 43])
        self.assertEqual(minimap.render([], 13.1, False)[45, 315].tolist(), [51, 125, 221])


if __name__ == "__main__":
    unittest.main()
