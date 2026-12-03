"""Mouse and keyboard tools for the Webots patrol test scene."""

import json
import math

from .core import EDITOR_CHECKPOINT_RADIUS


# Webots forwards the low bits of Qt Return, keypad Enter, Backspace and Delete.
ENTER_KEYS = {4, 5, 10, 13}
BACKSPACE_KEYS = {3, 8}
DELETE_KEYS = {7, 127}


def route_values(start, points):
    flat = []
    previous = start
    for x, y in points:
        flat.extend((x, y, math.atan2(y - previous[1], x - previous[0])))
        previous = x, y
    return flat


def route_segment(start, end):
    x, y = end
    dx, dy = x - start[0], y - start[1]
    green = "PBRAppearance { baseColor 0.05 0.95 0.23 emissiveColor 0.03 0.55 0.12 roughness 1 metalness 0 }"
    circle = " ".join(
        f"{EDITOR_CHECKPOINT_RADIUS * math.cos(angle):g} {EDITOR_CHECKPOINT_RADIUS * math.sin(angle):g} 0"
        for angle in (index * math.tau / 32 for index in range(32))
    )
    indices = " ".join(str(index) for index in range(32))
    return ("Group { children [ "
            f"Pose {{ translation {(start[0]+x)/2:g} {(start[1]+y)/2:g} 0.012 "
            f"rotation 0 0 1 {math.atan2(dy, dx):g} children [ "
            f"Shape {{ appearance {green} "
            f"geometry Box {{ size {math.hypot(dx, dy):g} 0.045 0.012 }} }} ] }} "
            f"Pose {{ translation {x:g} {y:g} 0.015 children [ "
            "Shape { appearance Appearance { material Material { "
            "diffuseColor 0.05 0.95 0.23 emissiveColor 0.05 0.95 0.23 } } geometry IndexedLineSet { "
            f"coord Coordinate {{ point [ {circle} ] }} coordIndex [ {indices} 0 -1 ] }} }} ] }} ] }}")


class SceneEditor:
    def __init__(self, robot, step_ms, start_route):
        self.robot = robot
        self.start_route = start_route
        self.children = robot.getRoot().getField("children")
        self.route_lines = robot.getFromDef("ARGUS_ROUTE_LINES").getField("children")
        self.mouse = robot.getMouse()
        self.mouse.enable(step_ms * 2)
        self.mouse.enable3dPosition()
        self.points = []
        self.origin = None
        self.left = False
        self.object_number = 0
        self.last_status = None
        self.robot.setLabel(20, "Click floor: route  |  Enter: drive  |  Backspace: undo  |  N: clear",
                            .02, .02, .03, 0x72EF8B)
        self.robot.setLabel(21, "Z: person  |  X: box  |  Select + Delete: remove  |  C: resume",
                            .02, .06, .03, 0xFFFFFF)

    def status(self, text):
        if text == self.last_status:
            return
        self.last_status = text
        self.robot.setLabel(22, text, .02, .10, .03, 0xFFFFFF)

    def robot_xy(self):
        return tuple(self.robot.getSelf().getPosition()[:2])

    def spawn(self, point, person):
        if math.dist(point, self.robot_xy()) < .70:
            self.status("Spawn on clear floor away from Argus")
            return
        self.object_number += 1
        number = self.object_number
        x, y = point
        if person:
            node = f'PatrolPerson {{ name "Test person {number}" translation {x:g} {y:g} 0 }}'
        else:
            node = (f'TestBox {{ name "Test box {number}" translation {x:g} {y:g} 0.35 '
                    'size 0.65 0.65 0.70 color 0.83 0.34 0.16 }')
        self.children.importMFNodeFromString(-1, f"DEF ARGUS_TEST_PROP_{number} {node}")
        self.status("Test person added" if person else "Test box added")

    def step(self, pressed, mode):
        mouse = self.mouse.getState()
        clicked = mouse.left and not self.left
        self.left = mouse.left
        on_floor = (-7.6 < mouse.x < 7.6 and -5.4 < mouse.y < 5.4 and -.02 < mouse.z < .09)
        point = mouse.x, mouse.y
        if pressed & DELETE_KEYS:
            node = self.robot.getSelected()
            if node is not None and node.getDef().startswith("ARGUS_TEST_PROP_"):
                node.remove()
                self.status("Test object removed")
        if pressed & {ord("Z"), ord("X")}:
            if on_floor:
                self.spawn(point, ord("Z") in pressed)
            else:
                self.status("Point at clear floor to spawn")
        if mode not in {"idle", "manual"}:
            return
        if ord("N") in pressed:
            for index in reversed(range(len(self.points))):
                self.route_lines.removeMF(index)
            self.points.clear()
            self.origin = None
            self.status("Route cleared")
        elif pressed & BACKSPACE_KEYS and self.points:
            self.route_lines.removeMF(len(self.points) - 1)
            self.points.pop()
            if not self.points:
                self.origin = None
            self.status(f"Route points: {len(self.points)}")
        elif clicked and on_floor and len(self.points) < 128:
            previous = self.points[-1] if self.points else self.robot_xy()
            if math.dist(point, previous) >= .05:
                if not self.points:
                    self.origin = previous
                self.route_lines.importMFNodeFromString(-1, route_segment(previous, point))
                self.points.append(point)
                self.status(f"Route points: {len(self.points)}")
        if pressed & ENTER_KEYS:
            if self.points:
                self.start_route("sim.route " + json.dumps(route_values(self.robot_xy(), self.points)))
            else:
                self.status("Click the floor to add route points first")
