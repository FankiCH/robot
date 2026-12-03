"""Render the complete ROS map in a Webots Display overlay."""

import cv2
import numpy as np

from .core import EDITOR_CHECKPOINT_RADIUS


class Minimap:
    def __init__(self, display):
        self.display = display
        self.width = display.getWidth()
        self.height = display.getHeight()
        self.map_height = self.height - 20
        self.static = self.costmap = None
        self.plan = ()
        self.robot = None

    def set_map(self, msg):
        self.static = self.grid(msg)

    def set_costmap(self, msg, now):
        layout, cells = self.grid(msg)
        if self.costmap is None or layout != self.costmap[0] or cells.shape != self.costmap[1].shape:
            self.costmap = layout, np.full(cells.shape, -np.inf)
        seen = self.costmap[1]
        seen[seen > now] = -np.inf
        seen[cells == 100] = now

    @staticmethod
    def grid(msg):
        info = msg.info
        origin = info.origin.position
        cells = np.asarray(msg.data, dtype=np.int8).reshape((info.height, info.width))
        return (origin.x, origin.y, info.resolution), cells

    def set_plan(self, msg):
        self.plan = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def set_pose(self, msg):
        point = msg.pose.pose.position
        self.robot = point.x, point.y

    def render(self, route, now, driving):
        image = np.full((self.height, self.width, 3), (10, 19, 26), dtype=np.uint8)
        if self.static is not None:
            geometry, cells = self.static
            x0, y0, resolution = geometry
            rows, columns = cells.shape
            scale = min(self.width / columns, self.map_height / rows)
            width, height = round(columns * scale), round(rows * scale)
            left, top = (self.width - width) // 2, (self.map_height - height) // 2
            colors = np.full((*cells.shape, 3), (21, 33, 43), dtype=np.uint8)
            colors[cells < 0] = (10, 19, 26)
            colors[cells >= 65] = (51, 125, 221)
            if self.costmap is not None:
                layout, seen = self.costmap
                if layout == geometry and seen.shape == cells.shape:
                    colors[(now - seen < 1.0) & (cells < 65)] = (145, 153, 165)
            image[top:top + height, left:left + width] = cv2.resize(
                np.flipud(colors), (width, height), interpolation=cv2.INTER_NEAREST)

            def pixel(point):
                x, y = point
                return (round(left + (x - x0) * width / (columns * resolution)),
                        round(top + height - (y - y0) * height / (rows * resolution)))

            for points, color in ((route, (85, 235, 113)),
                                  (self.plan if driving else (), (255, 155, 44))):
                for start, end in zip(points, points[1:]):
                    cv2.line(image, pixel(start), pixel(end), color, 2, cv2.LINE_AA)
            for point in route[1:]:
                radius = max(3, round(EDITOR_CHECKPOINT_RADIUS * scale / resolution))
                cv2.circle(image, pixel(point), radius, (85, 235, 113), 1, cv2.LINE_AA)
            if self.robot is not None:
                cv2.circle(image, pixel(self.robot), 4, (243, 248, 249), -1, cv2.LINE_AA)
        else:
            cv2.putText(image, "Waiting for map", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, .5, (210, 221, 225), 1)
        for label, x, color in (("Walls", 8, (51, 125, 221)), ("Obstacles", 65, (145, 153, 165)),
                                ("Checkpoints", 147, (85, 235, 113)), ("Nav2 plan", 251, (255, 155, 44))):
            cv2.putText(image, label, (x, self.height - 6), cv2.FONT_HERSHEY_SIMPLEX, .42, color, 1, cv2.LINE_AA)
        return image

    def draw(self, route, now, driving):
        image = self.render(route, now, driving)
        handle = self.display.imageNew(image.tobytes(), self.display.RGB, self.width, self.height)
        self.display.imagePaste(handle, 0, 0, False)
        self.display.imageDelete(handle)
