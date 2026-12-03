"""Hardware-neutral rules, geometry and route persistence."""

import json
import math
import re
import tempfile
from dataclasses import dataclass
from pathlib import Path

import numpy as np

EDITOR_CHECKPOINT_RADIUS = 0.50


COMMAND_PHRASES = {
    "patrol.start": ("начни патруль", "начни патрулировать", "начинай патрулировать", "патрулируй",
                     "start patrol", "patrol"),
    "stop": ("стоп", "остановись", "отмена", "stop", "halt"),
    "manual": ("ручной режим", "manual mode"),
    "alarm.ack": ("подтверди тревогу", "сбрось тревогу", "acknowledge alarm"),
    "route.start": ("запомни маршрут", "начни запись маршрута", "record route"),
    "route.save": ("сохрани маршрут", "закончи запись маршрута", "save route"),
    "route.replay": ("пройди записанный маршрут", "повтори маршрут", "replay route"),
    "follow.start": ("следуй за мной", "следуй за человеком", "follow me", "follow person"),
    "capture": ("снимок датчиков", "сохрани показания", "capture sensors"),
}


def voice_command(text, require_wake=True):
    words = re.findall(r"[\w]+", text.casefold().replace("ё", "е"))
    awakened = bool(words and words[0] in {"argus", "аргус"})
    if awakened:
        words = words[1:]
    phrase = " ".join(words)
    for command, alternatives in COMMAND_PHRASES.items():
        if phrase in alternatives and (awakened or command == "stop" or not require_wake):
            return command
    return None


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    yaw: float = 0.

    def distance(self, other):
        return math.hypot(other.x - self.x, other.y - self.y)


def angle_difference(a, b):
    return math.remainder(a - b, math.tau)


def yaw_of(q):
    return math.atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y * q.y + q.z * q.z))


def transform_points(points, transform):
    t, r = transform.translation, transform.rotation
    axis = np.array([r.x, r.y, r.z])
    twice_cross = 2. * np.cross(axis, points)
    return points + r.w * twice_cross + np.cross(axis, twice_cross) + np.array([t.x, t.y, t.z])


def decode_poses(flat):
    if len(flat) % 3 or not all(math.isfinite(v) for v in flat):
        raise ValueError("Route values must be finite x, y, yaw triples")
    return [Waypoint(*flat[i:i + 3]) for i in range(0, len(flat), 3)]


def load_route(path, frame):
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("frame") != frame or data.get("version") != 1:
        raise ValueError(f"Recorded route must use frame {frame!r} and version 1")
    return decode_poses([float(value) for pose in data["waypoints"] for value in pose])


def save_route(path, frame, route):
    path.parent.mkdir(parents=True, exist_ok=True)
    data = {"version": 1, "frame": frame, "waypoints": [[p.x, p.y, p.yaw] for p in route]}
    temp = None
    try:
        with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=path.parent, delete=False) as f:
            temp = Path(f.name)
            json.dump(data, f, indent=2, allow_nan=False)
        temp.replace(path)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def append_pose(route, pose, distance=0.28, angle=0.45):
    if not route or route[-1].distance(pose) >= distance or abs(angle_difference(pose.yaw, route[-1].yaw)) >= angle:
        route.append(pose)


def follow_goal(robot, person, standoff, deadband=0.15):
    distance = robot.distance(person)
    if distance <= standoff + deadband:
        return None
    yaw = math.atan2(person.y - robot.y, person.x - robot.x)
    return Waypoint(person.x - standoff * math.cos(yaw), person.y - standoff * math.sin(yaw), yaw)


def in_zone(x, y, zones):
    return any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in zones)


@dataclass
class AlarmWatch:
    required: int = 3
    max_gap: float = 0.7
    clear_time: float = 1.25
    last_seen: float = -math.inf
    count: int = 0
    armed: bool = True
    last_id: str = ""

    def observe(self, person_id, now):
        if person_id is None:
            self.count = 0
            if now - self.last_seen >= self.clear_time:
                self.armed = True
            return False
        if person_id != self.last_id or now - self.last_seen > self.max_gap:
            self.count = 0
        self.last_seen = now
        self.last_id = person_id
        self.count += 1
        if self.armed and self.count >= self.required:
            self.armed = False
            return True
        return False


def depth_array(msg):
    encodings = {"32FC1": ("f4", 1.), "16UC1": ("u2", 0.001)}
    dtype, scale = encodings[msg.encoding]
    dtype = np.dtype((">" if msg.is_bigendian else "<") + dtype)
    if msg.step < msg.width * dtype.itemsize:
        raise ValueError("Depth image row is shorter than its declared width")
    view = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=bytes(msg.data),
                      strides=(msg.step, dtype.itemsize))
    return view.astype(np.float32) * scale


def project_depth(image, k, stride=1):
    fx, fy = float(k[0]), float(k[4])
    if fx <= 0 or fy <= 0:
        raise ValueError("Depth camera has invalid focal lengths")
    z = image[::stride, ::stride]
    row, col = np.nonzero(np.isfinite(z) & (z > 0.04))
    z = z[row, col]
    return np.column_stack(((col * stride - k[2]) * z / fx, (row * stride - k[5]) * z / fy, z))


def scan_points(scan):
    return scan_samples(scan)[1]


def webots_scan_without_seam_artifacts(ranges):
    """Reject isolated near returns at the four joins of Argus's 720-ray scan."""
    filtered = list(ranges)
    if len(filtered) != 720:
        return filtered
    for beam in (90, 270, 450, 630):
        distance = filtered[beam]
        left, right = filtered[beam - 1], filtered[beam + 1]
        if (0.10 <= distance < 0.32 and math.isfinite(left) and math.isfinite(right)
                and min(left, right) >= distance + 0.35):
            filtered[beam] = math.nan
    return filtered


def scan_samples(scan):
    ranges = np.asarray(scan.ranges, dtype=np.float32)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    r, a = ranges[valid], angles[valid]
    return np.flatnonzero(valid), np.column_stack((r * np.cos(a), r * np.sin(a), np.zeros_like(r)))


def hazard(points, linear, angular, half_length, half_width):
    return blocking_point_index(points, linear, angular, half_length, half_width) is not None


def safe_nav_turn(points, linear, angular, half_length, half_width):
    """Try a slower arc, then a short-horizon turn within the stationary footprint."""
    for scale in (.75, .50, .25):
        if linear * scale >= .045 and all(
            not hazard(cloud, linear * scale, angular * scale, half_length, half_width)
            for cloud in points
        ):
            return linear * scale, angular * scale
    rotation = math.copysign(min(abs(angular), .45), angular)
    if all(not hazard(cloud, 0., rotation, half_length, half_width) for cloud in points):
        return 0., rotation
    return 0., 0.


def blocking_point_index(points, linear, angular, half_length, half_width):
    if not len(points):
        return None
    x, y = points[:, 0], points[:, 1]
    if abs(linear) < 0.045:
        # Check the padded footprint along the commanded arc, including slow creep.
        length, width = half_length + 0.015, half_width + 0.015
        horizon, intervals = 0.30, 8
        corner_speed = abs(linear) + abs(angular) * math.hypot(length, width)
        # Cover the maximum footprint displacement to the nearest sampled pose.
        between_samples = corner_speed * horizon / (2 * intervals)
        for elapsed in np.linspace(0., horizon, intervals + 1):
            turn = angular * elapsed
            distance = linear * elapsed * np.sinc(turn / math.tau)
            dx = x - distance * math.cos(turn / 2)
            dy = y - distance * math.sin(turn / 2)
            cos_turn, sin_turn = math.cos(turn), math.sin(turn)
            lx = cos_turn * dx + sin_turn * dy
            ly = -sin_turn * dx + cos_turn * dy
            hits = np.flatnonzero((np.abs(lx) <= length + between_samples) &
                                  (np.abs(ly) <= width + between_samples))
            if hits.size:
                return int(hits[0])
        return None
    reach = 0.13 + abs(linear) * 0.38 + linear * linear / 2.8
    signed_x = math.copysign(1., linear) * x
    straight = (signed_x > 0.08) & (signed_x < half_length + reach) & (np.abs(y) < half_width + 0.055)
    turn = angular * 0.30
    dx, dy = x - linear * 0.30, y - linear * angular * 0.045
    lx = math.cos(turn) * dx + math.sin(turn) * dy
    ly = -math.sin(turn) * dx + math.cos(turn) * dy
    swept = (np.abs(lx) < half_length + 0.025) & (np.abs(ly) < half_width + 0.035)
    hits = np.flatnonzero(straight | swept)
    return int(hits[0]) if hits.size else None


@dataclass
class WheelOdometry:
    radius: float
    track: float
    last: tuple | None = None
    pose: Waypoint = Waypoint(0., 0.)

    def update(self, left, right, measured_yaw=None):
        previous = self.last
        self.last = (left, right)
        if previous is None:
            return 0., 0.
        dl, dr = (left - previous[0]) * self.radius, (right - previous[1]) * self.radius
        distance = (dl + dr) / 2.
        dyaw = (dr - dl) / self.track if measured_yaw is None else angle_difference(measured_yaw, self.pose.yaw)
        heading = self.pose.yaw + dyaw / 2.
        self.pose = Waypoint(self.pose.x + distance * math.cos(heading),
                             self.pose.y + distance * math.sin(heading),
                             math.remainder(self.pose.yaw + dyaw, math.tau))
        return distance, dyaw
