"""Terminal teleoperation through the same ROS velocity safety gate."""

import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String


def main():
    if not sys.stdin.isatty():
        raise SystemExit("Run argus teleop in an interactive Linux terminal")
    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    rclpy.init()
    node = rclpy.create_node("argus_teleop")
    drive = node.create_publisher(Twist, "/cmd_vel_manual", 10)
    command = node.create_publisher(String, "/argus/command", 10)
    keys = {"w": (.36, 0.), "s": (-.23, 0.), "a": (0., .9), "d": (0., -.9)}
    actions = {"m": "manual", " ": "stop", "p": "patrol.start", "r": "route.start", "f": "route.save",
               "e": "route.replay", "c": "alarm.ack", "t": "capture"}
    expires = 0.
    demanded = (0., 0.)
    driving = False
    print("M manual | WASD move | Space stop | P patrol | R teach | F save | E replay | C ACK | T export | Q quit")
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            if select.select([sys.stdin], [], [], .04)[0]:
                key = sys.stdin.read(1).lower()
                if key == "q":
                    break
                if key in keys:
                    demanded, expires = keys[key], time.monotonic() + .24
                elif key in actions:
                    demanded, expires = (0., 0.), 0.
                    command.publish(String(data=actions[key]))
            active = time.monotonic() < expires
            if active:
                msg = Twist()
                msg.linear.x, msg.angular.z = demanded
                drive.publish(msg)
            elif driving:
                drive.publish(Twist())
            driving = active
            rclpy.spin_once(node, timeout_sec=0.)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, settings)
        if rclpy.ok():
            drive.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
