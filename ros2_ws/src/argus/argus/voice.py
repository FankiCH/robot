"""Translate a finalized speech transcript into an exact Argus command."""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .core import voice_command


class Voice(Node):
    def __init__(self):
        super().__init__("argus_voice")
        self.declare_parameter("require_wake_word", True)
        self.commands = self.create_publisher(String, "/argus/command", 10)
        self.create_subscription(String, "/argus/voice/transcript", self.transcript, 10)

    def transcript(self, msg):
        command = voice_command(msg.data, self.get_parameter("require_wake_word").value)
        if command is not None:
            self.commands.publish(String(data=command))


def main():
    rclpy.init()
    node = Voice()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
