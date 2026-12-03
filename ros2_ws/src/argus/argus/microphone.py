"""Optional offline Vosk microphone adapter."""

import json
import queue
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Microphone(Node):
    def __init__(self):
        super().__init__("argus_microphone")
        self.declare_parameter("model_path", "")
        self.declare_parameter("device", -1)
        self.declare_parameter("sample_rate", 16_000)
        self.output = self.create_publisher(String, "/argus/voice/transcript", 10)
        self.buffers = queue.Queue(maxsize=24)
        try:
            import sounddevice
            import vosk
        except ImportError as error:
            raise RuntimeError("Microphone mode requires the optional vosk and sounddevice packages") from error
        config = self.get_parameter("model_path").value
        path = Path(config).expanduser()
        if not config or not path.is_dir():
            raise ValueError("Set model_path to an installed Vosk speech model directory")
        rate = self.get_parameter("sample_rate").value
        device = self.get_parameter("device").value
        self.recognizer = vosk.KaldiRecognizer(vosk.Model(str(path)), rate)
        self.audio = sounddevice.RawInputStream(samplerate=rate, blocksize=int(rate * .12), dtype="int16",
                                                device=None if device < 0 else device, channels=1,
                                                callback=self.audio_callback)
        self.create_timer(.06, self.process_audio)
        self.audio.start()

    def audio_callback(self, data, _frames, _timestamp, _status):
        try:
            self.buffers.put_nowait(bytes(data))
        except queue.Full:
            pass

    def process_audio(self):
        for _ in range(6):
            try:
                data = self.buffers.get_nowait()
            except queue.Empty:
                return
            if self.recognizer.AcceptWaveform(data):
                text = json.loads(self.recognizer.Result()).get("text", "").strip()
                if text:
                    self.output.publish(String(data=text))


def main():
    rclpy.init()
    node = None
    try:
        node = Microphone()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.audio.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
