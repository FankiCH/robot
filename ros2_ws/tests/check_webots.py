"""Run a small Webots IO integration check using the local Python interpreter."""

import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

from test_core import PROJECT, WS


def main():
    home = Path(os.environ.get("WEBOTS_HOME", r"C:\Program Files\Webots"))
    exe = home / "msys64" / "mingw64" / "bin" / "webots.exe" if os.name == "nt" else home / "webots"
    if not exe.is_file():
        raise SystemExit(f"Set WEBOTS_HOME to the installed Webots directory: {exe}")
    with tempfile.TemporaryDirectory(prefix="argus_io_probe_", ignore_cleanup_errors=True) as temp:
        root = Path(temp)
        (root / "worlds").mkdir()
        shutil.copytree(PROJECT / "protos", root / "protos")
        controller = root / "controllers" / "ros_probe"
        controller.mkdir(parents=True)
        shutil.copyfile(WS / "tests" / "webots_probe.py", controller / "ros_probe.py")
        (controller / "runtime.ini").write_text(f'[python]\nCOMMAND = "{sys.executable}"\n', encoding="utf-8")
        world = (PROJECT / "worlds" / "lab_02_depth.wbt").read_text(encoding="utf-8")
        world = world.replace('DEF ARGUS PatrolRobot {',
                              'DEF ARGUS PatrolRobot {\n  controller "ros_probe"')
        world = world.replace('EXTERNPROTO "../protos/TestBox.proto"',
                              'EXTERNPROTO "../protos/TestBox.proto"\nEXTERNPROTO "../protos/PatrolPerson.proto"')
        world += '\nPatrolPerson { translation -2.0 0.8 0 }\n'
        path = root / "worlds" / "probe.wbt"
        path.write_text(world, encoding="utf-8")
        env = dict(os.environ, ARGUS_SOURCE=str(WS / "src" / "argus"))
        result = subprocess.run([str(exe), "--batch", "--fullscreen", "--mode=fast", "--stdout", "--stderr",
                                 str(path)], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                timeout=65)
        report = result.stdout.decode("utf-8", errors="replace")
        print(report, end="")
        if result.returncode or "ARGUS WEBOTS IO PASS" not in report:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
