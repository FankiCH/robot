"""Stage ROS-specific worlds without changing the standalone Webots scenes."""

import re
import shutil
import xml.etree.ElementTree as ET

import numpy as np


SCENES = {"patrol": "warehouse_patrol.wbt", "lidar": "lab_01_lidar.wbt", "depth": "lab_02_depth.wbt"}
TEST_BOX = re.compile(r"(?m)^(?:DEF \w+ )?TestBox \{[^{}]*\n\}")


def box_vector(box, field):
    match = re.search(rf"(?m)^  {field} ([^\n]+)", box)
    return tuple(map(float, match[1].split()))


def editor_world(text, temporary, lidar_height):
    def narrow_rack(match):
        box = match[0]
        name = re.search(r'name "rack (?:cargo |shelf |post )?([12])\.([123])(?: |")', box)
        if name is None:
            return box
        row, column = (int(value) - 1 for value in name.groups())
        center_x, center_y = (column - 1) * 2.9, (row * 2 - 1) * 1.65
        x, y, z = box_vector(box, "translation")
        sx, sy, sz = box_vector(box, "size")
        box = re.sub(r"(?m)^  translation .+", f"  translation {center_x + .73 * (x-center_x):g} "
                     f"{center_y + .80 * (y-center_y):g} {z:g}", box)
        return re.sub(r"(?m)^  size .+", f"  size {sx * .73:g} {sy * .80:g} {sz:g}", box)

    text = re.sub(r"(?m)^DEF (?:AISLE_BLOCK|INTRUDER) (?:TestBox|PatrolPerson) \{[^{}]*\n\}\n", "", text)
    text = text.replace('EXTERNPROTO "../protos/TestBox.proto"', 'IMPORTABLE EXTERNPROTO "../protos/TestBox.proto"')
    text = text.replace('EXTERNPROTO "../protos/PatrolPerson.proto"',
                        'IMPORTABLE EXTERNPROTO "../protos/PatrolPerson.proto"')
    text = TEST_BOX.sub(narrow_rack, text)
    text = text.replace("Click the 3D view. A: patrol, M: manual, arrows: drive, Space: stop.",
                        "Click floor: route point. Enter: drive. N: clear route. Space: stop.")
    text = text.replace("I: intruder, B: block aisle, C: clear alarm, T: sensor dump, V: record.",
                        "Z: person. X: box. Select and Delete: remove. C: resume after alarm.")
    text += "\nDEF ARGUS_ROUTE_LINES Group { children [ ] }\n"

    # Rasterize the static scene at the lidar plane in Webots world coordinates.
    resolution, width, height = .05, 328, 240
    xs = -8.2 + (np.arange(width) + .5) * resolution
    ys = -6.0 + (np.arange(height)[::-1] + .5) * resolution
    grid = np.where((np.abs(xs)[None, :] < 8.) & (np.abs(ys)[:, None] < 5.8), 254, 205).astype("uint8")
    for match in TEST_BOX.finditer(text):
        x, y, z = box_vector(match[0], "translation")
        sx, sy, sz = box_vector(match[0], "size")
        if z - sz / 2 <= lidar_height <= z + sz / 2:
            columns = np.abs(xs - x) <= (sx + resolution) / 2
            rows = np.abs(ys - y) <= (sy + resolution) / 2
            grid[np.ix_(rows, columns)] = 0
    (temporary / "editor.pgm").write_bytes(f"P5\n{width} {height}\n255\n".encode() + grid.tobytes())
    (temporary / "editor.yaml").write_text(
        "image: editor.pgm\nmode: trinary\nresolution: 0.05\norigin: [-8.2, -6.0, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n", encoding="utf-8")
    return text


def stage_simulation(project, temporary, scene, demo, editor=False):
    worlds = temporary / "worlds"
    worlds.mkdir()
    shutil.copytree(project / "protos", temporary / "protos")
    filename = SCENES[scene]
    original = project / "worlds" / filename
    text = original.read_text(encoding="utf-8")
    marker = "DEF ARGUS PatrolRobot {"
    if text.count(marker) != 1:
        raise ValueError(f"Expected a unique Argus model in {original}")
    text = text.replace(marker, marker + '\n  controller "<extern>"')
    text = text.replace('controller "warehouse_patrol"\n  controllerArgs [ "operator" ]',
                        'controller "<none>"')
    document = ET.parse(project / "urdf" / "argus.urdf")
    if editor:
        lidar = document.find(".//joint/child[@link='lidar_link']/../origin")
        text = editor_world(text, temporary, float(lidar.get("xyz").split()[2]))
        robot_proto = temporary / "protos" / "PatrolRobot.proto"
        model = robot_proto.read_text(encoding="utf-8")
        robot_proto.write_text(model.replace(
            'Display { name "sensor_panel" width 416 height 230 }',
            'Display { name "sensor_panel" width 416 height 230 }\n'
            '      Display { name "patrol_minimap" width 320 height 252 }'), encoding="utf-8")
    path = worlds / filename
    path.write_text(text, encoding="utf-8")
    view = original.with_name(f".{original.stem}.wbproj")
    if view.exists():
        if editor:
            (worlds / view.name).write_text(
                view.read_text(encoding="utf-8") +
                "\nrenderingDevicePerspectives: Argus:patrol_minimap;1;0.85;0.75;0.64\n", encoding="utf-8")
        else:
            shutil.copyfile(view, worlds / view.name)

    model = (project / "protos" / "PatrolRobot.proto").read_text(encoding="utf-8")
    camera_height = re.search(r"field SFFloat cameraHeight ([\d.]+)", model).group(1)
    for joint in document.findall("joint"):
        if joint.attrib["name"].startswith("rgb_"):
            origin = joint.find("origin")
            x, y, _ = origin.attrib["xyz"].split()
            origin.set("xyz", f"{x} {y} {camera_height}")
    webots = ET.SubElement(document.getroot(), "webots")
    # These four streams have explicit timing, frames and encodings in the Argus plugin.
    for name in ("lidar_2d", "tof_front", "tof_rear", *(f"rgb_{side}" for side in ("front", "left", "rear", "right")), "status_beacon", "alarm_radio"):
        device = ET.SubElement(webots, "device", reference=name)
        ET.SubElement(ET.SubElement(device, "ros"), "enabled").text = "false"
    plugin = ET.SubElement(webots, "plugin", type="argus.webots_driver.ArgusDriver")
    for name, value in (("camera_height", camera_height), ("scene", scene), ("demo", str(demo).lower()),
                        ("editor", str(editor).lower()), ("sound", str(project / "assets" / "alert.wav"))):
        ET.SubElement(plugin, name).text = value
    urdf = temporary / "driver.urdf"
    document.write(urdf, encoding="utf-8")
    return path, urdf
