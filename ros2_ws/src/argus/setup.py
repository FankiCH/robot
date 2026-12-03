from glob import glob

from setuptools import setup

setup(
    name="argus",
    version="0.1.0",
    packages=["argus"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/argus"]),
        ("share/argus", ["package.xml"]),
        ("share/argus/launch", glob("launch/*.launch.py")),
        ("share/argus/config", glob("config/*.yaml") + glob("config/*.rviz") + glob("config/*.xml")),
        ("share/argus/maps", glob("maps/*")),
        ("share/argus/urdf", glob("urdf/*.urdf")),
        ("share/argus/worlds", glob("../../../worlds/*.wbt") + glob("../../../worlds/.*.wbproj")),
        ("share/argus/protos", glob("../../../protos/*.proto")),
        ("share/argus/assets", ["../../../assets/alert.wav"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    entry_points={"console_scripts": [
        "mission = argus.mission:main",
        "safety = argus.safety:main",
        "evidence = argus.evidence:main",
        "voice = argus.voice:main",
        "microphone = argus.microphone:main",
        "teleop = argus.teleop:main",
    ]},
)
