"""Generate a mock-only AUBO i10 robot description."""

import math
import os
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


MOCK_PLUGIN = "mock_components/GenericSystem"
VENDOR_PLUGIN = "aubo_driver/AuboHardwareInterface"

JOINTS = (
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
)


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def verify_isolation():
    require(
        set(os.listdir("/sys/class/net")) == {"lo"},
        "Network isolation required: loopback only",
    )
    require(
        os.environ.get("ROS_LOCALHOST_ONLY") == "1",
        "ROS_LOCALHOST_ONLY must be 1",
    )
    require(
        os.environ.get("ROS_DOMAIN_ID") == "72",
        "ROS_DOMAIN_ID must be 72",
    )


def generate_mock_description(initial_positions_file):
    verify_isolation()

    positions = yaml.safe_load(
        Path(initial_positions_file).read_text()
    )

    require(
        isinstance(positions, dict)
        and set(positions) == set(JOINTS),
        "Invalid initial joint configuration",
    )

    description = Path(
        get_package_share_directory("aubo_description")
    )

    xacro = description / "urdf/xacro/inc/aubo_ros2.xacro"

    raw = subprocess.check_output(
        [
            "xacro",
            str(xacro),
            "aubo_type:=aubo_i10",
            "use_fake_hardware:=true",
            "fake_sensor_commands:=false",
            "robot_ip:=127.0.0.1",
            "prefix:=",
        ],
        text=True,
        timeout=20,
    )

    root = ET.fromstring(raw)

    controls = root.findall(".//ros2_control")

    require(
        len(controls) == 1,
        "Expected exactly one ros2_control component",
    )

    control = controls[0]
    hardware = control.findall("hardware")

    require(
        len(hardware) == 1,
        "Expected exactly one hardware element",
    )

    require(
        hardware[0].findtext("plugin") == VENDOR_PLUGIN,
        "Unexpected original hardware plugin",
    )

    hardware[0].clear()
    ET.SubElement(
        hardware[0], "plugin"
    ).text = MOCK_PLUGIN

    joints = control.findall("joint")

    require(
        len(joints) == 6
        and {j.attrib["name"] for j in joints} == set(JOINTS),
        "Unexpected controlled joints",
    )

    for joint in joints:
        name = joint.attrib["name"]
        value = float(positions[name])

        require(
            math.isfinite(value),
            f"Non-finite initial position: {name}",
        )

        model_joint = root.find(f"./joint[@name='{name}']")
        require(model_joint is not None, f"Missing model joint: {name}")

        limit = model_joint.find("limit")
        require(limit is not None, f"Missing joint limits: {name}")

        require(
            float(limit.attrib["lower"]) <= value
            <= float(limit.attrib["upper"]),
            f"Initial position outside URDF limits: {name}",
        )

        state = joint.find(
            "state_interface[@name='position']"
        )

        require(
            state is not None,
            f"Missing position state interface: {name}",
        )

        param = state.find("param[@name='initial_value']")

        if param is None:
            param = ET.SubElement(
                state, "param", {"name": "initial_value"}
            )

        param.text = str(value)

    plugins = [
        p.text
        for p in root.findall(".//ros2_control/hardware/plugin")
    ]

    require(
        plugins == [MOCK_PLUGIN],
        "Mock hardware verification failed",
    )

    require(
        not root.findall(".//param[@name='robot_ip']"),
        "Robot IP parameter remains in description",
    )

    return ET.tostring(root, encoding="unicode")
