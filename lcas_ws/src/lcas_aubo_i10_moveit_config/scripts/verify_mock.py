#!/usr/bin/env python3
"""Fail-closed startup verification for the AUBO i10 mock."""

import math
import os
import time

import rclpy

from controller_manager_msgs.srv import (
    ListControllers,
    ListHardwareComponents,
)
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


JOINTS = (
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
)

EXPECTED_Q = (0.0, -0.3, 1.0, 0.2, 1.0, 0.0)

MOCK_PLUGIN = "mock_components/GenericSystem"

POSITION_TOLERANCE = 0.01
VELOCITY_TOLERANCE = 0.001


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def verify_isolation():
    require(
        set(os.listdir("/sys/class/net")) == {"lo"},
        "Network isolation required",
    )
    require(
        os.environ.get("ROS_LOCALHOST_ONLY") == "1",
        "ROS_LOCALHOST_ONLY must be 1",
    )
    require(
        os.environ.get("ROS_DOMAIN_ID") == "72",
        "ROS_DOMAIN_ID must be 72",
    )

    print("PASS: Network and ROS isolation", flush=True)


def call(node, service_type, name, request=None):
    client = node.create_client(service_type, name)

    try:
        require(
            client.wait_for_service(timeout_sec=10.0),
            f"Service unavailable: {name}",
        )

        if request is None:
            request = service_type.Request()

        future = client.call_async(request)

        rclpy.spin_until_future_complete(
            node, future, timeout_sec=10.0
        )

        require(future.done(), f"Service timeout: {name}")

        result = future.result()
        require(result is not None, f"No response: {name}")

        return result

    finally:
        node.destroy_client(client)


def verify_hardware(node):
    components = call(
        node,
        ListHardwareComponents,
        "/controller_manager/list_hardware_components",
    ).component

    require(
        len(components) == 1,
        "Expected exactly one hardware component",
    )

    hw = components[0]

    require(
        hw.class_type == MOCK_PLUGIN,
        f"Forbidden hardware plugin: {hw.class_type}",
    )
    require(
        hw.state.label == "active",
        "Mock hardware is not active",
    )

    expected = {
        f"{joint}/{kind}"
        for joint in JOINTS
        for kind in ("position", "velocity")
    }

    for interfaces in (
        hw.command_interfaces,
        hw.state_interfaces,
    ):
        available = {
            i.name for i in interfaces if i.is_available
        }

        require(
            available == expected,
            "Unexpected hardware interfaces",
        )

    claimed = {
        i.name
        for i in hw.command_interfaces
        if i.is_claimed
    }

    require(
        claimed == {f"{j}/position" for j in JOINTS},
        "Unexpected claimed command interfaces",
    )

    print("PASS: Active GenericSystem hardware", flush=True)
    print("PASS: 12 command and 12 state interfaces", flush=True)
    print("PASS: Six claimed position interfaces", flush=True)


def verify_controllers(node):
    controllers = call(
        node,
        ListControllers,
        "/controller_manager/list_controllers",
    ).controller

    active = {
        c.name: c.type
        for c in controllers
        if c.state == "active"
    }

    expected = {
        "joint_state_broadcaster":
            "joint_state_broadcaster/JointStateBroadcaster",
        "joint_trajectory_controller":
            "joint_trajectory_controller/JointTrajectoryController",
    }

    require(
        active == expected,
        f"Unexpected active controllers: {active}",
    )

    request = GetParameters.Request()
    request.names = ["update_rate"]

    response = call(
        node,
        GetParameters,
        "/controller_manager/get_parameters",
        request,
    )

    require(
        len(response.values) == 1,
        "Missing controller update rate",
    )

    value = response.values[0]

    require(
        value.type == ParameterType.PARAMETER_INTEGER
        and value.integer_value == 200,
        "Unexpected controller update rate",
    )

    print("PASS: Both controllers active", flush=True)
    print("PASS: Controller update rate = 200 Hz", flush=True)


def verify_feedback(node):
    latest = []

    def callback(msg):
        if (
            len(msg.name) == 6
            and set(msg.name) == set(JOINTS)
            and len(msg.position) == 6
            and len(msg.velocity) == 6
        ):
            latest[:] = [(time.monotonic(), msg)]

    subscription = node.create_subscription(
        JointState,
        "/joint_states",
        callback,
        qos_profile_sensor_data,
    )

    try:
        deadline = time.monotonic() + 5.0

        while not latest and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

        require(latest, "Missing valid joint feedback")

        received, msg = latest[0]

        require(
            time.monotonic() - received < 0.2,
            "Stale joint feedback",
        )

        positions = dict(zip(msg.name, msg.position))
        velocities = dict(zip(msg.name, msg.velocity))

        q = [positions[j] for j in JOINTS]
        qd = [velocities[j] for j in JOINTS]

        require(
            all(math.isfinite(x) for x in q + qd),
            "Non-finite joint feedback",
        )

        print("Joint positions [rad]:", q, flush=True)
        print("Joint velocities [rad/s]:", qd, flush=True)

        error = max(
            abs(a - b) for a, b in zip(q, EXPECTED_Q)
        )

        require(
            error < POSITION_TOLERANCE,
            f"Unexpected initial posture: error={error:.6f} rad",
        )

        require(
            max(abs(v) for v in qd) < VELOCITY_TOLERANCE,
            "Robot is not stationary",
        )

        print("PASS: Fresh and finite feedback", flush=True)
        print("PASS: Qualified initial posture", flush=True)
        print("PASS: Stationary mock robot", flush=True)

    finally:
        node.destroy_subscription(subscription)


def main():
    verify_isolation()

    rclpy.init()
    node = rclpy.create_node("lcas_mock_readiness")

    try:
        verify_hardware(node)
        verify_controllers(node)
        verify_feedback(node)

        print("\nMOCK READINESS PASS", flush=True)

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"MOCK READINESS FAIL: {exc}", flush=True)
        raise SystemExit(1)
