#!/usr/bin/env python3
"""Direct streaming trajectory test for isolated mock hardware."""

import os
import csv
import math
import time
import statistics
from pathlib import Path

import rclpy

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import (
    JointTrajectory,
    JointTrajectoryPoint
)
from controller_manager_msgs.srv import ListHardwareComponents

JOINTS = [
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint"
]

TOPIC = "/joint_trajectory_controller/joint_trajectory"

PERIOD = 0.02
VELOCITY = 0.05
N = 100

assert set(os.listdir("/sys/class/net")) == {"lo"}
assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
assert os.environ.get("ROS_DOMAIN_ID") == "72"

rclpy.init()
node = rclpy.create_node("lcas_direct_controller_probe")

feedback = []
commands = []

pub = None
authorized = False


def on_feedback(msg):
    if not all(j in msg.name for j in JOINTS):
        return

    q = [msg.position[msg.name.index(j)] for j in JOINTS]

    if all(math.isfinite(x) for x in q):
        feedback.append((time.monotonic(), q))


node.create_subscription(
    JointState,
    "/joint_states",
    on_feedback,
    qos_profile_sensor_data
)


def observe(seconds):
    end = time.monotonic() + seconds

    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.001)


def current_q():
    assert feedback, "No feedback"
    assert time.monotonic() - feedback[-1][0] < 0.2, \
        "Stale feedback"

    return list(feedback[-1][1])


def send(q, velocity):
    msg = JointTrajectory()

    # Match Servo's zero timestamp and single waypoint.
    msg.header.frame_id = "base_link"
    msg.joint_names = JOINTS

    point = JointTrajectoryPoint()
    point.positions = q
    point.velocities = [velocity, 0., 0., 0., 0., 0.]
    point.time_from_start.nanosec = 20_000_000

    msg.points = [point]

    pub.publish(msg)


def slope(t, q):
    mt = statistics.mean(t)
    mq = statistics.mean(q)

    return (
        sum((x-mt)*(y-mq) for x,y in zip(t,q))
        / sum((x-mt)**2 for x in t)
    )


try:
    client = node.create_client(
        ListHardwareComponents,
        "/controller_manager/list_hardware_components"
    )

    assert client.wait_for_service(timeout_sec=3.0)

    future = client.call_async(
        ListHardwareComponents.Request()
    )

    rclpy.spin_until_future_complete(
        node, future, timeout_sec=3.0
    )

    assert future.done()
    components = future.result().component

    assert len(components) == 1
    assert components[0].class_type == \
        "mock_components/GenericSystem"
    assert components[0].state.label == "active"

    observe(1.0)

    assert node.count_publishers(TOPIC) == 0, \
        "Another trajectory publisher is active"

    pub = node.create_publisher(
        JointTrajectory, TOPIC, 1
    )

    observe(1.0)

    assert pub.get_subscription_count() == 1
    assert node.count_publishers(TOPIC) == 1

    q0 = current_q()

    assert abs(q0[0]) < 0.25
    assert max(abs(x) for x in q0[1:]) < 0.005

    authorized = True

    print("PASS: isolated mock hardware")
    print("Initial joints:", q0)

    t0 = time.monotonic()

    for k in range(N):
        scheduled = t0 + k * PERIOD

        while time.monotonic() < scheduled:
            rclpy.spin_once(node, timeout_sec=0.001)

        q = current_q()

        assert node.count_publishers(TOPIC) == 1

        assert abs(q[0] - q0[0]) < 0.12
        assert abs(q[0]) < 0.35

        assert max(
            abs(q[i] - q0[i])
            for i in range(1, 6)
        ) < 0.005

        target = q0.copy()
        target[0] += (k + 1) * VELOCITY * PERIOD

        assert abs(target[0] - q0[0]) <= 0.101
        assert abs(target[0]) < 0.35
        assert abs(target[0] - q[0]) < 0.03

        send(target, VELOCITY)

        commands.append((
            time.monotonic() - t0,
            q[0],
            target[0],
            VELOCITY
        ))

        rclpy.spin_once(node, timeout_sec=0.001)

    # Explicit stationary hold at the latest feedback.
    send(current_q(), 0.0)
    observe(1.0)

    qf = current_q()

    steady = [
        (t-t0, q[0])
        for t, q in feedback
        if 0.5 <= t-t0 <= 1.8
    ]

    assert len(steady) >= 20

    velocity = slope(
        [t for t,q in steady],
        [q for t,q in steady]
    )

    gain = velocity / VELOCITY

    print("\n=== Accumulated reference response ===")
    print("Commands:", len(commands))
    print("Command frequency [Hz]:",
          (len(commands)-1) /
          (commands[-1][0]-commands[0][0]))
    print("Commanded velocity [rad/s]:", VELOCITY)
    print("Steady-state velocity [rad/s]:", velocity)
    print("Controller transmission gain:", gain)
    print("Magnitude [dB]:",
          20*math.log10(gain) if gain > 0 else float("nan"))
    print("Final joints:", qf)
    print("J1 displacement [rad]:", qf[0]-q0[0])

    folder = Path("/tmp/lcas-servo/experiments") / (
        f"accumulated_controller_{time.time_ns()}"
    )

    folder.mkdir(parents=True)

    with (folder / "feedback.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", *JOINTS])
        writer.writerows(
            [t-t0, *q] for t,q in feedback
        )

    with (folder / "commands.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "time_s", "q_feedback",
            "q_target", "v_command"
        ])
        writer.writerows(commands)

    print("Evidence directory:", folder)

    assert 0 < velocity < 0.075
    assert abs(qf[0]-q0[0]) < 0.12
    assert max(abs(qf[i]-q0[i])
               for i in range(1,6)) < 0.005

    print("PASS: Accumulated reference probe")

finally:
    try:
        if authorized and node.count_publishers(TOPIC) == 1:
            send(current_q(), 0.0)
            observe(0.3)
    finally:
        node.destroy_node()
        rclpy.shutdown()
