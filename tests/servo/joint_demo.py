import os
import time
import math
import numpy as np
import rclpy

from control_msgs.msg import JointJog
from sensor_msgs.msg import JointState
from std_msgs.msg import Int8
from std_srvs.srv import Trigger
from controller_manager_msgs.srv import ListHardwareComponents
from rclpy.qos import qos_profile_sensor_data

JOINTS = [
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint"
]

EXPECTED_Q = np.array([0., -0.3, 1., 0.2, 1., 0.])
TOPIC = "/servo_node/delta_joint_cmds"

SPEED = 0.15
PERIOD = 0.02
N = 150

assert set(os.listdir("/sys/class/net")) == {"lo"}
assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
assert os.environ.get("ROS_DOMAIN_ID") == "72"

rclpy.init()
node = rclpy.create_node("lcas_rviz_joint_demo")

feedback = []
statuses = []
started = False


def on_feedback(msg):
    if all(j in msg.name for j in JOINTS):
        q = np.array([
            msg.position[msg.name.index(j)]
            for j in JOINTS
        ])
        if np.all(np.isfinite(q)):
            feedback.append((time.monotonic(), q))


node.create_subscription(
    JointState, "/joint_states",
    on_feedback, qos_profile_sensor_data
)

node.create_subscription(
    Int8, "/servo_node/status",
    lambda msg: statuses.append(msg.data),
    qos_profile_sensor_data
)


def call(service_type, name):
    client = node.create_client(service_type, name)
    assert client.wait_for_service(timeout_sec=3.0)

    future = client.call_async(service_type.Request())

    rclpy.spin_until_future_complete(
        node, future, timeout_sec=3.0
    )

    assert future.done()
    result = future.result()
    assert result is not None

    node.destroy_client(client)
    return result


def observe(seconds):
    end = time.monotonic() + seconds

    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.001)


def state():
    assert feedback, "Missing joint feedback"
    assert time.monotonic() - feedback[-1][0] < 0.2
    return feedback[-1][1].copy()


try:
    components = call(
        ListHardwareComponents,
        "/controller_manager/list_hardware_components"
    ).component

    assert len(components) == 1
    assert components[0].class_type == \
        "mock_components/GenericSystem"
    assert components[0].state.label == "active"

    observe(1.0)

    assert node.count_publishers(TOPIC) == 0
    assert node.count_publishers(
        "/servo_node/delta_twist_cmds"
    ) == 0

    pub = node.create_publisher(JointJog, TOPIC, 10)

    observe(1.0)

    assert pub.get_subscription_count() == 1

    q0 = state()

    assert np.max(np.abs(q0 - EXPECTED_Q)) < 0.01

    print("PASS: Isolated mock hardware")
    print("Initial joints [deg]:", np.degrees(q0))

    print("Watch the robot in RViz...")
    observe(2.0)

    result = call(Trigger, "/servo_node/start_servo")
    assert result.success
    started = True

    observe(0.5)
    statuses.clear()

    t0 = time.monotonic()

    for k in range(N):
        scheduled = t0 + k * PERIOD

        while time.monotonic() < scheduled:
            rclpy.spin_once(node, timeout_sec=0.001)

        assert time.monotonic() - scheduled < 0.05, \
            "Command deadline missed"

        dq = state() - q0

        assert abs(dq[0]) < 0.25
        assert np.max(np.abs(dq[1:])) < 0.005
        assert all(s == 0 for s in statuses)

        msg = JointJog()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.joint_names = ["shoulder_joint"]
        msg.velocities = [SPEED]

        pub.publish(msg)

    observe(1.0)

    qf = state()
    dq = qf - q0

    assert abs(dq[0]) < 0.25
    assert np.max(np.abs(dq[1:])) < 0.005
    assert set(statuses) == {0}

    observe(0.5)

    residual = np.max(np.abs(state() - qf))

    print("\n=== RViz Joint Motion ===")
    print("Final joints [deg]:", np.degrees(qf))
    print("Joint displacement [deg]:", np.degrees(dq))
    print("J1 rotation [deg]:", math.degrees(dq[0]))
    print("Residual motion [rad]:", residual)
    print("Servo statuses:", sorted(set(statuses)))

    assert 0.08 < dq[0] < 0.25
    assert residual < 0.001

    print("PASS: RViz joint motion demonstration")

finally:
    try:
        if started:
            result = call(Trigger, "/servo_node/stop_servo")
            print("Servo stop:", result.success)
            assert result.success
    finally:
        node.destroy_node()
        rclpy.shutdown()
