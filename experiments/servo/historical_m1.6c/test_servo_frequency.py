from pathlib import Path
import os
import math
import time
import statistics
import csv

import rclpy
from rclpy.qos import qos_profile_sensor_data
from control_msgs.msg import JointJog
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
from std_msgs.msg import Int8, Float64
from control_msgs.msg import JointTrajectoryControllerState
from std_srvs.srv import Trigger
from controller_manager_msgs.srv import ListHardwareComponents

JOINTS = (
    "shoulder_joint", "upperArm_joint", "foreArm_joint",
    "wrist1_joint", "wrist2_joint", "wrist3_joint"
)

VELOCITY = 0.05
PERIOD = 0.02
DURATION = 2.0

def require(condition, message):
    if not condition:
        raise RuntimeError(message)

require(set(os.listdir("/sys/class/net")) == {"lo"},
        "Network isolation required")
require(os.environ.get("ROS_LOCALHOST_ONLY") == "1",
        "ROS isolation required")
require(os.environ.get("ROS_DOMAIN_ID") == "72",
        "Unexpected ROS domain")

rclpy.init()
node = rclpy.create_node("lcas_joint_jog_probe")

feedback = []
outputs = []
trajectory_trace = []
controller_trace = []
collision_trace = []
commands = []
statuses = []

def on_state(msg):
    q = dict(zip(msg.name, msg.position))
    if all(j in q and math.isfinite(q[j]) for j in JOINTS):
        feedback.append((
            time.monotonic(),
            [q[j] for j in JOINTS]
        ))

def on_output(msg):
    t = time.monotonic()
    outputs.append(t)

    if not msg.points or JOINTS[0] not in msg.joint_names:
        return

    if not feedback:
        return

    i = msg.joint_names.index(JOINTS[0])
    point = msg.points[0]

    if len(point.positions) <= i:
        return

    q_ref = point.positions[i]
    q_actual = feedback[-1][1][0]

    v_ref = (
        point.velocities[i]
        if len(point.velocities) > i
        else float("nan")
    )

    horizon = (
        point.time_from_start.sec
        + point.time_from_start.nanosec * 1e-9
    )

    trajectory_trace.append((
        t, q_actual, q_ref,
        q_ref - q_actual,
        v_ref, horizon
    ))

def on_controller(msg):
    if JOINTS[0] not in msg.joint_names:
        return

    i = msg.joint_names.index(JOINTS[0])

    def value(values):
        return values[i] if len(values) > i else float("nan")

    controller_trace.append((
        time.monotonic(),
        value(msg.reference.positions),
        value(msg.reference.velocities),
        value(msg.feedback.positions),
        value(msg.feedback.velocities),
        value(msg.output.positions),
        value(msg.error.positions)
    ))

def on_collision(msg):
    collision_trace.append((
        time.monotonic(), msg.data
    ))

node.create_subscription(
    JointTrajectoryControllerState,
    "/joint_trajectory_controller/controller_state",
    on_controller, qos_profile_sensor_data
)

node.create_subscription(
    Float64,
    "/servo_node/collision_velocity_scale",
    on_collision, qos_profile_sensor_data
)

def on_status(msg):
    statuses.append(msg.data)

node.create_subscription(
    JointState, "/joint_states",
    on_state, qos_profile_sensor_data
)

node.create_subscription(
    JointTrajectory,
    "/joint_trajectory_controller/joint_trajectory",
    on_output, qos_profile_sensor_data
)

node.create_subscription(
    Int8, "/servo_node/status",
    on_status, qos_profile_sensor_data
)

pub = node.create_publisher(
    JointJog, "/servo_node/delta_joint_cmds", 10
)

def call(srv_type, name):
    client = node.create_client(srv_type, name)
    try:
        require(client.wait_for_service(timeout_sec=5),
                "Service unavailable: " + name)
        future = client.call_async(srv_type.Request())
        rclpy.spin_until_future_complete(
            node, future, timeout_sec=5
        )
        require(future.done(), "Service timeout: " + name)
        result = future.result()
        require(result is not None, "Service failed: " + name)
        return result
    finally:
        node.destroy_client(client)

def observe(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.005)

def rate(samples):
    if len(samples) < 2:
        return 0.0
    return (len(samples) - 1) / (samples[-1] - samples[0])


import sys
import numpy as np

FREQ = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
AMPLITUDE = 0.05
PERIOD = 0.02
WARMUP_CYCLES = 2
MEASURE_CYCLES = 5

require(0.2 <= FREQ <= 10.0, "Invalid frequency")

omega = 2 * math.pi * FREQ
duration = (WARMUP_CYCLES + MEASURE_CYCLES) / FREQ

def fit_signal(times, values):
    t = np.asarray(times)
    y = np.asarray(values)

    valid = np.isfinite(t) & np.isfinite(y)
    valid &= t >= WARMUP_CYCLES / FREQ
    valid &= t < duration

    t, y = t[valid], y[valid]

    require(len(t) >= 20, "Insufficient samples")

    X = np.column_stack([
        np.sin(omega * t),
        np.cos(omega * t),
        np.ones_like(t),
        t - t.mean()
    ])

    coeff, _, rank, _ = np.linalg.lstsq(X, y, rcond=None)

    require(rank == 4, "Rank-deficient regression")

    residual = y - X @ coeff
    rmse = np.sqrt(np.mean(residual**2))

    return complex(coeff[0], coeff[1]), rmse


started = False
input_trace = []

try:
    components = call(
        ListHardwareComponents,
        "/controller_manager/list_hardware_components"
    ).component

    require(
        len(components) == 1
        and components[0].class_type ==
            "mock_components/GenericSystem"
        and components[0].state.label == "active",
        "Active mock-only hardware required"
    )

    observe(1.0)

    require(feedback, "No joint feedback")
    require(pub.get_subscription_count() == 1,
            "Unexpected command subscriber count")

    q0 = feedback[-1][1]

    require(abs(q0[0]) < 0.25,
            "Unexpected initial J1 position")

    require(max(abs(q) for q in q0[1:]) < 0.005,
            "Unexpected initial configuration")

    result = call(Trigger, "/servo_node/start_servo")
    require(result.success, "Servo start failed")
    started = True

    observe(0.5)
    statuses.clear()

    t0 = time.monotonic()

    for k in range(round(duration / PERIOD)):
        target_time = t0 + k * PERIOD

        while time.monotonic() < target_time:
            rclpy.spin_once(node, timeout_sec=0.001)

        now = time.monotonic()
        elapsed = now - t0

        require(now - feedback[-1][0] < 0.2,
                "Stale feedback")

        q = feedback[-1][1]

        require(abs(q[0] - q0[0]) < 0.15,
                "Relative displacement guard exceeded")

        require(abs(q[0]) < 0.4,
                "Absolute displacement guard exceeded")

        require(max(abs(q[i] - q0[i])
                    for i in range(1, 6)) < 0.005,
                "Unexpected cross-joint motion")

        require(not statuses or statuses[-1] == 0,
                "Unexpected Servo status")

        velocity = AMPLITUDE * math.sin(omega * elapsed)

        msg = JointJog()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.joint_names = [JOINTS[0]]
        msg.velocities = [velocity]

        pub.publish(msg)
        input_trace.append((elapsed, velocity))

        rclpy.spin_once(node, timeout_sec=0.001)

    observe(1.0)

    u, u_rmse = fit_signal(
        [r[0] for r in input_trace],
        [r[1] for r in input_trace]
    )

    q, q_rmse = fit_signal(
        [t - t0 for t, _ in feedback],
        [positions[0] for _, positions in feedback]
    )

    servo, servo_rmse = fit_signal(
        [r[0] - t0 for r in trajectory_trace],
        [r[4] for r in trajectory_trace]
    )

    # Analytical derivative of fitted sinusoidal position.
    actual_velocity = 1j * omega * q

    H_servo = servo / u
    H_total = actual_velocity / u

    def report(name, H):
        phase = math.degrees(math.atan2(H.imag, H.real))

        print(name)
        print("  Gain:", abs(H))
        print("  Magnitude [dB]:", 20 * math.log10(abs(H)))
        print("  Phase [deg]:", phase)

    print("\n=== Frequency response ===")
    print("Frequency [Hz]:", FREQ)
    print("Commands:", len(input_trace))
    print("Input amplitude [rad/s]:", abs(u))
    print("Servo amplitude [rad/s]:", abs(servo))
    print("Actual velocity amplitude [rad/s]:",
          abs(actual_velocity))

    report("Servo response", H_servo)
    report("End-to-end response", H_total)

    print("Position regression RMSE [rad]:", q_rmse)
    print("Servo regression RMSE [rad/s]:", servo_rmse)
    print("Status codes:", sorted(set(statuses)))

    folder = Path("/tmp/lcas-servo/experiments") / (
        f"sine_{FREQ:g}Hz_{time.time_ns()}"
    )

    folder.mkdir(parents=True)

    with (folder / "input.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", "velocity_rad_s"])
        writer.writerows(input_trace)

    with (folder / "feedback.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", *JOINTS])
        writer.writerows(
            [t - t0, *positions]
            for t, positions in feedback
        )

    with (folder / "servo.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "time_s", "q_actual", "q_target",
            "delta_q", "velocity", "horizon"
        ])
        writer.writerows(
            [r[0] - t0, *r[1:]]
            for r in trajectory_trace
        )

    print("Evidence directory:", folder)

    require(set(statuses) == {0}, "Servo warning observed")

    print("PASS: Frequency response probe")

finally:
    try:
        if started:
            result = call(Trigger, "/servo_node/stop_servo")
            print("Servo stop service:", result.success)
    finally:
        node.destroy_node()
        rclpy.shutdown()
