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

started = False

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
            "Unexpected JointJog subscriber count")

    q0 = feedback[-1][1]

    require(abs(q0[0]) < 0.12,
            "Unexpected initial J1 position")
    require(max(abs(q) for q in q0[1:]) < 1e-4,
            "Unexpected initial cross-joint position")

    print("PASS: mock hardware and initial state")
    print("Initial joints:", q0)

    result = call(Trigger, "/servo_node/start_servo")
    require(result.success, "Servo start failed")
    started = True

    print("PASS: Servo started")
    observe(0.5)

    outputs.clear()
    statuses.clear()

    t0 = time.monotonic()

    for k in range(round(DURATION / PERIOD)):
        target_time = t0 + k * PERIOD

        while time.monotonic() < target_time:
            rclpy.spin_once(node, timeout_sec=0.001)

        require(time.monotonic() - feedback[-1][0] < 0.2,
                "Stale joint feedback")

        q = feedback[-1][1]

        require(abs(q[0] - q0[0]) < 0.15,
                "Displacement guard exceeded")

        require(max(abs(q[i] - q0[i]) for i in range(1, 6))
                < 0.005, "Unexpected cross-joint movement")

        msg = JointJog()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.joint_names = [JOINTS[0]]
        msg.velocities = [VELOCITY]

        pub.publish(msg)
        commands.append(time.monotonic())

        rclpy.spin_once(node, timeout_sec=0.001)

    t_end = time.monotonic()

    # Observe timeout without sending additional commands.
    observe(1.0)

    q_final = feedback[-1][1]
    delta = [b - a for a, b in zip(q0, q_final)]

    active_outputs = [
        t for t in outputs if t0 <= t <= t_end
    ]

    recent = [
        q[0] for t, q in feedback
        if t >= t_end + 0.5
    ]

    residual = (
        max(recent) - min(recent)
        if len(recent) > 1 else float("nan")
    )

    print("\n=== JointJog experiment ===")
    print("Commands published:", len(commands))
    print("Input frequency [Hz]:", rate(commands))
    print("Servo output samples:", len(active_outputs))
    print("Servo output frequency [Hz]:", rate(active_outputs))
    print("Final joints [rad]:", q_final)
    print("Displacement [rad]:", delta)
    print("Ideal J1 displacement [rad]:", VELOCITY * DURATION)
    print("Observed J1 displacement [deg]:",
          math.degrees(delta[0]))
    print("Post-timeout J1 variation [rad]:", residual)
    print("Observed Servo status codes:", sorted(set(statuses)))


    trace = [
        row for row in trajectory_trace
        if t0 + 0.5 <= row[0] <= t_end - 0.2
    ]

    require(trace, "No steady-state trajectory samples")

    print("\\n=== Steady-state trajectory diagnostics ===")
    print("Samples:", len(trace))

    for name, index in (
        ("Position increment [rad]", 3),
        ("Output velocity [rad/s]", 4),
        ("Trajectory horizon [s]", 5)
    ):
        values = [
            row[index] for row in trace
            if math.isfinite(row[index])
        ]

        if values:
            print(name)
            print("  Mean:", statistics.mean(values))
            print("  Median:", statistics.median(values))
            print("  Min:", min(values))
            print("  Max:", max(values))

    with open("/tmp/lcas-servo/trajectory_trace.csv",
              "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "time_s", "q_actual_rad", "q_target_rad",
            "delta_q_rad", "v_target_rad_s", "horizon_s"
        ])

        for row in trajectory_trace:
            writer.writerow([row[0] - t0, *row[1:]])

    with open("/tmp/lcas-servo/feedback_trace.csv",
              "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", *JOINTS])

        for t, q in feedback:
            writer.writerow([t - t0, *q])

    print("PASS: diagnostic CSV files saved")


    def slope(times, values):
        pairs = [
            (t, v) for t, v in zip(times, values)
            if math.isfinite(v)
        ]

        if len(pairs) < 3:
            return float("nan")

        mt = statistics.mean(t for t, v in pairs)
        mv = statistics.mean(v for t, v in pairs)

        return (
            sum((t-mt)*(v-mv) for t,v in pairs)
            / sum((t-mt)**2 for t,v in pairs)
        )

    ctrace = [
        row for row in controller_trace
        if t0 + 0.5 <= row[0] <= t_end - 0.2
    ]

    scales = [
        scale for t, scale in collision_trace
        if t0 + 0.5 <= t <= t_end - 0.2
    ]

    require(ctrace, "No controller state samples")
    require(scales, "No collision scale samples")

    print("\n=== Controller pipeline diagnostics ===")
    print("Controller samples:", len(ctrace))
    print("Controller feedback frequency [Hz]:",
          rate([r[0] for r in ctrace]))

    print("Collision velocity scale:")
    print("  Min:", min(scales))
    print("  Mean:", statistics.mean(scales))
    print("  Max:", max(scales))

    for name, index in (
        ("Reference position", 1),
        ("Feedback position", 3),
        ("Controller output position", 5)
    ):
        velocity = slope(
            [r[0] for r in ctrace],
            [r[index] for r in ctrace]
        )
        print(name + " slope [rad/s]:", velocity)

    for name, index in (
        ("Reference velocity", 2),
        ("Reported feedback velocity", 4),
        ("Position tracking error", 6)
    ):
        values = [
            r[index] for r in ctrace
            if math.isfinite(r[index])
        ]

        if values:
            print(name + " mean:",
                  statistics.mean(values))
        else:
            print(name + ": unavailable")

    with open("/tmp/lcas-servo/controller_trace.csv",
              "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "time_s",
            "reference_position",
            "reference_velocity",
            "feedback_position",
            "feedback_velocity",
            "output_position",
            "position_error"
        ])

        for row in controller_trace:
            writer.writerow([row[0] - t0, *row[1:]])

    with open("/tmp/lcas-servo/collision_trace.csv",
              "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", "velocity_scale"])

        for t, scale in collision_trace:
            writer.writerow([t - t0, scale])

    print("PASS: controller pipeline traces saved")

    require(active_outputs, "No Servo trajectory output")
    require(0.02 < delta[0] < 0.15,
            "Unexpected J1 displacement")
    require(max(abs(x) for x in delta[1:]) < 0.005,
            "Unexpected cross-joint displacement")
    require(math.isfinite(residual) and residual < 0.001,
            "Post-timeout motion detected")

    print("PASS: Initial JointJog functional probe")

finally:
    if started:
        try:
            result = call(Trigger, "/servo_node/stop_servo")
            print("Servo stop service:", result.success)
        finally:
            node.destroy_node()
            rclpy.shutdown()
    else:
        node.destroy_node()
        rclpy.shutdown()
