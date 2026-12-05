#!/usr/bin/env python3
"""Bounded Cartesian keyboard jogging for isolated mock hardware."""

import math
import os
import select
import sys
import termios
import time
import tty

import rclpy

from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Int8
from std_srvs.srv import Trigger

from verify_mock import (
    JOINTS,
    require,
    call,
    verify_isolation,
    verify_hardware,
    verify_controllers,
)

TOPIC = "/servo_node/delta_twist_cmds"
JOINT_TOPIC = "/servo_node/delta_joint_cmds"

LINEAR = 0.03
ANGULAR = 0.15
PERIOD = 0.02
PULSE = 0.25
MAX_JOINT_DISPLACEMENT = 0.25

KEYS = {
    "w": ( LINEAR, 0, 0, 0, 0, 0),
    "s": (-LINEAR, 0, 0, 0, 0, 0),
    "a": (0,  LINEAR, 0, 0, 0, 0),
    "d": (0, -LINEAR, 0, 0, 0, 0),
    "r": (0, 0,  LINEAR, 0, 0, 0),
    "f": (0, 0, -LINEAR, 0, 0, 0),
    "j": (0, 0, 0,  ANGULAR, 0, 0),
    "l": (0, 0, 0, -ANGULAR, 0, 0),
    "i": (0, 0, 0, 0,  ANGULAR, 0),
    "k": (0, 0, 0, 0, -ANGULAR, 0),
    "u": (0, 0, 0, 0, 0,  ANGULAR),
    "o": (0, 0, 0, 0, 0, -ANGULAR),
}

ZERO = (0.0,) * 6

HELP = """
LCAS Cartesian Keyboard Servo — MOCK ONLY

Translation            Rotation
 W / S : +X / -X       J / L : +Roll / -Roll
 A / D : +Y / -Y       I / K : +Pitch / -Pitch
 R / F : +Z / -Z       U / O : +Yaw / -Yaw

 SPACE : Stop jog
 Q     : Stop Servo and exit

Each key generates a bounded 250 ms jog.
Command frame: base_link
"""


def main():
    verify_isolation()
    require(sys.stdin.isatty(), "Interactive terminal required")

    rclpy.init(
        signal_handler_options=SignalHandlerOptions.NO
    )

    node = rclpy.create_node("lcas_keyboard_servo")

    fd = sys.stdin.fileno()
    terminal = termios.tcgetattr(fd)

    start_attempted = False
    feedback = []
    status = []

    def on_feedback(msg):
        if (
            len(msg.name) == 6
            and set(msg.name) == set(JOINTS)
            and len(msg.position) == 6
            and len(msg.velocity) == 6
        ):
            p = dict(zip(msg.name, msg.position))
            v = dict(zip(msg.name, msg.velocity))

            q = [p[j] for j in JOINTS]
            qd = [v[j] for j in JOINTS]

            if all(math.isfinite(x) for x in q + qd):
                feedback[:] = [(time.monotonic(), q, qd)]

    def publish(values):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"

        (
            msg.twist.linear.x,
            msg.twist.linear.y,
            msg.twist.linear.z,
            msg.twist.angular.x,
            msg.twist.angular.y,
            msg.twist.angular.z,
        ) = tuple(float(v) for v in values)

        pub.publish(msg)

    try:
        verify_hardware(node)
        verify_controllers(node)

        node.create_subscription(
            JointState,
            "/joint_states",
            on_feedback,
            qos_profile_sensor_data,
        )

        node.create_subscription(
            Int8,
            "/servo_node/status",
            lambda msg: status.append(msg.data),
            qos_profile_sensor_data,
        )

        deadline = time.monotonic() + 5.0

        while not feedback and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

        require(feedback, "Missing joint feedback")

        received, q0, qd = feedback[0]

        require(
            time.monotonic() - received < 0.2,
            "Stale joint feedback",
        )

        require(
            max(abs(v) for v in qd) < 0.001,
            "Mock robot is not stationary",
        )

        require(
            node.count_publishers(TOPIC) == 0
            and node.count_publishers(JOINT_TOPIC) == 0,
            "Another Servo command publisher is present",
        )

        pub = node.create_publisher(
            TwistStamped, TOPIC, 10
        )

        deadline = time.monotonic() + 5.0

        while (
            pub.get_subscription_count() == 0
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(node, timeout_sec=0.05)

        require(
            pub.get_subscription_count() == 1,
            "Expected exactly one Servo subscriber",
        )

        print(HELP, flush=True)

        input("Press ENTER to enable mock keyboard control: ")

        start_attempted = True

        response = call(
            node, Trigger, "/servo_node/start_servo"
        )

        require(response.success, "Servo start failed")

        print("PASS: Servo started", flush=True)

        tty.setcbreak(fd)

        command = ZERO
        expires = 0.0
        next_tick = time.monotonic()

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)

            now = time.monotonic()

            received, q, qd = feedback[0]

            require(
                now - received < 0.2,
                "Feedback watchdog expired",
            )

            require(
                max(abs(a-b) for a,b in zip(q,q0))
                < MAX_JOINT_DISPLACEMENT,
                "Session joint displacement limit reached",
            )

            require(
                node.count_publishers(TOPIC) == 1
                and node.count_publishers(JOINT_TOPIC) == 0,
                "Conflicting Servo command publisher",
            )

            if status:
                require(
                    all(s == 0 for s in status),
                    f"Non-normal Servo status: {status}",
                )
                status.clear()

            if select.select([fd], [], [], 0.0)[0]:
                key = os.read(fd, 1).decode(
                    errors="ignore"
                ).lower()

                if not key or key == "q":
                    break

                if key == " ":
                    command = ZERO
                    expires = 0.0
                    termios.tcflush(fd, termios.TCIFLUSH)
                    publish(ZERO)

                elif key in KEYS:
                    command = KEYS[key]
                    expires = now + PULSE
                    print(f"Jog: {key}", flush=True)

                else:
                    command = ZERO
                    expires = 0.0

            if now >= expires:
                command = ZERO

            if now >= next_tick:
                publish(command)
                next_tick = now + PERIOD

            time.sleep(0.001)

    except KeyboardInterrupt:
        print("\nKeyboard interrupt", flush=True)

    finally:
        termios.tcsetattr(
            fd, termios.TCSADRAIN, terminal
        )

        try:
            if start_attempted:
                response = call(
                    node, Trigger,
                    "/servo_node/stop_servo"
                )

                print(
                    "Servo stop:", response.success,
                    flush=True,
                )

                require(
                    response.success,
                    "Servo stop failed",
                )
        finally:
            node.destroy_node()

            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"KEYBOARD SERVO FAIL: {exc}", flush=True)
        raise SystemExit(1)
