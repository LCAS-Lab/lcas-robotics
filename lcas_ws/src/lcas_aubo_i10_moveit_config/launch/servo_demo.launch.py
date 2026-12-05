"""Isolated, mock-only AUBO i10 MoveIt Servo environment."""

import importlib.util
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


PACKAGE = "lcas_aubo_i10_moveit_config"


def load_yaml(path):
    return yaml.safe_load(Path(path).read_text())


def shutdown(reason):
    return [
        LogInfo(msg=f"LCAS FAILURE: {reason}"),
        EmitEvent(event=Shutdown(reason=reason)),
    ]


def advance_on_success(target, next_actions, stage):

    def callback(event, context):
        if context.is_shutdown:
            return []

        if event.returncode != 0:
            return shutdown(
                f"{stage} failed: exit={event.returncode}"
            )

        return [
            LogInfo(msg=f"LCAS PASS: {stage}"),
            *next_actions,
        ]

    return RegisterEventHandler(
        OnProcessExit(
            target_action=target,
            on_exit=callback,
        )
    )


def require_running(target, name):

    def callback(event, context):
        if context.is_shutdown:
            return []

        return shutdown(
            f"{name} exited unexpectedly: {event.returncode}"
        )

    return RegisterEventHandler(
        OnProcessExit(
            target_action=target,
            on_exit=callback,
        )
    )


def setup(context):
    share = Path(get_package_share_directory(PACKAGE))
    config = share / "config"

    spec = importlib.util.spec_from_file_location(
        "mock_description",
        share / "launch/mock_description.py",
    )

    mock = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mock)

    urdf = mock.generate_mock_description(
        config / "mock_initial_positions.yaml"
    )

    robot_description = {
        "robot_description": ParameterValue(
            urdf, value_type=str
        )
    }

    semantic = {
        "robot_description_semantic": ParameterValue(
            (config / "aubo_i10_servo_mock.srdf").read_text(),
            value_type=str,
        )
    }

    kinematics = {
        "robot_description_kinematics":
            load_yaml(config / "kinematics.yaml")
    }

    servo_parameters = {
        "moveit_servo": load_yaml(config / "servo.yaml"),
        "butterworth_filter_coeff": 1.5,
    }

    vendor = Path(
        get_package_share_directory("aubo_ros2_driver")
    )

    controllers = vendor / "config/aubo_controllers.yaml"

    controller_manager = Node(
        package="aubo_ros2_driver",
        executable="aubo_ros2_control_node",
        parameters=[
            robot_description,
            str(controllers),
        ],
        output="screen",
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="screen",
    )

    def spawner(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                name,
                "-c", "/controller_manager",
                "--controller-manager-timeout", "30",
            ],
            output="screen",
        )

    jsb = spawner("joint_state_broadcaster")
    jtc = spawner("joint_trajectory_controller")

    readiness = Node(
        package=PACKAGE,
        executable="verify_mock.py",
        output="screen",
    )

    servo = Node(
        package="moveit_servo",
        executable="servo_node_main",
        name="servo_node",
        parameters=[
            robot_description,
            semantic,
            kinematics,
            servo_parameters,
        ],
        output="screen",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=[
            "-d", str(share / "rviz/aubo_i10.rviz")
        ],
        condition=IfCondition(
            LaunchConfiguration("rviz")
        ),
        parameters=[robot_description],
        output="screen",
    )

    return [
        require_running(
            controller_manager, "Controller manager"
        ),
        require_running(rsp, "Robot state publisher"),
        require_running(servo, "MoveIt Servo"),

        advance_on_success(
            jsb, [jtc], "Joint state broadcaster"
        ),
        advance_on_success(
            jtc, [readiness], "Joint trajectory controller"
        ),
        advance_on_success(
            readiness,
            [servo, rviz],
            "Mock readiness verification",
        ),

        LogInfo(msg="LCAS: Starting isolated mock environment"),

        controller_manager,
        rsp,
        jsb,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="Enable RViz visualization",
        ),
        OpaqueFunction(function=setup),
    ])
