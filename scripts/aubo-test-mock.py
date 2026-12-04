#!/usr/bin/env python3
"""Run a bounded mock-only AUBO regression inside an isolated container."""
import math
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

JOINTS = ('shoulder_joint', 'upperArm_joint', 'foreArm_joint',
          'wrist1_joint', 'wrist2_joint', 'wrist3_joint')
PLUGIN = 'mock_components/GenericSystem'
TARGET = (0.1, 0.0, 0.0, 0.0, 0.0, 0.0)


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def prepare_mock(urdf):
    root = ET.fromstring(urdf)
    hardware = root.findall('.//ros2_control/hardware')
    require(len(hardware) == 1, 'Expected exactly one hardware component')
    require(hardware[0].findtext('plugin') == 'aubo_driver/AuboHardwareInterface',
            'Unexpected vendor hardware plugin')
    hardware[0].clear()
    ET.SubElement(hardware[0], 'plugin').text = PLUGIN
    require([p.text for p in root.findall('.//ros2_control/hardware/plugin')] == [PLUGIN],
            'Mock plugin verification failed')
    require(not root.findall('.//param[@name="robot_ip"]'), 'Robot IP remains in URDF')
    return ET.tostring(root, encoding='unicode')


def run_test(directory):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from action_msgs.msg import GoalStatus
    from control_msgs.action import FollowJointTrajectory
    from controller_manager_msgs.srv import ListHardwareComponents, ListControllers
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectoryPoint

    def prefix(package):
        return Path(subprocess.check_output(['ros2', 'pkg', 'prefix', package],
                                            text=True, timeout=10).strip())

    xacro = prefix('aubo_description') / 'share/aubo_description/urdf/xacro/inc/aubo_ros2.xacro'
    controllers = prefix('aubo_ros2_driver') / 'share/aubo_ros2_driver/config/aubo_controllers.yaml'
    raw = subprocess.check_output(['xacro', str(xacro), 'aubo_type:=aubo_i10',
                                   'use_fake_hardware:=true', 'fake_sensor_commands:=false',
                                   'robot_ip:=127.0.0.1', 'prefix:='], text=True, timeout=20)
    mock = prepare_mock(raw)
    params = directory / 'robot.yaml'
    params.write_text(yaml.safe_dump({'controller_manager': {'ros__parameters': {'robot_description': mock}}}))
    log = directory / 'controller.log'
    # Invoke the executable directly so teardown targets the actual controller process.
    executable = prefix('aubo_ros2_driver') / 'lib/aubo_ros2_driver/aubo_ros2_control_node'
    with log.open('w') as stream:
        process = subprocess.Popen([str(executable), '--ros-args', '--params-file', str(params),
                                    '--params-file', str(controllers)], stdout=stream, stderr=subprocess.STDOUT)
        node = None
        try:
            rclpy.init()
            node = rclpy.create_node('lcas_aubo_mock_test')

            def future_result(future, seconds=10):
                rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
                require(future.done(), 'ROS future timed out')
                return future.result()

            def call(service_type, name):
                client = node.create_client(service_type, '/controller_manager/' + name)
                try:
                    require(client.wait_for_service(timeout_sec=15), 'Service unavailable: ' + name)
                    return future_result(client.call_async(service_type.Request()))
                finally:
                    node.destroy_client(client)

            def check_mock():
                components = call(ListHardwareComponents, 'list_hardware_components').component
                require(len(components) == 1 and components[0].class_type == PLUGIN and
                        components[0].state.label == 'active', 'Active mock-only hardware required')
                expected = {f'{joint}/{kind}' for joint in JOINTS for kind in ('position', 'velocity')}
                for interfaces in (components[0].command_interfaces, components[0].state_interfaces):
                    require({i.name for i in interfaces if i.is_available} == expected,
                            'Unexpected available hardware interfaces')
                print('PASS: active mock plugin and 12+12 interfaces', flush=True)

            check_mock()
            for controller in ('joint_state_broadcaster', 'joint_trajectory_controller'):
                subprocess.run(['ros2', 'run', 'controller_manager', 'spawner', controller,
                                '-c', '/controller_manager', '--controller-manager-timeout', '10'],
                               check=True, timeout=30)
            states = call(ListControllers, 'list_controllers').controller
            require({s.name for s in states if s.state == 'active'} ==
                    {'joint_state_broadcaster', 'joint_trajectory_controller'}, 'Unexpected active controllers')
            trajectory = next(s for s in states if s.name == 'joint_trajectory_controller')
            require(set(trajectory.claimed_interfaces) == {j + '/position' for j in JOINTS},
                    'Unexpected claimed command interfaces')

            samples = []
            sub = node.create_subscription(JointState, '/joint_states', samples.append, qos_profile_sensor_data)

            def check_state(target):
                samples.clear()
                deadline = time.monotonic() + 8
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.2)
                    if not samples:
                        continue
                    msg = samples.pop()
                    if len(msg.name) != 6 or set(msg.name) != set(JOINTS) or len(msg.position) != 6 or len(msg.velocity) != 6:
                        continue
                    pos = dict(zip(msg.name, msg.position))
                    vel = dict(zip(msg.name, msg.velocity))
                    if all(math.isclose(pos[j], q, abs_tol=1e-6, rel_tol=0) and
                           math.isclose(vel[j], 0.0, abs_tol=1e-6, rel_tol=0) for j, q in zip(JOINTS, target)):
                        print('PASS: joint state', [pos[j] for j in JOINTS], flush=True)
                        return
                raise RuntimeError('Expected joint endpoint not observed')

            check_state((0.0,) * 6)
            check_mock()  # Fail closed immediately before sending a command.
            action = ActionClient(node, FollowJointTrajectory, '/joint_trajectory_controller/follow_joint_trajectory')
            require(action.wait_for_server(timeout_sec=10), 'Trajectory action unavailable')
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = list(JOINTS)
            point = JointTrajectoryPoint()
            point.positions = list(TARGET)
            point.time_from_start.sec = 4
            goal.trajectory.points = [point]
            handle = future_result(action.send_goal_async(goal))
            require(handle.accepted, 'Goal rejected')
            result = future_result(handle.get_result_async(), 15)
            require(result.status == GoalStatus.STATUS_SUCCEEDED and result.result.error_code == 0,
                    'Trajectory failed: ' + str(result.result))
            print('PASS: trajectory action SUCCEEDED, error_code=0', flush=True)
            check_state(TARGET)
            node.destroy_subscription(sub)
            print('PASS: mock functional regression; no physical robot qualification', flush=True)
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
            print(log.read_text(), flush=True)


if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='lcas-aubo-mock-') as tmp:
        run_test(Path(tmp))
