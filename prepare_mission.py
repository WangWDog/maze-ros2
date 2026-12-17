"""Initialize AMCL from a recorded spawn pose and leave the simulated dock."""
import argparse
import math
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from irobot_create_msgs.action import Undock
from irobot_create_msgs.msg import DockStatus
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data


def wait_until(node, condition, seconds, description):
    deadline = time.monotonic() + seconds
    while not condition():
        if time.monotonic() >= deadline:
            raise TimeoutError(description)
        rclpy.spin_once(node, timeout_sec=0.2)


def wait_for_active(node, service):
    client = node.create_client(GetState, service)
    deadline = time.monotonic() + 90
    while time.monotonic() < deadline:
        if client.wait_for_service(timeout_sec=1.0):
            reply = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, reply, timeout_sec=2.0)
            if reply.done() and reply.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                return
        time.sleep(0.25)
    raise TimeoutError(f'{service} did not become active')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('spawn_pose')
    args = parser.parse_args()
    with open(args.spawn_pose, encoding='utf-8') as source:
        origin = yaml.safe_load(source)
    rclpy.init()
    node = BasicNavigator()
    node.set_parameters([Parameter('use_sim_time', value=True)])
    dock = None

    def dock_status(message):
        nonlocal dock
        dock = message.is_docked

    subscription = node.create_subscription(
        DockStatus, '/dock_status', dock_status, qos_profile_sensor_data
    )
    try:
        wait_for_active(node, '/amcl/get_state')
        wait_until(node, lambda: node.get_clock().now().nanoseconds > 0, 30, 'No simulation clock')
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.position.x = float(origin['x'])
        pose.pose.position.y = float(origin['y'])
        pose.pose.orientation.z = math.sin(float(origin['yaw']) / 2)
        pose.pose.orientation.w = math.cos(float(origin['yaw']) / 2)
        deadline = time.monotonic() + 45
        next_publish = 0.0
        while not node.initial_pose_received and time.monotonic() < deadline:
            if time.monotonic() >= next_publish:
                pose.header.stamp = node.get_clock().now().to_msg()
                node.setInitialPose(pose)
                next_publish = time.monotonic() + 1.0
            rclpy.spin_once(node, timeout_sec=0.2)
        if not node.initial_pose_received:
            raise TimeoutError('AMCL did not publish a localized pose')
        wait_for_active(node, '/bt_navigator/get_state')
        wait_until(node, lambda: dock is not None, 30, 'No dock status')
        if dock:
            action = ActionClient(node, Undock, '/undock')
            if not action.wait_for_server(timeout_sec=10):
                raise TimeoutError('Undock action unavailable')
            accepted = action.send_goal_async(Undock.Goal())
            wait_until(node, accepted.done, 10, 'Undock goal response timed out')
            handle = accepted.result()
            if not handle.accepted:
                raise RuntimeError('Undock goal rejected')
            response = handle.get_result_async()
            try:
                wait_until(node, response.done, 120, 'Undock result timed out')
            except TimeoutError:
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel, timeout_sec=5)
                raise
            result = response.result()
            if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.is_docked:
                raise RuntimeError(f'Undock failed with status {result.status}')
        print('AMCL initialized, Nav2 active, robot off dock.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
