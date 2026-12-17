"""Connect Nav2's collision-filtered command to the Gazebo wheel controller."""
import os

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.parameter import Parameter


def main():
    if not os.environ.get('GZ_PARTITION', '').startswith('tb4_replay_'):
        raise RuntimeError('This relay is only for an isolated warehouse simulation run.')
    rclpy.init()
    node = rclpy.create_node('warehouse_sim_drive_relay')
    node.set_parameters([Parameter('use_sim_time', value=True)])
    output = node.create_publisher(TwistStamped, '/diffdrive_controller/cmd_vel', 10)
    command_topic = os.environ.get('WAREHOUSE_NAV_CMD_TOPIC', '/warehouse/nav_cmd_vel')
    subscription = node.create_subscription(TwistStamped, command_topic, output.publish, 10)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            stop = TwistStamped()
            stop.header.stamp = node.get_clock().now().to_msg()
            output.publish(stop)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
