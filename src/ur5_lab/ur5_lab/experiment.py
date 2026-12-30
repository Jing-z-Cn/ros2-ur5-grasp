"""This code runs from a built submission, against Gazebo's ROS 2 controller."""
import math
import sys
import time
import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


def validate(config):
    names = config['joint_names']
    if len(names) != 6 or len(set(names)) != 6:
        raise ValueError('Expected six unique UR5 joint names')
    for key in ['target_positions', 'home_positions']:
        if len(config[key]) != 6 or any(not math.isfinite(v) or abs(v) > math.pi * 2 for v in config[key]):
            raise ValueError(key + ' must contain six finite joint angles within ±2π')
    if not 2 <= config['duration_seconds'] <= 30:
        raise ValueError('duration_seconds must be between 2 and 30')
    if not 0 <= config['pause_seconds'] <= 30:
        raise ValueError('pause_seconds must be between 0 and 30')
    return config


def main():
    config = validate(yaml.safe_load(open(sys.argv[1])))
    rclpy.init()
    node = Node('learner_ur5_experiment')
    client = ActionClient(node, FollowJointTrajectory, '/joint_trajectory_controller/follow_joint_trajectory')
    try:
        if not client.wait_for_server(timeout_sec=90):
            raise RuntimeError('Gazebo trajectory controller was not ready in 90 seconds')
        while rclpy.ok():
            for label, values in [('target', config['target_positions']), ('home', config['home_positions'])]:
                goal = FollowJointTrajectory.Goal()
                goal.trajectory.joint_names = config['joint_names']
                point = JointTrajectoryPoint()
                point.positions = [float(v) for v in values]
                duration = float(config['duration_seconds'])
                point.time_from_start.sec = int(duration)
                point.time_from_start.nanosec = int((duration % 1) * 1e9)
                goal.trajectory.points = [point]
                node.get_logger().info(f'SUBMITTED_CODE: moving to {label}: {values}')
                future = client.send_goal_async(goal)
                rclpy.spin_until_future_complete(node, future, timeout_sec=20)
                if not future.done() or not future.result().accepted:
                    raise RuntimeError('Trajectory goal rejected or timed out')
                result = future.result().get_result_async()
                rclpy.spin_until_future_complete(node, result, timeout_sec=180)
                if not result.done() or result.result().result.error_code != 0:
                    raise RuntimeError('Trajectory execution failed or timed out')
                node.get_logger().info(f'SUBMITTED_CODE: {label} completed in Gazebo')
                time.sleep(float(config['pause_seconds']))
            if not config['repeat']:
                break
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
