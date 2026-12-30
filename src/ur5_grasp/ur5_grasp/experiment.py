"""One contact grasp in a fixed teaching scene. No attachment or teleportation."""
import json
import sys
import time
import subprocess
from pathlib import Path
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from ament_index_python.packages import get_package_share_directory
from gz.transport13 import Node as GzNode
from gz.msgs10.double_pb2 import Double
from .kinematics import Kinematics
from .learner import plan_waypoints


def validate(config):
    for key in ['pick','place']:
        values=config[key]
        if len(values)!=3 or not all(np.isfinite(values)): raise ValueError('Invalid '+key)
    duration=float(config['motion_seconds'])
    if not 2<=duration<=15 or not 0<=config['close_position']<=.035: raise ValueError('Invalid motion/gripper parameters')
    if not .06<=float(config['clearance'])<=.3: raise ValueError('clearance must be between 0.06 and 0.3 metres')
    return config

def main():
    config=validate(yaml.safe_load(Path(sys.argv[1]).read_text()))
    duration=float(config['motion_seconds'])
    own=Path(get_package_share_directory('ur5_grasp'))
    xml=subprocess.check_output(['xacro',str(own/'config/ur5_gripper.urdf.xacro'),'name:=ur','ur_type:=ur5'],text=True)
    ik=Kinematics(xml)
    rclpy.init(); node=Node('learner_grasp'); gz=GzNode()
    pubs=[gz.advertise('/gripper/'+s,Double) for s in ['left','right']]
    joints={}
    node.create_subscription(JointState,'/joint_states',lambda m:joints.update(zip(m.name,m.position)),10)
    client=ActionClient(node,FollowJointTrajectory,'/joint_trajectory_controller/follow_joint_trajectory')
    def wait(seconds):
        end=node.get_clock().now().nanoseconds+int(seconds*1e9); deadline=time.monotonic()+max(60,seconds*20)
        while node.get_clock().now().nanoseconds<end:
            if time.monotonic()>deadline: raise TimeoutError('Simulation clock stalled')
            rclpy.spin_once(node,timeout_sec=.1)
    def phase(name):
        node.get_logger().info('GRASP_EVENT '+json.dumps({'phase':name,'sim_time':node.get_clock().now().nanoseconds/1e9}))
    def gripper(position):
        for pub in pubs: pub.publish(Double(data=float(position)))
        wait(2)
    try:
        if not client.wait_for_server(timeout_sec=90): raise RuntimeError('Arm controller unavailable')
        deadline=time.monotonic()+30
        while not all(n in joints for n in ik.names):
            if time.monotonic()>deadline: raise TimeoutError('Joint states unavailable')
            rclpy.spin_once(node,timeout_sec=.1)
        seed=np.array([0,-1.3,1.6,-1.8,-1.57,0.])
        positions=plan_waypoints(config['pick'], config['place'], float(config['clearance']))
        # Precompute every target before commanding the robot.
        waypoints=[]
        for pos in positions:
            seed=ik.solve(pos,seed); waypoints.append(seed.copy())
        def move(index,label):
            phase(label); goal=FollowJointTrajectory.Goal(); goal.trajectory.joint_names=ik.names
            current=np.array([joints[n] for n in ik.names]); target=waypoints[index]
            # Cartesian interpolation between task waypoints (initial approach joint-interpolated).
            points=[]
            if index==0: points=[target]
            else:
                start=ik.forward(current)[:3,3]; seed=current
                for a in np.linspace(0,1,21)[1:]:
                    seed=ik.solve(start*(1-a)+ik.forward(target)[:3,3]*a,seed); points.append(seed.copy())
            for i,q in enumerate(points):
                p=JointTrajectoryPoint(); p.positions=q.tolist(); seconds=duration*(i+1)/len(points)
                p.time_from_start.sec=int(seconds); p.time_from_start.nanosec=int(seconds%1*1e9); goal.trajectory.points.append(p)
            f=client.send_goal_async(goal); rclpy.spin_until_future_complete(node,f,timeout_sec=20)
            if not f.done() or not f.result().accepted: raise RuntimeError('Trajectory rejected')
            f=f.result().get_result_async(); rclpy.spin_until_future_complete(node,f,timeout_sec=180)
            if not f.done() or f.result().status!=4 or f.result().result.error_code!=0: raise RuntimeError('Trajectory failed')
            wait(.5)
        phase('opening'); gripper(0)
        move(0,'approach'); move(1,'descend'); phase('closing'); gripper(config['close_position'])
        move(2,'lift'); wait(1.5); move(3,'transfer'); move(4,'place'); phase('release'); gripper(0)
        move(5,'retreat'); wait(3); phase('completed')
    except Exception as error:
        phase('failed'); node.get_logger().error(str(error)); raise
    finally:
        node.destroy_node(); rclpy.shutdown()

if __name__=='__main__': main()
