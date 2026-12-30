from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    own=Path(get_package_share_directory('ur5_grasp'))
    sim=Path(get_package_share_directory('ur_simulation_gz'))
    return LaunchDescription([SetParameter(name="use_sim_time", value=True), DeclareLaunchArgument("gui", default_value="true"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(sim/'launch/ur_sim_control.launch.py')),launch_arguments={'gazebo_gui':LaunchConfiguration('gui'),'launch_rviz':LaunchConfiguration('gui'),'ur_type':'ur5','initial_joint_controller':'joint_trajectory_controller','description_file':str(own/'config/ur5_gripper.urdf.xacro'),'world_file':str(own/'config/grasp.sdf'),'rviz_config_file':str(own/'config/grasp.rviz')}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=['/gripper/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model'], remappings=[('/gripper/joint_states','/joint_states')]),
        TimerAction(period=12.,actions=[Node(package='ur5_grasp',executable='grasp',output='screen',parameters=[{'use_sim_time':True}],arguments=[str(own/'config/grasp.yaml')])])])
