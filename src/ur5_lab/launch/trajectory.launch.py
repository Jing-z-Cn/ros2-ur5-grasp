from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    own = Path(get_package_share_directory('ur5_lab'))
    simulation = Path(get_package_share_directory('ur_simulation_gz'))
    return LaunchDescription([
        SetParameter(name='use_sim_time', value=True),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(simulation / 'launch/ur_sim_control.launch.py')),
            launch_arguments={'ur_type': 'ur5', 'launch_rviz': 'true', 'gazebo_gui': 'true',
                              'initial_joint_controller': 'joint_trajectory_controller',
                              'rviz_config_file': str(own / 'config/lab.rviz'),
                              'world_file': str(own / 'config/lab.sdf')}.items()),
        TimerAction(period=10.0, actions=[Node(package='ur5_lab', executable='experiment', output='screen',
            parameters=[{'use_sim_time': True}], arguments=[str(own / 'config/experiment.yaml')])])
    ])
