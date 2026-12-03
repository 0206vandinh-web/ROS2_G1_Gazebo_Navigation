from pathlib import Path

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.actions import ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    p = Path(__file__).resolve().parent

    gz = Path(
        get_package_share_directory('gazebo_ros')
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(gz / 'launch/gazebo.launch.py')
        ),
        launch_arguments={
            'world': str(p / 'large_hall.world'),
            'verbose': 'true'
        }.items()
    )

    robot_description = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'use_sim_time': True,
            'robot_description':
                (p / 'g1_walk.urdf').read_text()
        }],
        output='screen'
    )

    spawn_robot = ExecuteProcess(
        cmd=[
            '/usr/bin/python3',
            '/opt/ros/humble/lib/gazebo_ros/spawn_entity.py',
            '-entity', 'g1_nav',
            '-file', str(p / 'g1_walk.sdf'),
            '-x', '0',
            '-y', '0',
            '-z', '0.01',
            '-timeout', '120'
        ],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        robot_description,
        spawn_robot
    ])
