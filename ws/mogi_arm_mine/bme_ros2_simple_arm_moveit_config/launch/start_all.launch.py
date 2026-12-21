import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        'mogi_arm', package_name='bme_ros2_simple_arm_moveit_config'
    ).to_moveit_configs()

    # ① Gazebo（不開它自己的 RViz）
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('bme_ros2_simple_arm'),
            'launch', 'spawn_robot.launch.py')),
        launch_arguments={'rviz': 'False'}.items(),
    )

    # ② move_group，直接設好 use_sim_time
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict(), {'use_sim_time': True}],
    )

    # ③ RViz，直接把 SRDF 餵給它
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        arguments=['-d', os.path.join(
            get_package_share_directory('bme_ros2_simple_arm_moveit_config'),
            'config', 'moveit.rviz')],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {'use_sim_time': True},
        ],
    )

    # Gazebo 先開，等 5 秒再開 move_group 和 RViz
    return LaunchDescription([
        gazebo,
        TimerAction(period=5.0, actions=[move_group, rviz]),
    ])
