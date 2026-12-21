"""r005 + MoveIt 一鍵全開：Gazebo + 控制器 + move_group + MoveIt RViz

ros2 launch r005_moveit_config start_all.launch.py

跟教材手臂的 start_all 一樣：use_sim_time 直接寫死在這裡，
不用再開一個終端機跑 ros2 param set（重開 move_group 也不會忘）。
"""
import os
from launch.actions import ExecuteProcess
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        'r005_arm', package_name='r005_moveit_config'
    ).sensors_3d(file_path='config/sensors_3d.yaml').to_moveit_configs()

    # ① Gazebo + robot_state_publisher + JointTrajectoryController（不開它自己的 RViz）
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('r005_arm'), 'launch', 'one_arm_moveit.launch.py')),
        launch_arguments={'rviz': 'false'}.items(),
    )

    # ② move_group（MoveIt 大腦），use_sim_time 一開始就設好
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict(), {'use_sim_time': True,
                    'octomap_frame': 'world', 'octomap_resolution': 0.025, 'max_range': 2.0}],
    )

    # ③ MoveIt 的 RViz
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        arguments=['-d', os.path.join(
            get_package_share_directory('r005_moveit_config'), 'config', 'moveit.rviz')],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {'use_sim_time': True},
        ],
    )

    # Gazebo 先開，等控制器起來（約 8 秒）再開 move_group 和 RViz
    pendant = ExecuteProcess(
    cmd=['python3', os.path.expanduser('~/pendant/pendant_bridge.py')],
    output='screen',
)
    return LaunchDescription([
        gazebo,
        TimerAction(period=8.0, actions=[move_group, rviz, pendant]),
    ])
