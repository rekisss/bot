"""一支 r005 手臂（MoveIt 版：JointTrajectoryController）

ros2 launch r005_arm one_arm_moveit.launch.py
"""
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('r005_arm')

    # 讀 URDF，把 $(find r005_arm) 換成真的路徑（gz_ros2_control 才找得到 controllers.yaml）
    with open(os.path.join(pkg, 'urdf', 'r005_arm.urdf')) as f:
        urdf = f.read().replace('$(find r005_arm)', pkg).replace('controllers.yaml', 'controllers_moveit.yaml')

    return LaunchDescription([
        # rviz:=false 時不開這個 RViz（start_all 會開 MoveIt 的 RViz）
        DeclareLaunchArgument('rviz', default_value='true'),

        # 讓 Gazebo 找得到 package://r005_arm/meshes/*.stl
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg)),

        # 🌍 Gazebo（-r = 一開就開始跑）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': os.path.join(pkg, 'worlds', 'r005.sdf') + ' -r'}.items()),

        # ⏰ Gazebo 的時間 → ROS
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                        '/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                        '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                        '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                        '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                        # 12/26 手腕鏡頭
                        '/wrist_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                        '/wrist_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']),

        # 📢 唯一一個 robot_state_publisher：發 /robot_description 和 TF
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str),
                          'use_sim_time': True}]),

        # 🤖 把手臂放進 Gazebo
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', '/robot_description', '-name', 'r005']),

        # 🧠 啟動兩個控制器：回報員 + 執行者
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', 'arm_controller', 'gripper_controller']),

        # 👀 RViz
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(pkg, 'rviz', 'display.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
