import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('r005_arm')
    with open(os.path.join(pkg, 'urdf', 'r005_arm.urdf')) as f:
        urdf = f.read()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': 'empty.sdf -r'}.items())

    actions = [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg)),
        gazebo,
        # ⏰ 把 Gazebo 的時間傳給 ROS
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        # 👀 RViz
        Node(package='rviz2', executable='rviz2',
             parameters=[{'use_sim_time': True}]),
    ]

    # 🤖🤖 兩隻：門牌 + x 位置
    for ns, x in [('arm_a', 0.0), ('arm_b', 0.8)]:
        desc = urdf.replace('/arm_a', '/' + ns)
        actions += [
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 namespace=ns,
                 parameters=[{'robot_description': ParameterValue(desc, value_type=str),
                              'use_sim_time': True,
                              'frame_prefix': f'{ns}/'}]),          # 🏷️ 零件加門牌
            Node(package='tf2_ros', executable='static_transform_publisher',
                 arguments=['--x', str(x), '--z', '1.2',
                            '--frame-id', 'world', '--child-frame-id', f'{ns}/world']),  # 📍 位置
            # ...下面的 create 和 spawner 不用動
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 namespace=ns,
                 parameters=[{'robot_description': ParameterValue(desc, value_type=str),
                              'use_sim_time': True}]),
            Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', f'/{ns}/robot_description', '-name', ns, '-x', str(x)]),
            Node(package='controller_manager', executable='spawner',
                 arguments=['joint_state_broadcaster', 'arm_controller',
                            '-c', f'/{ns}/controller_manager']),
        ]

    return LaunchDescription(actions)