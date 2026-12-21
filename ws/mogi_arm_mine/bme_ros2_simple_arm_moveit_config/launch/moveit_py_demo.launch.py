from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder('mogi_arm', package_name='bme_ros2_simple_arm_moveit_config')
        .planning_pipelines(pipelines=['ompl'])
        .moveit_cpp(file_path='config/moveit_py.yaml')
        .to_moveit_configs()
    )

    demo_node = Node(
        package='bme_ros2_simple_arm_py',
        executable='moveit_py_demo',
        output='screen',
        parameters=[moveit_config.to_dict(), {'use_sim_time': True}],
    )

    return LaunchDescription([demo_node])