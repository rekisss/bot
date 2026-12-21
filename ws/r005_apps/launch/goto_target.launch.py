from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder('r005_arm', package_name='r005_moveit_config')
        .planning_pipelines(pipelines=['ompl'])
        .moveit_cpp(file_path='config/moveit_py.yaml')
        .to_moveit_configs()
    )

    # 12/21：MoveItConfigsBuilder 會自動讀 config/sensors_3d.yaml，
    # 結果這支程式自己又建一份 OctoMap，剛開時手臂自己被當成障礙物（6 個 link 全撞 <octomap>）。
    # OctoMap 交給 move_group 建就好 → 這裡把相機設定拿掉。
    params = moveit_config.to_dict()
    for k in ('sensors', 'camera_points'):
        params.pop(k, None)

    demo_node = Node(
        package='r005_apps',
        executable='goto_target',
        output='screen',
        parameters=[params, {'use_sim_time': True}],
    )

    return LaunchDescription([demo_node])
