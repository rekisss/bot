#!/usr/bin/env python3
import time
import rclpy
from rclpy.logging import get_logger
from moveit.planning import MoveItPy
from moveit.core.kinematic_constraints import construct_link_constraint
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

def plan_and_execute(robot, arm, logger):
    logger.info('規劃中...')
    plan_result = arm.plan()
    if plan_result:
        logger.info('規劃成功，執行！')
        robot.execute(plan_result.trajectory, controllers=[])
    else:
        logger.error('規劃失敗')

def add_box(robot, name, x, y, z, size_x, size_y, size_z):
    box = CollisionObject()
    box.header.frame_id = 'base_link'
    box.id = name

    shape = SolidPrimitive()
    shape.type = SolidPrimitive.BOX
    shape.dimensions = [size_x, size_y, size_z]

    pose = Pose()
    pose.position.x = x
    pose.position.y = y
    pose.position.z = z
    pose.orientation.w = 1.0

    box.primitives.append(shape)
    box.primitive_poses.append(pose)
    box.operation = CollisionObject.ADD

    scene_monitor = robot.get_planning_scene_monitor()
    with scene_monitor.read_write() as scene:
        scene.apply_collision_object(box)
        scene.current_state.update()

    # 廣播給 move_group，讓 RViz 也看得到
    node = rclpy.create_node('box_publisher')
    pub = node.create_publisher(CollisionObject, '/collision_object', 10)
    for _ in range(10):
        pub.publish(box)
        time.sleep(0.1)
    node.destroy_node()
    
def move_to(robot, arm, logger, x, y, z):
    target = construct_link_constraint(
        link_name='end_effector_link',
        source_frame='base_link',
        cartesian_position=[x, y, z],      # 填空 ①：換成函式收到的參數
        cartesian_position_tolerance=0.01,
    )
    arm.set_start_state_to_current_state()
    arm.set_goal_state(motion_plan_constraints=[target])
    plan_and_execute(robot, arm, logger)


def main():
    rclpy.init()
    logger = get_logger('moveit_py_demo')

    robot = MoveItPy(node_name='moveit_py_demo')
    arm = robot.get_planning_component('arm')

    add_box(robot, 'box1', 0.22, 0.22, 0.1, 0.08, 0.08, 0.2)

    targets = [
        [0.35, 0.0, 0.15],
        [0.0, 0.35, 0.15],
        [-0.30, 0.0, 0.25],
    ]

    for p in targets:
        logger.info(f'前往 {p}')
        move_to(robot, arm, logger,p[0], p[1], p[2])   # 填空 ②：從 p 拿出 x, y, z
        time.sleep(1.0)

    logger.info('完成，保持 60 秒讓你看箱子')
    time.sleep(60)
    rclpy.shutdown()

    rclpy.shutdown()


if __name__ == '__main__':
    main()