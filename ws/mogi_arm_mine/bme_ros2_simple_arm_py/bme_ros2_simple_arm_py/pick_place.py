#!/usr/bin/env python3
import time
import rclpy
from rclpy.logging import get_logger
from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState

# 借用你上週修好的 IK 函式
from bme_ros2_simple_arm_py.test_inverse_kinematics import inverse_kinematics


def plan_and_execute(robot, component, logger):
    plan_result = component.plan()
    if plan_result:
        robot.execute(plan_result.trajectory, controllers=[])
        return True
    logger.error('規劃失敗')
    return False


def move_arm(robot, arm, logger, x, y, z):
    # ① 你的 IK：算出「夾爪水平」的 4 個關節角度
    angles = inverse_kinematics([x, y, z], 'open', 0)[:4]

    # ② 交給 MoveIt：規劃一條不會撞到東西的路過去
    goal = RobotState(robot.get_robot_model())
    goal.set_joint_group_positions('arm', angles)
    goal.update()

    arm.set_start_state_to_current_state()
    arm.set_goal_state(robot_state=goal)
    return plan_and_execute(robot, arm, logger)


def set_gripper(robot, gripper, logger, width):
    # width = 每根手指離中心的距離（公尺）
    # 0.04 = 全開，數字越小夾越緊
    goal = RobotState(robot.get_robot_model())
    goal.set_joint_group_positions('gripper', [width, width])
    goal.update()

    gripper.set_start_state_to_current_state()
    gripper.set_goal_state(robot_state=goal)
    return plan_and_execute(robot, gripper, logger)


def main():
    rclpy.init()
    logger = get_logger('pick_place')

    robot = MoveItPy(node_name='pick_place')
    arm = robot.get_planning_component('arm')
    gripper = robot.get_planning_component('gripper')

    steps = [
        ('張開夾爪',     'gripper', 0.04),
        ('① 預備點',     'arm',     [0.38, 0.0, 0.02]),
        ('② 伸過去',     'arm',     [0.50, 0.0, 0.02]),
        ('③ 夾住',       'gripper', 0.0),
        ('④ 抬起',       'arm',     [0.45, 0.0, 0.15]),
        ('⑤ 移到放置點', 'arm',     [0.30, 0.30, 0.15]),
        ('⑥ 放下',       'arm',     [0.30, 0.30, 0.03]),
        ('⑦ 放開',       'gripper', 0.04),
        ('⑧ 退開',       'arm',     [0.25, 0.25, 0.15]),
    ]

    for label, part, target in steps:
        logger.info(label)
        if part == 'arm':
            ok = move_arm(robot, arm, logger, target[0], target[1], target[2])
        else:
            ok = set_gripper(robot, gripper, logger, target)
        if not ok:
            logger.error(f'在「{label}」停下來了')
            break
        time.sleep(0.5)

    logger.info('完成')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
    