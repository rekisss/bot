#!/usr/bin/env python3
# 步驟 12 A-4：收 /target_point（locate_object 算的 base_link 座標）→ tool0 走到正上方 5 cm
# 先試「夾爪朝下」，規劃不到再放寬姿態（只管位置）
import time
import rclpy
from rclpy.logging import get_logger
from geometry_msgs.msg import PointStamped
from moveit.planning import MoveItPy
from moveit.core.kinematic_constraints import construct_link_constraint

ABOVE = 0.05                       # 正上方幾公尺
ORI_DOWN = [1.0, 0.0, 0.0, 0.0]    # 夾爪朝下（步驟 10 加練）


def wait_target(timeout=10.0):
    """收 /target_point，取最近 5 筆的平均（去掉單張的雜訊）"""
    node = rclpy.create_node('goto_target_listener')
    pts = []
    node.create_subscription(PointStamped, '/target_point',
                             lambda m: pts.append((m.point.x, m.point.y, m.point.z)), 10)
    t0 = time.time()
    while len(pts) < 5 and time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    if not pts:
        return None
    n = len(pts)
    return [sum(p[i] for p in pts) / n for i in range(3)]


def try_move(robot, arm, logger, xyz, orientation):
    kw = dict(link_name='tool0', source_frame='world',
              cartesian_position=xyz, cartesian_position_tolerance=0.005)
    if orientation is not None:
        kw.update(orientation=orientation, orientation_tolerance=0.02)
    arm.set_start_state_to_current_state()
    arm.set_goal_state(motion_plan_constraints=[construct_link_constraint(**kw)])
    plan = arm.plan()
    if not plan:
        return False
    logger.info('規劃成功，執行！')
    robot.execute(plan.trajectory, controllers=[])
    return True


def main():
    rclpy.init()
    logger = get_logger('goto_target')
    robot = MoveItPy(node_name='goto_target')
    arm = robot.get_planning_component('arm')
    time.sleep(2.0)                     # 等 MoveIt 跟控制器連上線

    logger.info('① 等 /target_point（locate_object 要開著）...')
    p = wait_target()
    if p is None:
        logger.error('10 秒內沒收到 /target_point → locate_object 有沒有在印座標？')
    else:
        goal = [p[0], p[1], p[2] + ABOVE]
        logger.info(f'② 物體 ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}) → 目標 tool0 ({goal[0]:.3f}, {goal[1]:.3f}, {goal[2]:.3f})')
        if try_move(robot, arm, logger, goal, ORI_DOWN):
            logger.info('③ 到了（夾爪朝下）')
        elif try_move(robot, arm, logger, goal, None):
            logger.warn('③ 到了（夾爪朝下規劃不到，放寬姿態）')
        else:
            logger.error('③ 規劃失敗：可能搆不到，把方塊放近一點')

    time.sleep(2)
    robot.shutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
