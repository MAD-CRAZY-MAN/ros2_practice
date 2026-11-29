#!/usr/bin/env python3
"""11주차 미션 #4 — Pick & Place (A에서 집어 B에 놓기).

bringup(또는 gazebo) 상태에서:
  ros2 run ire_week11_moveit pick_demo_<학번>

POSES의 '?' 자리는 teleop으로 자세를 만든 뒤
  ros2 topic echo /joint_states --once
에서 joint1, joint2, joint3, joint4 값만 골라 이 순서로 넣는다 (바퀴·그리퍼 값은 제외).
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import GripperCommand
from builtin_interfaces.msg import Duration

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']

POSES = {                       # [joint1, joint2, joint3, joint4] (rad)
    'home':    [0.0, -1.0, 0.7, 0.3],                   # SRDF home (그대로)
    'a_above': [-0.4755, 0.5093, -0.2715, 0.9848],                    # TODO: A 물건 위 5~10 cm, 그리퍼 열린 상태
    'a_grasp': [-0.4755, 0.8391, -0.2761, 0.6489],      # TODO: 손가락이 물건을 감싸는 높이 (기록값으로 교체)
    'b_above': [0.4694, 0.4909, -0.3359, 0.8820],                    # TODO: B 놓을 곳 위 5~10 cm
    'b_place': [0.4694, 1.0922, -0.8038, 1.0830],                    # TODO: 물건 바닥이 B에 닿는 높이
}

GRIP_OPEN = 0.015               # 그리퍼 열기
GRIP_CLOSE = -0.017             # TODO: 물건을 잡았을 때 gripper_left_joint 값보다 0.002~0.003 작게

MOVE_SEC = 2.0                  # 일반 이동 시간 [s]
SLOW_SEC = 3.0                  # 하강·배치(물건 근처)는 천천히 [s]
WAIT_MARGIN = 0.8               # 동작 시간 + 여유를 기다린 뒤 다음 단계로 [s]
GRIP_WAIT = 2.0                 # 그리퍼 동작 대기 [s] — 놓치면 늘릴 것


class PickDemo(Node):
    def __init__(self):
        super().__init__('pick_demo')
        self.arm_pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.grip = ActionClient(self, GripperCommand,
                                 '/gripper_controller/gripper_cmd')

    def arm_to(self, name, sec=MOVE_SEC):
        traj = JointTrajectory()
        traj.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = POSES[name]
        pt.time_from_start = Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))
        traj.points = [pt]
        self.arm_pub.publish(traj)
        self.get_logger().info(f'arm → {name} ({sec:.1f}s)')

    def gripper(self, open_):
        goal = GripperCommand.Goal()
        goal.command.position = GRIP_OPEN if open_ else GRIP_CLOSE
        goal.command.max_effort = 5.0
        self.grip.wait_for_server()
        self.grip.send_goal_async(goal)
        self.get_logger().info('gripper ' + ('open' if open_ else 'close'))


def main():
    rclpy.init()
    node = PickDemo()
    time.sleep(1.0)             # publisher 연결 대기 (첫 지령이 빠지는 것 방지)

    # (자세 이름, 그리퍼 지령, 이동 시간)  그리퍼: True=열기, False=닫기, None=그대로
    seq = [
        ('home',    None,  MOVE_SEC),   # 시작
        (None,      True,  None),       #   그리퍼 열기
        ('a_above', None,  MOVE_SEC),   # ① 접근: A 물건 위
        ('a_grasp', None,  SLOW_SEC),   # ② 하강: 잡는 높이까지 천천히
        (None,      False, None),       # ③ 파지: 그리퍼 닫기
        ('a_above', None,  SLOW_SEC),   # ④ 상승: 수직으로 들어 올리기
        ('b_above', None,  MOVE_SEC),   # ⑤ 이송: B 위로 (높이 유지)
        ('b_place', None,  SLOW_SEC),   # ⑥ 배치: 천천히 내려놓기
        (None,      True,  None),       #   그리퍼 열기
        ('b_above', None,  MOVE_SEC),   #   후퇴: 위로 빠지기
        ('home',    None,  MOVE_SEC),   # 복귀
    ]

    for pose, grip, sec in seq:
        if pose:
            node.arm_to(pose, sec)
            time.sleep(sec + WAIT_MARGIN)
        if grip is not None:
            node.gripper(grip)
            time.sleep(GRIP_WAIT)

    node.get_logger().info('sequence done')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()