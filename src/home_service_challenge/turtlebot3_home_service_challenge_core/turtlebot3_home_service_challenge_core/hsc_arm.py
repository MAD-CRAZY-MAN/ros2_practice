#!/usr/bin/env python3
"""Final project arm node - pick_demo (Lecture 11, mission #4) structure, no MoveIt.

Replaces ROBOTIS manipulator_controller (same topics, so the core node works unchanged):
  /manipulator_control (String) in
      'pick_target'   open -> pick_above -> pick_grasp -> close -> pick_above -> carry
      'place_target'  place_above -> place_down -> open -> place_above -> home
      test: 'pose:<name>'  (e.g. pose:pick_grasp),  'open',  'close'
  /is_manipulator_completed (Bool) out - True after pick_target / place_target

Run (step 1, before setup.py):  python3 hsc_arm.py
                    with YAML:   python3 hsc_arm.py --ros-args --params-file final_real.yaml
"""
import threading
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import GripperCommand
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']

# [joint1, joint2, joint3, joint4] (rad)
# Start values = mission #4 pick_demo values with joint1 = 0.0
# (after ArUco parking the object is straight ahead). Re-record on the real arena.
DEFAULT_POSES = {
    'home':        [0.0, -1.0, 0.7, 0.3],            # SRDF home
    'pick_above':  [0.0, 0.5093, -0.2715, 0.9848],   # TODO above the object, gripper open
    'pick_grasp':  [0.0, 0.8391, -0.2761, 0.6489],   # TODO fingers around the object
    'carry':       [0.0, -1.0, 0.7, 0.3],            # pose while driving (holding the object)
    'place_above': [0.0, 0.4909, -0.3359, 0.8820],   # TODO above the place spot
    'place_down':  [0.0, 1.0922, -0.8038, 1.0830],   # TODO object bottom touches the spot
}


class HscArm(Node):

    def __init__(self):
        super().__init__('hsc_arm')

        for name, value in DEFAULT_POSES.items():
            self.declare_parameter(f'poses.{name}', value)
        self.declare_parameter('grip_open', 0.015)
        self.declare_parameter('grip_close', -0.017)   # object width dependent
        self.declare_parameter('grip_effort', 5.0)
        self.declare_parameter('move_sec', 2.0)        # normal motion
        self.declare_parameter('slow_sec', 3.0)        # near the object
        self.declare_parameter('wait_margin', 0.8)     # extra wait after each motion
        self.declare_parameter('grip_wait', 2.0)       # wait after gripper command

        self.arm_pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.grip = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')

        self.create_subscription(String, '/manipulator_control', self.control_callback, 10)
        self.done_pub = self.create_publisher(Bool, '/is_manipulator_completed', 10)
        self.busy = False
        self.get_logger().info('hsc_arm ready')

    def p(self, name):
        return self.get_parameter(name).value

    # ---------------- commands ----------------
    def control_callback(self, msg: String):
        cmd = msg.data.strip()
        if self.busy:
            self.get_logger().warn(f'busy - ignored {cmd}')
            return
        # run in a thread: sleeps must not block the ROS callbacks
        threading.Thread(target=self.execute, args=(cmd,), daemon=True).start()

    def execute(self, cmd):
        self.busy = True
        try:
            if cmd == 'pick_target':
                self.run_sequence(self.pick_sequence())
                self.done_pub.publish(Bool(data=True))
            elif cmd == 'place_target':
                self.run_sequence(self.place_sequence())
                self.done_pub.publish(Bool(data=True))
            elif cmd.startswith('pose:'):
                self.run_sequence([(cmd.split(':', 1)[1], None, self.p('move_sec'))])
            elif cmd in ('open', 'close'):
                self.run_sequence([(None, cmd == 'open', None)])
            else:
                self.get_logger().warn(f'unknown command: {cmd}')
        finally:
            self.busy = False

    # (pose name, gripper: True=open / False=close / None, motion time) - same as pick_demo
    def pick_sequence(self):
        mv, slow = self.p('move_sec'), self.p('slow_sec')
        return [
            (None,         True,  None),   # open
            ('pick_above', None,  mv),     # approach above the object
            ('pick_grasp', None,  slow),   # go down slowly
            (None,         False, None),   # grasp
            ('pick_above', None,  slow),   # lift straight up
            ('carry',      None,  mv),     # fold for driving
        ]

    def place_sequence(self):
        mv, slow = self.p('move_sec'), self.p('slow_sec')
        return [
            ('place_above', None, mv),     # above the place spot
            ('place_down',  None, slow),   # put down slowly
            (None,          True, None),   # release
            ('place_above', None, mv),     # move up away from the object
            ('home',        None, mv),
        ]

    def run_sequence(self, seq):
        for pose, grip, sec in seq:
            if pose:
                if not self.arm_to(pose, sec):
                    return
                time.sleep(sec + self.p('wait_margin'))
            if grip is not None:
                self.gripper(grip)
                time.sleep(self.p('grip_wait'))
        self.get_logger().info('sequence done')

    # ---------------- low level (pick_demo) ----------------
    def arm_to(self, name, sec):
        if not self.has_parameter(f'poses.{name}'):
            self.get_logger().warn(f'unknown pose: {name}')
            return False
        traj = JointTrajectory()
        traj.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in self.p(f'poses.{name}')]
        pt.time_from_start = Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))
        traj.points = [pt]
        self.arm_pub.publish(traj)
        self.get_logger().info(f'arm -> {name} ({sec:.1f}s)')
        return True

    def gripper(self, open_):
        goal = GripperCommand.Goal()
        goal.command.position = float(self.p('grip_open') if open_ else self.p('grip_close'))
        goal.command.max_effort = float(self.p('grip_effort'))
        if not self.grip.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('gripper action server not available')
            return
        self.grip.send_goal_async(goal)
        self.get_logger().info('gripper ' + ('open' if open_ else 'close'))


def main():
    rclpy.init()
    node = HscArm()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
