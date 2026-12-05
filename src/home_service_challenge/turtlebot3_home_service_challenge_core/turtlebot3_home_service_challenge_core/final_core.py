#!/usr/bin/env python3
"""
Final Project - Scenario 1 main node
  Start -> (Nav2) A -> ArUco parking -> pick -> (Nav2) C -> ArUco parking -> place -> stop

Based on ROBOTIS turtlebot3_home_service_challenge_core (Apache-2.0).
Uses the same topics, so the ROBOTIS aruco / manipulator nodes are reused as-is:
  /target_marker_id (Int32)       -> aruco_parking starts parking to that marker
  /is_parking_completed (Bool)    <- aruco_parking
  /manipulator_control (String)   -> 'pick_target' | 'place_target'
  /is_manipulator_completed (Bool)<- manipulator_controller

Commands (std_msgs/String on /mission_cmd):
  'all'        : whole scenario in one go
  'pick'       : go to A, park, pick
  'place'      : go to C, park, place
  'goto_a'     : Nav2 to A only            (voice: "A지점으로 가")
  'goto_c'     : Nav2 to C only            (voice: "C지점으로 가")
  'pick_here'  : park to pick marker, pick  (voice: "물건 잡아")
  'place_here' : park to place marker, place (voice: "내려놔")
  'stop'       : cancel navigation and parking
Progress is published on /mission_status (String).

Run (everything except Nav2):
  ros2 launch turtlebot3_home_service_challenge_core final.launch.py mode:=sim   # or mode:=real
  ros2 topic pub -1 /mission_cmd std_msgs/msg/String "{data: 'all'}"
"""
import math
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool, Int32, String


class FinalCore(Node):

    def __init__(self):
        super().__init__('final_core')

        # Poses are [x, y, yaw_deg] in the map frame (read them off RViz).
        self.declare_parameter('pose_a', [0.0, 0.0, 0.0])
        self.declare_parameter('pose_c', [0.9, 0.5, 90.0])
        # Waypoints before C: [x1, y1, yaw1, x2, y2, yaw2, ...]  (shorter than 3 = off)
        self.declare_parameter('via_c', [0.0])
        self.declare_parameter('pick_marker_id', 0)
        self.declare_parameter('place_marker_id', 1)
        # Skip Nav2 to A (useful in the ROBOTIS sim, where the robot already starts facing marker 0)
        self.declare_parameter('skip_nav_to_a', False)
        self.declare_parameter('nav_timeout', 90.0)
        self.declare_parameter('parking_timeout', 60.0)
        self.declare_parameter('arm_timeout', 30.0)
        # After pick the robot is right in front of the shelf: Nav2 sees its footprint
        # overlapping the shelf and cannot move. Back off straight before navigating.
        self.declare_parameter('backoff_after_pick', 0.25)   # [m], 0.0 = off
        self.declare_parameter('backoff_after_place', 0.0)   # [m], 0.0 = off
        self.declare_parameter('backoff_speed', 0.1)         # [m/s]

        self.marker_pub = self.create_publisher(Int32, '/target_marker_id', 10)
        self.arm_pub = self.create_publisher(String, '/manipulator_control', 10)
        self.status_pub = self.create_publisher(String, '/mission_status', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_subscription(String, '/mission_cmd', self.cmd_callback, 10)
        self.create_subscription(Bool, '/is_parking_completed', self.parking_callback, 10)
        self.create_subscription(Bool, '/is_manipulator_completed', self.arm_callback, 10)

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.nav_goal_handle = None

        self.parking_event = threading.Event()
        self.arm_event = threading.Event()
        self.busy = False
        self.has_object = False
        self.t0 = None

        self.status('ready - publish all / pick / place on /mission_cmd')

    # ---------------- callbacks ----------------
    def cmd_callback(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd == 'stop':
            self.cancel_nav()
            self.marker_pub.publish(Int32(data=-1))     # also stop parking
            return
        if cmd not in ('all', 'pick', 'place', 'goto_a', 'goto_c', 'pick_here', 'place_here'):
            self.get_logger().warn(f'unknown command: {cmd}')
            return
        if self.busy:
            self.get_logger().warn('mission already running - ignored')
            return
        threading.Thread(target=self.run, args=(cmd,), daemon=True).start()

    def parking_callback(self, msg: Bool):
        if msg.data:
            self.parking_event.set()

    def arm_callback(self, msg: Bool):
        if msg.data:
            self.arm_event.set()

    # ---------------- mission ----------------
    def run(self, cmd):
        self.busy = True
        if self.t0 is None or cmd in ('all', 'pick', 'goto_a'):
            self.t0 = time.time()
        try:
            # single steps (voice commands)
            if cmd == 'goto_a':
                self.status('navigating to A')
                if self.navigate(self.p('pose_a')):
                    self.status(f'arrived at A ({time.time() - self.t0:.1f} s)')
                return
            if cmd == 'goto_c':
                if self.go_to_c():
                    self.status(f'arrived at C ({time.time() - self.t0:.1f} s)')
                return
            if cmd == 'pick_here':
                self.pick_here()
                return
            if cmd == 'place_here':
                if self.place_here():
                    self.status(f'DONE - total {time.time() - self.t0:.1f} s')
                return
            # combined commands
            if cmd in ('all', 'pick'):
                if not self.phase_pick():
                    return
            if cmd in ('all', 'place'):
                if not self.has_object:
                    self.get_logger().warn('place requested but pick was not done (continuing anyway)')
                if not self.phase_place():
                    return
                self.status(f'DONE - total {time.time() - self.t0:.1f} s')
        finally:
            self.busy = False

    def phase_pick(self):
        if not self.p('skip_nav_to_a'):
            self.status('navigating to A')
            if not self.navigate(self.p('pose_a')):
                return False
        return self.pick_here()

    def pick_here(self):
        self.status('parking to pick marker')
        if not self.park(self.p('pick_marker_id')):
            return False
        self.status('picking')
        if not self.arm('pick_target'):
            return False
        self.has_object = True
        self.backoff(self.p('backoff_after_pick'))
        self.status(f'pick done ({time.time() - self.t0:.1f} s)')
        return True

    def go_to_c(self):
        via = list(self.p('via_c'))
        n = len(via) // 3
        for i in range(n):
            wp = via[3 * i: 3 * i + 3]
            self.status(f'navigating to C via point {i + 1}/{n} {wp}')
            if not self.navigate(wp):
                return False
        self.status('navigating to C')
        return self.navigate(self.p('pose_c'))

    def phase_place(self):
        if not self.go_to_c():
            return False
        return self.place_here()

    def place_here(self):
        self.status('parking to place marker')
        if not self.park(self.p('place_marker_id')):
            return False
        self.status('placing')
        if not self.arm('place_target'):
            return False
        self.has_object = False
        self.backoff(self.p('backoff_after_place'))
        return True

    # ---------------- building blocks ----------------
    def navigate(self, xy_yaw) -> bool:
        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.status('FAIL: navigate_to_pose server not available')
            return False
        goal = NavigateToPose.Goal()
        goal.pose = self.make_pose(*xy_yaw)

        fut = self.nav_client.send_goal_async(goal)
        if not self.wait_future(fut, 10.0):
            self.status('FAIL: nav goal send timeout')
            return False
        handle = fut.result()
        if not handle.accepted:
            self.status('FAIL: nav goal rejected')
            return False
        self.nav_goal_handle = handle

        res_fut = handle.get_result_async()
        if not self.wait_future(res_fut, self.p('nav_timeout')):
            handle.cancel_goal_async()
            self.status('FAIL: nav timeout')
            return False
        self.nav_goal_handle = None
        if res_fut.result().status != GoalStatus.STATUS_SUCCEEDED:
            self.status(f'FAIL: nav status {res_fut.result().status}')
            return False
        return True

    def park(self, marker_id) -> bool:
        self.parking_event.clear()          # clear BEFORE triggering (avoid stale True)
        self.marker_pub.publish(Int32(data=int(marker_id)))
        if not self.parking_event.wait(timeout=self.p('parking_timeout')):
            self.marker_pub.publish(Int32(data=-1))     # cancel aruco_parking
            self.status(f'FAIL: parking to marker {marker_id} timeout')
            return False
        return True

    def arm(self, command) -> bool:
        self.arm_event.clear()
        self.arm_pub.publish(String(data=command))
        if not self.arm_event.wait(timeout=self.p('arm_timeout')):
            self.status(f'FAIL: {command} timeout')
            return False
        return True

    def backoff(self, dist):
        """Drive straight backwards by dist [m] (time based), then stop."""
        dist = float(dist)
        speed = abs(float(self.p('backoff_speed')))
        if dist <= 0.0 or speed <= 0.0:
            return
        self.status(f'backing off {dist:.2f} m')
        tw = Twist()
        tw.linear.x = -speed
        end = time.time() + dist / speed
        while time.time() < end:
            self.cmd_vel_pub.publish(tw)
            time.sleep(0.05)
        self.cmd_vel_pub.publish(Twist())
        time.sleep(0.3)

    def cancel_nav(self):
        if self.nav_goal_handle is not None:
            self.nav_goal_handle.cancel_goal_async()
            self.status('navigation cancelled')

    # ---------------- utils ----------------
    def p(self, name):
        return self.get_parameter(name).value

    def make_pose(self, x, y, yaw_deg) -> PoseStamped:
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        # stamp left at 0 = "latest available TF" (avoids sim/wall clock mismatch)
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        yaw = math.radians(float(yaw_deg))
        ps.pose.orientation.z = math.sin(yaw / 2.0)
        ps.pose.orientation.w = math.cos(yaw / 2.0)
        return ps

    @staticmethod
    def wait_future(fut, timeout) -> bool:
        end = time.time() + timeout
        while not fut.done():
            if time.time() > end:
                return False
            time.sleep(0.05)
        return True

    def status(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))


def main(args=None):
    rclpy.init(args=args)
    node = FinalCore()
    try:
        rclpy.spin(node)        # mission runs in its own thread, so callbacks keep flowing
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()