#!/usr/bin/env python3
#
# Copyright 2025 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Authors: Leon Jung, Gilbert, ChanHyeong Lee
# Modified for the final project (same algorithm as the original, see below):
#   - every distance / speed / gain is a ROS parameter
#   - marker "freshness": a marker counts as seen only when a NEW detection arrives
#     (the original kept using the last TF forever after the marker left the image)
#   - marker lost during the final approach -> drive the remaining distance on odometry
#   - marker lost during alignment -> go back to searching
#   - lateral offset already small -> skip the "move nearby" manoeuvre
#   - optional LiDAR front stop
#   - /target_marker_id = -1 cancels parking
#   - fixed: set_init() no longer creates duplicate timers / TF buffers
#
# Sequence (top view, same as the original aruco_parking.py):
#   search  : turn in place until the marker is detected
#   align   : turn to face the marker
#   nearby  : turn 90 deg, drive to the marker's normal line, turn back   (skipped if close to it)
#   park    : drive towards the marker until it is parking_distance ahead (base_link x)
#   retry   : back off and do align/nearby/park once more (optional)

import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_msgs.msg import Int32
import tf2_ros


class ArUcoParking(Node):

    def __init__(self):
        super().__init__('aruco_parking')

        # ---------------- parameters ----------------
        p = self.declare_parameter
        p('parking_distance', 0.26)      # stop when marker is this far ahead of base_link [m]
        p('straight_speed', 0.2)         # 'nearby' straight segment [m/s]
        p('track_speed', 0.1)            # final approach [m/s]
        p('back_speed', 0.1)             # retry back-off [m/s]
        p('search_turn_speed', 0.3)      # turn speed while searching [rad/s]
        p('search_direction', 1.0)       # +1: counter-clockwise (original), -1: clockwise
        p('kp_turn', 1.0)
        p('kp_track', 0.6)
        p('max_angular', 1.0)            # clamp [rad/s]
        p('align_tolerance', 0.01)       # [rad]
        p('turn_tolerance', 0.05)        # [rad] for the 90 deg turns
        p('skip_nearby_lateral', 0.03)   # skip 'nearby' if lateral offset < this [m]
        p('retry_parking', True)         # do the second pass like the original
        p('retry_backoff', 0.1)          # back-off distance before the second pass [m]
        p('marker_lost_timeout', 0.5)    # no new detection for this long = lost [s]
        p('search_after_lost', 3.0)      # align/park: wait this long for the marker before searching again [s]
        p('confirm_detections', 2)       # after stopping, wait for this many NEW detections before trusting it
        p('base_frame', 'base_link')
        p('use_scan_stop', False)        # check /scan front values first (arm may hit the LiDAR)
        p('scan_stop_range', 0.20)       # stop if a front LiDAR range is below this [m]
        p('scan_front_half_angle', 10.0)  # front sector half width [deg]

        # ---------------- ROS interfaces ----------------
        self.create_subscription(Odometry, '/odom', self.get_robot_odom, QoSProfile(depth=10))
        self.create_subscription(Int32, '/target_marker_id', self.marker_id_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', QoSProfile(depth=10))
        self.pub_is_completed_parking = self.create_publisher(Bool, '/is_parking_completed', 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # robot odometry (theta is accumulated, no wrap)
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_theta = 0.0
        self.prev_raw_theta = None

        # marker (in base_link)
        self.marker_frame = None
        self.marker_x = 0.0
        self.marker_y = 0.0
        self.marker_theta = 0.0
        self.last_marker_stamp = None
        self.last_seen_time = None

        self.det_theta = 0.0            # robot_theta when the last detection arrived
        self.det_xy = (0.0, 0.0)        # robot position when the last detection arrived
        self.detect_count = 0           # number of detections so far
        self.confirm_from = None        # detect_count when the robot stopped to confirm alignment
        self.state_count = 0            # detect_count when the current state started
        self.state_time = None          # time when the current state started

        self.front_blocked = False
        self.state = 'idle'
        self.reset_sequence()

        self.create_timer(0.1, self.update_marker)
        self.create_timer(0.1, self.run)
        self.get_logger().info('aruco_parking ready - waiting for /target_marker_id')

    # ================= callbacks =================
    def p(self, name):
        return self.get_parameter(name).value

    def marker_id_callback(self, msg):
        if msg.data < 0:
            if self.state != 'idle':
                self.get_logger().info('Parking cancelled')
            self.stop()
            self.marker_frame = None
            self.state = 'idle'
            return
        self.marker_frame = f'ar_marker_{msg.data}'
        # ignore detections that happened before this request
        self.last_marker_stamp = self._lookup_stamp()
        self.last_seen_time = None
        self.reset_sequence()
        self.set_state('search')
        self.get_logger().info(f'Start parking to {self.marker_frame}')

    def get_robot_odom(self, msg):
        q = msg.pose.pose.orientation
        raw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[2]
        if self.prev_raw_theta is not None:
            d = raw - self.prev_raw_theta
            d = math.atan2(math.sin(d), math.cos(d))
            self.robot_theta += d
        else:
            self.robot_theta = raw
        self.prev_raw_theta = raw
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

    def scan_callback(self, msg):
        if not self.p('use_scan_stop'):
            self.front_blocked = False
            return
        half = math.radians(self.p('scan_front_half_angle'))
        limit = self.p('scan_stop_range')
        blocked = False
        for i, r in enumerate(msg.ranges):
            if not (msg.range_min < r < msg.range_max):
                continue
            a = msg.angle_min + i * msg.angle_increment
            a = math.atan2(math.sin(a), math.cos(a))
            if abs(a) <= half and r < limit:
                blocked = True
                break
        self.front_blocked = blocked

    def _lookup_stamp(self):
        if self.marker_frame is None:
            return None
        try:
            t = self.tf_buffer.lookup_transform(
                self.p('base_frame'), self.marker_frame, rclpy.time.Time())
            return (t.header.stamp.sec, t.header.stamp.nanosec)
        except Exception:
            return None

    def update_marker(self):
        """Read the marker TF; only a new stamp counts as a fresh detection."""
        if self.marker_frame is None:
            return
        try:
            t = self.tf_buffer.lookup_transform(
                self.p('base_frame'), self.marker_frame, rclpy.time.Time())
        except Exception:
            return
        stamp = (t.header.stamp.sec, t.header.stamp.nanosec)
        if stamp == self.last_marker_stamp:
            return
        self.last_marker_stamp = stamp
        self.last_seen_time = self.get_clock().now()

        q = t.transform.rotation
        yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[2]
        theta = (yaw + math.pi / 2.0) % (2 * math.pi)       # same convention as the original
        self.marker_x = t.transform.translation.x
        self.marker_y = t.transform.translation.y
        self.marker_theta = theta - math.pi
        self.det_theta = self.robot_theta       # heading at the moment we received this detection
        self.det_xy = (self.robot_x, self.robot_y)
        self.detect_count += 1

    def lost_for(self):
        if self.last_seen_time is None:
            return 1e9
        return (self.get_clock().now() - self.last_seen_time).nanoseconds * 1e-9

    def marker_fresh(self):
        return self.lost_for() < self.p('marker_lost_timeout')

    def bearing_now(self):
        """Marker bearing corrected by how much the robot has turned since that detection.
        The camera image arrives late (Wi-Fi), so without this the robot keeps turning on an
        old bearing, overshoots, loses the marker and falls back to search."""
        b = math.atan2(self.marker_y, self.marker_x) - (self.robot_theta - self.det_theta)
        return math.atan2(math.sin(b), math.cos(b))

    def marker_x_now(self):
        """Marker distance ahead, minus how far the robot drove since that detection."""
        dx = self.robot_x - self.det_xy[0]
        dy = self.robot_y - self.det_xy[1]
        driven = dx * math.cos(self.det_theta) + dy * math.sin(self.det_theta)
        return self.marker_x - driven

    def time_in_state(self):
        if self.state_time is None:
            return 0.0
        return (self.get_clock().now() - self.state_time).nanoseconds * 1e-9

    # ================= state machine =================
    def set_state(self, s):
        if s != self.state:
            self.get_logger().info(f'[parking] {self.state} -> {s}')
            self.state_count = self.detect_count
            self.state_time = self.get_clock().now()
            self.confirm_from = None
        self.state = s

    def reset_sequence(self):
        self.nearby_step = 'initial_turn'
        self.triggered = False
        self.retried = False
        self.seg_start = None           # (x, y) where a distance segment started
        self.seg_length = 0.0

    def run(self):
        s = self.state
        if s == 'idle':
            return
        elif s == 'search':
            self.do_search()
        elif s == 'align':
            self.do_align()
        elif s == 'nearby':
            self.do_nearby()
        elif s == 'park':
            self.do_park()
        elif s == 'blind':
            self.do_blind()
        elif s == 'retry':
            self.do_retry()
        elif s == 'done':
            self.stop()
            self.pub_is_completed_parking.publish(Bool(data=True))
            self.get_logger().info('Parking completed')
            self.marker_frame = None
            self.set_state('idle')

    def do_search(self):
        if self.marker_fresh():
            self.stop()
            self.set_state('align')
        else:
            self.cmd(0.0, self.p('search_direction') * self.p('search_turn_speed'))

    def do_align(self):
        if self.detect_count == self.state_count:
            # no detection since entering align (e.g. right after retry / blind):
            # stand still and wait for a new image instead of searching immediately
            self.stop()
            if self.time_in_state() > self.p('search_after_lost'):
                if self.retried:
                    # second pass, marker still too close to see: never spin in front of the shelf.
                    # drive back the distance we backed off and keep the first-pass result.
                    self.get_logger().warn('second pass: marker not visible - return to first-pass spot')
                    self.seg_start = (self.robot_x, self.robot_y)
                    self.seg_length = self.p('retry_backoff')
                    self.set_state('blind')
                else:
                    self.get_logger().warn('no marker after waiting - search again')
                    self.set_state('search')
            return
        if self.lost_for() > self.p('search_after_lost'):
            self.set_state('search')            # seen here, then really gone -> search again
            return
        if not self.marker_fresh():
            self.stop()                          # briefly lost -> stop and wait, don't spin
            self.confirm_from = None
            return
        bearing = self.bearing_now()
        if abs(bearing) >= self.p('align_tolerance'):
            self.confirm_from = None
            self.cmd(0.0, self.p('kp_turn') * bearing)
            return
        # within tolerance: stop and wait for detections taken AFTER stopping
        self.stop()
        if self.confirm_from is None:
            self.confirm_from = self.detect_count
            return
        if self.detect_count - self.confirm_from < self.p('confirm_detections'):
            return
        if abs(math.atan2(self.marker_y, self.marker_x)) >= self.p('align_tolerance'):
            self.confirm_from = None             # fresh image says not aligned yet -> keep turning
            return
        if True:
            lateral = abs(self.marker_x * math.sin(self.marker_theta))
            if lateral < self.p('skip_nearby_lateral'):
                self.get_logger().info(f'lateral {lateral:.3f} m small - skip nearby')
                self.set_state('park')
            else:
                self.nearby_step = 'initial_turn'
                self.triggered = False
                self.set_state('nearby')

    def do_nearby(self):
        """Same geometry as the original seq_move_nearby_parking_lot()."""
        if self.nearby_step == 'initial_turn':
            if not self.triggered:
                self.triggered = True
                self.init_robot_theta = self.robot_theta
                self.init_x = self.robot_x
                self.init_y = self.robot_y
                self.init_marker_theta = self.marker_theta
                self.init_marker_x = self.marker_x
            t0 = self.init_marker_theta
            turned = self.robot_theta - self.init_robot_theta
            if t0 < 0.0:
                d = (math.pi / 2.0) + t0 - turned
            elif t0 > 0.0:
                d = -(math.pi / 2.0) + t0 - turned
            else:
                d = 0.0
            d = -d
            self.cmd(0.0, -self.p('kp_turn') * d)
            if abs(d) < self.p('turn_tolerance'):
                self.stop()
                self.nearby_step = 'go_straight'
                self.triggered = False

        elif self.nearby_step == 'go_straight':
            dist = math.hypot(self.robot_x - self.init_x, self.robot_y - self.init_y)
            desired = self.init_marker_x * abs(math.sin(self.init_marker_theta))
            if desired - dist < 0.01 or self.front_blocked:
                self.stop()
                self.nearby_step = 'turn_back'
            else:
                self.cmd(self.p('straight_speed'), 0.0)

        elif self.nearby_step == 'turn_back':
            if not self.triggered:
                self.triggered = True
                self.init_robot_theta = self.robot_theta
            turned = self.robot_theta - self.init_robot_theta
            if self.init_marker_theta < 0.0:
                d = -(math.pi / 2.0) + turned
            elif self.init_marker_theta > 0.0:
                d = (math.pi / 2.0) + turned
            else:
                d = 0.0
            self.cmd(0.0, -self.p('kp_turn') * d)
            if abs(d) < self.p('turn_tolerance'):
                self.stop()
                self.triggered = False
                self.nearby_step = 'initial_turn'
                self.set_state('park')

    def do_park(self):
        if self.front_blocked:
            self.get_logger().warn('LiDAR front stop')
            self.finish_pass()
            return
        if not self.marker_fresh():
            if self.detect_count == self.state_count:
                # no detection since entering park (e.g. right after 'nearby') -> wait, don't use old data
                self.stop()
                if self.time_in_state() > self.p('search_after_lost'):
                    self.set_state('search')
                return
            # drive the remaining distance on odometry
            self.seg_start = (self.robot_x, self.robot_y)
            self.seg_length = max(0.0, self.marker_x_now() - self.p('parking_distance'))
            self.get_logger().warn(f'marker lost - blind {self.seg_length:.3f} m')
            self.set_state('blind')
            return
        if self.marker_x_now() < self.p('parking_distance'):
            self.finish_pass()
            return
        self.cmd(self.p('track_speed'), self.p('kp_track') * self.bearing_now())

    def do_blind(self):
        if self.marker_fresh():
            self.set_state('park')
            return
        traveled = math.hypot(self.robot_x - self.seg_start[0], self.robot_y - self.seg_start[1])
        if traveled >= self.seg_length or self.front_blocked:
            self.finish_pass()
        else:
            self.cmd(self.p('track_speed'), 0.0)

    def finish_pass(self):
        self.stop()
        if self.p('retry_parking') and not self.retried:
            self.seg_start = (self.robot_x, self.robot_y)
            self.set_state('retry')
        else:
            self.set_state('done')

    def do_retry(self):
        traveled = math.hypot(self.robot_x - self.seg_start[0], self.robot_y - self.seg_start[1])
        if traveled >= self.p('retry_backoff'):
            self.stop()
            self.retried = True
            self.set_state('align')
            return
        w = 0.0
        if self.marker_fresh():
            w = -0.6 * math.atan2(self.marker_y, self.marker_x)   # same as original fn_go_back
        self.cmd(-self.p('back_speed'), w)

    # ================= motion helpers =================
    def cmd(self, v, w):
        if v > 0.0 and self.front_blocked:
            v = 0.0
        lim = self.p('max_angular')
        w = max(-lim, min(lim, w))
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub_cmd_vel.publish(t)

    def stop(self):
        self.pub_cmd_vel.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = ArUcoParking()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()