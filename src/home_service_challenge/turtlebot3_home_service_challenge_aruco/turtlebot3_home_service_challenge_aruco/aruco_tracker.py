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
# Author: ChanHyeong Lee
# Modified for the final project:
#   - camera topics / image type / dictionary / frame are parameters
#   - raw sensor_msgs/Image support (camera_ros on the real kit publishes /camera/image_raw)
#   - optional debug image (/aruco/image) to check detection range in rqt_image_view / RViz
#   - OpenCV API fallback (ArucoDetector / solvePnP) for newer OpenCV versions

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import Image
from tf2_ros import TransformBroadcaster


# Defaults per launch_mode. Any parameter left as '' falls back to these.
DEFAULTS = {
    'simulation': {
        'image_topic': '/pi_camera/image_raw/compressed',
        'camera_info_topic': '/pi_camera/camera_info',
        'image_type': 'compressed',
    },
    'actual': {
        'image_topic': '/camera/image_raw',          # camera_ros (Lecture 08)
        'camera_info_topic': '/camera/camera_info',
        'image_type': 'raw',
    },
}


class ArUcoTracker(Node):

    def __init__(self):
        super().__init__('aruco_tracker')

        self.declare_parameter('launch_mode', 'simulation')
        self.declare_parameter('marker_size', 0.088)              # black square side [m]
        self.declare_parameter('marker_dict', 'DICT_5X5_250')     # e.g. DICT_4X4_50 (Lecture 08)
        self.declare_parameter('image_topic', '')
        self.declare_parameter('camera_info_topic', '')
        self.declare_parameter('image_type', '')                  # 'raw' | 'compressed'
        self.declare_parameter('camera_frame', 'camera_rgb_frame')
        self.declare_parameter('publish_debug_image', True)

        launch_mode = self.get_parameter('launch_mode').value
        if launch_mode not in DEFAULTS:
            self.get_logger().warn(f'unknown launch_mode {launch_mode}, using simulation')
            launch_mode = 'simulation'
        d = DEFAULTS[launch_mode]

        def param_or_default(name):
            v = self.get_parameter(name).value
            return v if v else d[name]

        self.marker_size = float(self.get_parameter('marker_size').value)
        self.marker_dict_id = self.get_parameter('marker_dict').value
        self.camera_frame = self.get_parameter('camera_frame').value
        self.publish_debug = bool(self.get_parameter('publish_debug_image').value)
        image_topic = param_or_default('image_topic')
        info_topic = param_or_default('camera_info_topic')
        self.image_type = param_or_default('image_type')

        self.get_logger().info(
            f'mode={launch_mode} image={image_topic} ({self.image_type}) info={info_topic} '
            f'dict={self.marker_dict_id} size={self.marker_size} frame={self.camera_frame}')

        self.sub_camera_info = self.create_subscription(
            CameraInfo, info_topic, self.camera_info_callback, qos_profile_sensor_data)

        if self.image_type == 'raw':
            self.sub_camera_image = self.create_subscription(
                Image, image_topic, self.raw_image_callback, qos_profile_sensor_data)
        else:
            self.sub_camera_image = self.create_subscription(
                CompressedImage, image_topic, self.compressed_image_callback,
                qos_profile_sensor_data)

        self.debug_pub = self.create_publisher(Image, '/aruco/image', 1)

        self.camera_info_msg = None
        self.intrinsic_mat = None
        self.distortion = None

        dict_id = getattr(cv2.aruco, self.marker_dict_id)
        self.marker_dict = cv2.aruco.getPredefinedDictionary(dict_id)
        if hasattr(cv2.aruco, 'DetectorParameters_create'):
            self.ar_param = cv2.aruco.DetectorParameters_create()
        else:
            self.ar_param = cv2.aruco.DetectorParameters()
        # OpenCV >= 4.7 has the ArucoDetector class; older versions use detectMarkers()
        self.detector = None
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.detector = cv2.aruco.ArucoDetector(self.marker_dict, self.ar_param)

        # 3D corners of a marker (centre origin, z out of the marker) for solvePnP
        h = self.marker_size / 2.0
        self.obj_points = np.array(
            [[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]], dtype=np.float32)

        self.bridge = CvBridge()
        self.br = TransformBroadcaster(self)
        self.warned_no_info = False

    def camera_info_callback(self, camera_info_msg):
        k = np.array(camera_info_msg.k)
        if not np.any(k):
            self.get_logger().warn('camera_info K is all zeros - camera not calibrated!')
            return
        self.camera_info_msg = camera_info_msg
        self.intrinsic_mat = np.reshape(k, (3, 3))
        self.distortion = np.array(camera_info_msg.d)
        self.get_logger().info(f'camera_info received: fx={k[0]:.1f} fy={k[4]:.1f}')
        self.destroy_subscription(self.sub_camera_info)

    def raw_image_callback(self, img_msg: Image):
        if not self._has_info():
            return
        cv_gray = self.bridge.imgmsg_to_cv2(img_msg, desired_encoding='mono8')
        self.tracking_markers(cv_gray, img_msg.header.stamp)

    def compressed_image_callback(self, img_msg: CompressedImage):
        if not self._has_info():
            return
        np_arr = np.frombuffer(img_msg.data, dtype=np.uint8)
        cv_gray = cv2.imdecode(np_arr, cv2.IMREAD_GRAYSCALE)
        self.tracking_markers(cv_gray, img_msg.header.stamp)

    def _has_info(self):
        if self.camera_info_msg is None:
            if not self.warned_no_info:
                self.get_logger().warn('No camera info yet')
                self.warned_no_info = True
            return False
        return True

    def detect(self, cv_gray):
        if self.detector is not None:
            return self.detector.detectMarkers(cv_gray)
        return cv2.aruco.detectMarkers(cv_gray, self.marker_dict, parameters=self.ar_param)

    def estimate_pose(self, corner):
        """Return (rvec, tvec) of one marker, each shape (3,)."""
        if hasattr(cv2.aruco, 'estimatePoseSingleMarkers'):
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                [corner], self.marker_size, self.intrinsic_mat, self.distortion)
            return rvecs[0][0], tvecs[0][0]
        ok, rvec, tvec = cv2.solvePnP(
            self.obj_points, corner.reshape(4, 2).astype(np.float32),
            self.intrinsic_mat, self.distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        return rvec.flatten(), tvec.flatten()

    def tracking_markers(self, cv_gray, stamp):
        corners, marker_ids, _ = self.detect(cv_gray)

        if self.publish_debug and self.debug_pub.get_subscription_count() > 0:
            dbg = cv2.cvtColor(cv_gray, cv2.COLOR_GRAY2BGR)
            if marker_ids is not None:
                cv2.aruco.drawDetectedMarkers(dbg, corners, marker_ids)
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(dbg, encoding='bgr8'))

        if marker_ids is None:
            return

        R_corr = Rotation.from_euler('xyz', [-np.pi/2, 0, -np.pi/2]).as_matrix()

        for i, marker_id in enumerate(marker_ids.flatten()):
            rvec, tvec = self.estimate_pose(corners[i])

            R_marker, _ = cv2.Rodrigues(rvec)
            R_corrected = R_corr @ R_marker
            t_corrected = R_corr @ tvec
            quat = Rotation.from_matrix(R_corrected).as_quat()

            t_msg = TransformStamped()
            t_msg.header.stamp = stamp
            t_msg.header.frame_id = self.camera_frame
            t_msg.child_frame_id = f'ar_marker_{marker_id}'
            t_msg.transform.translation.x = float(t_corrected[0])
            t_msg.transform.translation.y = float(t_corrected[1])
            t_msg.transform.translation.z = float(t_corrected[2])
            t_msg.transform.rotation.x = float(quat[0])
            t_msg.transform.rotation.y = float(quat[1])
            t_msg.transform.rotation.z = float(quat[2])
            t_msg.transform.rotation.w = float(quat[3])

            self.br.sendTransform(t_msg)


def main():
    rclpy.init()
    node = ArUcoTracker()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
