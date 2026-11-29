#!/usr/bin/env python3
"""Project RPLIDAR scan points onto the YOLOE overlay image.

Subscribes the coloured detection overlay (or resized_image if pointed at
it), transforms each /scan point from laser_frame into the IMX577 optical
frame, projects through the cam0_stream1 intrinsics, draws one dot per
return, and republishes.

  in  : image_topic (sensor_msgs/Image, default yoloe/overlay — the
        detection-annotated 640x640 stream; resized_image works too and
        publishes even with zero detections)
        scan_topic  (sensor_msgs/LaserScan, default /scan)
  out : output_topic (sensor_msgs/Image, default yoloe/overlay_lidar)

The IMX577 has no URDF frame, so this node broadcasts the static
base_link -> cam0_stream1 transform itself from the cam_* params below.
Defaults measured on qb3rt-20 (2026-11-29): optical centre at
base_link + (85, 81, 149) mm — same height/orientation as the OV9282 mount
position shifted 6.5 cm LEFT (+y), camera axis level (the OV9282's 35.3 deg
tilt is specific to its mount, the IMX577 views horizontally).

The image is a non-uniform stretch of the 1920x1080 sensor frame to 640x640
(CvTensorCommonProcessNode resize, verified: no letterbox bars), so u and v
get independent scale factors.
"""

import math
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from tf2_ros import (
    Buffer,
    StaticTransformBroadcaster,
    TransformException,
    TransformListener,
)
from geometry_msgs.msg import TransformStamped


def _quat_to_mat(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


# Jet ramp LUT, index 0 = near (red) .. 255 = far (blue); BGR for cv2.
_RANGE_LUT = cv2.applyColorMap(
    np.arange(256, dtype=np.uint8).reshape(256, 1)[::-1], cv2.COLORMAP_JET
).reshape(256, 3)


def _range_colour(r, r_max):
    t = min(max(r / r_max, 0.0), 1.0)
    b, g, rr = _RANGE_LUT[int(t * 255)]
    return int(b), int(g), int(rr)


class LidarOverlay(Node):
    def __init__(self):
        super().__init__("lidar_overlay")

        self.declare_parameter("image_topic", "/yoloe/overlay")
        self.declare_parameter("output_topic", "/yoloe/overlay_lidar")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("camera_info_topic", "/cam0_stream1_camera_info")
        self.declare_parameter("tf_parent_frame", "base_link")
        # Optical-frame extrinsic (x right / y down / z fwd) relative to
        # tf_parent_frame. Tune live: ros2 param set + restart, or pass at
        # launch. -pi/2 roll & yaw = level forward-facing optical frame.
        self.declare_parameter("cam_x", 0.085)
        self.declare_parameter("cam_y", 0.081)
        self.declare_parameter("cam_z", 0.149)
        self.declare_parameter("cam_roll", -math.pi / 2)
        self.declare_parameter("cam_pitch", 0.0)
        self.declare_parameter("cam_yaw", -math.pi / 2)
        # Fallback intrinsics (IMX577 cam0 defaults) if camera_info never
        # arrives — then dots are drawn assuming a 1920x1080 -> image stretch.
        self.declare_parameter("fx", 1432.258)
        self.declare_parameter("fy", 1432.258)
        self.declare_parameter("cx", 960.0)
        self.declare_parameter("cy", 540.0)
        self.declare_parameter("src_width", 1920)
        self.declare_parameter("src_height", 1080)
        self.declare_parameter("dot_radius", 3)
        self.declare_parameter("range_max", 4.0)  # colour map far end, metres
        self.declare_parameter("min_z", 0.05)     # drop points behind/near plane

        gp = lambda n: self.get_parameter(n).value
        self._out_topic = gp("output_topic")
        self._radius = int(gp("dot_radius"))
        self._rmax = float(gp("range_max"))
        self._min_z = float(gp("min_z"))

        # Broadcast base_link -> cam optical once; the scan->cam lookup
        # then resolves through the URDF chain (laser_frame -> base_link).
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = gp("tf_parent_frame")
        t.child_frame_id = "cam0_stream1"
        t.transform.translation.x = float(gp("cam_x"))
        t.transform.translation.y = float(gp("cam_y"))
        t.transform.translation.z = float(gp("cam_z"))
        cr, cp, cy_ = (
            float(gp("cam_roll")),
            float(gp("cam_pitch")),
            float(gp("cam_yaw")),
        )
        q = self._rpy_to_quat(cr, cp, cy_)
        (
            t.transform.rotation.x,
            t.transform.rotation.y,
            t.transform.rotation.z,
            t.transform.rotation.w,
        ) = q
        StaticTransformBroadcaster(self).sendTransform(t)
        self._cam_frame = t.child_frame_id

        self._tf = Buffer()
        TransformListener(self._tf, self)

        self._K = np.array(
            [[gp("fx"), 0.0, gp("cx")], [0.0, gp("fy"), gp("cy")], [0, 0, 1]]
        )
        self._src = (int(gp("src_width")), int(gp("src_height")))

        img_qos = QoSProfile(
            depth=5,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self._scans = deque(maxlen=4)
        self.create_subscription(
            LaserScan, gp("scan_topic"), self._on_scan,
            rclpy.qos.qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo, gp("camera_info_topic"), self._on_info, img_qos
        )
        self._pub = self.create_publisher(Image, self._out_topic, img_qos)
        self.create_subscription(
            Image, gp("image_topic"), self._on_image, img_qos
        )
        self.get_logger().info(
            f"lidar_overlay: {gp('scan_topic')} + {gp('image_topic')}"
            f" -> {self._out_topic} (cam {self._cam_frame}"
            f" at [{gp('cam_x'):.3f} {gp('cam_y'):.3f} {gp('cam_z'):.3f}])"
        )

    @staticmethod
    def _rpy_to_quat(r, p, y):
        cy, sy = math.cos(y / 2), math.sin(y / 2)
        cp, sp = math.cos(p / 2), math.sin(p / 2)
        cr, sr = math.cos(r / 2), math.sin(r / 2)
        return (
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        )

    def _on_info(self, msg):
        k = np.asarray(msg.k).reshape(3, 3)
        if k[0, 0] > 0:
            self._K = k
            self._src = (msg.width, msg.height)

    def _on_scan(self, msg):
        self._scans.append(msg)

    def _latest_scan(self, stamp):
        if not self._scans:
            return None
        best = min(
            self._scans,
            key=lambda s: abs(
                (Time.from_msg(s.header.stamp) - Time.from_msg(stamp)).nanoseconds
            ),
        )
        return best

    def _on_image(self, msg):
        scan = self._latest_scan(msg.header.stamp)
        if scan is None:
            return
        cam_frame = msg.header.frame_id or self._cam_frame
        try:
            tf = self._tf.lookup_transform(
                cam_frame, scan.header.frame_id, Time()
            )
        except TransformException as e:
            self.get_logger().warn(f"tf {cam_frame}<-{scan.header.frame_id}: {e}",
                                   throttle_duration_sec=5.0)
            return

        q = tf.transform.rotation
        R = _quat_to_mat(q.x, q.y, q.z, q.w)
        tr = np.array([
            tf.transform.translation.x,
            tf.transform.translation.y,
            tf.transform.translation.z,
        ])

        r = np.asarray(scan.ranges)
        ang = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
        r, ang = r[ok], ang[ok]
        if not len(r):
            return
        pl = np.stack([r * np.cos(ang), r * np.sin(ang),
                       np.zeros_like(r)], axis=1)
        pc = pl @ R.T + tr
        front = pc[:, 2] > self._min_z
        pc, r = pc[front], r[front]
        if not len(r):
            return

        su = msg.width / self._src[0]
        sv = msg.height / self._src[1]
        u = (self._K[0, 0] * pc[:, 0] / pc[:, 2] + self._K[0, 2]) * su
        v = (self._K[1, 1] * pc[:, 1] / pc[:, 2] + self._K[1, 2]) * sv
        inside = (u >= 0) & (u < msg.width) & (v >= 0) & (v < msg.height)

        bgr = msg.encoding != "bgr8"
        img = np.frombuffer(msg.data, np.uint8).reshape(
            msg.height, msg.step // 3, 3
        )[:, : msg.width]
        if bgr:
            img = img[:, :, ::-1]
        img = np.ascontiguousarray(img)
        for uu, vv, rr in zip(u[inside], v[inside], r[inside]):
            cv2.circle(
                img, (int(uu), int(vv)), self._radius,
                _range_colour(rr, self._rmax), -1, cv2.LINE_AA,
            )
        if bgr:
            img = img[:, :, ::-1]

        out = Image()
        out.header = msg.header
        out.encoding = msg.encoding
        out.height, out.width = msg.height, msg.width
        out.step = msg.width * 3
        out.data = np.ascontiguousarray(img).tobytes()
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LidarOverlay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
