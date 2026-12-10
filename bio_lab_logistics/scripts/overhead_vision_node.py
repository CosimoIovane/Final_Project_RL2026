#!/usr/bin/env python3
"""Markerless overhead vision node: detects red/yellow/blue lab vials and Fra2mo magenta tray via OpenCV HSV."""

import math
import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from cv_bridge import CvBridge

from bio_lab_interfaces.msg import DetectedObject, DetectedObjectArray


class OverheadVisionNode(Node):
    """Detects lab vials and Fra2mo carrier tray without fiducial markers and deprojects to 3D world."""

    def __init__(self) -> None:
        super().__init__('overhead_vision_node')

        self.cam_x = float(self.declare_parameter('camera_x', 0.0).value)
        self.cam_y = float(self.declare_parameter('camera_y', 0.0).value)
        self.cam_z = float(self.declare_parameter('camera_z', 1.40).value)
        self.vial_z = float(self.declare_parameter('vial_top_z', 0.200).value)
        self.tray_z = float(self.declare_parameter('fra2mo_tray_z', 0.191).value)
        self.min_area = float(self.declare_parameter('min_area_px', 120.0).value)
        self.default_hfov = float(self.declare_parameter('default_hfov', 1.05).value)
        self.publish_debug = bool(self.declare_parameter('publish_debug_image', True).value)

        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        self.bridge = CvBridge()
        self.kernel = np.ones((5, 5), np.uint8)

        # (label, hsv_ranges, plane_z, bgr_color, roi_y_mode)
        self.targets = [
            (
                'vial_red',
                [
                    (np.array([0, 115, 75]), np.array([12, 255, 255])),
                    (np.array([168, 115, 75]), np.array([180, 255, 255])),
                ],
                self.vial_z,
                (40, 40, 255),
                'north',
            ),
            (
                'vial_yellow',
                [(np.array([20, 115, 95]), np.array([40, 255, 255]))],
                self.vial_z,
                (0, 220, 255),
                'north',
            ),
            (
                'vial_blue',
                [(np.array([105, 115, 75]), np.array([132, 255, 255]))],
                self.vial_z,
                (255, 110, 30),
                'north',
            ),
            (
                'fra2mo_tray',
                [(np.array([140, 105, 75]), np.array([166, 255, 255]))],
                self.tray_z,
                (240, 40, 240),
                'south',
            ),
        ]

        self.info_sub = self.create_subscription(
            CameraInfo, '/overhead_camera/camera_info', self._info_cb, 10
        )
        self.img_sub = self.create_subscription(
            Image, '/overhead_camera/image_raw', self._image_cb, 10
        )
        self.det_pub = self.create_publisher(
            DetectedObjectArray, '/vision/workspace_objects', 10
        )
        self.debug_pub = self.create_publisher(
            Image, '/vision/overhead_debug', 10
        )

        self.get_logger().info('OverheadVisionNode ready (markerless HSV + pinhole 3D).')

    def _info_cb(self, msg: CameraInfo) -> None:
        if msg.k[0] > 1.0 and msg.k[4] > 1.0:
            self.fx = float(msg.k[0])
            self.fy = float(msg.k[4])
            self.cx = float(msg.k[2])
            self.cy = float(msg.k[5])

    def _ensure_intrinsics(self, width: int, height: int) -> None:
        if self.fx is None:
            f = (width / 2.0) / math.tan(self.default_hfov / 2.0)
            self.fx = f
            self.fy = f
            self.cx = width / 2.0
            self.cy = height / 2.0

    def _image_cb(self, msg: Image) -> None:
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().warn(f'cv_bridge conversion failed: {exc}')
            return

        h, w = frame.shape[:2]
        self._ensure_intrinsics(w, h)

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        debug_img = frame.copy() if self.publish_debug else None

        out = DetectedObjectArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'world'

        for label, bounds_list, plane_z, draw_bgr, roi_mode in self.targets:
            mask = np.zeros((h, w), dtype=np.uint8)
            for low, high in bounds_list:
                mask = cv2.bitwise_or(mask, cv2.inRange(hsv, low, high))

            # Optional half-plane ROI: vials start on north rack (v < cy), Fra2mo approaches from south (v > cy)
            if roi_mode == 'south':
                mask[: int(h * 0.45), :] = 0

            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue

            best = max(contours, key=cv2.contourArea)
            area = float(cv2.contourArea(best))
            if area < self.min_area:
                continue

            moments = cv2.moments(best)
            if moments['m00'] <= 1e-6:
                continue

            u = moments['m10'] / moments['m00']
            v = moments['m01'] / moments['m00']
            x_bb, y_bb, w_bb, h_bb = cv2.boundingRect(best)

            perim = max(cv2.arcLength(best, True), 1.0)
            circularity = min(1.0, (4.0 * math.pi * area) / (perim * perim))

            # Overhead camera mounted at (0, 0, cam_z, rpy=[0, pi/2, pi/2]) -> +u=+X, -v=+Y
            depth = self.cam_z - plane_z
            x_world = self.cam_x + (u - self.cx) * depth / self.fx
            y_world = self.cam_y - (v - self.cy) * depth / self.fy

            det = DetectedObject()
            det.header = out.header
            det.label = label
            det.position.x = float(x_world)
            det.position.y = float(y_world)
            det.position.z = float(plane_z)
            det.u_norm = float((u - self.cx) / (w / 2.0))
            det.v_norm = float((v - self.cy) / (h / 2.0))
            det.apparent_width_px = float(w_bb)
            det.estimated_distance = float(depth)
            det.area_px = area
            det.confidence = float(circularity)
            out.objects.append(det)

            if debug_img is not None:
                cv2.rectangle(debug_img, (x_bb, y_bb), (x_bb + w_bb, y_bb + h_bb), draw_bgr, 2)
                cv2.circle(debug_img, (int(u), int(v)), 4, (255, 255, 255), -1)
                cv2.putText(
                    debug_img,
                    f'{label} ({x_world:.2f},{y_world:.2f})',
                    (max(4, x_bb - 15), max(18, y_bb - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    draw_bgr,
                    2,
                )

        self.det_pub.publish(out)

        if debug_img is not None:
            cv2.putText(
                debug_img,
                'MARKERLESS OVERHEAD VISION (LAB VIALS + FRA2MO TRAY)',
                (10, 22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.50,
                (255, 255, 255),
                2,
            )
            dbg = self.bridge.cv2_to_imgmsg(debug_img, encoding='bgr8')
            dbg.header = msg.header
            self.debug_pub.publish(dbg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OverheadVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
