#!/usr/bin/env python3
"""Markerless Fra2mo front-camera vision node: detects Cyan loading beacon & Green analysis beacon."""

import math
import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from cv_bridge import CvBridge

from bio_lab_interfaces.msg import DetectedObject, DetectedObjectArray


class Fra2moVisionNode(Node):
    """Detects visual landmarks without markers for Fra2mo Image-Based Visual Servoing (IBVS)."""

    def __init__(self) -> None:
        super().__init__('fra2mo_vision_node')

        self.handover_w = float(self.declare_parameter('handover_beacon_width_m', 0.07).value)
        self.analysis_h = float(self.declare_parameter('analysis_beacon_height_m', 0.070).value)
        self.home_w = float(self.declare_parameter('home_beacon_width_m', 0.24).value)
        self.min_area = float(self.declare_parameter('min_area_px', 100.0).value)
        self.default_hfov = float(self.declare_parameter('default_hfov', 1.15).value)
        self.publish_debug = bool(self.declare_parameter('publish_debug_image', True).value)

        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        self.bridge = CvBridge()
        self.kernel = np.ones((5, 5), np.uint8)

        # (label, low_hsv, high_hsv, phys_size_m, measure_mode ('w'|'floor_lane'), debug_bgr)
        self.beacons = [
            (
                'handover_beacon',
                np.array([82, 115, 75]),
                np.array([102, 255, 255]),
                self.handover_w,
                'w',
                (255, 255, 0),
            ),
            (
                'analysis_beacon',
                np.array([46, 110, 75]),
                np.array([78, 255, 255]),
                self.analysis_h,
                'floor_lane',
                (40, 255, 40),
            ),
            (
                'home_beacon',
                np.array([138, 105, 70]),
                np.array([166, 255, 255]),
                self.home_w,
                'w',
                (230, 40, 220),
            ),
        ]

        self.info_sub = self.create_subscription(
            CameraInfo, '/fra2mo/camera/camera_info', self._info_cb, 10
        )
        self.img_sub = self.create_subscription(
            Image, '/fra2mo/camera/image_raw', self._image_cb, 10
        )
        self.det_pub = self.create_publisher(
            DetectedObjectArray, '/vision/fra2mo_targets', 10
        )
        self.debug_pub = self.create_publisher(
            Image, '/vision/fra2mo_debug', 10
        )

        self.get_logger().info('Fra2moVisionNode ready (markerless HSV beacon detector).')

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
        out.header.frame_id = 'fra2mo_camera_optical_frame'

        if debug_img is not None:
            cv2.line(debug_img, (w // 2, 0), (w // 2, h), (180, 180, 180), 1)

        for label, low, high, phys_size, mode, draw_bgr in self.beacons:
            mask = cv2.inRange(hsv, low, high)
            if mode == 'floor_lane':
                # Look-ahead floor band below horizon (ignores distant clutter, tracks lane on ground)
                mask[: int(h * 0.54), :] = 0
                mask[int(h * 0.92) :, :] = 0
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

            if mode == 'floor_lane':
                # Lane cruising returns virtual dist=2.0 (>0.90 obstacle mode); horizontal T-bar at bench switches to <1.0
                is_t_bar = (w_bb >= 260) and (w_bb >= 3.0 * max(h_bb, 1))
                est_dist = (0.48 * self.fx) / max(float(w_bb), 4.0) if is_t_bar else 2.0
            else:
                est_dist = (phys_size * self.fx) / max(float(w_bb), 4.0)
            u_norm = (u - self.cx) / (w / 2.0)
            v_norm = (v - self.cy) / (h / 2.0)

            det = DetectedObject()
            det.header = out.header
            det.label = label
            det.position.x = float((u - self.cx) * est_dist / self.fx)
            det.position.y = float((v - self.cy) * est_dist / self.fy)
            det.position.z = float(est_dist)
            det.u_norm = float(u_norm)
            det.v_norm = float(v_norm)
            det.apparent_width_px = float(w_bb)
            det.estimated_distance = float(est_dist)
            det.area_px = area
            det.confidence = min(1.0, area / max(float(w_bb * h_bb), 1.0))
            out.objects.append(det)

            if debug_img is not None:
                cv2.rectangle(debug_img, (x_bb, y_bb), (x_bb + w_bb, y_bb + h_bb), draw_bgr, 2)
                cv2.circle(debug_img, (int(u), int(v)), 5, (255, 255, 255), -1)
                cv2.putText(
                    debug_img,
                    f'{label}: d={est_dist:.2f}m u={u_norm:+.2f}',
                    (max(6, x_bb - 10), max(22, y_bb - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.50,
                    draw_bgr,
                    2,
                )

        self.det_pub.publish(out)

        if debug_img is not None:
            cv2.putText(
                debug_img,
                'FRA2MO FRONT MARKERLESS VISION (IBVS)',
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
    node = Fra2moVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
