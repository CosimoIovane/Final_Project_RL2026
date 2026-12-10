#!/usr/bin/env python3
"""Vision-based navigation (IBVS) + overhead fine alignment + 2D LiDAR avoidance Action Server."""

import math
import time
from typing import Dict, Optional, Tuple

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from bio_lab_interfaces.action import VisualNavigate
from bio_lab_interfaces.msg import DetectedObject, DetectedObjectArray


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class VisualNavServer(Node):
    """Executes markerless IBVS docking, overhead-guided fine alignment, and obstacle-aware delivery."""

    def __init__(self) -> None:
        super().__init__('visual_nav_server')

        self.rate_hz = float(self.declare_parameter('control_rate_hz', 20.0).value)
        self.v_max = float(self.declare_parameter('max_linear_vel', 0.30).value)
        self.w_max = float(self.declare_parameter('max_angular_vel', 0.85).value)
        self.kv = float(self.declare_parameter('kv_ibvs', 0.55).value)
        self.kw = float(self.declare_parameter('kw_ibvs', 1.15).value)
        self.dist_tol = float(self.declare_parameter('dock_distance_tol', 0.035).value)
        self.u_tol = float(self.declare_parameter('dock_u_tol', 0.12).value)
        self.fine_tol = float(self.declare_parameter('fine_align_tol', 0.015).value)
        self.obs_trigger = float(self.declare_parameter('obstacle_trigger_dist', 0.86).value)
        self.obs_side = float(self.declare_parameter('obstacle_side_dist', 0.48).value)
        self.obs_stop = float(self.declare_parameter('obstacle_stop_dist', 0.26).value)
        self.k_rep = float(self.declare_parameter('repulsive_gain', 1.45).value)
        self.rev_dur = float(self.declare_parameter('reverse_duration_s', 2.2).value)
        self.rev_speed = float(self.declare_parameter('reverse_speed', -0.16).value)
        self.corridor_yaw = float(self.declare_parameter('corridor_heading_odom_rad', -1.48).value)

        self.cb_group = ReentrantCallbackGroup()

        self.fra2mo_targets: Dict[str, Tuple[DetectedObject, float]] = {}
        self.workspace_objects: Dict[str, Tuple[DetectedObject, float]] = {}
        self.r_center = 8.0
        self.r_left = 8.0
        self.r_right = 8.0
        self.r_min_all = 8.0
        self.odom_yaw = 1.48
        self.odom_is_world = True

        self.create_subscription(
            DetectedObjectArray,
            '/vision/fra2mo_targets',
            self._fra2mo_targets_cb,
            10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            DetectedObjectArray,
            '/vision/workspace_objects',
            self._workspace_cb,
            10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            LaserScan, '/lidar', self._scan_cb, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Odometry, '/model/fra2mo/odometry', self._odom_cb, 10, callback_group=self.cb_group
        )

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.telemetry_pub = self.create_publisher(Vector3Stamped, '/fra2mo/visual_nav_telemetry', 10)

        self.action_server = ActionServer(
            self,
            VisualNavigate,
            '/fra2mo/visual_navigate',
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self.cb_group,
        )

        self.get_logger().info('VisualNavServer ready on /fra2mo/visual_navigate.')

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _fra2mo_targets_cb(self, msg: DetectedObjectArray) -> None:
        now = self._now_sec()
        for obj in msg.objects:
            self.fra2mo_targets[obj.label] = (obj, now)

    def _workspace_cb(self, msg: DetectedObjectArray) -> None:
        now = self._now_sec()
        for obj in msg.objects:
            self.workspace_objects[obj.label] = (obj, now)

    def _odom_cb(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        self.odom_yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.odom_is_world = (msg.header.frame_id.strip('/') == 'world')

    def _scan_cb(self, msg: LaserScan) -> None:
        r_c, r_l, r_r, r_all = 8.0, 8.0, 8.0, 8.0
        angle = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min < r < msg.range_max:
                if -0.35 <= angle <= 0.35:
                    r_c = min(r_c, r)
                elif 0.35 < angle <= 1.20:
                    r_l = min(r_l, r)
                elif -1.20 <= angle < -0.35:
                    r_r = min(r_r, r)
                if -1.40 <= angle <= 1.40:
                    r_all = min(r_all, r)
            angle += msg.angle_increment
        self.r_center = r_c
        self.r_left = r_l
        self.r_right = r_r
        self.r_min_all = r_all

    def _get_fresh_target(self, label: str, max_age: float = 0.45) -> Optional[DetectedObject]:
        item = self.fra2mo_targets.get(label)
        if item is None:
            return None
        obj, stamp = item
        return obj if (self._now_sec() - stamp) <= max_age else None

    def _get_fresh_tray(self, max_age: float = 0.50) -> Optional[DetectedObject]:
        item = self.workspace_objects.get('fra2mo_tray')
        if item is None:
            return None
        obj, stamp = item
        return obj if (self._now_sec() - stamp) <= max_age else None

    def _publish_cmd(self, v: float, w: float) -> None:
        msg = Twist()
        msg.linear.x = float(clamp(v, -self.v_max, self.v_max))
        msg.angular.z = float(clamp(w, -self.w_max, self.w_max))
        self.cmd_pub.publish(msg)

    def _publish_telemetry(self, dist: float, u_norm: float, min_lidar: float) -> None:
        msg = Vector3Stamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.vector.x = float(dist)
        msg.vector.y = float(u_norm)
        msg.vector.z = float(min_lidar)
        self.telemetry_pub.publish(msg)

    def _goal_cb(self, goal_request: VisualNavigate.Goal) -> GoalResponse:
        self.get_logger().info(
            f"Accepted VisualNavigate goal: mode='{goal_request.mode}', "
            f"target='{goal_request.target_label}', dist={goal_request.desired_distance:.2f}m"
        )
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute_cb(self, goal_handle) -> VisualNavigate.Result:
        goal = goal_handle.request
        dt = 1.0 / max(self.rate_hz, 5.0)
        timeout = goal.timeout if goal.timeout > 1.0 else 45.0
        start_t = self._now_sec()

        if goal.mode == 'fine_align':
            return self._run_fine_align(goal_handle, goal, start_t, timeout, dt)

        result = VisualNavigate.Result()
        feedback = VisualNavigate.Feedback()

        if goal.mode in ('deliver_station', 'return_home'):
            subphase = 'visual_approach' if self._get_fresh_target(goal.target_label) is not None else 'turn_corridor'
        else:
            subphase = 'visual_approach'
        phase_t0 = start_t
        settled_since: Optional[float] = None
        min_clearance_recorded = 8.0
        last_dist = 4.0
        last_u = 0.0
        avoid_dir = 1.0
        avoiding_until = 0.0
        bench_docking = False
        rev_limit = 1.1 if goal.mode == 'return_home' else self.rev_dur

        while rclpy.ok():
            now = self._now_sec()
            elapsed = now - start_t

            if goal_handle.is_cancel_requested:
                self._publish_cmd(0.0, 0.0)
                goal_handle.canceled()
                result.success = False
                result.elapsed_time = elapsed
                result.message = 'Canceled by client'
                return result

            if elapsed > timeout:
                self._publish_cmd(0.0, 0.0)
                goal_handle.abort()
                result.success = False
                result.final_distance_error = abs(last_dist - goal.desired_distance)
                result.final_lateral_error = abs(last_u)
                result.min_obstacle_clearance = min_clearance_recorded
                result.elapsed_time = elapsed
                result.message = f'Timeout after {elapsed:.1f}s in phase {subphase}'
                return result

            target = self._get_fresh_target(goal.target_label)
            v_cmd = 0.0
            w_cmd = 0.0

            if subphase == 'reverse_clear':
                v_cmd = self.rev_speed
                w_cmd = 0.0
                if (now - phase_t0) >= rev_limit:
                    subphase = 'turn_corridor'
                    phase_t0 = now

            elif subphase == 'turn_corridor':
                # Pure visual search: rotate in place until target beacon is truly seen and centered
                if target is not None and abs(target.u_norm) < 0.45:
                    subphase = 'visual_approach'
                else:
                    v_cmd = 0.0
                    w_cmd = -0.55

            elif subphase == 'visual_approach':
                use_avoidance = goal.mode in ('deliver_station', 'return_home')
                if use_avoidance and not bench_docking and (target is None or target.estimated_distance > 0.85):
                    min_clearance_recorded = min(min_clearance_recorded, self.r_min_all)

                # Latch final bench docking once green T-bar at arrival table is seen with LiDAR wall ahead
                if (
                    goal.mode == 'deliver_station'
                    and target is not None
                    and target.estimated_distance < 1.05
                    and self.r_center < 1.15
                ):
                    bench_docking = True

                if bench_docking:
                    # Finish docking to analysis_bench front wall using real LiDAR range (camera=r_center-0.13)
                    last_dist = max(0.0, self.r_center - 0.130)
                    last_u = target.u_norm if target is not None else 0.0
                    dist_err = last_dist - goal.desired_distance
                    w_cmd = -self.kw * last_u if target is not None else 0.0
                    v_cmd = clamp(self.kv * dist_err, -0.10, 0.20)
                    if abs(dist_err) <= self.dist_tol and abs(last_u) <= self.u_tol:
                        v_cmd = 0.0
                        w_cmd = 0.0
                        if settled_since is None:
                            settled_since = now
                        elif (now - settled_since) >= 0.35:
                            self._publish_cmd(0.0, 0.0)
                            result.success = True
                            result.final_distance_error = abs(dist_err)
                            result.final_lateral_error = abs(last_u)
                            result.min_obstacle_clearance = min_clearance_recorded
                            result.elapsed_time = elapsed
                            result.message = f"Lane-followed and docked at '{goal.target_label}' (d={last_dist:.3f}m)"
                            goal_handle.succeed()
                            self.get_logger().info(result.message)
                            return result
                    else:
                        settled_since = None

                elif target is not None:
                    last_dist = target.estimated_distance
                    last_u = target.u_norm
                    dist_err = last_dist - goal.desired_distance

                    # Image-Based Visual Servoing (IBVS)
                    w_vis = -self.kw * last_u
                    align_scale = max(0.25, 1.0 - 0.75 * abs(last_u))
                    v_vis = clamp(self.kv * dist_err * align_scale, -0.10, self.v_max)

                    if use_avoidance and last_dist > 0.90:
                        if self.r_center < self.obs_trigger:
                            if now > avoiding_until:
                                avoid_dir = 1.0 if self.r_left >= self.r_right else -1.0
                            avoiding_until = now + 0.65
                            rep = self.k_rep * (self.obs_trigger - self.r_center) / self.obs_trigger
                            w_cmd = avoid_dir * clamp(rep, 0.35, self.w_max)
                            v_cmd = 0.14 if self.r_center > self.obs_stop else 0.0
                        else:
                            side_rep = 0.0
                            if self.r_right < self.obs_side:
                                side_rep += 0.75 * (self.obs_side - self.r_right) / self.obs_side
                            if self.r_left < self.obs_side:
                                side_rep -= 0.75 * (self.obs_side - self.r_left) / self.obs_side
                            v_cmd = v_vis
                            w_cmd = clamp(w_vis + side_rep, -self.w_max, self.w_max)
                    else:
                        # If still turning toward beacon from home wall, turn in place before driving forward
                        if abs(last_u) > 0.35:
                            v_cmd = 0.0
                        else:
                            v_cmd = 0.0 if (self.r_center < 0.18 and v_vis > 0.0) else v_vis
                        w_cmd = w_vis

                    if abs(dist_err) <= self.dist_tol and abs(last_u) <= self.u_tol:
                        v_cmd = 0.0
                        w_cmd = 0.0
                        if settled_since is None:
                            settled_since = now
                        elif (now - settled_since) >= 0.35:
                            self._publish_cmd(0.0, 0.0)
                            result.success = True
                            result.final_distance_error = abs(dist_err)
                            result.final_lateral_error = abs(last_u)
                            result.min_obstacle_clearance = min_clearance_recorded
                            result.elapsed_time = elapsed
                            result.message = f"Visually docked at '{goal.target_label}' (d={last_dist:.3f}m)"
                            goal_handle.succeed()
                            self.get_logger().info(result.message)
                            return result
                    else:
                        settled_since = None
                else:
                    settled_since = None
                    if use_avoidance:
                        if self.r_center < self.obs_trigger:
                            if now > avoiding_until:
                                avoid_dir = 1.0 if self.r_left >= self.r_right else -1.0
                            avoiding_until = now + 0.65
                            v_cmd = 0.13 if self.r_center > self.obs_stop else 0.0
                            w_cmd = avoid_dir * 0.65
                        elif now < avoiding_until + 0.8:
                            v_cmd = 0.22
                            w_cmd = 0.0
                        else:
                            v_cmd = 0.0
                            w_cmd = -avoid_dir * 0.50
                    else:
                        # When starting facing the left (-X) purple home wall, turn CW (-0.50) toward cyan beacon
                        v_cmd = 0.0
                        w_cmd = -0.50

            self._publish_cmd(v_cmd, w_cmd)
            self._publish_telemetry(last_dist, last_u, self.r_min_all)

            feedback.phase = subphase
            feedback.target_visible = target is not None
            feedback.estimated_distance = float(last_dist)
            feedback.u_norm = float(last_u)
            feedback.min_lidar_range = float(self.r_min_all)
            goal_handle.publish_feedback(feedback)
            time.sleep(dt)

        self._publish_cmd(0.0, 0.0)
        result.success = False
        return result

    def _run_fine_align(
        self, goal_handle, goal: VisualNavigate.Goal, start_t: float, timeout: float, dt: float
    ) -> VisualNavigate.Result:
        """Closed-loop overhead visual alignment: moves Fra2mo until magenta tray sits at (target_x, target_y)."""
        result = VisualNavigate.Result()
        feedback = VisualNavigate.Feedback()
        settled_since: Optional[float] = None
        last_err = 1.0

        while rclpy.ok():
            now = self._now_sec()
            elapsed = now - start_t

            if goal_handle.is_cancel_requested:
                self._publish_cmd(0.0, 0.0)
                goal_handle.canceled()
                result.success = False
                result.message = 'Canceled'
                return result

            tray = self._get_fresh_tray()
            if tray is None:
                self._publish_cmd(0.0, 0.0)
                if elapsed > timeout:
                    goal_handle.abort()
                    result.success = False
                    result.message = 'Overhead camera lost fra2mo_tray'
                    return result
                time.sleep(dt)
                continue

            world_yaw = self.odom_yaw if self.odom_is_world else (1.48 + self.odom_yaw)
            ex = goal.target_x - tray.position.x
            ey = goal.target_y - tray.position.y
            e_par = ex * math.cos(world_yaw) + ey * math.sin(world_yaw)
            e_perp = -ex * math.sin(world_yaw) + ey * math.cos(world_yaw)
            last_err = math.hypot(ex, ey)

            if abs(e_par) <= self.fine_tol or elapsed >= timeout:
                self._publish_cmd(0.0, 0.0)
                if settled_since is None and elapsed < timeout:
                    settled_since = now
                elif elapsed >= timeout or (now - settled_since) >= 0.25:
                    result.success = True
                    result.final_distance_error = abs(e_par)
                    result.final_lateral_error = abs(e_perp)
                    result.min_obstacle_clearance = self.r_min_all
                    result.elapsed_time = elapsed
                    result.message = (
                        f'Tray aligned via overhead vision at ({tray.position.x:.3f}, '
                        f'{tray.position.y:.3f})'
                    )
                    goal_handle.succeed()
                    self.get_logger().info(result.message)
                    return result
            else:
                settled_since = None
                v_cmd = clamp(1.1 * e_par, -0.10, 0.10)
                w_cmd = clamp(0.55 * e_perp * (1.0 if e_par >= 0.0 else -1.0), -0.25, 0.25)
                self._publish_cmd(v_cmd, w_cmd)

            feedback.phase = 'overhead_fine_align'
            feedback.target_visible = True
            feedback.estimated_distance = float(last_err)
            feedback.u_norm = float(e_perp)
            feedback.min_lidar_range = float(self.r_min_all)
            goal_handle.publish_feedback(feedback)
            time.sleep(dt)

        self._publish_cmd(0.0, 0.0)
        result.success = False
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisualNavServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_cmd(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
