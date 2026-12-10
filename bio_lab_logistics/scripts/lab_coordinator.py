#!/usr/bin/env python3
"""Collaborative Lab Mission Coordinator (SampleMission Action Server + CSV KPI Recorder)."""

import csv
import math
import os
import subprocess
import threading
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import Point, PointStamped, Vector3Stamped

from bio_lab_interfaces.action import MoveCartesian, SampleMission, VisualNavigate
from bio_lab_interfaces.msg import DetectedObject, DetectedObjectArray
from bio_lab_interfaces.srv import SetGripper


def make_point(x: float, y: float, z: float) -> Point:
    p = Point()
    p.x = float(x)
    p.y = float(y)
    p.z = float(z)
    return p


class _MissionCanceled(Exception):
    """Raised when the client cancels SampleMission mid-execution."""


def wait_future(future, timeout: float = 60.0):
    done = threading.Event()
    future.add_done_callback(lambda _f: done.set())
    if not done.wait(timeout=timeout):
        return None
    return future.result()


class LabCoordinator(Node):
    """Coordinates parallel execution and closed-loop collaborative handover between Armando and Fra2mo."""

    def __init__(self) -> None:
        super().__init__('lab_coordinator')

        self.default_color = str(self.declare_parameter('default_vial_color', 'red').value)
        self.auto_start = bool(self.declare_parameter('auto_start', True).value)
        self.auto_start_delay = float(self.declare_parameter('auto_start_delay_s', 6.0).value)
        self.default_fine_align = bool(self.declare_parameter('enable_fine_alignment', False).value)
        self.record_metrics = bool(self.declare_parameter('record_metrics', True).value)
        self.metrics_dir = str(self.declare_parameter('metrics_dir', '/tmp').value)

        self.vial_mass = float(self.declare_parameter('vial_mass_kg', 0.05).value)
        self.handover_dock_dist = float(self.declare_parameter('handover_dock_dist_m', 0.090).value)
        self.station_dock_dist = float(self.declare_parameter('station_dock_dist_m', 0.25).value)
        self.home_dock_dist = float(self.declare_parameter('home_dock_dist_m', 0.44).value)
        self.auto_return_home = bool(self.declare_parameter('auto_return_home', True).value)
        self.handover_x = float(self.declare_parameter('handover_target_x', 0.0).value)
        self.handover_y = float(self.declare_parameter('handover_target_y', -0.205).value)
        self.grasp_z = float(self.declare_parameter('grasp_z_m', 0.222).value)
        self.place_z = float(self.declare_parameter('place_z_m', 0.252).value)

        self.cb_group = ReentrantCallbackGroup()
        self._nav_lock = threading.Lock()
        self._active_nav_goals = []
        self.vial_on_fra2mo: Optional[str] = None
        self.last_handover_err: float = 0.0

        self.workspace_objects: Dict[str, Tuple[DetectedObject, float]] = {}
        self.arm_err = (0.0, 0.0, 0.0)
        self.ee_pos = (0.0, 0.0, 0.0)
        self.fra2mo_tel = (0.0, 0.0, 8.0)

        self.logging_active = False
        self.log_t0 = 0.0
        self.telemetry_rows: List[Tuple[float, ...]] = []

        self.create_subscription(
            DetectedObjectArray,
            '/vision/workspace_objects',
            self._workspace_cb,
            10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            Vector3Stamped,
            '/armando/cartesian_error',
            self._arm_err_cb,
            10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            PointStamped,
            '/armando/ee_position',
            self._ee_pos_cb,
            10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            Vector3Stamped,
            '/fra2mo/visual_nav_telemetry',
            self._fra2mo_tel_cb,
            10,
            callback_group=self.cb_group,
        )

        self.live_target_pub = self.create_publisher(PointStamped, '/armando/live_target', 10)

        self.arm_client = ActionClient(
            self, MoveCartesian, '/armando/move_cartesian', callback_group=self.cb_group
        )
        self.nav_client = ActionClient(
            self, VisualNavigate, '/fra2mo/visual_navigate', callback_group=self.cb_group
        )
        self.gripper_client = self.create_client(
            SetGripper, '/lab/set_gripper', callback_group=self.cb_group
        )
        self.self_client = ActionClient(
            self, SampleMission, '/lab/sample_mission', callback_group=self.cb_group
        )

        self.mission_server = ActionServer(
            self,
            SampleMission,
            '/lab/sample_mission',
            execute_callback=self._execute_mission,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self.cb_group,
        )

        self.create_timer(0.1, self._record_sample, callback_group=self.cb_group)

        if self.auto_start:
            self._auto_timer = self.create_timer(
                self.auto_start_delay, self._trigger_auto_mission, callback_group=self.cb_group
            )

        self.get_logger().info(
            f"LabCoordinator ready (default_vial_color='{self.default_color}', auto_start={self.auto_start})."
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _workspace_cb(self, msg: DetectedObjectArray) -> None:
        now = self._now_sec()
        for obj in msg.objects:
            self.workspace_objects[obj.label] = (obj, now)

    def _arm_err_cb(self, msg: Vector3Stamped) -> None:
        self.arm_err = (msg.vector.x, msg.vector.y, msg.vector.z)

    def _ee_pos_cb(self, msg: PointStamped) -> None:
        p = msg.point
        self.ee_pos = (p.x, p.y, p.z)

    def _fra2mo_tel_cb(self, msg: Vector3Stamped) -> None:
        self.fra2mo_tel = (msg.vector.x, msg.vector.y, msg.vector.z)

    def _record_sample(self) -> None:
        if not self.logging_active:
            return
        t = self._now_sec() - self.log_t0
        self.telemetry_rows.append(
            (
                t,
                self.arm_err[0],
                self.arm_err[1],
                self.arm_err[2],
                self.ee_pos[0],
                self.ee_pos[1],
                self.ee_pos[2],
                self.fra2mo_tel[0],
                self.fra2mo_tel[1],
                self.fra2mo_tel[2],
            )
        )

    def _save_metrics_csv(self, color: str) -> Optional[str]:
        if not self.record_metrics or not self.telemetry_rows:
            return None
        os.makedirs(self.metrics_dir, exist_ok=True)
        out_path = os.path.join(self.metrics_dir, f'lab_mission_metrics_{color}.csv')
        with open(out_path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    'time_s',
                    'arm_pos_err_m',
                    'arm_vel_err_mps',
                    'arm_torque_norm_nm',
                    'ee_x_m',
                    'ee_y_m',
                    'ee_z_m',
                    'fra2mo_beacon_dist_m',
                    'fra2mo_u_norm',
                    'fra2mo_min_lidar_m',
                ]
            )
            writer.writerows(self.telemetry_rows)
        return out_path

    def _trigger_auto_mission(self) -> None:
        self._auto_timer.cancel()
        threading.Thread(target=self._send_self_goal, daemon=True).start()

    def _send_self_goal(self) -> None:
        self.get_logger().info(f"Auto-starting SampleMission for vial_color='{self.default_color}'...")
        if not self.self_client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error('SampleMission server not ready.')
            return
        goal = SampleMission.Goal()
        goal.vial_color = self.default_color
        goal.enable_fine_alignment = self.default_fine_align
        self.self_client.send_goal_async(goal)

    def _wait_for_object(self, label: str, timeout: float = 12.0) -> Optional[DetectedObject]:
        t0 = time.monotonic()
        while (time.monotonic() - t0) < timeout and rclpy.ok():
            item = self.workspace_objects.get(label)
            if item is not None:
                obj, stamp = item
                if (self._now_sec() - stamp) <= 0.6:
                    return obj
            time.sleep(0.1)
        return None

    def _place_vial_on_analysis_bench(self, vial_model: str, color: str) -> None:
        """Simulate human/station unloading by moving delivered vial onto the analysis bench."""
        y_slots = {'red': -0.38, 'yellow': -0.50, 'blue': -0.62}
        y_pos = y_slots.get(color, -0.50)
        req = (
            f'name: "{vial_model}", '
            f'position: {{ x: 3.46, y: {y_pos:.2f}, z: 0.465 }}, '
            f'orientation: {{ x: 0.0, y: 0.0, z: 0.0, w: 1.0 }}'
        )
        try:
            subprocess.run(
                [
                    'ign', 'service', '-s', '/world/bio_lab/set_pose',
                    '--reqtype', 'ignition.msgs.Pose',
                    '--reptype', 'ignition.msgs.Boolean',
                    '--timeout', '2000',
                    '--req', req,
                ],
                check=False,
                capture_output=True,
                text=True,
            )
            self.get_logger().info(f"Placed '{vial_model}' onto analysis bench at (3.46, {y_pos:.2f}, 0.465).")
        except Exception as exc:
            self.get_logger().warn(f'Failed to move vial to analysis bench: {exc}')

    def _call_gripper(self, model_name: str, robot_name: str, attach: bool) -> bool:
        if not self.gripper_client.wait_for_service(timeout_sec=5.0):
            return False
        req = SetGripper.Request()
        req.target_model = model_name
        req.robot_name = robot_name
        req.attach = attach
        res = wait_future(self.gripper_client.call_async(req), timeout=5.0)
        return bool(res is not None and res.success)

    def _register_nav_goal(self, gh) -> None:
        if gh is not None:
            with self._nav_lock:
                self._active_nav_goals.append(gh)

    def _unregister_nav_goal(self, gh) -> None:
        if gh is not None:
            with self._nav_lock:
                self._active_nav_goals = [g for g in self._active_nav_goals if g is not gh]

    def _cancel_active_nav(self) -> None:
        with self._nav_lock:
            handles = list(self._active_nav_goals)
        for gh in handles:
            try:
                gh.cancel_goal_async()
            except Exception:
                pass

    def _wait_nav_cancellable(self, future, timeout: float, mission_gh):
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        deadline = time.monotonic() + timeout
        while not done.wait(timeout=0.05):
            if mission_gh is not None and mission_gh.is_cancel_requested:
                self._cancel_active_nav()
                raise _MissionCanceled()
            if time.monotonic() >= deadline:
                return None
        if mission_gh is not None and mission_gh.is_cancel_requested:
            self._cancel_active_nav()
            raise _MissionCanceled()
        return future.result()

    def _move_arm(
        self,
        mode: str,
        x: float,
        y: float,
        z: float,
        duration: float,
        payload_mass: float,
    ) -> Optional[MoveCartesian.Result]:
        if not self.arm_client.wait_for_server(timeout_sec=10.0):
            return None
        goal = MoveCartesian.Goal()
        goal.mode = mode
        goal.target_position = make_point(x, y, z)
        goal.duration = float(duration)
        goal.payload_mass = float(payload_mass)
        gh = wait_future(self.arm_client.send_goal_async(goal), timeout=10.0)
        if gh is None or not gh.accepted:
            return None
        wrapped = wait_future(gh.get_result_async(), timeout=duration + 12.0)
        return wrapped.result if wrapped is not None else None

    def _start_nav_async(
        self,
        mode: str,
        target_label: str,
        desired_distance: float,
        timeout: float = 45.0,
        target_x: float = 0.0,
        target_y: float = -0.175,
        cancellable_by_mission: bool = False,
    ):
        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            return None
        goal = VisualNavigate.Goal()
        goal.mode = mode
        goal.target_label = target_label
        goal.desired_distance = float(desired_distance)
        goal.target_x = float(target_x)
        goal.target_y = float(target_y)
        goal.timeout = float(timeout)
        gh = wait_future(self.nav_client.send_goal_async(goal), timeout=10.0)
        if gh is None or not gh.accepted:
            return None
        res_fut = gh.get_result_async()
        if cancellable_by_mission:
            self._register_nav_goal(gh)
            res_fut.add_done_callback(lambda _f, handle=gh: self._unregister_nav_goal(handle))
        return res_fut

    def _goal_cb(self, goal_request: SampleMission.Goal) -> GoalResponse:
        if goal_request.vial_color not in ('red', 'yellow', 'blue'):
            self.get_logger().warn(f"Invalid vial_color '{goal_request.vial_color}'.")
            return GoalResponse.REJECT
        if self.vial_on_fra2mo is not None and goal_request.vial_color != self.vial_on_fra2mo:
            self.get_logger().warn(
                f"Fra2mo is already carrying 'vial_{self.vial_on_fra2mo}'. "
                f"Send vial_color='{self.vial_on_fra2mo}' first to complete delivery."
            )
            return GoalResponse.REJECT
        self.get_logger().info(
            f"Accepted SampleMission: vial_color='{goal_request.vial_color}'"
            + (' [RECOVERY RESUME]' if self.vial_on_fra2mo == goal_request.vial_color else '')
        )
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle) -> CancelResponse:
        self.get_logger().warn(
            'Cancel requested on /lab/sample_mission: Armando is non-interruptible and will finish safely; '
            'Fra2mo delivery/navigation will halt.'
        )
        self._cancel_active_nav()
        return CancelResponse.ACCEPT

    def _execute_mission(self, goal_handle) -> SampleMission.Result:
        goal = goal_handle.request
        color = goal.vial_color
        vial_model = f'vial_{color}'
        result = SampleMission.Result()
        fb = SampleMission.Feedback()

        def stage(name: str, progress: float, detail: str) -> None:
            fb.stage = name
            fb.progress = float(progress)
            fb.detail = detail
            goal_handle.publish_feedback(fb)
            self.get_logger().info(f'[{int(progress * 100):3d}%] {name}: {detail}')

        self.arm_client.wait_for_server(timeout_sec=15.0)
        self.nav_client.wait_for_server(timeout_sec=15.0)
        self.gripper_client.wait_for_service(timeout_sec=15.0)

        t0 = self._now_sec()
        self.log_t0 = t0
        self.telemetry_rows.clear()
        self.logging_active = True
        arm_rmses: List[float] = []
        handover_err = self.last_handover_err

        try:
            if self.vial_on_fra2mo == color:
                stage(
                    'recovery_resume',
                    0.80,
                    f"Recovery: '{vial_model}' already on Fra2mo tray; resuming delivery to green bench",
                )
            else:
                # --- 1. MARKERLESS VIAL PERCEPTION ---
                stage('perceive_vial', 0.06, f"Locating markerless '{vial_model}' via overhead vision")
                vial_det = self._wait_for_object(vial_model, timeout=15.0)
                if vial_det is None:
                    raise RuntimeError(f"Could not detect '{vial_model}' in overhead camera.")
                vx, vy = vial_det.position.x, vial_det.position.y
                stage('perceive_vial', 0.12, f"Detected {vial_model} at ({vx:.3f}, {vy:.3f})")

                # --- 2. SIMULTANEOUS COLLABORATION: Fra2mo docks while Armando picks vial ---
                stage('collaborative_approach', 0.18, 'Fra2mo IBVS docking + Armando Cartesian pick in parallel')
                dock_future = self._start_nav_async(
                    mode='dock_handover',
                    target_label='handover_beacon',
                    desired_distance=self.handover_dock_dist,
                    timeout=35.0,
                )
                if dock_future is None:
                    raise RuntimeError('Failed to dispatch Fra2mo dock_handover.')

                r = self._move_arm('move_to', vx, vy, 0.265, 2.2, 0.0)
                if r is None or not r.success:
                    raise RuntimeError('Armando failed pre-grasp approach.')
                arm_rmses.append(r.rmse)

                r = self._move_arm('move_to', vx, vy, self.grasp_z, 1.5, 0.0)
                if r is None or not r.success:
                    raise RuntimeError('Armando failed descending onto vial.')
                arm_rmses.append(r.rmse)

                if not self._call_gripper(vial_model, 'armando', True):
                    raise RuntimeError('Failed to attach vial to Armando.')
                stage('vial_grasped', 0.38, f'Armando grasped {vial_model} (effort + 50g payload FF active)')

                r = self._move_arm('move_to', vx, vy, 0.285, 1.5, self.vial_mass)
                if r is None:
                    raise RuntimeError('Armando failed lifting vial.')
                arm_rmses.append(r.rmse)

                # Safe +X Cartesian arc pauses slightly retracted so Armando does not occlude Fra2mo's tray in overhead view
                r = self._move_arm('move_to', self.handover_x, -0.11, 0.34, 2.8, self.vial_mass)
                if r is None:
                    raise RuntimeError('Armando failed moving to handover hover.')
                arm_rmses.append(r.rmse)

                stage('sync_handover', 0.52, 'Waiting for Fra2mo IBVS docking completion')
                dock_res = wait_future(dock_future, timeout=35.0)
                if dock_res is None or not dock_res.result.success:
                    raise RuntimeError('Fra2mo failed visual docking.')

                # --- 3. CLOSED-LOOP COLLABORATIVE FINE ALIGNMENT (OPTIONAL) ---
                if goal.enable_fine_alignment:
                    stage(
                        'collaborative_fine_align',
                        0.60,
                        'Closed-loop overhead alignment: Fra2mo aligns tray while Armando tracks live',
                    )
                    tray0 = self._wait_for_object('fra2mo_tray', timeout=5.0)
                    tx0 = tray0.position.x if tray0 else self.handover_x
                    ty0 = tray0.position.y if tray0 else self.handover_y

                    track_goal = MoveCartesian.Goal()
                    track_goal.mode = 'track'
                    track_goal.target_position = make_point(tx0, ty0, 0.31)
                    track_goal.duration = 12.0
                    track_goal.payload_mass = self.vial_mass
                    track_gh = wait_future(self.arm_client.send_goal_async(track_goal), timeout=5.0)

                    align_future = self._start_nav_async(
                        mode='fine_align',
                        target_label='fra2mo_tray',
                        desired_distance=0.0,
                        timeout=14.0,
                        target_x=self.handover_x,
                        target_y=self.handover_y,
                    )

                    while align_future is not None and not align_future.done() and rclpy.ok():
                        live_tray = self._wait_for_object('fra2mo_tray', timeout=0.3)
                        if live_tray is not None:
                            ps = PointStamped()
                            ps.header.frame_id = 'world'
                            ps.point = make_point(
                                max(-0.08, min(0.08, live_tray.position.x)),
                                max(-0.212, min(-0.15, live_tray.position.y)),
                                0.31,
                            )
                            self.live_target_pub.publish(ps)
                        time.sleep(0.08)

                    if track_gh is not None and track_gh.accepted:
                        wait_future(track_gh.cancel_goal_async(), timeout=3.0)

                time.sleep(0.25)
                final_tray = self._wait_for_object('fra2mo_tray', timeout=6.0)
                px = max(-0.08, min(0.08, final_tray.position.x if final_tray else self.handover_x))
                py = max(-0.212, min(-0.15, final_tray.position.y if final_tray else self.handover_y))

                stage('adaptive_handover', 0.70, f'Placing vial onto measured tray center ({px:.3f}, {py:.3f})')
                r = self._move_arm('move_to', px, py, 0.285, 1.5, self.vial_mass)
                if r is not None:
                    arm_rmses.append(r.rmse)

                r = self._move_arm('move_to', px, py, self.place_z, 2.2, self.vial_mass)
                if r is None or not r.success:
                    raise RuntimeError('Armando failed lowering vial onto Fra2mo tray.')
                arm_rmses.append(r.rmse)
                handover_err = math.hypot(self.ee_pos[0] - px, self.ee_pos[1] - py)
                self.last_handover_err = handover_err

                # Synchronized DetachableJoint handoff: lock onto Fra2mo first, then release Armando
                if not self._call_gripper(vial_model, 'fra2mo', True):
                    raise RuntimeError('Failed to lock vial onto Fra2mo tray.')
                if not self._call_gripper(vial_model, 'armando', False):
                    raise RuntimeError('Failed to release vial from Armando.')
                self.vial_on_fra2mo = color

                stage('handover_complete', 0.78, f'Vial transferred to Fra2mo (err={handover_err * 1000:.1f}mm)')
                r = self._move_arm('move_to', px, py, 0.34, 1.5, 0.0)
                if r is not None:
                    arm_rmses.append(r.rmse)

                stage('arm_returning_home', 0.81, 'Fra2mo waiting while Armando returns safely to Home')
                r_home = self._move_arm('home', 0.0, 0.0, 0.0, 2.2, 0.0)
                if r_home is not None:
                    arm_rmses.append(r_home.rmse)

                # If mission was canceled during pick/handover: Armando is at home, leave Fra2mo holding vial
                if goal_handle.is_cancel_requested:
                    raise _MissionCanceled()

            # --- 4. ANALYSIS STATION DELIVERY (Fra2mo turns in place to find green, no reverse) ---
            stage(
                'deliver_station',
                0.85,
                'Fra2mo turning in place to locate green beacon and delivering (IBVS + LiDAR avoidance)',
            )
            deliver_future = self._start_nav_async(
                mode='deliver_station',
                target_label='analysis_beacon',
                desired_distance=self.station_dock_dist,
                timeout=45.0,
                cancellable_by_mission=True,
            )

            deliver_res = self._wait_nav_cancellable(deliver_future, 45.0, goal_handle)
            if deliver_res is None or not deliver_res.result.success:
                raise RuntimeError('Fra2mo failed delivery to analysis station.')

            min_clearance = deliver_res.result.min_obstacle_clearance

            # --- 5. STATION UNLOAD + VISION-BASED RETURN TO PURPLE HOME WALL ---
            stage('station_unload', 0.89, f'Unloading {vial_model} onto analysis bench')
            self._call_gripper(vial_model, 'fra2mo', False)
            self.vial_on_fra2mo = None
            time.sleep(0.8)
            self._place_vial_on_analysis_bench(vial_model, color)

            if self.auto_return_home:
                stage('return_home', 0.93, 'Fra2mo returning to purple home wall and waiting facing it')
                ret_future = self._start_nav_async(
                    mode='return_home',
                    target_label='home_beacon',
                    desired_distance=self.home_dock_dist,
                    timeout=55.0,
                    cancellable_by_mission=True,
                )
                ret_res = self._wait_nav_cancellable(ret_future, 55.0, goal_handle)
                if ret_res is None or not ret_res.result.success:
                    raise RuntimeError('Fra2mo failed returning to purple home beacon.')
                min_clearance = min(min_clearance, ret_res.result.min_obstacle_clearance)

            total_time = self._now_sec() - t0
            mean_rmse = sum(arm_rmses) / max(len(arm_rmses), 1)

            self.logging_active = False
            csv_path = self._save_metrics_csv(color)

            kpi_ok = (
                mean_rmse < 0.025
                and handover_err < 0.030
                and min_clearance > 0.18
                and total_time < 120.0
            )
            summary = (
                f"LAB MISSION {'PASS' if kpi_ok else 'WARN'} | vial={color} | "
                f"time={total_time:.1f}s | arm_RMSE={mean_rmse * 1000:.1f}mm | "
                f"handover_err={handover_err * 1000:.1f}mm | min_lidar={min_clearance:.2f}m"
                + (f' | csv={csv_path}' if csv_path else '')
            )
            stage('mission_complete', 1.0, summary)

            result.success = True
            result.total_time = float(total_time)
            result.arm_rmse = float(mean_rmse)
            result.handover_error = float(handover_err)
            result.min_obstacle_clearance = float(min_clearance)
            result.summary = summary
            goal_handle.succeed()
            return result

        except _MissionCanceled:
            self._cancel_active_nav()
            self.logging_active = False
            self._save_metrics_csv(color)
            result.success = False
            result.total_time = self._now_sec() - t0
            result.summary = (
                f"Mission canceled cleanly: Armando returned Home; Fra2mo stopped"
                + (f" carrying '{vial_model}'." if self.vial_on_fra2mo else '.')
            )
            self.get_logger().warn(result.summary)
            goal_handle.canceled()
            return result

        except Exception as exc:
            self.logging_active = False
            self._save_metrics_csv(color)
            result.success = False
            result.total_time = self._now_sec() - t0
            result.summary = f'Mission aborted: {exc}'
            self.get_logger().error(result.summary)
            goal_handle.abort()
            return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LabCoordinator()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
