#!/usr/bin/env python3
"""RMUC_2027 Loopback 追击测试模拟敌车与虚拟云台相机感知脚本（默认开启 camera 模式）。

功能特性：
  1. 默认开启虚拟相机感知模式 (--sensor camera，可随时切换 god 全知直发模式)：
     - 复现 PKA 实车「下位机云台 360° 巡航扫描 + 上位机自瞄发现即锁头」逻辑；
     - 订阅 /map 栅格地图与哨兵实时 TF (map -> base_footprint)，每帧同时检查：
       ① 距离 <= max_range (默认 8.0 m)
       ② 位于云台当前水平视场角 FOV (默认 57.3° ≈ 1.0 rad) 内
       ③ /map 墙体射线无遮挡 (Bresenham LOS)
     - 仅当真实可见时叠加随距离增大的相机 PnP 测距噪声并发布 /tracker/target；
       被墙遮挡或位于视野外时绝不泄露敌车坐标，丢失后凝视 hold_sec (1.0 s) 再恢复 360° 扫描；
     - 同步发布 /sim_gimbal/yaw 驱动 RViz 哨兵 3D 模型云台与工业相机实时旋转。
  2. 在 /sim_enemy/marker 中实时绘制被墙体真实截断的 57° 相机视锥光束（蓝=扫描 / 绿=锁定 / 黄=凝视）
     及敌车可见/遮挡原因标签（LOCKED / HIDDEN:OUT_OF_FOV / HIDDEN:OCCLUDED / HIDDEN:OUT_OF_RANGE）。
  3. 监听 RViz 的 Publish Point (/clicked_point)：鼠标在地图上点哪，敌车就瞬移或平滑走到哪。
  4. 内置 9 个针对 rmuc_2027_01 / rmuc_2027 地图校验过的追击与遮挡场景预设 + 一键 auto_demo 自动演示。
"""

import argparse
import math
import random
import sys
import threading
import time
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point, PointStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rm_interfaces.msg import Target
from std_msgs.msg import ColorRGBA, Float64
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


LEFT_ANCHOR = (3.5, 5.0)
CENTER_ANCHOR = (1.6, 0.0)


def wrap_angle(angle: float) -> float:
    """Wrap angle into [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def angle_in_swept_fov(
    target_angle: float, prev_yaw: float, curr_yaw: float, half_fov: float, sweep_delta: float
) -> bool:
    """Check whether target_angle falls inside [curr_yaw - half_fov, curr_yaw + half_fov]
    or was swept across between prev_yaw and curr_yaw during this tick."""
    if abs(wrap_angle(target_angle - curr_yaw)) <= half_fov:
        return True
    if abs(wrap_angle(target_angle - prev_yaw)) <= half_fov:
        return True
    if abs(sweep_delta) > 1e-6:
        rel = wrap_angle(target_angle - prev_yaw)
        if sweep_delta > 0.0 and 0.0 <= rel <= sweep_delta:
            return True
        if sweep_delta < 0.0 and sweep_delta <= rel <= 0.0:
            return True
    return False


PRESETS = {
    "clear": {
        "desc": "无目标 (tracking=false) -> 云台保持 360° 扫描，哨兵待命/守锚",
        "mode": "clear",
    },
    "near_left": {
        "desc": "左路开阔近敌 (1.8, 5.2), id=3 -> 云台扫到后锁定并触发多圈选点追击",
        "mode": "static",
        "x": 1.8,
        "y": 5.2,
        "id": "3",
    },
    "behind_wall": {
        "desc": "北梯形高地斜墙后盲区藏敌 (7.5, 3.5), id=3 -> 距左锚 4.27m，验证相机视线被墙阻挡不穿墙追击",
        "mode": "static",
        "x": 7.5,
        "y": 3.5,
        "id": "3",
    },
    "corner_los": {
        "desc": "北远隧道口隔墙侧翼遇敌 (5.8, 6.95), id=3 -> 距左锚 3.02m 且锚点处被隔墙遮挡，测试 3.5m 拴绳内绕墙 LOS 选点",
        "mode": "static",
        "x": 5.8,
        "y": 6.95,
        "id": "3",
    },
    "tether_pull": {
        "desc": "警戒圈内/拴绳拉满 (-0.5, 1.0), id=3 -> 距左锚点 5.66m (<=6.0m)，测试拴绳 3.5m 边界截断",
        "mode": "static",
        "x": -0.5,
        "y": 1.0,
        "id": "3",
    },
    "out_of_range": {
        "desc": "超警戒距远敌 (3.2, -1.8), id=3 -> 距左锚点 6.81m (>6.0m，且避开红方堡垒在 8m 相机通视内)，应忽略不追",
        "mode": "static",
        "x": 3.2,
        "y": -1.8,
        "id": "3",
    },
    "patrol_left": {
        "desc": "左路连续机动敌车 (0.8 m/s 沿北翼与隧道隔墙拐角往返) -> 测试云台持续锁头 + 拐角遮挡失锁重捕",
        "mode": "patrol",
        "waypoints": [
            (1.2, 5.6),
            (3.8, 5.8),
            (4.0, 6.95),
            (6.2, 6.95),
            (4.0, 6.95),
            (3.8, 4.0),
        ],
        "speed": 0.8,
        "id": "3",
    },
    "near_center": {
        "desc": "中路堡垒前近敌 (3.0, -0.5), id=4 -> 配合裁判 'outpost 0' 切换前哨倒自由追击模式测跨区追击与失锁返航",
        "mode": "static",
        "x": 3.0,
        "y": -0.5,
        "id": "4",
    },
    "flicker": {
        "desc": "间歇丢帧闪烁敌车 (2.0, 4.8) 每 1.0s 失锁 0.4s -> 测试 1.0s 凝视与丢帧容忍",
        "mode": "flicker",
        "x": 2.0,
        "y": 4.8,
        "id": "3",
        "period": 1.0,
        "drop_duration": 0.4,
    },
    "ignore_eng": {
        "desc": "免追目标 id=2 (工程/重装豁免) 在 (2.5, 5.0) -> 测试 ignore_ids 过滤",
        "mode": "static",
        "x": 2.5,
        "y": 5.0,
        "id": "2",
    },
}

AUTO_DEMO_STAGES = [
    ("near_left", 9.0, "阶段 1/6: 左路近敌 (1.8, 5.2)，验证云台扫描发现 -> 锁头 -> 触发追击"),
    ("patrol_left", 15.0, "阶段 2/6: 连续绕墙机动，验证锁头跟随、无缝抢占与墙角遮挡重捕获"),
    ("behind_wall", 6.0, "阶段 3/6: 敌车藏入斜墙后盲区 (7.5, 3.5)，验证视线阻挡失锁不穿墙"),
    ("tether_pull", 8.0, "阶段 4/6: 敌车转移至 (-0.5, 1.0)，验证重新扫描捕获与 3.5m 拴绳截断"),
    ("flicker", 5.0, "阶段 5/6: 视觉短暂丢帧 (0.4s)，验证云台凝视与 1.0s 容忍不抽搐"),
    ("clear", 6.0, "阶段 6/6: 目标消失，验证 >1.0s 后云台恢复 360° 巡航扫描"),
]


class SimEnemyNode(Node):
    def __init__(
        self,
        topic_name: str,
        frame_id: str,
        rate_hz: float,
        initial_preset: str,
        click_mode: str,
        walk_speed: float,
        sensor_mode: str,
        fov_deg: float,
        max_range: float,
        scan_speed: float,
        track_speed: float,
        hold_sec: float,
        noise_std: float,
        robot_base_frame: str,
    ) -> None:
        super().__init__("sim_enemy_pursuit")
        self._lock = threading.Lock()
        self.frame_id = frame_id
        self.rate_hz = max(rate_hz, 2.0)
        self.dt = 1.0 / self.rate_hz
        self.click_mode = click_mode  # "teleport" or "walk"
        self.default_walk_speed = max(walk_speed, 0.1)
        self.robot_base_frame = robot_base_frame

        # Sensor / virtual gimbal camera parameters (Scheme B)
        self.sensor_mode = sensor_mode  # "camera" (default) or "god"
        self.fov_deg = float(np_clip(fov_deg, 5.0, 360.0))
        self.max_range = max(0.5, float(max_range))
        self.scan_speed = float(scan_speed)  # rad/s (360 deg patrol scan)
        self.track_speed = max(0.5, float(track_speed))  # rad/s (lock-on slew rate)
        self.hold_sec = max(0.0, float(hold_sec))  # gaze hold on target loss
        self.noise_std = max(0.0, float(noise_std))  # base range noise std (m)

        # Virtual gimbal state
        self.gimbal_world_yaw = 0.0
        self.gimbal_state = "SCAN"  # SCAN | LOCK | HOLD
        self.visibility_reason = "NO_TARGET"
        self.last_lock_yaw = 0.0
        self.last_lock_time = -1e9
        self.was_visible = False

        # Robot pose cache (from TF) & static map cache
        self.has_robot_pose = False
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.static_map: Optional[OccupancyGrid] = None
        self.fallback_costmap: Optional[OccupancyGrid] = None

        # Enemy ground-truth state
        self.mode = "clear"
        self.tracking = False
        self.enemy_id = "3"
        self.x = 1.8
        self.y = 5.2
        self.vx = 0.0
        self.vy = 0.0
        self.yaw = 0.0
        self.waypoints: List[Tuple[float, float]] = []
        self.wp_idx = 0
        self.move_speed = 0.8
        self.loop_waypoints = False

        # Flicker state
        self.flicker_period = 1.0
        self.flicker_drop = 0.4
        self.flicker_t0 = time.monotonic()

        # Auto demo state
        self.demo_active = False
        self.demo_idx = 0
        self.demo_stage_start = 0.0

        # TF listener for robot pose
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Publishers & subscribers
        self.pub_target = self.create_publisher(Target, topic_name, 10)
        self.pub_marker = self.create_publisher(MarkerArray, "sim_enemy/marker", 5)
        self.pub_gimbal_yaw = self.create_publisher(Float64, "sim_gimbal/yaw", 10)

        self.sub_clicked = self.create_subscription(
            PointStamped, "/clicked_point", self._on_clicked_point, 10
        )

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.sub_map = self.create_subscription(
            OccupancyGrid, "map", self._on_static_map, map_qos
        )
        self.sub_costmap = self.create_subscription(
            OccupancyGrid, "global_costmap/costmap", self._on_fallback_costmap, 5
        )

        self.apply_preset(initial_preset)
        self.timer = self.create_timer(self.dt, self._on_timer)

    def _on_static_map(self, msg: OccupancyGrid) -> None:
        if msg.data:
            with self._lock:
                self.static_map = msg

    def _on_fallback_costmap(self, msg: OccupancyGrid) -> None:
        if msg.data:
            with self._lock:
                self.fallback_costmap = msg

    def _lookup_robot_pose(self) -> Tuple[bool, float, float, float]:
        candidate_frames = [self.robot_base_frame, "base_footprint", "chassis", "base_link"]
        seen = set()
        for base in candidate_frames:
            if not base or base in seen:
                continue
            seen.add(base)
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.frame_id, base, Time(), timeout=Duration(seconds=0.0)
                )
                rx = float(tf.transform.translation.x)
                ry = float(tf.transform.translation.y)
                q = tf.transform.rotation
                ryaw = quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
                return True, rx, ry, ryaw
            except TransformException:
                continue
        return False, 0.0, 0.0, 0.0

    @staticmethod
    def _world_to_grid(wx: float, wy: float, grid: OccupancyGrid) -> Tuple[bool, int, int]:
        res = float(grid.info.resolution)
        w = int(grid.info.width)
        h = int(grid.info.height)
        if res <= 0.0 or w <= 0 or h <= 0:
            return False, 0, 0
        gx = int(math.floor((wx - float(grid.info.origin.position.x)) / res))
        gy = int(math.floor((wy - float(grid.info.origin.position.y)) / res))
        if 0 <= gx < w and 0 <= gy < h:
            return True, gx, gy
        return False, gx, gy

    @staticmethod
    def _cell_blocked(val: int, is_costmap: bool) -> bool:
        if val < 0:
            return True
        return val >= (99 if is_costmap else 65)

    def _get_active_grid_locked(self) -> Tuple[Optional[OccupancyGrid], bool]:
        if self.static_map is not None:
            return self.static_map, False
        if self.fallback_costmap is not None:
            return self.fallback_costmap, True
        return None, False

    def _has_map_los_locked(self, rx: float, ry: float, ex: float, ey: float) -> bool:
        grid, is_costmap = self._get_active_grid_locked()
        if grid is None:
            return False
        ok0, x0, y0 = self._world_to_grid(rx, ry, grid)
        ok1, x1, y1 = self._world_to_grid(ex, ey, grid)
        if not ok0 or not ok1:
            return False

        res = max(float(grid.info.resolution), 0.01)
        end_margin = max(1, int(math.ceil(0.20 / res)))
        width = int(grid.info.width)
        height = int(grid.info.height)
        data = grid.data

        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        x, y = x0, y0

        while True:
            if x < 0 or x >= width or y < 0 or y >= height:
                return False
            if max(abs(x1 - x), abs(y1 - y)) <= end_margin:
                return True
            if not (x == x0 and y == y0):
                if self._cell_blocked(int(data[y * width + x]), is_costmap):
                    return False
            if x == x1 and y == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy
        return True

    def _cast_fov_ray_locked(self, rx: float, ry: float, angle: float, max_dist: float) -> Tuple[float, float]:
        """Ray-cast from robot camera along angle until hitting a map wall or max_dist."""
        grid, is_costmap = self._get_active_grid_locked()
        ca = math.cos(angle)
        sa = math.sin(angle)
        if grid is None:
            return rx + ca * max_dist, ry + sa * max_dist

        step = max(0.08, float(grid.info.resolution) * 1.5)
        width = int(grid.info.width)
        data = grid.data
        d = step
        last_x, last_y = rx, ry
        while d <= max_dist:
            px = rx + ca * d
            py = ry + sa * d
            ok, gx, gy = self._world_to_grid(px, py, grid)
            if not ok or self._cell_blocked(int(data[gy * width + gx]), is_costmap):
                return last_x, last_y
            last_x, last_y = px, py
            d += step
        return rx + ca * max_dist, ry + sa * max_dist

    def _on_clicked_point(self, msg: PointStamped) -> None:
        cx = float(msg.point.x)
        cy = float(msg.point.y)
        with self._lock:
            self.demo_active = False
            if self.click_mode == "walk" and self.tracking:
                self.mode = "walk"
                self.waypoints = [(cx, cy)]
                self.wp_idx = 0
                self.move_speed = self.default_walk_speed
                self.loop_waypoints = False
                action = f"平滑移动至 ({cx:.2f}, {cy:.2f}) @ {self.move_speed:.1f} m/s"
            else:
                self.mode = "static"
                self.tracking = True
                self.x = cx
                self.y = cy
                self.vx = 0.0
                self.vy = 0.0
                self.waypoints = []
                action = f"瞬移至 ({cx:.2f}, {cy:.2f})"
        print(f"\n[RViz /clicked_point] 模拟敌车 (id={self.enemy_id}) {action}")
        print(self.format_status(), flush=True)

    def apply_preset(self, name: str, from_demo: bool = False) -> None:
        cfg = PRESETS[name]
        with self._lock:
            if not from_demo:
                self.demo_active = False
            mode = cfg["mode"]
            self.mode = mode
            self.waypoints = []
            self.wp_idx = 0
            self.vx = 0.0
            self.vy = 0.0
            self.loop_waypoints = False

            if mode == "clear":
                self.tracking = False
            elif mode == "static":
                self.tracking = True
                self.x = float(cfg["x"])
                self.y = float(cfg["y"])
                self.enemy_id = str(cfg.get("id", "3"))
            elif mode == "patrol":
                self.tracking = True
                self.waypoints = list(cfg["waypoints"])
                self.x, self.y = self.waypoints[0]
                self.wp_idx = 1 if len(self.waypoints) > 1 else 0
                self.move_speed = float(cfg.get("speed", 0.8))
                self.loop_waypoints = True
                self.enemy_id = str(cfg.get("id", "3"))
            elif mode == "flicker":
                self.tracking = True
                self.x = float(cfg["x"])
                self.y = float(cfg["y"])
                self.enemy_id = str(cfg.get("id", "3"))
                self.flicker_period = float(cfg.get("period", 1.0))
                self.flicker_drop = float(cfg.get("drop_duration", 0.4))
                self.flicker_t0 = time.monotonic()

    def start_auto_demo(self) -> None:
        with self._lock:
            self.demo_active = True
            self.demo_idx = 0
            self.demo_stage_start = time.monotonic()
        preset, dur, desc = AUTO_DEMO_STAGES[0]
        print(f"\n[AUTO_DEMO] {desc} (持续 {dur:.0f}s)")
        self.apply_preset(preset, from_demo=True)

    def set_static(self, x: float, y: float, enemy_id: Optional[str] = None) -> None:
        with self._lock:
            self.demo_active = False
            self.mode = "static"
            self.tracking = True
            self.x = x
            self.y = y
            self.vx = 0.0
            self.vy = 0.0
            self.waypoints = []
            if enemy_id is not None:
                self.enemy_id = enemy_id

    def walk_to(self, tx: float, ty: float, speed: Optional[float] = None) -> None:
        with self._lock:
            self.demo_active = False
            if not self.tracking:
                self.tracking = True
            self.mode = "walk"
            self.waypoints = [(tx, ty)]
            self.wp_idx = 0
            self.move_speed = speed if speed is not None and speed > 0 else self.default_walk_speed
            self.loop_waypoints = False

    def set_id(self, enemy_id: str) -> None:
        with self._lock:
            self.enemy_id = enemy_id

    def set_click_mode(self, mode: str) -> None:
        with self._lock:
            self.click_mode = mode

    def set_sensor_mode(self, mode: str) -> None:
        with self._lock:
            self.sensor_mode = mode
            if mode == "god":
                self.gimbal_state = "GOD"
                self.visibility_reason = "GOD_DIRECT"
            else:
                self.gimbal_state = "SCAN"
                self.was_visible = False

    def set_fov_deg(self, deg: float) -> None:
        with self._lock:
            self.fov_deg = float(np_clip(deg, 5.0, 360.0))

    def set_max_range(self, max_range: float) -> None:
        with self._lock:
            self.max_range = max(0.5, float(max_range))

    def set_scan_speed(self, rad_s: float) -> None:
        with self._lock:
            self.scan_speed = float(rad_s)

    def set_noise_std(self, std_m: float) -> None:
        with self._lock:
            self.noise_std = max(0.0, float(std_m))

    def _step_motion_locked(self) -> None:
        if self.mode not in ("patrol", "walk") or not self.waypoints:
            self.vx = 0.0
            self.vy = 0.0
            return

        tx, ty = self.waypoints[self.wp_idx]
        dx = tx - self.x
        dy = ty - self.y
        dist = math.hypot(dx, dy)
        step = self.move_speed * self.dt

        if dist <= max(step, 1e-3):
            self.x = tx
            self.y = ty
            if self.loop_waypoints:
                self.wp_idx = (self.wp_idx + 1) % len(self.waypoints)
            else:
                self.vx = 0.0
                self.vy = 0.0
                self.mode = "static"
                self.waypoints = []
                return
            tx, ty = self.waypoints[self.wp_idx]
            dx = tx - self.x
            dy = ty - self.y
            dist = math.hypot(dx, dy)

        if dist > 1e-4:
            ux = dx / dist
            uy = dy / dist
            self.vx = ux * self.move_speed
            self.vy = uy * self.move_speed
            self.x += self.vx * self.dt
            self.y += self.vy * self.dt
            self.yaw = math.atan2(uy, ux)

    def _slew_gimbal_towards(self, target_yaw: float) -> None:
        diff = wrap_angle(target_yaw - self.gimbal_world_yaw)
        max_step = self.track_speed * self.dt
        if abs(diff) <= max_step:
            self.gimbal_world_yaw = wrap_angle(target_yaw)
        else:
            self.gimbal_world_yaw = wrap_angle(
                self.gimbal_world_yaw + (max_step if diff > 0.0 else -max_step)
            )

    def _step_camera_sensor_locked(
        self, logical_active: bool, now_mono: float
    ) -> Tuple[bool, float, float, Optional[str]]:
        """Update virtual gimbal scan/lock state machine and return (visible, obs_x, obs_y, event_log)."""
        event_log: Optional[str] = None

        if not self.has_robot_pose:
            self.gimbal_state = "WAIT_TF"
            self.visibility_reason = "WAIT_ROBOT_TF"
            self.was_visible = False
            return False, 0.0, 0.0, None

        rx, ry = self.robot_x, self.robot_y
        half_fov = math.radians(self.fov_deg) * 0.5
        dx = self.x - rx
        dy = self.y - ry
        dist = math.hypot(dx, dy)
        bearing = math.atan2(dy, dx) if dist > 1e-6 else self.gimbal_world_yaw

        # Step 1: Physical visibility independent of gimbal angle (range + map wall LOS)
        line_clear = False
        block_reason = "NO_TARGET"
        if not self.tracking:
            block_reason = "NO_TARGET"
        elif not logical_active:
            block_reason = "FLICKER_DROP"
        elif dist > self.max_range:
            block_reason = "OUT_OF_RANGE"
        elif self._get_active_grid_locked()[0] is None:
            block_reason = "WAIT_MAP"
        elif not self._has_map_los_locked(rx, ry, self.x, self.y):
            block_reason = "OCCLUDED"
        else:
            line_clear = True

        # Step 2: Gimbal SCAN / LOCK / HOLD state transitions
        visible = False
        prev_state = self.gimbal_state

        if prev_state == "LOCK" and line_clear:
            self._slew_gimbal_towards(bearing)
            if abs(wrap_angle(bearing - self.gimbal_world_yaw)) <= half_fov:
                visible = True
                self.gimbal_state = "LOCK"
                self.last_lock_yaw = bearing
                self.last_lock_time = now_mono
                self.visibility_reason = "LOCKED"
            else:
                self.gimbal_state = "HOLD"
                self.visibility_reason = "OUT_OF_FOV"
        else:
            # Determine candidate gimbal yaw for this tick (gaze hold vs 360-deg scan)
            in_hold_window = (
                self.tracking
                and (now_mono - self.last_lock_time) <= self.hold_sec
                and prev_state in ("LOCK", "HOLD")
            )
            prev_yaw = self.gimbal_world_yaw
            sweep_delta = 0.0
            if in_hold_window:
                self._slew_gimbal_towards(self.last_lock_yaw)
            else:
                sweep_delta = self.scan_speed * self.dt
                self.gimbal_world_yaw = wrap_angle(prev_yaw + sweep_delta)

            if line_clear and angle_in_swept_fov(
                bearing, prev_yaw, self.gimbal_world_yaw, half_fov, sweep_delta
            ):
                # Target swept by camera FOV -> snap/lock immediately!
                visible = True
                self.gimbal_state = "LOCK"
                # Align gimbal so target is guaranteed inside FOV cone and tracked smoothly
                self.gimbal_world_yaw = bearing
                self.last_lock_yaw = bearing
                self.last_lock_time = now_mono
                self.visibility_reason = "LOCKED"
            else:
                if in_hold_window:
                    self.gimbal_state = "HOLD"
                else:
                    self.gimbal_state = "SCAN"
                self.visibility_reason = "OUT_OF_FOV" if line_clear else block_reason

        # Edge notifications (non-spamming)
        if visible and not self.was_visible:
            event_log = (
                f"[CAMERA] 扫描发现并锁定敌车 #{self.enemy_id}! "
                f"dist={dist:.2f}m, yaw={math.degrees(bearing):.1f}°"
            )
        elif not visible and prev_state in ("LOCK", "HOLD") and self.gimbal_state == "SCAN":
            event_log = (
                f"[CAMERA] 目标失锁 ({self.visibility_reason}) -> 云台恢复 360° 巡航扫描"
            )
        self.was_visible = visible

        if not visible:
            return False, 0.0, 0.0, event_log

        # Step 3: Distance-dependent PnP observation noise
        obs_x, obs_y = self.x, self.y
        if self.noise_std > 0.0 and dist > 0.05:
            ratio = min(dist / max(self.max_range, 1.0), 1.5)
            sigma_r = self.noise_std * (0.4 + 0.6 * ratio * ratio)
            sigma_ang = 0.004 * (0.5 + 0.5 * ratio)
            noisy_r = max(0.15, dist + random.gauss(0.0, sigma_r))
            noisy_ang = bearing + random.gauss(0.0, sigma_ang)
            obs_x = rx + noisy_r * math.cos(noisy_ang)
            obs_y = ry + noisy_r * math.sin(noisy_ang)

        return True, obs_x, obs_y, event_log

    def _on_timer(self) -> None:
        demo_advance_preset = None
        demo_advance_desc = None
        demo_done = False

        with self._lock:
            if self.demo_active:
                _, dur, _ = AUTO_DEMO_STAGES[self.demo_idx]
                if time.monotonic() - self.demo_stage_start >= dur:
                    self.demo_idx += 1
                    if self.demo_idx < len(AUTO_DEMO_STAGES):
                        self.demo_stage_start = time.monotonic()
                        demo_advance_preset, next_dur, demo_advance_desc = AUTO_DEMO_STAGES[
                            self.demo_idx
                        ]
                        demo_advance_desc = f"{demo_advance_desc} (持续 {next_dur:.0f}s)"
                    else:
                        self.demo_active = False
                        demo_done = True

        if demo_advance_preset is not None:
            print(f"\n[AUTO_DEMO] {demo_advance_desc}", flush=True)
            self.apply_preset(demo_advance_preset, from_demo=True)
        elif demo_done:
            print("\n[AUTO_DEMO] 全部 6 个测试阶段演示完成！可继续交互控制或点 RViz 地图。", flush=True)

        has_tf, rx, ry, ryaw = self._lookup_robot_pose()
        now_mono = time.monotonic()
        event_log: Optional[str] = None

        with self._lock:
            self.has_robot_pose = has_tf
            if has_tf:
                self.robot_x = rx
                self.robot_y = ry
                self.robot_yaw = ryaw

            self._step_motion_locked()

            logical_active = self.tracking
            if self.mode == "flicker" and self.tracking:
                phase = (now_mono - self.flicker_t0) % max(self.flicker_period, 0.1)
                if phase >= (self.flicker_period - self.flicker_drop):
                    logical_active = False

            if self.sensor_mode == "camera":
                detected, obs_x, obs_y, event_log = self._step_camera_sensor_locked(
                    logical_active, now_mono
                )
                gimbal_joint_yaw = (
                    wrap_angle(self.gimbal_world_yaw - self.robot_yaw) if has_tf else 0.0
                )
            else:
                detected = logical_active
                obs_x, obs_y = self.x, self.y
                self.gimbal_state = "GOD"
                self.visibility_reason = "GOD_DIRECT" if detected else "NO_TARGET"
                if has_tf and detected:
                    self.gimbal_world_yaw = math.atan2(self.y - ry, self.x - rx)
                    gimbal_joint_yaw = wrap_angle(self.gimbal_world_yaw - ryaw)
                else:
                    gimbal_joint_yaw = 0.0

            msg = Target()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.tracking = detected
            msg.id = self.enemy_id if detected else ""
            msg.armors_num = 4 if detected else 0
            msg.position.x = float(obs_x) if detected else 0.0
            msg.position.y = float(obs_y) if detected else 0.0
            msg.position.z = 0.0
            msg.velocity.x = float(self.vx) if detected else 0.0
            msg.velocity.y = float(self.vy) if detected else 0.0
            msg.velocity.z = 0.0
            msg.yaw = float(self.yaw) if detected else 0.0
            msg.radius_1 = 0.25
            msg.radius_2 = 0.25

            fov_poly: List[Tuple[float, float]] = []
            if self.sensor_mode == "camera" and self.has_robot_pose:
                half_fov = math.radians(self.fov_deg) * 0.5
                num_rays = 20
                for i in range(num_rays + 1):
                    ang = self.gimbal_world_yaw - half_fov + (2.0 * half_fov * i / num_rays)
                    fov_poly.append(self._cast_fov_ray_locked(rx, ry, ang, self.max_range))

            marker_snapshot = (
                detected,
                self.tracking,
                self.sensor_mode,
                self.gimbal_state,
                self.visibility_reason,
                self.enemy_id,
                self.x,
                self.y,
                obs_x,
                obs_y,
                self.has_robot_pose,
                self.robot_x,
                self.robot_y,
                fov_poly,
                list(self.waypoints),
                self.loop_waypoints,
            )

        if event_log:
            print(f"\n{event_log}", flush=True)

        self.pub_target.publish(msg)
        self.pub_gimbal_yaw.publish(Float64(data=float(gimbal_joint_yaw)))
        self._publish_markers(*marker_snapshot)

    def _publish_markers(
        self,
        detected: bool,
        logical_tracking: bool,
        sensor_mode: str,
        gimbal_state: str,
        vis_reason: str,
        enemy_id: str,
        gt_x: float,
        gt_y: float,
        obs_x: float,
        obs_y: float,
        has_robot: bool,
        rx: float,
        ry: float,
        fov_poly: List[Tuple[float, float]],
        waypoints: List[Tuple[float, float]],
        loop_wp: bool,
    ) -> None:
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        clear_all = Marker()
        clear_all.action = Marker.DELETEALL
        arr.markers.append(clear_all)

        # 1. Virtual camera FOV cone (ray-cast clipped against map walls)
        if sensor_mode == "camera" and has_robot and len(fov_poly) >= 2:
            if gimbal_state == "LOCK":
                cr, cg, cb, fill_a, edge_a = 0.15, 0.95, 0.35, 0.22, 0.85
            elif gimbal_state == "HOLD":
                cr, cg, cb, fill_a, edge_a = 1.0, 0.75, 0.10, 0.20, 0.80
            else:
                cr, cg, cb, fill_a, edge_a = 0.15, 0.75, 1.0, 0.16, 0.65

            fov_fill = Marker()
            fov_fill.header.frame_id = self.frame_id
            fov_fill.header.stamp = stamp
            fov_fill.ns = "sim_camera_fov_fill"
            fov_fill.id = 0
            fov_fill.type = Marker.TRIANGLE_LIST
            fov_fill.action = Marker.ADD
            fov_fill.pose.orientation.w = 1.0
            fov_fill.scale.x = fov_fill.scale.y = fov_fill.scale.z = 1.0
            fov_fill.color = ColorRGBA(r=cr, g=cg, b=cb, a=fill_a)
            origin_pt = Point(x=float(rx), y=float(ry), z=0.05)
            for i in range(len(fov_poly) - 1):
                p1 = Point(x=float(fov_poly[i][0]), y=float(fov_poly[i][1]), z=0.05)
                p2 = Point(x=float(fov_poly[i + 1][0]), y=float(fov_poly[i + 1][1]), z=0.05)
                fov_fill.points.extend([origin_pt, p1, p2])
            arr.markers.append(fov_fill)

            fov_edge = Marker()
            fov_edge.header.frame_id = self.frame_id
            fov_edge.header.stamp = stamp
            fov_edge.ns = "sim_camera_fov_edge"
            fov_edge.id = 0
            fov_edge.type = Marker.LINE_STRIP
            fov_edge.action = Marker.ADD
            fov_edge.pose.orientation.w = 1.0
            fov_edge.scale.x = 0.035
            fov_edge.color = ColorRGBA(r=cr, g=cg, b=cb, a=edge_a)
            fov_edge.points.append(Point(x=float(rx), y=float(ry), z=0.06))
            for px, py in fov_poly:
                fov_edge.points.append(Point(x=float(px), y=float(py), z=0.06))
            fov_edge.points.append(Point(x=float(rx), y=float(ry), z=0.06))
            arr.markers.append(fov_edge)

            if detected:
                lock_ray = Marker()
                lock_ray.header.frame_id = self.frame_id
                lock_ray.header.stamp = stamp
                lock_ray.ns = "sim_camera_lock_ray"
                lock_ray.id = 0
                lock_ray.type = Marker.LINE_STRIP
                lock_ray.action = Marker.ADD
                lock_ray.pose.orientation.w = 1.0
                lock_ray.scale.x = 0.045
                lock_ray.color = ColorRGBA(r=0.2, g=1.0, b=0.35, a=0.95)
                lock_ray.points = [
                    Point(x=float(rx), y=float(ry), z=0.32),
                    Point(x=float(obs_x), y=float(obs_y), z=0.28),
                ]
                arr.markers.append(lock_ray)

        if not logical_tracking:
            self.pub_marker.publish(arr)
            return

        # 2. Enemy robot cylinder body (bright red when seen, dim slate/orange when hidden)
        body = Marker()
        body.header.frame_id = self.frame_id
        body.header.stamp = stamp
        body.ns = "sim_enemy_body"
        body.id = 0
        body.type = Marker.CYLINDER
        body.action = Marker.ADD
        body.pose.position.x = gt_x
        body.pose.position.y = gt_y
        body.pose.position.z = 0.25
        body.pose.orientation.w = 1.0
        body.scale.x = 0.55
        body.scale.y = 0.55
        body.scale.z = 0.50
        if detected:
            body.color = ColorRGBA(r=1.0, g=0.15, b=0.15, a=0.90)
        elif vis_reason == "FLICKER_DROP":
            body.color = ColorRGBA(r=1.0, g=0.60, b=0.10, a=0.38)
        else:
            body.color = ColorRGBA(r=0.55, g=0.45, b=0.70, a=0.38)
        arr.markers.append(body)

        # 3. Floating status label
        label = Marker()
        label.header.frame_id = self.frame_id
        label.header.stamp = stamp
        label.ns = "sim_enemy_label"
        label.id = 0
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = gt_x
        label.pose.position.y = gt_y
        label.pose.position.z = 0.85
        label.pose.orientation.w = 1.0
        label.scale.z = 0.30
        label.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        if sensor_mode == "camera":
            if detected and has_robot:
                d_r = math.hypot(gt_x - rx, gt_y - ry)
                tag = f"LOCKED {d_r:.1f}m"
            else:
                tag = f"HIDDEN:{vis_reason}"
        else:
            tag = "TRACK" if detected else "DROP"
        label.text = f"Enemy#{enemy_id} [{tag}] ({gt_x:.1f},{gt_y:.1f})"
        arr.markers.append(label)

        # 4. Patrol / walk trajectory preview
        if waypoints:
            path = Marker()
            path.header.frame_id = self.frame_id
            path.header.stamp = stamp
            path.ns = "sim_enemy_path"
            path.id = 0
            path.type = Marker.LINE_STRIP
            path.action = Marker.ADD
            path.pose.orientation.w = 1.0
            path.scale.x = 0.05
            path.color = ColorRGBA(r=1.0, g=0.35, b=0.35, a=0.65)
            pts = list(waypoints)
            if loop_wp and len(pts) > 1:
                pts.append(pts[0])
            else:
                pts.insert(0, (gt_x, gt_y))
            for wx, wy in pts:
                path.points.append(Point(x=float(wx), y=float(wy), z=0.06))
            arr.markers.append(path)

        self.pub_marker.publish(arr)

    def format_status(self) -> str:
        with self._lock:
            cam_info = (
                f"sensor={self.sensor_mode}({self.gimbal_state}, fov={self.fov_deg:.0f}°, "
                f"range={self.max_range:.1f}m, scan={self.scan_speed:.1f}rad/s)"
            )
            if not self.tracking:
                return f"{cam_info} | enemy=NONE | click_mode={self.click_mode}"
            d_robot_str = (
                f"{math.hypot(self.x - self.robot_x, self.y - self.robot_y):.2f}m"
                if self.has_robot_pose
                else "no_tf"
            )
            return (
                f"{cam_info} | vis={self.visibility_reason} | id='{self.enemy_id}' | "
                f"pos=({self.x:.2f}, {self.y:.2f}) | dist_robot={d_robot_str} | "
                f"click_mode={self.click_mode}"
            )


def np_clip(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def print_help() -> None:
    print("\n[Loopback 模拟敌车 & 虚拟云台相机感知控制台]")
    print("可用预设场景 (输入名称回车):")
    for name, cfg in PRESETS.items():
        print(f"  {name:<14s} - {cfg['desc']}")
    print("  auto_demo      - 一键串行演示 6 个扫描发现/遮挡失锁/追击场景")
    print("敌车操控命令:")
    print("  pos <x> <y> [id]     - 设置静态敌车位置 (如: pos 2.0 5.0)")
    print("  walk <x> <y> [speed] - 让敌车平滑移动到新点 (如: walk 4.0 6.95 0.8)")
    print("  id <str>             - 修改敌车 ID (如: id 2 测试豁免, id 3 正常追击)")
    print("  click teleport|walk  - 切换 RViz Publish Point 点击模式")
    print("虚拟相机感知命令 (默认 camera 模式):")
    print("  sensor camera|god    - 切换 [虚拟相机扫描发现模式] 与 [全知上帝直发模式]")
    print("  fov <deg>            - 修改相机水平视场角 (默认 57.3°)")
    print("  range <m>            - 修改相机最大有效视距 (默认 8.0 m)")
    print("  scan <rad_s>         - 修改云台巡航扫描角速度 (默认 2.0 rad/s，设 0 暂停旋转)")
    print("  noise <m>            - 修改相机测距噪声标准差 (默认 0.03 m，设 0 无噪声)")
    print("  show / help / q(退出)")
    print("提示: 在 RViz 点击 'Publish Point' 在墙后或视野外点放敌车，观察扇形视锥扫到敌车瞬间锁定追击！\n")


def interactive_loop(node: SimEnemyNode) -> None:
    print_help()
    print("当前状态:", node.format_status())
    while rclpy.ok():
        try:
            line = input("ENEMY> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not line:
            continue
        if line in ("q", "quit", "exit"):
            break
        if line in ("h", "help"):
            print_help()
            continue
        if line == "show":
            print("当前状态:", node.format_status())
            continue
        if line == "auto_demo":
            node.start_auto_demo()
            continue
        if line in PRESETS:
            node.apply_preset(line)
            print(f"已切换预设 [{line}]:", node.format_status())
            continue

        parts = line.split()
        cmd = parts[0]
        if cmd == "pos" and len(parts) in (3, 4):
            try:
                x, y = float(parts[1]), float(parts[2])
            except ValueError:
                print("用法: pos <x> <y> [id]")
                continue
            eid = parts[3] if len(parts) == 4 else None
            node.set_static(x, y, eid)
            print("已更新:", node.format_status())
        elif cmd == "walk" and len(parts) in (3, 4):
            try:
                x, y = float(parts[1]), float(parts[2])
                spd = float(parts[3]) if len(parts) == 4 else None
            except ValueError:
                print("用法: walk <x> <y> [speed]")
                continue
            node.walk_to(x, y, spd)
            print("开始移动:", node.format_status())
        elif cmd == "id" and len(parts) == 2:
            node.set_id(parts[1])
            print("已更新 ID:", node.format_status())
        elif cmd == "click" and len(parts) == 2 and parts[1] in ("teleport", "walk"):
            node.set_click_mode(parts[1])
            print("已切换点击模式:", node.format_status())
        elif cmd == "sensor" and len(parts) == 2 and parts[1] in ("camera", "god"):
            node.set_sensor_mode(parts[1])
            print("已切换感知模式:", node.format_status())
        elif cmd == "fov" and len(parts) == 2:
            try:
                node.set_fov_deg(float(parts[1]))
                print("已更新视场角:", node.format_status())
            except ValueError:
                print("用法: fov <度数>")
        elif cmd == "range" and len(parts) == 2:
            try:
                node.set_max_range(float(parts[1]))
                print("已更新最大视距:", node.format_status())
            except ValueError:
                print("用法: range <米>")
        elif cmd == "scan" and len(parts) == 2:
            try:
                node.set_scan_speed(float(parts[1]))
                print("已更新扫描角速度:", node.format_status())
            except ValueError:
                print("用法: scan <rad/s>")
        elif cmd == "noise" and len(parts) == 2:
            try:
                node.set_noise_std(float(parts[1]))
                print("已更新测距噪声:", node.format_status())
            except ValueError:
                print("用法: noise <米>")
        else:
            print(f"未知指令: {line} (输入 help 查看用法)")

    rclpy.shutdown()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Loopback 模拟敌车与虚拟云台相机感知脚本 (默认 camera 模式)"
    )
    parser.add_argument(
        "--preset",
        choices=list(PRESETS.keys()) + ["auto_demo"],
        default="clear",
        help="启动时的初始预设 (默认: clear，等待命令或 RViz 点选)",
    )
    sensor_group = parser.add_mutually_exclusive_group()
    sensor_group.add_argument(
        "--sensor",
        choices=["camera", "god"],
        default="camera",
        help="感知模式: camera=虚拟云台相机扫描发现 (默认), god=全知上帝直发坐标",
    )
    sensor_group.add_argument(
        "--camera",
        dest="sensor",
        action="store_const",
        const="camera",
        help="启用虚拟相机扫描发现模式 (默认)",
    )
    sensor_group.add_argument(
        "--god",
        dest="sensor",
        action="store_const",
        const="god",
        help="切换回旧版全知上帝直发坐标模式",
    )
    parser.add_argument(
        "--fov",
        type=float,
        default=57.3,
        help="虚拟相机水平视场角度数 (默认: 57.3°，对应 1.0 rad 工业相机)",
    )
    parser.add_argument(
        "--max-range",
        type=float,
        default=8.0,
        help="虚拟相机最大有效视距 m (默认: 8.0)",
    )
    parser.add_argument(
        "--scan-speed",
        type=float,
        default=2.0,
        help="无目标时虚拟云台 360° 巡航扫描角速度 rad/s (默认: 2.0)",
    )
    parser.add_argument(
        "--track-speed",
        type=float,
        default=8.0,
        help="锁敌时虚拟云台最大跟踪角速度 rad/s (默认: 8.0)",
    )
    parser.add_argument(
        "--hold-sec",
        type=float,
        default=1.0,
        help="目标丢失后云台在原方位凝视等待时间 s (默认: 1.0)",
    )
    parser.add_argument(
        "--noise",
        type=float,
        default=0.03,
        help="虚拟相机 PnP 测距基准噪声标准差 m (默认: 0.03，设 0 关闭噪声)",
    )
    parser.add_argument(
        "--base-frame",
        default="base_footprint",
        help="哨兵底盘 TF 坐标系 (默认: base_footprint)",
    )
    parser.add_argument("--topic", default="tracker/target", help="Target 话题名 (默认: tracker/target)")
    parser.add_argument("--frame", default="map", help="Target 坐标系 (默认: map)")
    parser.add_argument("--rate", type=float, default=20.0, help="仿真与发布频率 Hz (默认: 20.0)")
    parser.add_argument(
        "--click-mode",
        choices=["teleport", "walk"],
        default="teleport",
        help="RViz Publish Point 点击模式 (默认: teleport)",
    )
    parser.add_argument("--speed", type=float, default=0.8, help="walk 模式默认移动速度 m/s")
    parser.add_argument("--no-interactive", action="store_true", help="非交互模式持续运行")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    init_preset = "clear" if args.preset == "auto_demo" else args.preset

    rclpy.init()
    node = SimEnemyNode(
        topic_name=args.topic,
        frame_id=args.frame,
        rate_hz=args.rate,
        initial_preset=init_preset,
        click_mode=args.click_mode,
        walk_speed=args.speed,
        sensor_mode=args.sensor,
        fov_deg=args.fov,
        max_range=args.max_range,
        scan_speed=args.scan_speed,
        track_speed=args.track_speed,
        hold_sec=args.hold_sec,
        noise_std=args.noise,
        robot_base_frame=args.base_frame,
    )
    if args.preset == "auto_demo":
        node.start_auto_demo()

    try:
        if args.no_interactive or not sys.stdin.isatty():
            print(f"[SimEnemy] 以 {args.rate} Hz 发布到 '{args.topic}':", node.format_status())
            rclpy.spin(node)
        else:
            spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
            spin_thread.start()
            interactive_loop(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
