#!/usr/bin/env python3
"""RMUC_LEFT_PURSUIT_TEST 模拟敌车与追击测试脚本。

功能特性：
  1. 发布 rm_interfaces/msg/Target 到 /tracker/target (默认 10 Hz，frame_id=map)
  2. 同步发布敌车圆柱/标签/轨迹 MarkerArray 到 /sim_enemy/marker 供 RViz 可视化
  3. 监听 RViz 的 Publish Point (/clicked_point)：鼠标在地图上点哪，敌车就瞬移或平滑走到哪
  4. 内置 8 个针对 rmuc_2025 地图自由空间校验过的追击场景预设 + 一键 auto_demo 自动演示
"""

import argparse
import math
import sys
import threading
import time
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from rm_interfaces.msg import Target
from visualization_msgs.msg import Marker, MarkerArray


LEFT_ANCHOR = (7.2, 4.7)
CENTER_ANCHOR = (2.7, -0.6)

PRESETS = {
    "clear": {
        "desc": "无目标 (tracking=false) -> 哨兵回驻守锚点",
        "mode": "clear",
    },
    "near_left": {
        "desc": "左路开阔近敌 (5.0, 5.2), id=3 -> 正常多圈选点追击",
        "mode": "static",
        "x": 5.0,
        "y": 5.2,
        "id": "3",
    },
    "corner_los": {
        "desc": "障碍侧翼遇敌 (10.5, 3.5), id=3 -> 测试多圈水波纹 + LOS 绕墙通视选点",
        "mode": "static",
        "x": 10.5,
        "y": 3.5,
        "id": "3",
    },
    "tether_pull": {
        "desc": "警戒圈内/拴绳拉满 (1.5, 5.5), id=3 -> 距左锚点 5.76m，测试拴绳 3.5m 边界截断",
        "mode": "static",
        "x": 1.5,
        "y": 5.5,
        "id": "3",
    },
    "out_of_range": {
        "desc": "超警戒距远敌 (13.5, 1.0), id=3 -> 距左锚点 7.3m (>6.0m)，应忽略并守锚点",
        "mode": "static",
        "x": 13.5,
        "y": 1.0,
        "id": "3",
    },
    "patrol_left": {
        "desc": "左路连续机动敌车 (0.8 m/s 沿 4 航点绕墙往返) -> 测试无缝抢占 + 防抖死区",
        "mode": "patrol",
        "waypoints": [
            (4.5, 5.4),
            (8.6, 5.4),
            (8.6, 3.3),
            (11.0, 3.3),
            (8.6, 3.3),
            (8.6, 5.4),
        ],
        "speed": 0.8,
        "id": "3",
    },
    "near_center": {
        "desc": "前哨站倒后锚点遇敌 (4.8, -0.5), id=4 -> 配合裁判 'outpost 0' 测中路追击",
        "mode": "static",
        "x": 4.8,
        "y": -0.5,
        "id": "4",
    },
    "flicker": {
        "desc": "间歇丢帧闪烁敌车 (5.2, 5.2) 每 1.0s 失锁 0.4s -> 测试 1.0s 丢帧容忍不回撤",
        "mode": "flicker",
        "x": 5.2,
        "y": 5.2,
        "id": "3",
        "period": 1.0,
        "drop_duration": 0.4,
    },
    "ignore_eng": {
        "desc": "免追目标 id=2 (工程/重装豁免) 在 (5.5, 5.0) -> 测试 ignore_ids 过滤",
        "mode": "static",
        "x": 5.5,
        "y": 5.0,
        "id": "2",
    },
}

AUTO_DEMO_STAGES = [
    ("near_left", 8.0, "阶段 1/6: 左路开阔近敌 (5.0, 5.2)，验证触发追击"),
    ("patrol_left", 14.0, "阶段 2/6: 左路连续机动，验证无缝抢占与 0.3m 死区"),
    ("tether_pull", 8.0, "阶段 3/6: 敌车拉远至 (1.5, 5.5)，验证 3.5m 拴绳边界不脱岗"),
    ("corner_los", 8.0, "阶段 4/6: 敌车躲至障碍侧翼 (10.5, 3.5)，验证 LOS 通视绕墙选点"),
    ("flicker", 5.0, "阶段 5/6: 视觉短暂丢帧 (0.4s)，验证 1.0s 容忍不抽搐"),
    ("clear", 6.0, "阶段 6/6: 目标彻底消失，验证 >1.0s 后平稳回左路锚点 (7.2, 4.7)"),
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
    ) -> None:
        super().__init__("sim_enemy_pursuit")
        self._lock = threading.Lock()
        self.frame_id = frame_id
        self.rate_hz = max(rate_hz, 1.0)
        self.dt = 1.0 / self.rate_hz
        self.click_mode = click_mode  # "teleport" or "walk"
        self.default_walk_speed = max(walk_speed, 0.1)

        # Enemy state
        self.mode = "clear"
        self.tracking = False
        self.enemy_id = "3"
        self.x = 5.0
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

        self.pub_target = self.create_publisher(Target, topic_name, 10)
        self.pub_marker = self.create_publisher(MarkerArray, "sim_enemy/marker", 5)
        self.sub_clicked = self.create_subscription(
            PointStamped, "/clicked_point", self._on_clicked_point, 10
        )

        self.apply_preset(initial_preset)
        self.timer = self.create_timer(self.dt, self._on_timer)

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

        with self._lock:
            self._step_motion_locked()
            effective_tracking = self.tracking
            if self.mode == "flicker" and self.tracking:
                phase = (time.monotonic() - self.flicker_t0) % max(self.flicker_period, 0.1)
                if phase >= (self.flicker_period - self.flicker_drop):
                    effective_tracking = False

            msg = Target()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.tracking = effective_tracking
            msg.id = self.enemy_id if effective_tracking else ""
            msg.armors_num = 4 if effective_tracking else 0
            msg.position.x = float(self.x)
            msg.position.y = float(self.y)
            msg.position.z = 0.0
            msg.velocity.x = float(self.vx)
            msg.velocity.y = float(self.vy)
            msg.velocity.z = 0.0
            msg.yaw = float(self.yaw)
            msg.radius_1 = 0.25
            msg.radius_2 = 0.25

            state_snapshot = (
                effective_tracking,
                self.tracking,
                self.mode,
                self.enemy_id,
                self.x,
                self.y,
                list(self.waypoints),
                self.loop_waypoints,
            )

        self.pub_target.publish(msg)
        self._publish_markers(*state_snapshot)

    def _publish_markers(
        self,
        effective_tracking: bool,
        logical_tracking: bool,
        mode: str,
        enemy_id: str,
        x: float,
        y: float,
        waypoints: List[Tuple[float, float]],
        loop_wp: bool,
    ) -> None:
        arr = MarkerArray()
        clear_all = Marker()
        clear_all.action = Marker.DELETEALL
        arr.markers.append(clear_all)

        if not logical_tracking:
            self.pub_marker.publish(arr)
            return

        # Enemy robot cylinder body
        body = Marker()
        body.header.frame_id = self.frame_id
        body.header.stamp = self.get_clock().now().to_msg()
        body.ns = "sim_enemy_body"
        body.id = 0
        body.type = Marker.CYLINDER
        body.action = Marker.ADD
        body.pose.position.x = x
        body.pose.position.y = y
        body.pose.position.z = 0.25
        body.pose.orientation.w = 1.0
        body.scale.x = 0.55
        body.scale.y = 0.55
        body.scale.z = 0.50
        if effective_tracking:
            body.color.r = 1.0
            body.color.g = 0.15
            body.color.b = 0.15
            body.color.a = 0.85
        else:
            # Flicker dropout state shown as translucent orange
            body.color.r = 1.0
            body.color.g = 0.6
            body.color.b = 0.1
            body.color.a = 0.35
        arr.markers.append(body)

        # Floating text label
        label = Marker()
        label.header.frame_id = self.frame_id
        label.header.stamp = body.header.stamp
        label.ns = "sim_enemy_label"
        label.id = 0
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = x
        label.pose.position.y = y
        label.pose.position.z = 0.85
        label.pose.orientation.w = 1.0
        label.scale.z = 0.32
        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 1.0
        tag = "TRACK" if effective_tracking else "DROP"
        label.text = f"Enemy#{enemy_id} [{tag}] ({x:.1f},{y:.1f})"
        arr.markers.append(label)

        # Patrol / walk trajectory preview
        if waypoints:
            path = Marker()
            path.header.frame_id = self.frame_id
            path.header.stamp = body.header.stamp
            path.ns = "sim_enemy_path"
            path.id = 0
            path.type = Marker.LINE_STRIP
            path.action = Marker.ADD
            path.pose.orientation.w = 1.0
            path.scale.x = 0.05
            path.color.r = 1.0
            path.color.g = 0.35
            path.color.b = 0.35
            path.color.a = 0.65
            pts = list(waypoints)
            if loop_wp and len(pts) > 1:
                pts.append(pts[0])
            else:
                pts.insert(0, (x, y))
            for wx, wy in pts:
                path.points.append(Point(x=float(wx), y=float(wy), z=0.06))
            arr.markers.append(path)

        self.pub_marker.publish(arr)

    def format_status(self) -> str:
        with self._lock:
            d_left = math.hypot(self.x - LEFT_ANCHOR[0], self.y - LEFT_ANCHOR[1])
            d_center = math.hypot(self.x - CENTER_ANCHOR[0], self.y - CENTER_ANCHOR[1])
            if not self.tracking:
                return f"mode={self.mode} | tracking=False | click_mode={self.click_mode}"
            return (
                f"mode={self.mode} | tracking=True | id='{self.enemy_id}' | "
                f"pos=({self.x:.2f}, {self.y:.2f}) | dist_left={d_left:.2f}m | "
                f"dist_center={d_center:.2f}m | click_mode={self.click_mode}"
            )


def print_help() -> None:
    print("\n[RMUC_LEFT_PURSUIT 模拟敌车控制台]")
    print("可用预设场景 (输入名称回车):")
    for name, cfg in PRESETS.items():
        print(f"  {name:<14s} - {cfg['desc']}")
    print("  auto_demo      - 一键串行演示 6 个核心追击场景 (约 49 秒)")
    print("自定义交互命令:")
    print("  pos <x> <y> [id]     - 设置静态敌车位置 (如: pos 6.0 5.0)")
    print("  walk <x> <y> [speed] - 让敌车平滑移动到新点 (如: walk 9.5 3.4 0.8)")
    print("  id <str>             - 修改敌车 ID (如: id 2 测试豁免, id 3 正常追击)")
    print("  click teleport|walk  - 切换 RViz Publish Point 点击模式")
    print("  show / help / q(退出)")
    print("提示: 在 RViz 工具栏点击 'Publish Point' 后直接点击地图，即可实时放置/移动敌车！\n")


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
        else:
            print(f"未知指令: {line} (输入 help 查看用法)")

    rclpy.shutdown()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="RMUC_LEFT_PURSUIT 模拟敌车发布脚本")
    parser.add_argument(
        "--preset",
        choices=list(PRESETS.keys()) + ["auto_demo"],
        default="clear",
        help="启动时的初始预设 (默认: clear，等待命令或 RViz 点选)",
    )
    parser.add_argument("--topic", default="tracker/target", help="Target 话题名 (默认: tracker/target)")
    parser.add_argument("--frame", default="map", help="Target 坐标系 (默认: map)")
    parser.add_argument("--rate", type=float, default=10.0, help="发布频率 Hz (默认: 10.0)")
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
