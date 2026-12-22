#!/usr/bin/env python3
"""RMUC_RIGHT 行为树裁判系统模拟发布脚本。

对应行为树: RM_PKA_Sentry/src/rm_sentry_nav/rm_behavior_tree/config/RMUC_RIGHT.xml
订阅话题 (7 个):
  - current_hp    (rm_interfaces/msg/CurrentHP)     [uint16]  ==400 满血, 200<hp<400 中血, <=200 低血
  - game_progress (rm_interfaces/msg/GameProgress)  [uint16]  ==4 比赛中
  - is_supply     (rm_interfaces/msg/IsSupply)      [uint8]   ==1 在补给区
  - bullet_rest   (rm_interfaces/msg/BulletRest)    [uint16]  >50 弹量充足
  - is_fortress   (rm_interfaces/msg/IsFortress)    [uint8]   ==1 刷到堡垒 RFID -> Attack 姿态
  - is_battling   (rm_interfaces/msg/IsBattling)    [uint8]   ==1 交战中 -> Defend 姿态 (否则 Run)
  - outpost_hp    (rm_interfaces/msg/OutpostHP)     [uint16]  >0 去右路 (5.15, -3.95), ==0 去 (2.7, -0.6)
"""

import argparse
import sys
import threading

import rclpy
from rclpy.node import Node
from rm_interfaces.msg import (
    BulletRest,
    CurrentHP,
    GameProgress,
    IsBattling,
    IsFortress,
    IsSupply,
    OutpostHP,
)


PRESETS = {
    "pregame": {
        "desc": "未开赛 -> 回起点 (0, 0)",
        "game_progress": 0,
        "current_hp": 400,
        "bullet_rest": 200,
        "is_supply": 0,
        "is_fortress": 0,
        "is_battling": 0,
        "outpost_hp": 1500,
    },
    "attack": {
        "desc": "开赛满血满弹 + 前哨站存活 -> 右路进攻点 (5.15, -3.95), Run 姿态",
        "game_progress": 4,
        "current_hp": 400,
        "bullet_rest": 200,
        "is_supply": 0,
        "is_fortress": 0,
        "is_battling": 0,
        "outpost_hp": 1500,
    },
    "battle": {
        "desc": "交战中中血 (320) -> 保持右路 (5.15, -3.95), Defend 姿态",
        "game_progress": 4,
        "current_hp": 320,
        "bullet_rest": 180,
        "is_supply": 0,
        "is_fortress": 0,
        "is_battling": 1,
        "outpost_hp": 1500,
    },
    "fortress_pose": {
        "desc": "刷到堡垒 RFID -> 右路 (5.15, -3.95), Attack 姿态",
        "game_progress": 4,
        "current_hp": 400,
        "bullet_rest": 200,
        "is_supply": 0,
        "is_fortress": 1,
        "is_battling": 0,
        "outpost_hp": 1500,
    },
    "outpost_down": {
        "desc": "前哨站被毁 (outpost_hp=0) -> 切换点位 (2.7, -0.6)",
        "game_progress": 4,
        "current_hp": 400,
        "bullet_rest": 200,
        "is_supply": 0,
        "is_fortress": 0,
        "is_battling": 0,
        "outpost_hp": 0,
    },
    "low_hp": {
        "desc": "低血量 (150 <= 200) -> 回补给区 (-1.5, -5.74)",
        "game_progress": 4,
        "current_hp": 150,
        "bullet_rest": 200,
        "is_supply": 0,
        "is_fortress": 0,
        "is_battling": 0,
        "outpost_hp": 1500,
    },
    "supplying": {
        "desc": "补给区回血中 (hp=320, is_supply=1) -> 滞回留在补给区 (-1.5, -5.74) 直到满血 400",
        "game_progress": 4,
        "current_hp": 320,
        "bullet_rest": 200,
        "is_supply": 1,
        "is_fortress": 0,
        "is_battling": 0,
        "outpost_hp": 1500,
    },
    "low_bullet": {
        "desc": "低弹量 (bullet=30 <= 50) -> 回补给区 (-1.5, -5.74)",
        "game_progress": 4,
        "current_hp": 400,
        "bullet_rest": 30,
        "is_supply": 0,
        "is_fortress": 0,
        "is_battling": 0,
        "outpost_hp": 1500,
    },
}


class RightRefereePublisher(Node):
    def __init__(self, initial_state: dict, rate_hz: float) -> None:
        super().__init__("mock_referee_right")
        self._lock = threading.Lock()
        self.state = dict(initial_state)

        self.pub_hp = self.create_publisher(CurrentHP, "current_hp", 10)
        self.pub_game = self.create_publisher(GameProgress, "game_progress", 10)
        self.pub_supply = self.create_publisher(IsSupply, "is_supply", 10)
        self.pub_bullet = self.create_publisher(BulletRest, "bullet_rest", 10)
        self.pub_fortress = self.create_publisher(IsFortress, "is_fortress", 10)
        self.pub_battling = self.create_publisher(IsBattling, "is_battling", 10)
        self.pub_outpost = self.create_publisher(OutpostHP, "outpost_hp", 10)

        self.timer = self.create_timer(1.0 / max(rate_hz, 0.1), self.publish_once)

    def publish_once(self) -> None:
        with self._lock:
            s = dict(self.state)

        self.pub_hp.publish(CurrentHP(current_hp=int(s["current_hp"])))
        self.pub_game.publish(GameProgress(game_progress=int(s["game_progress"])))
        self.pub_supply.publish(IsSupply(is_supply=int(s["is_supply"])))
        self.pub_bullet.publish(BulletRest(bullet_rest=int(s["bullet_rest"])))
        self.pub_fortress.publish(IsFortress(is_fortress=int(s["is_fortress"])))
        self.pub_battling.publish(IsBattling(is_battling=int(s["is_battling"])))
        self.pub_outpost.publish(OutpostHP(outpost_hp=int(s["outpost_hp"])))

    def expected_behavior(self) -> str:
        with self._lock:
            s = dict(self.state)
        if s["game_progress"] != 4:
            return "未开赛 -> 目标 (0, 0)"
        if s["is_fortress"] == 1:
            pose = "Attack"
        elif s["is_battling"] == 1:
            pose = "Defend"
        else:
            pose = "Run"
        hp_ok = s["current_hp"] == 400 or (
            s["is_supply"] == 0 and 200 < s["current_hp"] < 400
        )
        bullet_ok = s["bullet_rest"] > 50
        if hp_ok and bullet_ok:
            goal = "(5.15, -3.95) [右路]" if s["outpost_hp"] > 0 else "(2.7, -0.6) [前哨站倒后]"
        else:
            goal = "(-1.5, -5.74) [补给区]"
        return f"目标 {goal} | 姿态 {pose}"

    def format_state(self) -> str:
        with self._lock:
            s = dict(self.state)
        return (
            f"game={s['game_progress']} hp={s['current_hp']} bullet={s['bullet_rest']} "
            f"supply={s['is_supply']} fortress={s['is_fortress']} "
            f"battling={s['is_battling']} outpost={s['outpost_hp']}  ==>  {self.expected_behavior()}"
        )

    def apply_preset(self, name: str) -> None:
        preset = PRESETS[name]
        with self._lock:
            for k in self.state:
                self.state[k] = preset[k]

    def set_field(self, key: str, value: int) -> None:
        with self._lock:
            self.state[key] = value


FIELD_ALIASES = {
    "game": "game_progress",
    "game_progress": "game_progress",
    "hp": "current_hp",
    "current_hp": "current_hp",
    "bullet": "bullet_rest",
    "bullet_rest": "bullet_rest",
    "supply": "is_supply",
    "is_supply": "is_supply",
    "fortress": "is_fortress",
    "is_fortress": "is_fortress",
    "battling": "is_battling",
    "is_battling": "is_battling",
    "outpost": "outpost_hp",
    "outpost_hp": "outpost_hp",
}


def print_help() -> None:
    print("\n[RMUC_RIGHT 裁判系统模拟控制台]")
    print("可用预设场景 (直接输入名称回车):")
    for name, cfg in PRESETS.items():
        print(f"  {name:<15s} - {cfg['desc']}")
    print("单项修改 (如 'hp 180' / 'outpost 0' / 'supply 1' / 'bullet 40' / 'game 4' / 'fortress 1' / 'battling 1'):")
    print("  show / help / q(退出)\n")


def interactive_loop(node: RightRefereePublisher) -> None:
    print_help()
    print("当前状态:", node.format_state())
    while rclpy.ok():
        try:
            line = input("RIGHT> ").strip()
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
            print("当前状态:", node.format_state())
            continue
        if line in PRESETS:
            node.apply_preset(line)
            print(f"已切换预设 [{line}]:", node.format_state())
            continue

        parts = line.split()
        if len(parts) == 2 and parts[0] in FIELD_ALIASES:
            try:
                val = int(parts[1])
            except ValueError:
                print("请输入整数值，例如: hp 300")
                continue
            node.set_field(FIELD_ALIASES[parts[0]], val)
            print("已更新:", node.format_state())
        else:
            print(f"未知指令: {line} (输入 help 查看用法)")

    rclpy.shutdown()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="RMUC_RIGHT 行为树裁判系统模拟发布脚本")
    parser.add_argument(
        "--preset",
        choices=list(PRESETS.keys()),
        default="attack",
        help="初始预设场景 (默认: attack)",
    )
    parser.add_argument("--game", type=int, default=None, help="覆盖 game_progress (4=比赛中)")
    parser.add_argument("--hp", type=int, default=None, help="覆盖 current_hp (0~400)")
    parser.add_argument("--bullet", type=int, default=None, help="覆盖 bullet_rest")
    parser.add_argument("--supply", type=int, choices=[0, 1], default=None, help="覆盖 is_supply (0/1)")
    parser.add_argument("--fortress", type=int, choices=[0, 1], default=None, help="覆盖 is_fortress (0/1)")
    parser.add_argument("--battling", type=int, choices=[0, 1], default=None, help="覆盖 is_battling (0/1)")
    parser.add_argument("--outpost", type=int, default=None, help="覆盖 outpost_hp")
    parser.add_argument("--rate", type=float, default=5.0, help="发布频率 Hz (默认: 5.0)")
    parser.add_argument("--no-interactive", action="store_true", help="非交互模式，按当前状态持续发布")
    parser.add_argument("--once", action="store_true", help="仅发布一次后退出")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    state = {k: v for k, v in PRESETS[args.preset].items() if k != "desc"}
    overrides = {
        "game_progress": args.game,
        "current_hp": args.hp,
        "bullet_rest": args.bullet,
        "is_supply": args.supply,
        "is_fortress": args.fortress,
        "is_battling": args.battling,
        "outpost_hp": args.outpost,
    }
    for k, v in overrides.items():
        if v is not None:
            state[k] = v

    rclpy.init()
    node = RightRefereePublisher(state, args.rate)
    try:
        if args.once:
            node.publish_once()
            print("已发布一次:", node.format_state())
            return

        if args.no_interactive or not sys.stdin.isatty():
            print(f"[RMUC_RIGHT] 以 {args.rate} Hz 持续发布:", node.format_state())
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
