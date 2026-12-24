#!/usr/bin/env python3
"""RMUC_LEFT_PURSUIT_TEST 行为树裁判系统闭环模拟控制台（含 RM 2027 0x020D/0x0120 战亡复活闭环）。

对应行为树: RM_PKA_Sentry/src/rm_sentry_nav/rm_behavior_tree/config/RMUC_LEFT_PURSUIT_TEST.xml
发布话题 (8 个):
  - current_hp    (rm_interfaces/msg/CurrentHP)     [uint16]  ==0 战亡挂起, ==400 满血, 200<hp<400 中血, <=200 低血
  - game_progress (rm_interfaces/msg/GameProgress)  [uint16]  ==4 比赛中
  - is_supply     (rm_interfaces/msg/IsSupply)      [uint8]   ==1 在补给区
  - bullet_rest   (rm_interfaces/msg/BulletRest)    [uint16]  >50 弹量充足
  - is_fortress   (rm_interfaces/msg/IsFortress)    [uint8]   ==1 刷到堡垒 RFID -> Attack 姿态
  - is_battling   (rm_interfaces/msg/IsBattling)    [uint8]   ==1 交战中 -> Defend 姿态 (否则 Run)
  - outpost_hp    (rm_interfaces/msg/OutpostHP)     [uint16]  >0 左路锚点 (7.2, 4.7), ==0 中路锚点 (2.7, -0.6)
  - sentry_info   (rm_interfaces/msg/SentryInfo)    [0x020D]  免费复活/立即复活/复活花费/金币/剩余时间/基地血量等

订阅话题 (1 个，模拟裁判服务器 0x8080 闭环响应):
  - sentry_cmd    (rm_interfaces/msg/SentryCmd)     [0x0120]  接收确认免费复活(bit0) / 兑换立即复活(bit1) 并自动结算复活
"""

import argparse
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rm_interfaces.msg import (
    BulletRest,
    CurrentHP,
    GameProgress,
    IsBattling,
    IsFortress,
    IsSupply,
    OutpostHP,
    SentryCmd,
    SentryInfo,
)


BASE_DEFAULT = {
    "game_progress": 4,
    "current_hp": 400,
    "bullet_rest": 200,
    "is_supply": 0,
    "is_fortress": 0,
    "is_battling": 0,
    "outpost_hp": 1500,
    "can_free_resurrect": 0,
    "can_instant_resurrect": 0,
    "instant_resurrect_cost": 100,
    "remaining_gold_coin": 300,
    "stage_remain_time": 300,
    "base_hp": 5000,
    "exchanged_ammo": 0,
    "remote_ammo_count": 0,
    "remote_hp_count": 0,
    "countdown_sec": 0.0,
}


def _preset(desc: str, **overrides) -> dict:
    cfg = dict(BASE_DEFAULT)
    cfg.update(overrides)
    cfg["desc"] = desc
    return cfg


PRESETS = {
    "pregame": _preset("未开赛 -> 回起点 (0, 0)", game_progress=0),
    "attack": _preset(
        "开赛满血满弹 + 前哨站存活 -> 左路锚点 (7.2, 4.7) 警戒/追击, Run 姿态"
    ),
    "battle": _preset(
        "交战中中血 (320) -> 保持左路 (7.2, 4.7), Defend 姿态",
        current_hp=320,
        bullet_rest=180,
        is_battling=1,
    ),
    "fortress_pose": _preset(
        "刷到堡垒 RFID -> 左路 (7.2, 4.7), Attack 姿态",
        is_fortress=1,
    ),
    "outpost_down": _preset(
        "前哨站被毁 (outpost_hp=0) -> 切换中路锚点 (2.7, -0.6)",
        outpost_hp=0,
    ),
    "low_hp": _preset(
        "低血量 (150 <= 200) -> 立即打断追击撤回补给区 (-1.5, -5.74)",
        current_hp=150,
    ),
    "supplying": _preset(
        "补给区回血中 (hp=320, is_supply=1) -> 滞回留在补给区直到回满 400",
        current_hp=320,
        is_supply=1,
    ),
    "low_bullet": _preset(
        "低弹量 (bullet=30 <= 50) -> 立即打断追击撤回补给区 (-1.5, -5.74)",
        bullet_rest=30,
    ),
    "dead_countdown": _preset(
        "中期常规阵亡 (hp=0, 非残局/前哨存活) -> 挂起停稳，等 8s 读秒结束后自动免费复活",
        current_hp=0,
        can_free_resurrect=0,
        can_instant_resurrect=1,
        instant_resurrect_cost=100,
        remaining_gold_coin=300,
        stage_remain_time=300,
        outpost_hp=1500,
        base_hp=5000,
        countdown_sec=8.0,
    ),
    "dead_free": _preset(
        "阵亡且免费复活已就绪 (hp=0, can_free=1) -> 优先发 bit0=1 免费复活 (不扣金币)",
        current_hp=0,
        can_free_resurrect=1,
        can_instant_resurrect=1,
        instant_resurrect_cost=100,
        remaining_gold_coin=300,
        stage_remain_time=90,
    ),
    "dead_instant_endgame": _preset(
        "残局阵亡 (hp=0, remain=90s<=120s, gold=300>=100) -> 立即发 bit1=1 扣金币买活",
        current_hp=0,
        can_free_resurrect=0,
        can_instant_resurrect=1,
        instant_resurrect_cost=100,
        remaining_gold_coin=300,
        stage_remain_time=90,
        countdown_sec=15.0,
    ),
    "dead_instant_crisis": _preset(
        "中期危机阵亡 (hp=0, 前哨已毁/基地掉血, gold=300>=100) -> 立即发 bit1=1 买活回防",
        current_hp=0,
        can_free_resurrect=0,
        can_instant_resurrect=1,
        instant_resurrect_cost=100,
        remaining_gold_coin=300,
        stage_remain_time=260,
        outpost_hp=0,
        base_hp=4500,
        countdown_sec=15.0,
    ),
    "dead_no_gold": _preset(
        "残局阵亡但金币不足 (hp=0, cost=200 > gold=50) -> 拦截买活，等 8s 读秒转免费复活",
        current_hp=0,
        can_free_resurrect=0,
        can_instant_resurrect=1,
        instant_resurrect_cost=200,
        remaining_gold_coin=50,
        stage_remain_time=60,
        countdown_sec=8.0,
    ),
}


class PursuitRefereePublisher(Node):
    def __init__(
        self, initial_state: dict, rate_hz: float, auto_ack: bool = True, revive_hp: int = 400
    ) -> None:
        super().__init__("mock_referee_left_pursuit")
        self._lock = threading.Lock()
        self.state = dict(initial_state)
        self.auto_ack = auto_ack
        self.revive_hp = revive_hp
        self._countdown_deadline = 0.0
        self._last_cmd_raw = None

        if float(self.state.get("countdown_sec", 0.0)) > 0.0 and int(self.state["current_hp"]) == 0:
            self._countdown_deadline = time.monotonic() + float(self.state["countdown_sec"])

        self.pub_hp = self.create_publisher(CurrentHP, "current_hp", 10)
        self.pub_game = self.create_publisher(GameProgress, "game_progress", 10)
        self.pub_supply = self.create_publisher(IsSupply, "is_supply", 10)
        self.pub_bullet = self.create_publisher(BulletRest, "bullet_rest", 10)
        self.pub_fortress = self.create_publisher(IsFortress, "is_fortress", 10)
        self.pub_battling = self.create_publisher(IsBattling, "is_battling", 10)
        self.pub_outpost = self.create_publisher(OutpostHP, "outpost_hp", 10)
        self.pub_sentry_info = self.create_publisher(SentryInfo, "sentry_info", 10)

        self.sub_sentry_cmd = self.create_subscription(
            SentryCmd, "sentry_cmd", self._on_sentry_cmd, 10
        )

        self.timer = self.create_timer(1.0 / max(rate_hz, 0.1), self.publish_once)

    def _remaining_countdown_unlocked(self) -> float:
        if self._countdown_deadline <= 0.0 or int(self.state["current_hp"]) > 0:
            return 0.0
        return max(0.0, self._countdown_deadline - time.monotonic())

    def _on_sentry_cmd(self, msg: SentryCmd) -> None:
        log_line = None
        with self._lock:
            changed_raw = msg.raw_cmd != self._last_cmd_raw
            self._last_cmd_raw = msg.raw_cmd

            if int(self.state["current_hp"]) <= 0 and int(self.state["game_progress"]) == 4:
                if msg.confirm_resurrect:
                    if int(self.state["can_free_resurrect"]) == 1 and self.auto_ack:
                        self.state["current_hp"] = self.revive_hp
                        self.state["can_free_resurrect"] = 0
                        self.state["can_instant_resurrect"] = 0
                        self._countdown_deadline = 0.0
                        log_line = (
                            f"\n[裁判服务器 ACK] 收到 0x0120 确认免费复活 "
                            f"(raw=0x{msg.raw_cmd:08X}) -> 免费复活成功! hp={self.revive_hp}"
                        )
                    elif changed_raw:
                        log_line = (
                            f"\n[裁判服务器 RX] 收到确认免费复活请求 (raw=0x{msg.raw_cmd:08X}, "
                            f"auto_ack={self.auto_ack})"
                        )
                elif msg.confirm_instant_resurrect:
                    cost = int(self.state["instant_resurrect_cost"])
                    gold = int(self.state["remaining_gold_coin"])
                    if (
                        int(self.state["can_instant_resurrect"]) == 1
                        and gold >= cost
                        and self.auto_ack
                    ):
                        self.state["remaining_gold_coin"] = gold - cost
                        self.state["current_hp"] = self.revive_hp
                        self.state["can_free_resurrect"] = 0
                        self.state["can_instant_resurrect"] = 0
                        self._countdown_deadline = 0.0
                        log_line = (
                            f"\n[裁判服务器 ACK] 收到 0x0120 兑换立即复活 "
                            f"(raw=0x{msg.raw_cmd:08X}) -> 扣除金币 {cost} "
                            f"(剩余 {self.state['remaining_gold_coin']}), "
                            f"立即复活成功! hp={self.revive_hp}"
                        )
                    elif changed_raw:
                        log_line = (
                            f"\n[裁判服务器 RX] 收到立即复活请求 (raw=0x{msg.raw_cmd:08X}, "
                            f"can_instant={self.state['can_instant_resurrect']}, "
                            f"gold={gold}, cost={cost}, auto_ack={self.auto_ack})"
                        )
            elif changed_raw and not msg.confirm_resurrect and not msg.confirm_instant_resurrect:
                log_line = f"\n[裁判服务器 RX] 收到 0x0120 复活位清零同步帧 (raw=0x{msg.raw_cmd:08X})"

        if log_line:
            print(log_line, flush=True)

    def publish_once(self) -> None:
        countdown_ready_notice = False
        with self._lock:
            if (
                int(self.state["current_hp"]) <= 0
                and self._countdown_deadline > 0.0
                and time.monotonic() >= self._countdown_deadline
            ):
                self._countdown_deadline = 0.0
                if int(self.state["can_free_resurrect"]) == 0:
                    self.state["can_free_resurrect"] = 1
                    countdown_ready_notice = True
            s = dict(self.state)

        if countdown_ready_notice:
            print(
                "\n[裁判服务器] 复活读秒结束 -> 0x020D can_free_resurrect=1 已下发!",
                flush=True,
            )

        self.pub_hp.publish(CurrentHP(current_hp=int(s["current_hp"])))
        self.pub_game.publish(GameProgress(game_progress=int(s["game_progress"])))
        self.pub_supply.publish(IsSupply(is_supply=int(s["is_supply"])))
        self.pub_bullet.publish(BulletRest(bullet_rest=int(s["bullet_rest"])))
        self.pub_fortress.publish(IsFortress(is_fortress=int(s["is_fortress"])))
        self.pub_battling.publish(IsBattling(is_battling=int(s["is_battling"])))
        self.pub_outpost.publish(OutpostHP(outpost_hp=int(s["outpost_hp"])))

        info = SentryInfo()
        info.exchanged_projectile_allowance = int(s["exchanged_ammo"])
        info.remote_projectile_exchange_count = int(s["remote_ammo_count"])
        info.remote_hp_exchange_count = int(s["remote_hp_count"])
        info.can_free_resurrect = bool(s["can_free_resurrect"])
        info.can_instant_resurrect = bool(s["can_instant_resurrect"])
        info.instant_resurrect_cost = int(s["instant_resurrect_cost"])
        info.is_out_of_combat = not bool(s["is_battling"])
        info.remaining_ammo_exchange = 500
        info.current_posture = (
            1 if int(s["is_fortress"]) == 1 else (2 if int(s["is_battling"]) == 1 else 3)
        )
        info.can_activate_energy_mechanism = False
        info.is_enhanced_posture = False
        info.attack_weakening_remain_sec = 60
        info.defend_weakening_remain_sec = 60
        info.move_weakening_remain_sec = 60
        info.remaining_gold_coin = int(s["remaining_gold_coin"])
        info.projectile_allowance_fortress = 0
        info.stage_remain_time = int(s["stage_remain_time"])
        info.base_hp = int(s["base_hp"])
        self.pub_sentry_info.publish(info)

    def expected_behavior(self) -> str:
        with self._lock:
            s = dict(self.state)
            cd = self._remaining_countdown_unlocked()

        if int(s["current_hp"]) <= 0:
            if int(s["game_progress"]) != 4:
                return "战亡挂起 (赛外静默锁死底盘，不发复活请求)"
            if int(s["can_free_resurrect"]) == 1:
                return "战亡挂起 -> 立即发送 0x0120 确认免费复活 (bit0=1)"
            urgent = (
                (0 < int(s["stage_remain_time"]) <= 120)
                or int(s["outpost_hp"]) == 0
                or (0 < int(s["base_hp"]) < 5000)
            )
            affordable = int(s["remaining_gold_coin"]) >= int(s["instant_resurrect_cost"])
            if int(s["can_instant_resurrect"]) == 1 and urgent and affordable:
                return (
                    f"战亡挂起 -> 立即发送 0x0120 兑换立即复活 "
                    f"(bit1=1, 花费 {s['instant_resurrect_cost']} 金币)"
                )
            cd_txt = f", 免费读秒剩余 {cd:.1f}s" if cd > 0.0 else ""
            return f"战亡挂起 -> 取消导航并锁零速，等待复活条件{cd_txt}"

        if int(s["game_progress"]) != 4:
            return "未开赛 -> 目标 (0, 0)"
        if int(s["is_fortress"]) == 1:
            pose = "Attack"
        elif int(s["is_battling"]) == 1:
            pose = "Defend"
        else:
            pose = "Run"
        hp_ok = int(s["current_hp"]) == 400 or (
            int(s["is_supply"]) == 0 and 200 < int(s["current_hp"]) < 400
        )
        bullet_ok = int(s["bullet_rest"]) > 50
        if hp_ok and bullet_ok:
            goal = (
                "(7.2, 4.7) [左路警戒/追击]"
                if int(s["outpost_hp"]) > 0
                else "(2.7, -0.6) [中路警戒/追击]"
            )
        else:
            goal = "(-1.5, -5.74) [补给区撤退]"
        return f"目标 {goal} | 姿态 {pose}"

    def format_state(self) -> str:
        with self._lock:
            s = dict(self.state)
            cd = self._remaining_countdown_unlocked()
        cd_part = f" cd={cd:.1f}s" if cd > 0.0 else ""
        return (
            f"game={s['game_progress']} remain={s['stage_remain_time']}s "
            f"hp={s['current_hp']} bullet={s['bullet_rest']} gold={s['remaining_gold_coin']} "
            f"outpost={s['outpost_hp']} base={s['base_hp']} "
            f"free={s['can_free_resurrect']} instant={s['can_instant_resurrect']}"
            f"(cost={s['instant_resurrect_cost']}){cd_part} "
            f"ack={int(self.auto_ack)}  ==>  {self.expected_behavior()}"
        )

    def apply_preset(self, name: str) -> None:
        preset = PRESETS[name]
        with self._lock:
            for k in BASE_DEFAULT:
                self.state[k] = preset[k]
            cd = float(preset.get("countdown_sec", 0.0))
            self._countdown_deadline = (
                time.monotonic() + cd if (cd > 0.0 and int(self.state["current_hp"]) <= 0) else 0.0
            )

    def trigger_kill(self, countdown_sec: float = 8.0) -> None:
        with self._lock:
            self.state["current_hp"] = 0
            self.state["can_free_resurrect"] = 1 if countdown_sec <= 0.0 else 0
            self.state["can_instant_resurrect"] = 1
            self._countdown_deadline = (
                time.monotonic() + countdown_sec if countdown_sec > 0.0 else 0.0
            )

    def set_field(self, key: str, value: int) -> None:
        with self._lock:
            self.state[key] = value
            if key == "current_hp" and value > 0:
                self._countdown_deadline = 0.0
                self.state["can_free_resurrect"] = 0
                self.state["can_instant_resurrect"] = 0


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
    "free": "can_free_resurrect",
    "can_free_resurrect": "can_free_resurrect",
    "instant": "can_instant_resurrect",
    "can_instant_resurrect": "can_instant_resurrect",
    "cost": "instant_resurrect_cost",
    "instant_resurrect_cost": "instant_resurrect_cost",
    "gold": "remaining_gold_coin",
    "remaining_gold_coin": "remaining_gold_coin",
    "remain": "stage_remain_time",
    "stage_remain_time": "stage_remain_time",
    "base": "base_hp",
    "base_hp": "base_hp",
}


def print_help() -> None:
    print("\n[RMUC_LEFT_PURSUIT 裁判系统闭环模拟控制台 (含 RM 2027 战亡复活)]")
    print("可用预设场景 (直接输入名称回车):")
    for name, cfg in PRESETS.items():
        print(f"  {name:<22s} - {cfg['desc']}")
    print("\n快捷战亡/复活与单项修改指令:")
    print("  kill [秒数]    - 模拟哨兵阵亡并启动免费复活倒计时 (默认 8s，例: 'kill' 或 'kill 5')")
    print("  hp <0~400>     - 修改当前血量 (设为 >0 手动复活)")
    print("  gold <金币>    - 修改队伍剩余金币 (0x0208)")
    print("  cost <金币>    - 修改立即复活所需金币 (0x020D)")
    print("  remain <秒>    - 修改比赛剩余时间 (<=120s 触发残局买活)")
    print("  outpost <血量> - 修改前哨站血量 (0 触发危机买活 & 切中路锚点)")
    print("  base <血量>    - 修改己方基地血量 (<5000 触发基地危机买活)")
    print("  free <0|1>     - 修改是否可确认免费复活 (0x020D bit19)")
    print("  instant <0|1>  - 修改是否可兑换立即复活 (0x020D bit20)")
    print("  revive_hp <值> - 设置自动确认复活后的恢复血量 (默认 400，设 150 可测复活后自动回补给)")
    print("  ack <0|1>      - 开关裁判服务器对 0x0120 复活指令的自动结算响应 (默认 1)")
    print("  bullet / supply / fortress / battling / game / show / help / q(退出)\n")


def interactive_loop(node: PursuitRefereePublisher) -> None:
    print_help()
    print("当前状态:", node.format_state())
    while rclpy.ok():
        try:
            line = input("PURSUIT_REF> ").strip()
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
        if parts[0] == "kill" and len(parts) in (1, 2):
            try:
                sec = float(parts[1]) if len(parts) == 2 else 8.0
            except ValueError:
                print("请输入数字秒数，例如: kill 8")
                continue
            node.trigger_kill(sec)
            print(f"已模拟阵亡 (倒计时 {sec:.1f}s):", node.format_state())
            continue

        if len(parts) == 2 and parts[0] == "ack":
            node.auto_ack = parts[1] not in ("0", "off", "false", "False")
            print("已更新 auto_ack:", node.format_state())
            continue

        if len(parts) == 2 and parts[0] == "revive_hp":
            try:
                node.revive_hp = max(1, int(parts[1]))
            except ValueError:
                print("请输入正整数血量，例如: revive_hp 400 或 revive_hp 150")
                continue
            print(f"已设置自动复活恢复血量 revive_hp={node.revive_hp}")
            continue

        if len(parts) == 2 and parts[0] in FIELD_ALIASES:
            try:
                val = int(parts[1])
            except ValueError:
                print("请输入整数值，例如: hp 0 或 gold 300")
                continue
            node.set_field(FIELD_ALIASES[parts[0]], val)
            print("已更新:", node.format_state())
        else:
            print(f"未知指令: {line} (输入 help 查看用法)")

    rclpy.shutdown()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="RMUC_LEFT_PURSUIT_TEST 行为树裁判系统闭环模拟发布脚本"
    )
    parser.add_argument(
        "--preset",
        choices=list(PRESETS.keys()),
        default="attack",
        help="初始预设场景 (默认: attack)",
    )
    parser.add_argument("--game", type=int, default=None, help="覆盖 game_progress (4=比赛中)")
    parser.add_argument("--hp", type=int, default=None, help="覆盖 current_hp (0~400)")
    parser.add_argument("--bullet", type=int, default=None, help="覆盖 bullet_rest")
    parser.add_argument("--supply", type=int, choices=[0, 1], default=None, help="覆盖 is_supply")
    parser.add_argument(
        "--fortress", type=int, choices=[0, 1], default=None, help="覆盖 is_fortress"
    )
    parser.add_argument(
        "--battling", type=int, choices=[0, 1], default=None, help="覆盖 is_battling"
    )
    parser.add_argument("--outpost", type=int, default=None, help="覆盖 outpost_hp")
    parser.add_argument(
        "--free-revive", type=int, choices=[0, 1], default=None, help="覆盖 can_free_resurrect"
    )
    parser.add_argument(
        "--instant-revive",
        type=int,
        choices=[0, 1],
        default=None,
        help="覆盖 can_instant_resurrect",
    )
    parser.add_argument("--cost", type=int, default=None, help="覆盖 instant_resurrect_cost")
    parser.add_argument("--gold", type=int, default=None, help="覆盖 remaining_gold_coin")
    parser.add_argument("--remain", type=int, default=None, help="覆盖 stage_remain_time (秒)")
    parser.add_argument("--base", type=int, default=None, help="覆盖 base_hp")
    parser.add_argument(
        "--countdown", type=float, default=None, help="阵亡免费复活倒计时秒数 (0=不倒计时)"
    )
    parser.add_argument(
        "--revive-hp", type=int, default=400, help="自动确认复活后的恢复血量 (默认: 400)"
    )
    parser.add_argument(
        "--no-auto-ack",
        action="store_true",
        help="关闭裁判对 0x0120 复活指令的自动结算恢复 (仅打印接收日志)",
    )
    parser.add_argument("--rate", type=float, default=5.0, help="发布频率 Hz (默认: 5.0)")
    parser.add_argument(
        "--no-interactive", action="store_true", help="非交互模式，按当前状态持续发布"
    )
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
        "can_free_resurrect": args.free_revive,
        "can_instant_resurrect": args.instant_revive,
        "instant_resurrect_cost": args.cost,
        "remaining_gold_coin": args.gold,
        "stage_remain_time": args.remain,
        "base_hp": args.base,
        "countdown_sec": args.countdown,
    }
    for k, v in overrides.items():
        if v is not None:
            state[k] = v

    rclpy.init()
    node = PursuitRefereePublisher(
        state, args.rate, auto_ack=not args.no_auto_ack, revive_hp=args.revive_hp
    )
    try:
        if args.once:
            node.publish_once()
            print("已发布一次:", node.format_state())
            return

        if args.no_interactive or not sys.stdin.isatty():
            print(f"[RMUC_LEFT_PURSUIT] 以 {args.rate} Hz 持续发布:", node.format_state())
            rclpy.spin(node)
        else:
            def _spin_worker() -> None:
                try:
                    rclpy.spin(node)
                except ExternalShutdownException:
                    pass

            spin_thread = threading.Thread(target=_spin_worker, daemon=True)
            spin_thread.start()
            interactive_loop(node)
            spin_thread.join(timeout=1.0)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        node.destroy_node()


if __name__ == "__main__":
    main()
