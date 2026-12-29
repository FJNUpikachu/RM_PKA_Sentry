#!/usr/bin/env python3
"""RMUL_2027 行为树裁判系统闭环模拟控制台（适配 3V3 联盟赛策略 + 0x020D/0x0120 免费复活闭环）。

对应行为树: RM_PKA_Sentry/src/rm_sentry_nav/rm_behavior_tree/config/RMUL_2027.xml
发布话题 (5 个):
  - current_hp    (rm_interfaces/msg/CurrentHP)     [uint16]  ==0 战亡挂起; <20%(80) 触发回补, >=90%(360) 离场
  - game_progress (rm_interfaces/msg/GameProgress)  [uint16]  ==4 比赛中 (其余回原点 (0,0))
  - is_supply     (rm_interfaces/msg/IsSupply)      [uint8]   ==1 在补给区
  - bullet_rest   (rm_interfaces/msg/BulletRest)    [uint16]  <5% 触发回补, >=90% 离场 (默认峰值 200: <10 回补, >=180 离场)
  - sentry_info   (rm_interfaces/msg/SentryInfo)    [0x020D]  免费复活/剩余时间/基地血量等

订阅话题 (1 个，模拟裁判服务器 0x8080 闭环响应):
  - sentry_cmd    (rm_interfaces/msg/SentryCmd)     [0x0120]  接收确认免费复活(bit0=1)并自动结算复活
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
    IsSupply,
    SentryCmd,
    SentryInfo,
)

MAX_HP = 400

BASE_DEFAULT = {
    "game_progress": 4,
    "current_hp": 400,
    "bullet_rest": 200,
    "is_supply": 0,
    "can_free_resurrect": 0,
    "can_instant_resurrect": 0,
    "instant_resurrect_cost": 0,
    "remaining_gold_coin": 200,
    "stage_remain_time": 240,
    "base_hp": 5000,
    "countdown_sec": 0.0,
}


def _preset(desc: str, **overrides) -> dict:
    cfg = dict(BASE_DEFAULT)
    cfg.update(overrides)
    cfg["desc"] = desc
    return cfg


PRESETS = {
    "pregame": _preset("未开赛 -> 始终导航回原点 (0, 0)", game_progress=0),
    "attack": _preset(
        "开赛满血满弹 (hp=400, bullet=200) -> 占领中心控制区 (4.8, -2.4) 并沿绿框巡逻 + 围栏内追击"
    ),
    "low_hp": _preset(
        "低血量 (hp=70 < 20%) -> 立即打断巡逻/追击撤回补给区 (0, 0)",
        current_hp=70,
    ),
    "supplying_hp": _preset(
        "补给区回血中 (hp=320 [80% < 90%], is_supply=1) -> 滞回留在补给区直到 hp>=360 (90%)",
        current_hp=320,
        is_supply=1,
    ),
    "low_bullet": _preset(
        "低弹药 (bullet=8 [4% < 5%]) -> 立即打断巡逻/追击撤回补给区 (0, 0)",
        bullet_rest=8,
    ),
    "supplying_bullet": _preset(
        "补给区补弹中 (bullet=160 [80% < 90%], is_supply=1) -> 滞回留在补给区直到 >=90%",
        bullet_rest=160,
        is_supply=1,
    ),
    "recovered": _preset(
        "血弹恢复达标 (hp=380 [95%], bullet=190 [95%]) -> 解锁离开补给区重返中心巡逻",
        current_hp=380,
        bullet_rest=190,
        is_supply=0,
    ),
    "dead_countdown": _preset(
        "赛中阵亡 (hp=0) -> 立即挂起锁零速，等 8s 免费读秒结束自动确认免费复活",
        current_hp=0,
        can_free_resurrect=0,
        countdown_sec=8.0,
    ),
    "dead_free": _preset(
        "阵亡且免费复活已就绪 (hp=0, can_free=1) -> 立即发 bit0=1 免费复活",
        current_hp=0,
        can_free_resurrect=1,
    ),
    "endgame": _preset("比赛结束 (game_progress=5) -> 始终返回原点 (0, 0)", game_progress=5),
}

FIELD_ALIASES = {
    "game": "game_progress",
    "game_progress": "game_progress",
    "hp": "current_hp",
    "current_hp": "current_hp",
    "bullet": "bullet_rest",
    "bullet_rest": "bullet_rest",
    "supply": "is_supply",
    "is_supply": "is_supply",
    "free": "can_free_resurrect",
    "remain": "stage_remain_time",
    "base": "base_hp",
}


class RmulRefereePublisher(Node):
    def __init__(
        self,
        initial_state: dict,
        rate_hz: float,
        auto_ack: bool = True,
        revive_hp: int = 400,
    ) -> None:
        super().__init__("referee_sim_rmul_2027")
        self._lock = threading.Lock()
        self.state = dict(initial_state)
        self.auto_ack = auto_ack
        self.revive_hp = max(1, int(revive_hp))
        self.bullet_peak = max(1, int(self.state["bullet_rest"]))
        self._hp_latched = False
        self._bullet_latched = False
        self._last_cmd_raw = None
        self._countdown_deadline = 0.0
        cd = float(self.state.get("countdown_sec", 0.0))
        if cd > 0.0 and int(self.state["current_hp"]) <= 0:
            self._countdown_deadline = time.monotonic() + cd

        self.pub_hp = self.create_publisher(CurrentHP, "current_hp", 10)
        self.pub_game = self.create_publisher(GameProgress, "game_progress", 10)
        self.pub_supply = self.create_publisher(IsSupply, "is_supply", 10)
        self.pub_bullet = self.create_publisher(BulletRest, "bullet_rest", 10)
        self.pub_sentry_info = self.create_publisher(SentryInfo, "sentry_info", 10)
        self.sub_sentry_cmd = self.create_subscription(
            SentryCmd, "sentry_cmd", self._on_sentry_cmd, 10
        )

        self.timer = self.create_timer(1.0 / max(rate_hz, 0.5), self.publish_once)

    def _remaining_countdown_unlocked(self) -> float:
        if self._countdown_deadline <= 0.0:
            return 0.0
        return max(0.0, self._countdown_deadline - time.monotonic())

    def _on_sentry_cmd(self, msg: SentryCmd) -> None:
        with self._lock:
            changed = msg.raw_cmd != self._last_cmd_raw
            self._last_cmd_raw = msg.raw_cmd
            if changed:
                print(
                    f"\n[裁判收到 0x0120] raw=0x{msg.raw_cmd:08X} "
                    f"free={int(msg.confirm_resurrect)} instant={int(msg.confirm_instant_resurrect)}",
                    flush=True,
                )

            if not self.auto_ack or int(self.state["current_hp"]) > 0:
                return
            if int(self.state["game_progress"]) != 4:
                return

            if msg.confirm_resurrect and int(self.state["can_free_resurrect"]) == 1:
                self.state["current_hp"] = self.revive_hp
                self.state["can_free_resurrect"] = 0
                self._countdown_deadline = 0.0
                print(
                    f"[裁判结算 0x8080] 免费复活生效! current_hp -> {self.revive_hp}",
                    flush=True,
                )

    def _update_countdown_unlocked(self) -> None:
        if (
            int(self.state["current_hp"]) <= 0
            and self._countdown_deadline > 0.0
            and time.monotonic() >= self._countdown_deadline
        ):
            self._countdown_deadline = 0.0
            self.state["can_free_resurrect"] = 1
            print("\n[裁判读秒结束] can_free_resurrect -> 1 (等待哨兵发送 0x0120 bit0=1)", flush=True)

    def _update_hysteresis_preview(self, s: dict) -> tuple:
        hp = int(s["current_hp"])
        bul = int(s["bullet_rest"])
        if bul > self.bullet_peak:
            self.bullet_peak = bul
        hp_ratio = hp / float(MAX_HP)
        bul_ratio = bul / float(max(1, self.bullet_peak))
        if hp > 0:
            if hp_ratio + 1e-9 < 0.20:
                self._hp_latched = True
            elif hp_ratio + 1e-9 >= 0.90:
                self._hp_latched = False
            if bul_ratio + 1e-9 < 0.05:
                self._bullet_latched = True
            elif bul_ratio + 1e-9 >= 0.90:
                self._bullet_latched = False
        return hp_ratio, bul_ratio

    def publish_once(self) -> None:
        with self._lock:
            self._update_countdown_unlocked()
            s = dict(self.state)
            self._update_hysteresis_preview(s)

        self.pub_hp.publish(CurrentHP(current_hp=int(s["current_hp"])))
        self.pub_game.publish(GameProgress(game_progress=int(s["game_progress"])))
        self.pub_supply.publish(IsSupply(is_supply=int(s["is_supply"])))
        self.pub_bullet.publish(BulletRest(bullet_rest=int(s["bullet_rest"])))

        info = SentryInfo()
        info.can_free_resurrect = bool(s["can_free_resurrect"])
        info.can_instant_resurrect = bool(s["can_instant_resurrect"])
        info.instant_resurrect_cost = int(s["instant_resurrect_cost"])
        info.remaining_gold_coin = int(s["remaining_gold_coin"])
        info.stage_remain_time = int(s["stage_remain_time"])
        info.base_hp = int(s["base_hp"])
        self.pub_sentry_info.publish(info)

    def expected_behavior(self) -> str:
        with self._lock:
            s = dict(self.state)
            cd = self._remaining_countdown_unlocked()
            hp_r, bul_r = self._update_hysteresis_preview(s)
            need_sup = self._hp_latched or self._bullet_latched

        if int(s["current_hp"]) <= 0:
            if int(s["game_progress"]) != 4:
                return "战亡挂起 (赛外静默停稳)"
            if int(s["can_free_resurrect"]) == 1:
                return "战亡挂起 -> 立即发送 0x0120 确认免费复活 (bit0=1)"
            cd_txt = f", 免费读秒剩余 {cd:.1f}s" if cd > 0.0 else ""
            return f"战亡挂起 -> 停稳等待免费复活{cd_txt}"

        if int(s["game_progress"]) != 4:
            return "非比赛阶段 -> 始终回原点 (0, 0)"

        if need_sup:
            reasons = []
            if self._hp_latched:
                reasons.append(f"血{hp_r*100:.0f}%<90%")
            if self._bullet_latched:
                reasons.append(f"弹{bul_r*100:.0f}%<90%")
            return f"滞回补给中 ({', '.join(reasons)}) -> 目标补给区 (0, 0)"

        return "状态健康 -> 占领中心 (4.8,-2.4) 并沿绿框巡逻 / 围栏内(x<=7.70)追击"

    def format_state(self) -> str:
        with self._lock:
            s = dict(self.state)
            cd = self._remaining_countdown_unlocked()
        cd_part = f" cd={cd:.1f}s" if cd > 0.0 else ""
        return (
            f"game={s['game_progress']} hp={s['current_hp']}/{MAX_HP} "
            f"bullet={s['bullet_rest']}/{self.bullet_peak} supply={s['is_supply']} "
            f"free={s['can_free_resurrect']}{cd_part} ack={int(self.auto_ack)}  ==>  "
            f"{self.expected_behavior()}"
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
            self._update_hysteresis_preview(self.state)

    def trigger_kill(self, countdown_sec: float = 8.0) -> None:
        with self._lock:
            self.state["current_hp"] = 0
            self.state["can_free_resurrect"] = 1 if countdown_sec <= 0.0 else 0
            self._countdown_deadline = (
                time.monotonic() + countdown_sec if countdown_sec > 0.0 else 0.0
            )

    def set_field(self, key: str, value: int) -> None:
        with self._lock:
            self.state[key] = value
            if key == "current_hp" and value > 0:
                self._countdown_deadline = 0.0
                self.state["can_free_resurrect"] = 0
            self._update_hysteresis_preview(self.state)


def print_help() -> None:
    print("\n================ RMUL_2027 裁判模拟控制台 ================")
    print("预设列表:")
    for k, v in PRESETS.items():
        print(f"  preset {k:<17s} - {v['desc']}")
    print("\n快捷命令:")
    print("  hp <值>          设置血量 (0~400; <80 回补, >=360 离场)")
    print("  bullet <值>      设置允许发弹量 (<5% 回补, >=90% 离场)")
    print("  supply <0|1>     设置补给区 RFID")
    print("  game <0..5>      设置比赛阶段 (4=比赛中)")
    print("  kill [秒]        模拟阵亡并启动免费复活读秒 (默认 8s, 0=立即可免费复活)")
    print("  revive [血量]    手动强制复活 (默认 400)")
    print("  ack <0|1>        开关裁判对 0x0120 复活指令自动结算")
    print("  status / help / quit")
    print("==========================================================\n")


def interactive_loop(node: RmulRefereePublisher) -> None:
    print_help()
    print("当前状态:", node.format_state())
    while rclpy.ok():
        try:
            line = input("RMUL-Referee> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not line:
            continue
        parts = line.split()
        cmd = parts[0].lower()

        if cmd in ("quit", "exit", "q"):
            break
        if cmd in ("help", "h", "?"):
            print_help()
            continue
        if cmd == "status":
            print("当前状态:", node.format_state())
            continue
        if cmd == "preset" and len(parts) == 2 and parts[1] in PRESETS:
            node.apply_preset(parts[1])
            print("已切换预设:", node.format_state())
            continue
        if cmd in PRESETS and len(parts) == 1:
            node.apply_preset(cmd)
            print("已切换预设:", node.format_state())
            continue
        if cmd == "kill":
            sec = 8.0
            if len(parts) >= 2:
                try:
                    sec = max(0.0, float(parts[1]))
                except ValueError:
                    print("用法: kill [读秒秒数]")
                    continue
            node.trigger_kill(sec)
            print("已触发阵亡:", node.format_state())
            continue
        if cmd == "revive":
            hp = node.revive_hp
            if len(parts) >= 2:
                try:
                    hp = max(1, int(parts[1]))
                except ValueError:
                    print("用法: revive [恢复血量]")
                    continue
            node.set_field("current_hp", hp)
            print("已手动复活:", node.format_state())
            continue
        if cmd == "ack" and len(parts) == 2 and parts[1] in ("0", "1"):
            node.auto_ack = parts[1] == "1"
            print("已更新自动结算:", node.format_state())
            continue
        if len(parts) == 2 and cmd in FIELD_ALIASES:
            try:
                val = int(parts[1])
            except ValueError:
                print("请输入整数值，例如: hp 70 或 bullet 8")
                continue
            node.set_field(FIELD_ALIASES[cmd], val)
            print("已更新:", node.format_state())
            continue

        print(f"未知指令: {line} (输入 help 查看用法)")

    rclpy.shutdown()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="RMUL_2027 行为树裁判系统闭环模拟发布脚本")
    parser.add_argument(
        "--preset", choices=list(PRESETS.keys()), default="attack", help="初始预设场景 (默认: attack)"
    )
    parser.add_argument("--game", type=int, default=None, help="覆盖 game_progress (4=比赛中)")
    parser.add_argument("--hp", type=int, default=None, help="覆盖 current_hp (0~400)")
    parser.add_argument("--bullet", type=int, default=None, help="覆盖 bullet_rest")
    parser.add_argument("--supply", type=int, choices=[0, 1], default=None, help="覆盖 is_supply")
    parser.add_argument("--free-revive", type=int, choices=[0, 1], default=None, help="覆盖 can_free_resurrect")
    parser.add_argument("--countdown", type=float, default=None, help="阵亡免费复活倒计时秒数")
    parser.add_argument("--revive-hp", type=int, default=400, help="自动复活恢复血量 (默认: 400)")
    parser.add_argument("--no-auto-ack", action="store_true", help="关闭自动结算复活")
    parser.add_argument("--rate", type=float, default=5.0, help="发布频率 Hz (默认: 5.0)")
    parser.add_argument("--no-interactive", action="store_true", help="非交互模式持续发布")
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
        "can_free_resurrect": args.free_revive,
        "countdown_sec": args.countdown,
    }
    for k, v in overrides.items():
        if v is not None:
            state[k] = v

    rclpy.init()
    node = RmulRefereePublisher(
        state, args.rate, auto_ack=not args.no_auto_ack, revive_hp=args.revive_hp
    )
    try:
        if args.once:
            node.publish_once()
            print("已发布一次:", node.format_state())
            return
        if args.no_interactive or not sys.stdin.isatty():
            print(f"[RMUL_2027] 以 {args.rate} Hz 持续发布:", node.format_state())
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
