#!/usr/bin/env python3
"""RMUL_2027 行为树裁判系统闭环模拟控制台（对齐 RMUL 2027 V1.0.0 规则 3.1.3 & 3.3.2）。

对应行为树: RM_PKA_Sentry/src/rm_sentry_nav/rm_behavior_tree/config/RMUL_2027.xml
发布话题 (5 个，已移除补弹触发，新增虚弱状态):
  - current_hp    (rm_interfaces/msg/CurrentHP)     [uint16]  ==0 战亡挂起; <20%(80) 触发回补, >90%(>360) 离场
  - game_progress (rm_interfaces/msg/GameProgress)  [uint16]  ==4 比赛中 (其余回原点 (0,0))
  - is_supply     (rm_interfaces/msg/IsSupply)      [uint8]   ==1 在补给区 (踩卡自动解除虚弱)
  - is_weakened   (std_msgs/msg/Bool)               [bool]    true=虚弱状态 (复活后自动置 true, 进补给区置 false)
  - sentry_info   (rm_interfaces/msg/SentryInfo)    [0x020D]  剩余时间/基地血量等伴随字段

RMUL 2027 复活规则闭环 (3.3.2.2):
  - 战亡自动读条复活：首次 5s，后续每次战亡 +5s (5s -> 10s -> 15s ...)，无需 0x0120 确认
  - 复活瞬间恢复 20% 血量 (80 HP) 并进入虚弱状态 (is_weakened=True)
  - 检测到己方补给区 RFID (supply 1) 时立即解除虚弱 (is_weakened=False)，并可按 25%/s (100 HP/s) 回血
  - 行为树要求：复活后或虚弱状态下必须前往补给点，直至解除虚弱且 hp > 90% (>360) 才重新出发
"""

import argparse
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rm_interfaces.msg import (
    CurrentHP,
    GameProgress,
    IsSupply,
    SentryCmd,
    SentryInfo,
)
from std_msgs.msg import Bool

MAX_HP = 400
REVIVE_HP_DEFAULT = 80  # RMUL 2027: 复活恢复 20% 上限血量 (400 * 0.20 = 80)
SUPPLY_HEAL_PER_SEC = 100.0  # RMUL 2027: 补给区每秒恢复 25% 上限血量 (100 HP/s)

BASE_DEFAULT = {
    "game_progress": 4,
    "current_hp": 400,
    "is_supply": 0,
    "is_weakened": 0,
    "can_free_resurrect": 0,
    "can_instant_resurrect": 0,
    "instant_resurrect_cost": 0,
    "remaining_gold_coin": 0,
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
        "开赛满血无虚弱 (hp=400, weakened=0) -> 占领中心控制区 (4.8, -2.4) 并沿绿框巡逻 + 围栏内追击"
    ),
    "low_hp": _preset(
        "低血量 (hp=70 < 20%) -> 立即打断巡逻/追击撤回补给区 (0, 0)",
        current_hp=70,
    ),
    "weakened": _preset(
        "满血但处于虚弱状态 (hp=400, weakened=1, supply=0) -> 必须撤回补给点 (0, 0) 解除虚弱",
        current_hp=400,
        is_weakened=1,
        is_supply=0,
    ),
    "revived_weak": _preset(
        "刚复活状态 (hp=80 [20%], weakened=1, supply=0) -> 必须赴补给点解虚弱并回血至 >90% (>360)",
        current_hp=80,
        is_weakened=1,
        is_supply=0,
    ),
    "supplying_hp": _preset(
        "补给区已解虚弱但未达标 (hp=360 [90% 未>90%], weakened=0, supply=1) -> 继续留守补给区",
        current_hp=360,
        is_weakened=0,
        is_supply=1,
    ),
    "recovered": _preset(
        "虚弱已解除且血量 >90% (hp=380 [95%], weakened=0, supply=0) -> 解锁重返中心控制区",
        current_hp=380,
        is_weakened=0,
        is_supply=0,
    ),
    "dead_countdown": _preset(
        "赛中阵亡 (hp=0) -> 挂起锁零速，5s 后自动复活为 80 HP (20%) + 虚弱状态",
        current_hp=0,
        is_weakened=0,
        countdown_sec=5.0,
    ),
    "endgame": _preset("比赛结束 (game_progress=5) -> 始终返回原点 (0, 0)", game_progress=5),
}

FIELD_ALIASES = {
    "game": "game_progress",
    "game_progress": "game_progress",
    "hp": "current_hp",
    "current_hp": "current_hp",
    "supply": "is_supply",
    "is_supply": "is_supply",
    "weakened": "is_weakened",
    "weak": "is_weakened",
    "is_weakened": "is_weakened",
    "remain": "stage_remain_time",
    "base": "base_hp",
}


class RmulRefereePublisher(Node):
    def __init__(
        self,
        initial_state: dict,
        rate_hz: float,
        auto_heal: bool = False,
        revive_hp: int = REVIVE_HP_DEFAULT,
    ) -> None:
        super().__init__("referee_sim_rmul_2027")
        self._lock = threading.Lock()
        self.state = dict(initial_state)
        self.auto_heal = bool(auto_heal)
        self.revive_hp = max(1, min(MAX_HP, int(revive_hp)))
        self.death_count = 0
        self._hp_latched = False
        self._post_revive_weakened = False
        self._last_cmd_raw = None
        self._last_tick_time = time.monotonic()
        self._hp_float = float(self.state["current_hp"])
        self._countdown_deadline = 0.0
        cd = float(self.state.get("countdown_sec", 0.0))
        if cd > 0.0 and int(self.state["current_hp"]) <= 0:
            self.death_count = 1
            self._countdown_deadline = time.monotonic() + cd

        self.pub_hp = self.create_publisher(CurrentHP, "current_hp", 10)
        self.pub_game = self.create_publisher(GameProgress, "game_progress", 10)
        self.pub_supply = self.create_publisher(IsSupply, "is_supply", 10)
        self.pub_weakened = self.create_publisher(Bool, "is_weakened", 10)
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

    def _step_dynamics_unlocked(self) -> None:
        now = time.monotonic()
        dt = max(0.0, min(1.0, now - self._last_tick_time))
        self._last_tick_time = now

        # 1. RMUL 2027 自动复活读条结束 -> 直接复活至 20% 血 (80 HP) 并进入虚弱状态
        if (
            int(self.state["current_hp"]) <= 0
            and self._countdown_deadline > 0.0
            and now >= self._countdown_deadline
        ):
            self._countdown_deadline = 0.0
            self.state["current_hp"] = self.revive_hp
            self._hp_float = float(self.revive_hp)
            self.state["can_free_resurrect"] = 0
            if int(self.state["is_supply"]) == 1:
                self.state["is_weakened"] = 0
                self._post_revive_weakened = False
                self._hp_latched = True
                print(
                    f"\n[裁判自动复活] 读条结束 -> hp={self.revive_hp} (已在补给区，虚弱即时解除，继续回血至 >90%)",
                    flush=True,
                )
            else:
                self.state["is_weakened"] = 1
                self._post_revive_weakened = True
                self._hp_latched = True
                print(
                    f"\n[裁判自动复活] 读条结束 -> hp={self.revive_hp} (20%), is_weakened=1 "
                    "(必须前往补给点踩 RFID 解除虚弱且回血至 >90%)",
                    flush=True,
                )

        # 2. 在补给区 (is_supply == 1) 时自动按 25%/s (100 HP/s) 回血 (仅 auto_heal 开启时)
        if (
            self.auto_heal
            and int(self.state["is_supply"]) == 1
            and 0 < int(self.state["current_hp"]) < MAX_HP
        ):
            self._hp_float = min(float(MAX_HP), self._hp_float + SUPPLY_HEAL_PER_SEC * dt)
            self.state["current_hp"] = int(self._hp_float)

    def _update_hysteresis_preview(self, s: dict) -> float:
        hp = int(s["current_hp"])
        hp_ratio = hp / float(MAX_HP)
        in_supply = int(s["is_supply"]) != 0
        weakened = int(s["is_weakened"]) != 0
        if hp > 0:
            if in_supply and not weakened:
                self._post_revive_weakened = False
            if weakened:
                self._hp_latched = True
            if hp_ratio + 1e-9 < 0.20:
                self._hp_latched = True
            elif (not weakened) and (not self._post_revive_weakened) and (hp_ratio > 0.90 + 1e-9):
                self._hp_latched = False
        return hp_ratio

    def publish_once(self) -> None:
        with self._lock:
            self._step_dynamics_unlocked()
            s = dict(self.state)
            self._update_hysteresis_preview(s)

        self.pub_hp.publish(CurrentHP(current_hp=int(s["current_hp"])))
        self.pub_game.publish(GameProgress(game_progress=int(s["game_progress"])))
        self.pub_supply.publish(IsSupply(is_supply=int(s["is_supply"])))
        self.pub_weakened.publish(Bool(data=bool(s["is_weakened"])))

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
            hp_r = self._update_hysteresis_preview(s)
            weakened = int(s["is_weakened"]) != 0
            need_sup = self._hp_latched or weakened or self._post_revive_weakened

        if int(s["current_hp"]) <= 0:
            if int(s["game_progress"]) != 4:
                return "战亡挂起 (赛外静默停稳)"
            cd_txt = f", 自动复活读条剩余 {cd:.1f}s" if cd > 0.0 else ""
            return f"战亡挂起 -> 取消导航并锁零速，等待自动复活{cd_txt}"

        if int(s["game_progress"]) != 4:
            return "非比赛阶段 -> 始终回原点 (0, 0)"

        if need_sup:
            reasons = []
            if weakened or self._post_revive_weakened:
                reasons.append("虚弱未解除(需踩补给区RFID)")
            if self._hp_latched:
                reasons.append(f"血{hp_r*100:.1f}%<=90%")
            return f"强制赴补给点 ({', '.join(reasons)}) -> 目标补给区 (0, 0)"

        return "状态健康且无虚弱 -> 占领中心 (4.8,-2.4) 并沿绿框巡逻 / 围栏内(x<=7.70)追击"

    def format_state(self) -> str:
        with self._lock:
            s = dict(self.state)
            cd = self._remaining_countdown_unlocked()
        cd_part = f" cd={cd:.1f}s" if cd > 0.0 else ""
        return (
            f"game={s['game_progress']} hp={s['current_hp']}/{MAX_HP} "
            f"supply={s['is_supply']} weakened={s['is_weakened']} "
            f"heal={int(self.auto_heal)}{cd_part}  ==>  {self.expected_behavior()}"
        )

    def apply_preset(self, name: str) -> None:
        preset = PRESETS[name]
        with self._lock:
            for k in BASE_DEFAULT:
                self.state[k] = preset[k]
            self._hp_float = float(self.state["current_hp"])
            if name in ("pregame", "attack", "endgame"):
                self._hp_latched = False
                self._post_revive_weakened = False
            elif name == "revived_weak":
                self._hp_latched = True
                self._post_revive_weakened = True
            cd = float(preset.get("countdown_sec", 0.0))
            if cd > 0.0 and int(self.state["current_hp"]) <= 0:
                self.death_count += 1
                self._countdown_deadline = time.monotonic() + cd
            else:
                self._countdown_deadline = 0.0
            self._update_hysteresis_preview(self.state)

    def trigger_kill(self, countdown_sec: float = None) -> float:
        with self._lock:
            self.death_count += 1
            cd = float(5 * self.death_count) if countdown_sec is None else max(0.0, float(countdown_sec))
            self.state["current_hp"] = 0
            self._hp_float = 0.0
            self.state["is_weakened"] = 0
            self.state["can_free_resurrect"] = 0
            self._countdown_deadline = time.monotonic() + cd if cd > 0.0 else 0.0
            return cd

    def trigger_revive(self, hp: int = None) -> None:
        with self._lock:
            revive_val = self.revive_hp if hp is None else max(1, min(MAX_HP, int(hp)))
            self.state["current_hp"] = revive_val
            self._hp_float = float(revive_val)
            self._countdown_deadline = 0.0
            self.state["can_free_resurrect"] = 0
            if int(self.state["is_supply"]) == 1:
                self.state["is_weakened"] = 0
                self._post_revive_weakened = False
            else:
                self.state["is_weakened"] = 1
                self._post_revive_weakened = True
            self._hp_latched = True
            self._update_hysteresis_preview(self.state)

    def set_field(self, key: str, value: int) -> None:
        with self._lock:
            self.state[key] = value
            if key == "current_hp":
                self._hp_float = float(max(0, value))
                if value > 0:
                    self._countdown_deadline = 0.0
                    self.state["can_free_resurrect"] = 0
            elif key == "is_supply" and value == 1:
                if int(self.state["is_weakened"]) == 1:
                    self.state["is_weakened"] = 0
                    print(
                        "[裁判结算] 检测到补给区 RFID (is_supply=1) -> 虚弱状态已解除!",
                        flush=True,
                    )
                self._post_revive_weakened = False
            self._update_hysteresis_preview(self.state)


def print_help() -> None:
    print("\n================ RMUL_2027 裁判模拟控制台 (无补弹 / 含复活虚弱闭环) ================")
    print("预设列表:")
    for k, v in PRESETS.items():
        print(f"  preset {k:<15s} - {v['desc']}")
    print("\n快捷命令:")
    print("  hp <值>          设置血量 (0~400; <80 回补, >360 且解除虚弱才离场)")
    print("  supply <0|1>     设置补给区 RFID (设为 1 时按规则立即解除虚弱状态)")
    print("  weakened <0|1>   直接设置虚弱状态 (1=虚弱，必须赴补给点解除且 hp>90%)")
    print("  game <0..5>      设置比赛阶段 (4=比赛中)")
    print("  kill [秒]        模拟阵亡并启动自动复活读条 (默认按规则 5s/10s/15s...，结束后复活至 80HP+虚弱)")
    print("  revive [血量]    手动立即复活 (默认 80 HP + 虚弱状态)")
    print("  heal <0|1>       开关补给区 100 HP/s (25%/s) 自动回血")
    print("  status / help / quit")
    print("===================================================================================\n")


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
            sec = None
            if len(parts) >= 2:
                try:
                    sec = max(0.0, float(parts[1]))
                except ValueError:
                    print("用法: kill [读条秒数]")
                    continue
            actual_cd = node.trigger_kill(sec)
            print(f"已触发阵亡 (第 {node.death_count} 次, 读条 {actual_cd:.1f}s):", node.format_state())
            continue
        if cmd == "revive":
            hp = None
            if len(parts) >= 2:
                try:
                    hp = max(1, int(parts[1]))
                except ValueError:
                    print("用法: revive [恢复血量]")
                    continue
            node.trigger_revive(hp)
            print("已触发复活:", node.format_state())
            continue
        if cmd == "heal" and len(parts) == 2 and parts[1] in ("0", "1"):
            node.auto_heal = parts[1] == "1"
            print("已更新补给区自动回血:", node.format_state())
            continue
        if len(parts) == 2 and cmd in FIELD_ALIASES:
            try:
                val = int(parts[1])
            except ValueError:
                print("请输入整数值，例如: hp 70 / supply 1 / weakened 1")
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
    parser.add_argument("--supply", type=int, choices=[0, 1], default=None, help="覆盖 is_supply")
    parser.add_argument("--weakened", type=int, choices=[0, 1], default=None, help="覆盖 is_weakened")
    parser.add_argument("--countdown", type=float, default=None, help="阵亡自动复活读条秒数")
    parser.add_argument(
        "--revive-hp",
        type=int,
        default=REVIVE_HP_DEFAULT,
        help=f"自动复活恢复血量 (默认 RMUL 2027 20%% = {REVIVE_HP_DEFAULT})",
    )
    parser.add_argument(
        "--auto-heal",
        action="store_true",
        help="开启补给区 100 HP/s (25%%/s) 自动回血 (交互模式可随时用 heal 0|1 切换)",
    )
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
        "is_supply": args.supply,
        "is_weakened": args.weakened,
        "countdown_sec": args.countdown,
    }
    for k, v in overrides.items():
        if v is not None:
            state[k] = v

    rclpy.init()
    node = RmulRefereePublisher(
        state, args.rate, auto_heal=args.auto_heal, revive_hp=args.revive_hp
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
