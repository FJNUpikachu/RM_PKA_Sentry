"""Keyboard control for the Gazebo Classic sentry / mecanum simulation."""

import argparse
import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool


LINEAR_SPEED = float(os.environ.get("SIM_TELEOP_LINEAR_SPEED", "1.5"))
ANGULAR_SPEED = float(os.environ.get("SIM_TELEOP_ANGULAR_SPEED", "3.0"))
KEY_TIMEOUT = 0.35

COMMANDS = {
    b"w": (LINEAR_SPEED, 0.0, 0.0),
    b"s": (-LINEAR_SPEED, 0.0, 0.0),
    b"a": (0.0, LINEAR_SPEED, 0.0),
    b"d": (0.0, -LINEAR_SPEED, 0.0),
    b"q": (0.0, 0.0, ANGULAR_SPEED),
    b"e": (0.0, 0.0, -ANGULAR_SPEED),
}


def toggle_fold(fold_publisher, fold_state):
    fold_state["folded"] = not fold_state["folded"]
    msg = Bool()
    msg.data = fold_state["folded"]
    fold_publisher.publish(msg)
    status = "折叠 (过洞模式)" if fold_state["folded"] else "展开 (常规模式)"
    print(f"\r[sim_teleop] 云台状态切换: {status}        ", flush=True)


def drive_terminal(terminal, publisher, fold_publisher):
    deadline = None
    fold_state = {"folded": False}
    while True:
        timeout = None if deadline is None else max(0.0, deadline - time.monotonic())
        readable, _, _ = select.select([terminal], [], [], timeout)
        if not readable:
            publisher.publish(Twist())
            deadline = None
            continue

        key = os.read(terminal, 1)
        if not key:
            return
        lower = key.lower()
        if lower == b" ":
            publisher.publish(Twist())
            deadline = None
        elif lower == b"f":
            toggle_fold(fold_publisher, fold_state)
        elif lower in COMMANDS:
            command = Twist()
            command.linear.x, command.linear.y, command.angular.z = COMMANDS[lower]
            publisher.publish(command)
            deadline = time.monotonic() + KEY_TIMEOUT


def drive_global(publisher, fold_publisher, cmd_topic):
    """Capture desktop-wide keys through X11/WSLg using pynput."""
    try:
        from pynput import keyboard
    except ImportError as exc:
        raise SystemExit(
            "全局键盘模式需要 python3-pynput，请执行 sudo apt install python3-pynput。"
        ) from exc

    key_map = {
        "w": (LINEAR_SPEED, 0.0, 0.0),
        "s": (-LINEAR_SPEED, 0.0, 0.0),
        "a": (0.0, LINEAR_SPEED, 0.0),
        "d": (0.0, -LINEAR_SPEED, 0.0),
        "q": (0.0, 0.0, ANGULAR_SPEED),
        "e": (0.0, 0.0, -ANGULAR_SPEED),
    }
    state = {
        "command": Twist(),
        "last_key": 0.0,
        "running": True,
        "folded": False,
        "f_down": False,
    }

    def on_press(key):
        try:
            value = key.char.lower()
        except AttributeError:
            value = ""
        if value in key_map:
            command = Twist()
            command.linear.x, command.linear.y, command.angular.z = key_map[value]
            state["command"] = command
            state["last_key"] = time.monotonic()
        elif value == "f":
            if not state["f_down"]:
                state["f_down"] = True
                toggle_fold(fold_publisher, state)
        elif key == keyboard.Key.space:
            state["command"] = Twist()
            state["last_key"] = 0.0
        elif key == keyboard.Key.esc:
            state["running"] = False
            return False
        return True

    def on_release(key):
        try:
            value = key.char.lower()
        except AttributeError:
            value = ""
        if value in key_map:
            state["command"] = Twist()
            state["last_key"] = 0.0
        elif value == "f":
            state["f_down"] = False

    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()
    print(
        f"全局键盘控制已启动（话题: {cmd_topic}，缩头: /fold）。"
        f"W/S 前后，A/D 横移，Q/E 旋转，F 折叠/展开云台，空格停车，Esc 退出。"
        f"速度 {LINEAR_SPEED:g} m/s，角速度 {ANGULAR_SPEED:g} rad/s。"
    )
    try:
        while state["running"] and listener.is_alive():
            if state["last_key"] and time.monotonic() - state["last_key"] > KEY_TIMEOUT:
                state["command"] = Twist()
                state["last_key"] = 0.0
            publisher.publish(state["command"])
            time.sleep(0.02)
    finally:
        listener.stop()
        publisher.publish(Twist())


def main():
    default_profile = os.environ.get("NAV_SIM_PROFILE", "sentry").strip().lower()
    default_topic = "/mbot/cmd_vel" if default_profile == "mecanum" else "/cmd_vel"

    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--global",
        dest="global_keyboard",
        action="store_true",
        help="use pynput to capture desktop-wide keyboard events",
    )
    parser.add_argument(
        "--topic",
        default=default_topic,
        help=f"cmd_vel topic (default: {default_topic} based on NAV_SIM_PROFILE={default_profile})",
    )
    parser.add_argument(
        "--fold-topic",
        default="/fold",
        help="fold control topic (default: /fold)",
    )
    args = parser.parse_args()

    if not args.global_keyboard and not sys.stdin.isatty():
        raise SystemExit("终端模式需要交互式 WSL 终端，请使用 --global 启用全局模式。")

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("sim_keyboard_teleop")
    publisher = node.create_publisher(Twist, args.topic, 10)
    fold_publisher = node.create_publisher(Bool, args.fold_topic, 10)
    try:
        if args.global_keyboard:
            drive_global(publisher, fold_publisher, args.topic)
            return

        terminal = sys.stdin.fileno()
        original_settings = termios.tcgetattr(terminal)
        print(
            f"终端键盘控制已启动（话题: {args.topic}，缩头: {args.fold_topic}）。"
            f"W/S 前进/后退，A/D 左/右横移，Q/E 左/右转，F 折叠/展开云台，空格停车，Ctrl+C 退出。"
            f"速度 {LINEAR_SPEED:g} m/s，角速度 {ANGULAR_SPEED:g} rad/s。"
        )
        try:
            tty.setcbreak(terminal)
            drive_terminal(terminal, publisher, fold_publisher)
        finally:
            termios.tcsetattr(terminal, termios.TCSADRAIN, original_settings)
    except KeyboardInterrupt:
        pass
    finally:
        publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
