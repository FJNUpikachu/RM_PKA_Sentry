"""Keyboard control for the Gazebo Classic mecanum base."""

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


def drive_terminal(terminal, publisher):
    deadline = None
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
        if key == b" ":
            publisher.publish(Twist())
            deadline = None
        elif key in COMMANDS:
            command = Twist()
            command.linear.x, command.linear.y, command.angular.z = COMMANDS[key]
            publisher.publish(command)
            deadline = time.monotonic() + KEY_TIMEOUT


def drive_global(publisher):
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
    state = {"command": Twist(), "last_key": 0.0, "running": True}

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

    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()
    print(
        f"全局键盘控制已启动。W/S 前后，A/D 横移，Q/E 旋转，空格停车，Esc 退出。"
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
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--global",
        dest="global_keyboard",
        action="store_true",
        help="use pynput to capture desktop-wide keyboard events",
    )
    args = parser.parse_args()

    if not args.global_keyboard and not sys.stdin.isatty():
        raise SystemExit("终端模式需要交互式 WSL 终端，请使用 --global 启用全局模式。")

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("sim_keyboard_teleop")
    publisher = node.create_publisher(Twist, "/mbot/cmd_vel", 10)
    try:
        if args.global_keyboard:
            drive_global(publisher)
            return

        terminal = sys.stdin.fileno()
        original_settings = termios.tcgetattr(terminal)
        print(
            f"W/S 前进/后退，A/D 左/右横移，Q/E 左/右转，空格停车，Ctrl+C 退出。"
            f"速度 {LINEAR_SPEED:g} m/s，角速度 {ANGULAR_SPEED:g} rad/s。"
        )
        try:
            tty.setcbreak(terminal)
            drive_terminal(terminal, publisher)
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