"""Keyboard control for the Gazebo Classic mecanum base."""

import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions


COMMANDS = {
    b"w": (0.3, 0.0, 0.0),
    b"s": (-0.3, 0.0, 0.0),
    b"a": (0.0, 0.3, 0.0),
    b"d": (0.0, -0.3, 0.0),
    b"q": (0.0, 0.0, 0.6),
    b"e": (0.0, 0.0, -0.6),
}
KEY_TIMEOUT = 0.35


def drive(terminal, publisher):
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


def main():
    if not sys.stdin.isatty():
        raise SystemExit("请在交互式 WSL 终端运行 bash sim_teleop.sh。")

    terminal = sys.stdin.fileno()
    original_settings = termios.tcgetattr(terminal)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("sim_keyboard_teleop")
    publisher = node.create_publisher(Twist, "/mbot/cmd_vel", 10)
    print("W/S 前进/后退，A/D 左/右横移，Q/E 左/右转，空格停车，Ctrl+C 退出。")
    try:
        tty.setcbreak(terminal)
        drive(terminal, publisher)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(terminal, termios.TCSADRAIN, original_settings)
        publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
