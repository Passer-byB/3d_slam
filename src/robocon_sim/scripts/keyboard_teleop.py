#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
键盘遥控节点（robocon_sim）

把键盘输入转成 geometry_msgs/msg/Twist 发到差速控制器：
    /diff_drive_controller/cmd_vel_unstamped

为什么是这个名字：
  diff_drive_controller 在 ros2_controllers 里用私有名 `~/cmd_vel_unstamped`
  订阅未带时间戳的速度（`~/cmd_vel` 则是 TwistStamped）。
  我们 config/ros2_controllers.yaml 里用了 use_stamped_vel: false，
  所以订阅的是 **_unstamped** 那个，消息类型是 Twist。
  （用 `ros2 topic list | grep diff_drive` 可核对。）

按键（按住才走，松开自动停）：
    w / s      前进 / 后退
    a / d      左转 / 右转
    空格       立即停车
    + / -      线速度和角速度整体缩放
    Ctrl+C     退出（退出时会发一次零速度，防止机器人继续跑）

“按住才走”的实现说明：
  终端只能收到 keydown（字符），收不到 keyup。按住按键时，终端会以
  ~20-33 Hz 自动重复发送同一个字符；松开后停止。所以这里记录“最近一次
  按键时间”，超过 hold_timeout（默认 0.6 s）没收到新按键就认为已松开并停车。
  如果某些终端关闭了按键自动重复，按住也会在 hold_timeout 后停下，此时
  可把 hold_timeout 调大，或改用重新按一次的方式点动。

用法：
    ros2 run robocon_sim keyboard_teleop
    # 自定义参数
    ros2 run robocon_sim keyboard_teleop --ros-args \
        -p topic:=/diff_drive_controller/cmd_vel_unstamped \
        -p linear_speed:=0.3 \
        -p angular_speed:=0.8 \
        -p hold_timeout:=0.6
"""

import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

BANNER = """
========================================
  键盘遥控 - robocon_sim
----------------------------------------
  按住才走，松开自动停：
    w : 前进          s : 后退
    a : 左转          d : 右转
    空格 : 立即停车
    + / - : 加速 / 减速
    Ctrl+C : 退出
========================================
"""


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')

        # 话题名、基础速度、发布频率都可以用 ROS 参数覆盖
        self.declare_parameter('topic', '/diff_drive_controller/cmd_vel_unstamped')
        self.declare_parameter('linear_speed', 0.3)
        self.declare_parameter('angular_speed', 0.8)
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('speed_scale_step', 0.1)
        self.declare_parameter('min_speed_scale', 0.1)
        self.declare_parameter('max_speed_scale', 2.0)
        # “按住才走”：松开按键后，超过这个时间没有新的按键就自动停车。
        # 终端没有 keyup 事件，只能靠“按键自动重复”判断是否还按着：
        # 按住时终端会以 ~20-33Hz 重复发送同一个字符，松开就停止重复。
        self.declare_parameter('hold_timeout', 0.6)

        self.topic = self.get_parameter('topic').value
        self.base_linear = self.get_parameter('linear_speed').value
        self.base_angular = self.get_parameter('angular_speed').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.scale_step = self.get_parameter('speed_scale_step').value
        self.min_scale = self.get_parameter('min_speed_scale').value
        self.max_scale = self.get_parameter('max_speed_scale').value
        self.hold_timeout = self.get_parameter('hold_timeout').value

        # 遥控节点必须用真实时间，不能用仿真时间：
        # 否则 Gazebo 一暂停，定时器就停，按键也不响应了。
        self.set_parameters([rclpy.parameter.Parameter(
            'use_sim_time', rclpy.Parameter.Type.BOOL, False)])

        self.publisher = self.create_publisher(Twist, self.topic, 10)

        # 当前速度指令 + 最近一次按键时间（用于“按住才走”）
        self.lin = 0.0
        self.ang = 0.0
        self.scale = 1.0
        self.last_key_time = 0.0

        # 固定频率发布：diff_drive_controller 有 cmd_vel_timeout（默认 0.5s），
        # 不持续发布会被判为超时并停车。
        self.timer = self.create_timer(1.0 / self.publish_rate, self.publish_cmd)

        self.get_logger().info(f'发布话题: {self.topic}')

    # ---------- 发布 ----------
    def publish_cmd(self):
        # 按住才走：超过 hold_timeout 没有新的按键，说明已经松开了
        if self.last_key_time and \
                (time.monotonic() - self.last_key_time) > self.hold_timeout:
            if self.lin != 0.0 or self.ang != 0.0:
                self.lin = 0.0
                self.ang = 0.0
                self.print_status()

        msg = Twist()
        msg.linear.x = self.lin * self.scale
        msg.angular.z = self.ang * self.scale
        self.publisher.publish(msg)

    def stop(self):
        self.lin = 0.0
        self.ang = 0.0
        # Ctrl+C 会触发 rclpy 默认的信号处理，先 shutdown 掉 context，
        # 这时再发布会抛 "publisher's context is invalid"，所以做一下保护。
        if rclpy.ok():
            try:
                self.publish_cmd()
            except Exception:
                pass

    # ---------- 按键处理 ----------
    def handle_key(self, key):
        if key == 'w':
            self.lin, self.ang = self.base_linear, 0.0
        elif key == 's':
            self.lin, self.ang = -self.base_linear, 0.0
        elif key == 'a':
            self.lin, self.ang = 0.0, self.base_angular
        elif key == 'd':
            self.lin, self.ang = 0.0, -self.base_angular
        elif key in (' ', 'k'):
            self.lin, self.ang = 0.0, 0.0
        elif key in ('+', '='):
            self.scale = min(self.max_scale, self.scale + self.scale_step)
        elif key in ('-', '_'):
            self.scale = max(self.min_scale, self.scale - self.scale_step)
        elif key in ('q', '\x03'):          # q 或 Ctrl+C
            return False
        else:
            return True

        # 每次按键都刷新时间戳；按住时终端会自动重复发送同一字符，
        # 松开后不再刷新，publish_cmd() 里据此自动停车。
        self.last_key_time = time.monotonic()
        self.print_status()
        return True

    def print_status(self):
        # \r 回到行首覆盖上一行状态，保持单行显示
        sys.stdout.write(
            '\r当前: 线速度 %+.2f m/s  角速度 %+.2f rad/s  速度倍率 %.1fx   '
            % (self.lin * self.scale, self.ang * self.scale, self.scale))
        sys.stdout.flush()

    def spin_keys(self):
        """阻塞读取键盘，返回 False 表示要退出。"""
        fd = sys.stdin.fileno()
        while rclpy.ok():
            # select 带超时，这样定时器（发布 cmd_vel）还能正常跑
            ready, _, _ = select.select([sys.stdin], [], [], 0.05)
            if not ready:
                rclpy.spin_once(self, timeout_sec=0.0)
                continue
            key = sys.stdin.read(1)
            if not self.handle_key(key):
                return False
            rclpy.spin_once(self, timeout_sec=0.0)
        return True


def main():
    rclpy.init()
    node = KeyboardTeleop()

    if not sys.stdin.isatty():
        node.get_logger().error(
            'stdin 不是终端，键盘遥控必须在真实终端里运行（不要通过 launch 启动）。')
        node.destroy_node()
        rclpy.shutdown()
        return 1

    print(BANNER)
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    running = False
    try:
        # cbreak 模式：按键立即可读，但保留 ISIG（Ctrl+C 仍是信号）。
        # 用 TCSANOW 而不是默认的 TCSAFLUSH：后者会把缓冲区里已按下的键丢掉。
        tty.setcbreak(fd, termios.TCSANOW)
        running = node.spin_keys()
    except KeyboardInterrupt:
        running = False
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        node.stop()                     # 退出前停车
        print('\n已停车，退出。')
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()

    return 0 if running else 0


if __name__ == '__main__':
    sys.exit(main())
