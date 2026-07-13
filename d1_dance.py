#!/usr/bin/env python3
"""
d1_dance.py —— 向 D1 机器人发布 UserCommand，让它进入 rl_3 模式跳舞

话题:  /<namespace>/command/user_command
类型:  ddt_msgs/msg/UserCommand
        std_msgs/Header      header
        string               fsm_mode   # transform_up/down, loco, joint_pd, car, rl_1/2/3
        geometry_msgs/Pose   pose       # 机身姿态
        geometry_msgs/Twist  twist      # 底盘速度

用法:
  # 让机器人进入 rl_3 跳舞（默认按 20Hz 持续发布，Ctrl+C 停止）
  python3 d1_dance.py

  # 指定 namespace（默认 d15019978）
  python3 d1_dance.py --namespace d15019978

  # 只发一次
  python3 d1_dance.py --once

  # 切换到其他 fsm 模式
  python3 d1_dance.py --fsm loco
  python3 d1_dance.py --fsm rl_2

  # 调整发布频率
  python3 d1_dance.py --rate 50

  # 让机身姿态摆动（正弦）：绕俯仰轴 ±10°、0.5Hz
  python3 d1_dance.py --sway-pitch 10 --sway-freq 0.5

  # 左右摇摆（横滚）+ 前后点头（俯仰）组合
  python3 d1_dance.py --sway-roll 8 --sway-pitch 6 --sway-freq 0.6

  # 下蹲动作：一直 transform_up，每 1 秒插入一次 transform_down 后立即恢复
  python3 d1_dance.py --dip
  python3 d1_dance.py --dip --dip-interval 0.8   # 下蹲更频繁

  # loco 舞步：进入 loco，循环 前进→后退→左移→右移，每个动作 1 秒
  python3 d1_dance.py --loco-dance
  python3 d1_dance.py --loco-dance --loco-speed 0.4 --loco-step 1.0

  # loco 只左移右移 / 只前进后退
  python3 d1_dance.py --loco-dance --loco-moves lr
  python3 d1_dance.py --loco-dance --loco-moves fb
"""

import argparse
import math
import sys

import rclpy
from rclpy.node import Node
from ddt_msgs.msg import UserCommand


def euler_to_quaternion(roll, pitch, yaw):
    """roll/pitch/yaw(弧度) -> 四元数 (x, y, z, w)。"""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    w = cr * cp * cy + sr * sp * sy
    return x, y, z, w


class D1CommandPublisher(Node):
    def __init__(self, namespace='d15019978', fsm_mode='rl_3', rate=20.0, once=False,
                 sway_roll=0.0, sway_pitch=0.0, sway_yaw=0.0, sway_freq=0.5,
                 dip=False, dip_interval=1.0,
                 loco_dance=False, loco_speed=0.3, loco_step=1.0, loco_moves='all'):
        super().__init__('d1_dance_publisher')

        self.namespace = namespace
        self.fsm_mode = fsm_mode
        self.once = once

        # 摆动参数（角度转弧度）
        self.sway_roll = math.radians(sway_roll)
        self.sway_pitch = math.radians(sway_pitch)
        self.sway_yaw = math.radians(sway_yaw)
        self.sway_freq = sway_freq
        self.sway_on = (sway_roll or sway_pitch or sway_yaw) and sway_freq > 0

        # 下蹲(dip)动作：平时发 transform_up，每隔 dip_interval 秒插入
        # 一次 transform_down（单次发布）后立即切回 transform_up
        self.dip = dip
        self.dip_interval = max(0.1, dip_interval)
        self._dip_count = 0  # 已经触发的下蹲次数

        # loco 舞步：fsm=loco，按选定动作 每 loco_step 秒循环
        # linear.x 前后(正=前)，linear.y 左右(正=左)
        self.loco_dance = loco_dance
        self.loco_speed = loco_speed
        self.loco_step = max(0.1, loco_step)
        all_moves = {
            '前进': (loco_speed, 0.0),
            '后退': (-loco_speed, 0.0),
            '左移': (0.0, loco_speed),
            '右移': (0.0, -loco_speed),
        }
        # loco_moves: 'all'=四方向; 'lr'=只左右; 'fb'=只前后
        if loco_moves == 'lr':
            order = ['左移', '右移']
        elif loco_moves == 'fb':
            order = ['前进', '后退']
        else:
            order = ['前进', '后退', '左移', '右移']
        self._loco_seq = [(n, all_moves[n]) for n in order]
        self._loco_idx = -1  # 当前动作序号，用于变更时打印日志

        # 摆动相位计时基准
        self._t0 = self.get_clock().now()

        topic = self.build_topic_name('command/user_command')
        self.pub = self.create_publisher(UserCommand, topic, 10)
        self.get_logger().info(f'发布话题: {topic}')
        if self.loco_dance:
            self.fsm_mode = 'loco'
            seq_names = '→'.join(n for n, _ in self._loco_seq)
            self.get_logger().info(
                f'loco 舞步: {seq_names} 循环，每步 {self.loco_step:.1f}s，'
                f'速度 {self.loco_speed} m/s')
        elif self.dip:
            self.fsm_mode = 'transform_up'
            self.get_logger().info(
                f'下蹲模式: 常态 transform_up，每 {self.dip_interval:.1f}s '
                f'插入一次 transform_down 后立即恢复')
        else:
            self.get_logger().info(f'目标模式: fsm_mode="{self.fsm_mode}"')
        if self.sway_on:
            self.get_logger().info(
                f'姿态摆动: roll±{sway_roll}° pitch±{sway_pitch}° yaw±{sway_yaw}° '
                f'@ {sway_freq}Hz')

        if once:
            # 稍等片刻确保发布者与订阅者完成匹配，再发一次
            self._sent = False
            self.timer = self.create_timer(0.5, self._publish_once)
        else:
            period = 1.0 / max(1.0, rate)
            self.timer = self.create_timer(period, self._publish)
            self.get_logger().info(f'持续发布中（{rate:.0f}Hz），按 Ctrl+C 停止...')

    def build_topic_name(self, topic_name):
        if not self.namespace or self.namespace == '/':
            return topic_name
        ns = self.namespace.strip('/')
        return f'/{ns}/{topic_name}'

    def _elapsed(self):
        """自启动以来的秒数。"""
        return (self.get_clock().now() - self._t0).nanoseconds * 1e-9

    # ---- 构造消息 ----
    def make_msg(self, fsm_override=None, twist_xy=None):
        msg = UserCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.fsm_mode = fsm_override if fsm_override is not None else self.fsm_mode

        if self.sway_on:
            # 正弦摆动：每个轴按 sin(2πft) 摆动到设定幅度
            phase = 2.0 * math.pi * self.sway_freq * self._elapsed()
            s = math.sin(phase)
            roll = self.sway_roll * s
            pitch = self.sway_pitch * s
            yaw = self.sway_yaw * s
            x, y, z, w = euler_to_quaternion(roll, pitch, yaw)
            msg.pose.orientation.x = x
            msg.pose.orientation.y = y
            msg.pose.orientation.z = z
            msg.pose.orientation.w = w
        else:
            # 不摆动：单位四元数，保持默认机身姿态
            msg.pose.orientation.w = 1.0

        # twist: loco 舞步时设置底盘速度 (x=前后, y=左右)，否则全 0
        if twist_xy is not None:
            msg.twist.linear.x = float(twist_xy[0])
            msg.twist.linear.y = float(twist_xy[1])
        return msg

    def _publish(self):
        if self.loco_dance:
            # 按经过的时间落在哪个 loco_step 区间，循环选取动作
            step = int(self._elapsed() / self.loco_step) % len(self._loco_seq)
            name, xy = self._loco_seq[step]
            if step != self._loco_idx:
                self._loco_idx = step
                self.get_logger().info(
                    f'[loco] {name}  linear=(x={xy[0]:.2f}, y={xy[1]:.2f})')
            self.pub.publish(self.make_msg(fsm_override='loco', twist_xy=xy))
            return
        if self.dip:
            # 到达下一个整数倍 dip_interval 时刻 -> 插入一次 transform_down
            due = int(self._elapsed() / self.dip_interval)
            if due > self._dip_count:
                self._dip_count = due
                self.pub.publish(self.make_msg(fsm_override='transform_down'))
                self.get_logger().info(
                    f'[下蹲 #{self._dip_count}] 发布一次 transform_down，随即恢复 transform_up')
                return
            # 平时持续发 transform_up
            self.pub.publish(self.make_msg(fsm_override='transform_up'))
            return
        self.pub.publish(self.make_msg())

    def _publish_once(self):
        if self._sent:
            return
        self.pub.publish(self.make_msg())
        self._sent = True
        self.get_logger().info('已发布一次 UserCommand，退出。')
        # 让 spin 循环结束
        raise SystemExit


def main():
    parser = argparse.ArgumentParser(description='向 D1 发布 UserCommand（默认让其 rl_3 跳舞）')
    parser.add_argument('--namespace', default='d15019978', help='ROS 命名空间 (默认 d15019978)')
    parser.add_argument('--fsm', default='rl_3',
                        help='fsm_mode 模式名 (默认 rl_3；可选 transform_up/down, loco, joint_pd, car, rl_1/2/3)')
    parser.add_argument('--rate', type=float, default=20.0, help='持续发布频率 Hz (默认 20)')
    parser.add_argument('--once', action='store_true', help='只发布一次后退出')
    parser.add_argument('--sway-roll', type=float, default=0.0,
                        help='机身横滚(左右摇摆)摆动幅度，单位度 (默认0=不摆)')
    parser.add_argument('--sway-pitch', type=float, default=0.0,
                        help='机身俯仰(前后点头)摆动幅度，单位度 (默认0=不摆)')
    parser.add_argument('--sway-yaw', type=float, default=0.0,
                        help='机身偏航(左右转头)摆动幅度，单位度 (默认0=不摆)')
    parser.add_argument('--sway-freq', type=float, default=0.5,
                        help='姿态摆动频率 Hz (默认0.5，即2秒摆一个来回)')
    parser.add_argument('--dip', action='store_true',
                        help='下蹲动作：常态发 transform_up，每隔 --dip-interval 秒'
                             '插入一次 transform_down 后立即恢复(会忽略 --fsm)')
    parser.add_argument('--dip-interval', type=float, default=1.0,
                        help='下蹲间隔秒数 (默认1.0，即每秒下蹲一次)')
    parser.add_argument('--loco-dance', action='store_true',
                        help='loco 舞步：fsm=loco，循环 前进→后退→左移→右移(会忽略 --fsm)')
    parser.add_argument('--loco-speed', type=float, default=0.3,
                        help='loco 舞步移动速度 m/s (默认0.3)')
    parser.add_argument('--loco-step', type=float, default=1.0,
                        help='loco 舞步每个动作持续秒数 (默认1.0)')
    parser.add_argument('--loco-moves', choices=['all', 'lr', 'fb'], default='all',
                        help='loco 舞步动作集: all=前后左右, lr=只左移右移, fb=只前进后退 (默认all)')
    args = parser.parse_args()

    rclpy.init(args=sys.argv)
    node = D1CommandPublisher(
        namespace=args.namespace, fsm_mode=args.fsm, rate=args.rate, once=args.once,
        sway_roll=args.sway_roll, sway_pitch=args.sway_pitch,
        sway_yaw=args.sway_yaw, sway_freq=args.sway_freq,
        dip=args.dip, dip_interval=args.dip_interval,
        loco_dance=args.loco_dance, loco_speed=args.loco_speed,
        loco_step=args.loco_step, loco_moves=args.loco_moves)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('已退出。')


if __name__ == '__main__':
    main()
