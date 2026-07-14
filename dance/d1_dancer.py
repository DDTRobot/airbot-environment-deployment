#!/usr/bin/env python3
"""
d1_dancer.py —— D1 机器人随节拍跳舞的后台发布器（供 dance_to_music.py 调用）

在一个后台线程里按固定频率(默认20Hz)向 /<ns>/command/user_command 发布 UserCommand，
按"编舞循环"随时间推进切换动作，与机械臂共用同一个音乐/节拍时钟。

编舞循环（可用参数调时长）:
    阶段1 平移舞步(loco)  —— 左移↔右移，每个节拍切换一次
    阶段2 机身摆动(rl_3)  —— pitch/yaw 正弦摆动
    阶段3 蹲起蹲下        —— 常态 transform_up，每 dip_interval 秒插一次 transform_down
                            (dip_count 次后进入下一循环)
    -> 回到阶段1，一直循环

依赖: ROS2 (rclpy) + ddt_msgs
本模块只负责"发布"，不需要 spin。
"""

import math
import threading
import time

import rclpy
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


class D1Dancer:
    def __init__(self, namespace='d15019978', beat_period=0.5, rate=20.0,
                 loco_dur=8.0, sway_dur=8.0, dip_interval=5.0, dip_count=2,
                 loco_speed=0.3, sway_pitch_deg=15.0, sway_yaw_deg=20.0,
                 logger=None):
        # 允许在同一进程里安全地初始化（机械臂路径可能没 init 过）
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node('d1_dancer')

        ns = (namespace or '').strip('/')
        topic = f'/{ns}/command/user_command' if ns else 'command/user_command'
        self.pub = self.node.create_publisher(UserCommand, topic, 10)
        self.topic = topic

        self.beat_period = beat_period if beat_period > 0 else 0.5
        self.rate = max(1.0, rate)

        self.loco_dur = max(0.0, loco_dur)
        self.sway_dur = max(0.0, sway_dur)
        self.dip_interval = max(0.1, dip_interval)
        self.dip_count = max(0, int(dip_count))
        self.dip_dur = self.dip_interval * self.dip_count
        self.cycle = self.loco_dur + self.sway_dur + self.dip_dur
        if self.cycle <= 0:
            self.cycle = 1.0

        self.loco_speed = loco_speed
        self.sway_pitch = math.radians(sway_pitch_deg)
        self.sway_yaw = math.radians(sway_yaw_deg)

        self._logger = logger
        self._t0 = None
        self._stop = threading.Event()
        self._thread = None
        self._last_label = None
        self._last_dip_key = None

    def _log(self, msg):
        if self._logger:
            self._logger(msg)
        else:
            print(msg)

    # ---- 生命周期 ----
    def start(self, t0=None):
        """启动后台发布线程。t0 可传入共享的起始时间(time.time())以对齐音乐。"""
        self._t0 = t0 if t0 is not None else time.time()
        self._log(f'[D1] 开始跳舞，发布话题 {self.topic}  '
                  f'循环时长={self.cycle:.1f}s (平移{self.loco_dur:.0f}s+'
                  f'摆动{self.sway_dur:.0f}s+蹲{self.dip_dur:.0f}s)')
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        try:
            self.node.destroy_node()
        except Exception:
            pass
        # 只关闭我们自己开的 rclpy（若 arm 侧没用 rclpy）
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        self._log('[D1] 停止跳舞。')

    # ---- 发布循环 ----
    def _run(self):
        period = 1.0 / self.rate
        while not self._stop.is_set():
            t = time.time() - self._t0
            msg, label = self._make(t)
            try:
                self.pub.publish(msg)
            except Exception as e:
                self._log(f'[D1] 发布失败: {e}')
            if label != self._last_label:
                self._last_label = label
                self._log(f'[D1] -> {label}')
            time.sleep(period)

    def _base_msg(self, fsm_mode):
        msg = UserCommand()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.fsm_mode = fsm_mode
        msg.pose.orientation.w = 1.0
        return msg

    def _make(self, t):
        cycle_num = int(t / self.cycle)
        tc = t % self.cycle

        # 阶段1：平移舞步（loco，左移↔右移，每拍切换）
        if tc < self.loco_dur:
            msg = self._base_msg('loco')
            step = int(tc / self.beat_period) % 2
            y = self.loco_speed if step == 0 else -self.loco_speed
            msg.twist.linear.y = float(y)
            return msg, ('平移-左移' if step == 0 else '平移-右移')

        # 阶段2：机身摆动（rl_3，pitch/yaw 正弦）
        if tc < self.loco_dur + self.sway_dur:
            phase_t = tc - self.loco_dur
            msg = self._base_msg('rl_3')
            # 每 2 拍摆一个来回
            freq = 1.0 / (2.0 * self.beat_period)
            s = math.sin(2.0 * math.pi * freq * phase_t)
            x, y, z, w = euler_to_quaternion(0.0, self.sway_pitch * s, self.sway_yaw * s)
            msg.pose.orientation.x = x
            msg.pose.orientation.y = y
            msg.pose.orientation.z = z
            msg.pose.orientation.w = w
            return msg, '机身摆动'

        # 阶段3：蹲起蹲下（常态 transform_up，每 dip_interval 秒插一次 transform_down）
        phase_t = tc - self.loco_dur - self.sway_dur
        idx = int(phase_t / self.dip_interval)  # 第几次蹲
        key = (cycle_num, idx)
        # 每个 dip 边界只发一次 transform_down，其余时间 transform_up
        if key != self._last_dip_key:
            self._last_dip_key = key
            return self._base_msg('transform_down'), f'蹲下#{idx + 1}(单次)'
        return self._base_msg('transform_up'), '起立(transform_up)'
