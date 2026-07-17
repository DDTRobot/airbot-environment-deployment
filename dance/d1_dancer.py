#!/usr/bin/env python3
"""
d1_dancer.py —— D1 机器人随节拍跳舞的后台发布器（供 dance_to_music.py 调用）

在一个后台线程里按固定频率(默认20Hz)向 /<ns>/command/user_command 发布 UserCommand，
按"编舞循环"随时间推进切换动作，与机械臂共用同一个音乐/节拍时钟。

编舞循环（可用参数调时长）:
    阶段1 摆头(rl_3)      —— 按节拍切换头部朝向(头左右/上下/歪头各来回3次)，时长 sway_dur
    阶段2 机身摆动(loco)  —— 整机左移↔右移，每个节拍切换一次，时长 loco_dur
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


# 机身摆动的定格姿态（实测四元数 x, y, z, w）。
# 头右移/头左移 = yaw ±15°；头下移/头上移 = pitch ±15°；左歪头/右歪头 = roll ±15°。
_POSE = {
    '头右移': (0.0, 0.0, 0.12957536442763437, 0.9915695764460736),
    '头左移': (0.0, 0.0, -0.13052619222005157, 0.9914448613738104),
    '头下移': (0.0, 0.13052619222005157, 0.0, 0.9914448613738104),
    '头上移': (0.0, -0.13052619222005157, 0.0, 0.9914448613738104),
    '左歪头': (-0.13052619222005157, 0.0, 0.0, 0.9914448613738104),
    '右歪头': (0.13052619222005157, 0.0, 0.0, 0.9914448613738104),
}


def _repeat(pair, times):
    """把一对来回动作(a, b)重复 times 次，摊平成 [a, b, a, b, ...]。"""
    out = []
    for _ in range(times):
        out.extend(pair)
    return out


# 摆动序列（按节拍依次切换、整体循环）：
#   头左右来回 3 次 -> 头上下来回 3 次 -> 头歪头来回 3 次
SWAY_SEQUENCE = (
    _repeat(['头右移', '头左移'], 3) +
    _repeat(['头上移', '头下移'], 3) +
    _repeat(['左歪头', '右歪头'], 3)
)
SWAY_POSES = [(name, _POSE[name]) for name in SWAY_SEQUENCE]


class D1Dancer:
    def __init__(self, namespace='d15019978', beat_period=0.5, rate=20.0,
                 loco_dur=8.0, sway_dur=8.0, dip_interval=5.0, dip_count=1,
                 loco_speed=0.3, sway_pitch_deg=15.0, sway_yaw_deg=20.0,
                 beat_times=None, logger=None):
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

        # 真实节拍时间点（秒，相对歌曲开始）。有它就"卡节拍"：每个节拍推进一步，
        # 快歌节拍密→动作切得快，慢歌节拍疏→动作切得慢，自动跟节奏调速。
        self._beats = sorted(float(b) for b in beat_times) if beat_times is not None else None

        self.loco_dur = max(0.0, loco_dur)
        # 摆头阶段至少要够把整个 SWAY_POSES 序列（头左右/上下/歪头各来回3次）
        # 完整跳完一周，否则排在后面的歪头会被时长掐断、轮不到。
        min_sway = len(SWAY_POSES) * self.beat_period
        self.sway_dur = max(max(0.0, sway_dur), min_sway)
        self.dip_interval = max(0.1, dip_interval)
        self.dip_count = max(0, int(dip_count))
        self.dip_dur = self.dip_interval * self.dip_count
        self.cycle = self.loco_dur + self.sway_dur + self.dip_dur
        if self.cycle <= 0:
            self.cycle = 1.0

        # 卡节拍模式：把各阶段时长换算成"节拍数"，动作在真实节拍点上切换
        self.sway_beats = len(SWAY_POSES)                                   # 摆头每拍一姿态
        self.loco_beats = max(1, round(self.loco_dur / self.beat_period))   # 平移每拍换向
        self.dip_beats = max(1, round(self.dip_interval / self.beat_period))# 每几拍蹲一次
        self.cycle_beats = self.sway_beats + self.loco_beats + self.dip_beats * self.dip_count
        if self.cycle_beats <= 0:
            self.cycle_beats = 1

        self.loco_speed = loco_speed
        self.sway_pitch = math.radians(sway_pitch_deg)
        self.sway_yaw = math.radians(sway_yaw_deg)

        self._logger = logger
        self._t0 = None
        self._stop = threading.Event()
        self._thread = None
        self._last_label = None
        self._last_dip_key = None
        self._need_loco_activate = False  # 起立后置位：下一步先发一帧平地模式激活底盘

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

    def _beat_index(self, t):
        """已经过去多少个节拍（真实节拍点计数）。快歌节拍密→增长快，慢歌→增长慢。"""
        beats = self._beats
        if not beats:
            return None
        import bisect
        return bisect.bisect_right(beats, t)

    def _make(self, t):
        # 有真实节拍序列 -> 卡节拍推进（自动随节奏快慢调速）
        bi = self._beat_index(t)
        if bi is not None:
            return self._make_by_beat(bi)
        # 否则退回固定单拍时长的时间驱动
        return self._make_by_time(t)

    # ---- 卡节拍：按"第几个节拍"决定当前动作，随节奏快慢自动调速 ----
    def _make_by_beat(self, beat_i):
        cycle_num = beat_i // self.cycle_beats
        b = beat_i % self.cycle_beats

        # 阶段1：摆头（每个节拍切一个头部姿态）
        if b < self.sway_beats:
            if self._need_loco_activate:
                self._need_loco_activate = False
                return self._base_msg('loco'), '平地模式(起立后激活)'
            label, (qx, qy, qz, qw) = SWAY_POSES[b % len(SWAY_POSES)]
            msg = self._base_msg('rl_3')
            msg.pose.orientation.x = qx
            msg.pose.orientation.y = qy
            msg.pose.orientation.z = qz
            msg.pose.orientation.w = qw
            return msg, f'摆头-{label}'

        # 阶段2：机身平移（一顿一顿：一个节拍移动、下一个节拍停住）
        if b < self.sway_beats + self.loco_beats:
            off = b - self.sway_beats
            msg = self._base_msg('loco')
            if off % 2 == 0:
                # 移动拍：左右方向随"移动次数"交替
                move_i = off // 2
                y = self.loco_speed if move_i % 2 == 0 else -self.loco_speed
                msg.twist.linear.y = float(y)
                return msg, ('平移-左移' if move_i % 2 == 0 else '平移-右移')
            else:
                # 停顿拍：速度归零，原地停一拍
                return msg, '平移-停'

        # 阶段3：蹲起蹲下（每 dip_beats 个节拍蹲一次）
        pb = b - self.sway_beats - self.loco_beats
        idx = pb // self.dip_beats
        key = (cycle_num, idx)
        if key != self._last_dip_key:
            self._last_dip_key = key
            return self._base_msg('transform_down'), f'蹲下#{idx + 1}(单次)'
        self._need_loco_activate = True
        return self._base_msg('transform_up'), '起立(transform_up)'

    # ---- 无节拍序列时的时间驱动（旧逻辑，固定单拍时长）----
    def _make_by_time(self, t):
        cycle_num = int(t / self.cycle)
        tc = t % self.cycle

        # 阶段1：摆头（rl_3，按节拍切换头部朝向；序列见 SWAY_POSES）
        if tc < self.sway_dur:
            # 上一轮起立后，先发一帧平地模式激活底盘，否则动不了下一步
            if self._need_loco_activate:
                self._need_loco_activate = False
                return self._base_msg('loco'), '平地模式(起立后激活)'
            phase_t = tc
            step = int(phase_t / self.beat_period) % len(SWAY_POSES)
            label, (qx, qy, qz, qw) = SWAY_POSES[step]
            msg = self._base_msg('rl_3')
            msg.pose.orientation.x = qx
            msg.pose.orientation.y = qy
            msg.pose.orientation.z = qz
            msg.pose.orientation.w = qw
            return msg, f'摆头-{label}'

        # 阶段2：机身平移（一顿一顿：一拍移动、一拍停住）
        if tc < self.sway_dur + self.loco_dur:
            phase_t = tc - self.sway_dur
            step = int(phase_t / self.beat_period)
            msg = self._base_msg('loco')
            if step % 2 == 0:
                move_i = step // 2
                y = self.loco_speed if move_i % 2 == 0 else -self.loco_speed
                msg.twist.linear.y = float(y)
                return msg, ('平移-左移' if move_i % 2 == 0 else '平移-右移')
            return msg, '平移-停'

        # 阶段3：蹲起蹲下（常态 transform_up，每 dip_interval 秒插一次 transform_down）
        phase_t = tc - self.sway_dur - self.loco_dur
        idx = int(phase_t / self.dip_interval)  # 第几次蹲
        key = (cycle_num, idx)
        # 每个 dip 边界只发一次 transform_down，其余时间 transform_up
        if key != self._last_dip_key:
            self._last_dip_key = key
            return self._base_msg('transform_down'), f'蹲下#{idx + 1}(单次)'
        # 起立：置位，让下一轮进入动作阶段前先补一帧平地模式激活
        self._need_loco_activate = True
        return self._base_msg('transform_up'), '起立(transform_up)'
