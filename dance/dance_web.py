#!/usr/bin/env python3
"""
dance_web.py —— AIRBOT 机械臂网页控制台

在浏览器里点按钮就能：
  * 录制机械臂动作（连续轨迹 record / 关键帧 keyframe 两种模式）
  * 上传音乐到本目录（dance/）
  * 让录好的动作跟随音乐节拍播放（play，含 dry-run 预演）

只用 Python 标准库实现 HTTP 服务（离线环境无 Flask），机械臂控制与节拍分析
逻辑直接复用同目录的 dance_to_music.py / teach_record_replay.py。

用法：
  cd dance
  python3 dance_web.py                       # 监听 0.0.0.0:8082
  python3 dance_web.py --port 9000           # 换端口
  python3 dance_web.py --arm-url 192.168.1.5 # 机械臂地址

浏览器打开 http://<机器真实IP>:8082
（监听 0.0.0.0 表示所有网卡，浏览器里不要用 0.0.0.0，要用机器的真实 IP）

安全：播放会真实移动机械臂，网页会弹窗二次确认；请确认周围留足空间、无人靠近。
"""

import argparse
import json
import os
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

# --- 复用同目录已有脚本里的纯逻辑 ---
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dance_to_music as dtm  # analyze_beats / segment_trajectory / load_traj / TRAJ_DIR ...

TRAJ_DIR = dtm.TRAJ_DIR  # dance/airbot_trajectories（由 dance_to_music 统一定义）
MUSIC_DIR = os.path.dirname(os.path.abspath(__file__))  # 音乐上传到 dance/ 根目录
SEQ_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'd1_sequences')  # D1 自定义动作序列
AUDIO_EXTS = ('.mp3', '.wav', '.ogg', '.flac', '.m4a')

# D1 自定义序列可选动作枚举（与 d1_dancer.SEQUENCE_ACTIONS 保持一致；这里独立定义，
# 使序列的保存/校验不依赖需要 ROS2/rclpy 才能导入的 d1_dancer 模块）。
D1_SEQUENCE_ACTIONS = (
    '头右移', '头左移', '头下移', '头上移', '左歪头', '右歪头',
    '平移-左', '平移-右', '平移-停', '蹲下', '起立',
)

# 机械臂连接参数（由命令行填入，供后台线程使用）
ARM_URL = 'localhost'
ARM_PORT = 50051


# =============================================================================
# 机械臂操作控制器：保证同一时刻只有一个操作在跑
# =============================================================================
class RobotController:
    def __init__(self):
        self.lock = threading.Lock()
        self.state = 'idle'          # idle / recording / keyframe / playing
        self.op_name = ''            # 当前操作对应的轨迹/音乐名，便于前端展示
        self.thread = None
        self.stop_event = threading.Event()
        self._log = deque(maxlen=400)
        # 关键帧录制时线程与主循环之间共享的数据
        self._robot = None           # keyframe 模式下持有的 robot 句柄
        self._kf_lock = threading.Lock()
        self._keyframes = []
        self._kf_ready = threading.Event()   # keyframe 线程已进入拖动模式
        self._kf_save = None                 # keyframe 结束时是否保存 {'name','force'}
        # 播放就绪握手：服务器把机械臂移动到起始姿态后置位 _play_ready，
        # 前端轮询到后出声播放并回发 /api/play/go，服务器收到才启动节拍时钟。
        self._play_ready = threading.Event()   # 机械臂已就位，等待网页出声
        self._play_go = threading.Event()      # 前端已出声，可以起跳节拍

    # ---------- 日志 ----------
    def log(self, msg):
        line = f'{time.strftime("%H:%M:%S")}  {msg}'
        self._log.append(line)
        print(line, flush=True)

    def snapshot(self):
        with self.lock:
            return {
                'state': self.state,
                'op_name': self.op_name,
                'keyframes': len(self._keyframes) if self.state == 'keyframe' else 0,
                'play_ready': self._play_ready.is_set(),
                'log': list(self._log)[-60:],
            }

    def busy(self):
        return self.state != 'idle'

    # ---------- 通用：启动一个后台操作 ----------
    def _start(self, state, op_name, target, args=()):
        with self.lock:
            if self.busy():
                return False, f'正忙（当前：{self.state}），请先停止当前操作'
            self.stop_event.clear()
            self.state = state
            self.op_name = op_name
            self.thread = threading.Thread(target=target, args=args, daemon=True)
            self.thread.start()
            return True, 'ok'

    def _finish(self):
        with self.lock:
            self.state = 'idle'
            self.op_name = ''
            self._robot = None

    def stop(self):
        if not self.busy():
            return False, '当前没有正在进行的操作'
        self.log('收到停止请求...')
        self.stop_event.set()
        # keyframe 模式下线程阻塞在 _kf_ready 等待，需唤醒它去保存
        self._kf_ready.set()
        return True, '正在停止'

    # ========================= 录制：连续轨迹 =========================
    def start_record(self, name, rate, force):
        rate = max(1, int(rate))
        ok, msg = self._start('recording', name, self._record_worker,
                              (name, rate, bool(force)))
        return ok, msg

    def _record_worker(self, name, rate, force):
        try:
            from airbot_py.arm import AIRBOTPlay, RobotMode
        except Exception as e:
            self.log(f'无法导入 airbot_py: {e}')
            self._finish()
            return

        os.makedirs(TRAJ_DIR, exist_ok=True)
        path = dtm.traj_path(name)
        if os.path.exists(path) and not force:
            self.log(f'轨迹 {path} 已存在（勾选“覆盖”以替换），已取消')
            self._finish()
            return

        dt = 1.0 / rate
        frames = []
        try:
            with AIRBOTPlay(url=ARM_URL, port=ARM_PORT) as robot:
                self.log('进入重力补偿(拖动示教)模式，可自由拖动机械臂')
                robot.switch_mode(RobotMode.GRAVITY_COMP)
                self.log(f'开始录制（{rate} Hz），点“停止保存”结束')
                t0 = time.time()
                while not self.stop_event.is_set():
                    loop_start = time.time()
                    joints = robot.get_joint_pos()
                    eef = robot.get_eef_pos()
                    if joints is None:
                        time.sleep(dt)
                        continue
                    frames.append({
                        't': round(time.time() - t0, 4),
                        'joints': list(joints),
                        'eef': list(eef) if eef else [],
                    })
                    if len(frames) % rate == 0:
                        self.log(f'已录制 {len(frames)} 帧 ({frames[-1]["t"]:.1f}s)')
                    elapsed = time.time() - loop_start
                    if elapsed < dt:
                        time.sleep(dt - elapsed)
                robot.switch_mode(RobotMode.PLANNING_POS)
        except Exception as e:
            self.log(f'录制出错: {e}')
            self._finish()
            return

        if not frames:
            self.log('未录制到任何数据，未保存')
            self._finish()
            return
        meta = {
            'name': name, 'rate': rate, 'n_frames': len(frames),
            'duration': frames[-1]['t'], 'has_eef': bool(frames[0]['eef']),
            'frames': frames,
        }
        with open(path, 'w') as f:
            json.dump(meta, f)
        self.log(f'已保存 {len(frames)} 帧到 {path}（时长 {meta["duration"]:.1f}s）')
        self._finish()

    # ========================= 录制：关键帧 =========================
    def start_keyframe(self, name, force):
        with self._kf_lock:
            self._keyframes = []
        self._kf_ready.clear()
        self._kf_save = None
        ok, msg = self._start('keyframe', name, self._keyframe_worker,
                              (name, bool(force)))
        return ok, msg

    def _keyframe_worker(self, name, force):
        try:
            from airbot_py.arm import AIRBOTPlay, RobotMode
        except Exception as e:
            self.log(f'无法导入 airbot_py: {e}')
            self._finish()
            return

        os.makedirs(TRAJ_DIR, exist_ok=True)
        path = dtm.traj_path(name)
        if os.path.exists(path) and not force:
            self.log(f'轨迹 {path} 已存在（勾选“覆盖”以替换），已取消')
            self._finish()
            return

        try:
            with AIRBOTPlay(url=ARM_URL, port=ARM_PORT) as robot:
                self.log('进入重力补偿模式（关键帧录制）：摆好姿态后点“记录当前姿态”')
                robot.switch_mode(RobotMode.GRAVITY_COMP)
                self._robot = robot
                # 阻塞直到收到停止（其间 capture/undo 由 HTTP 线程直接操作 self._robot）
                while not self.stop_event.is_set():
                    self._kf_ready.wait(timeout=0.2)
                robot.switch_mode(RobotMode.PLANNING_POS)
        except Exception as e:
            self.log(f'关键帧录制出错: {e}')
            self._finish()
            return

        with self._kf_lock:
            kfs = list(self._keyframes)
        if len(kfs) < 2:
            self.log(f'只记录到 {len(kfs)} 个关键帧，至少需要 2 个，未保存')
            self._finish()
            return
        meta = {
            'name': name, 'type': 'keyframe', 'n_keyframes': len(kfs),
            'has_eef': bool(kfs[0]['eef']), 'keyframes': kfs,
        }
        with open(path, 'w') as f:
            json.dump(meta, f)
        self.log(f'已保存 {len(kfs)} 个关键帧到 {path}')
        self._finish()

    def keyframe_capture(self):
        if self.state != 'keyframe' or self._robot is None:
            return False, '当前不在关键帧录制中'
        try:
            joints = self._robot.get_joint_pos()
            eef = self._robot.get_eef_pos()
        except Exception as e:
            return False, f'读取姿态失败: {e}'
        if joints is None:
            return False, '读取关节失败，请重试'
        with self._kf_lock:
            self._keyframes.append({
                'joints': list(joints), 'eef': list(eef) if eef else [],
            })
            n = len(self._keyframes)
        self.log(f'✓ 记录关键帧 #{n-1}  joints={[round(j,3) for j in joints]}')
        return True, f'已记录 {n} 个关键帧'

    def keyframe_undo(self):
        if self.state != 'keyframe':
            return False, '当前不在关键帧录制中'
        with self._kf_lock:
            if not self._keyframes:
                return False, '没有可撤销的关键帧'
            self._keyframes.pop()
            n = len(self._keyframes)
        self.log(f'已撤销，现有 {n} 个关键帧')
        return True, f'已撤销，现有 {n} 个关键帧'

    # ========================= 播放 =========================
    def start_play(self, opts):
        name = opts.get('name')
        music = opts.get('music')
        if not music:
            return False, '请选择音乐文件'
        music_path = music if os.path.isabs(music) else os.path.join(MUSIC_DIR, music)
        if not os.path.exists(music_path):
            return False, f'找不到音乐文件: {music_path}'
        opts['music_path'] = music_path
        # 每次播放前复位握手标志
        self._play_ready.clear()
        self._play_go.clear()
        ok, msg = self._start('playing', name or music, self._play_worker, (opts,))
        return ok, msg

    def play_go(self):
        """前端已出声，通知服务器起跳节拍时钟。"""
        if self.state != 'playing':
            return False, '当前没有正在播放的操作'
        self._play_go.set()
        return True, 'ok'

    def _play_worker(self, opts):
        try:
            self._play_impl(opts)
        except SystemExit as e:
            # analyze_beats/load_traj 里遇到缺依赖或找不到文件会调用 sys.exit
            self.log(f'播放已终止：{e if str(e) not in ("", "1") else "缺少依赖或找不到文件（详见服务器终端输出）"}')
        except Exception as e:
            self.log(f'播放出错: {e}')
        finally:
            self._finish()

    def _play_impl(self, opts):
        who = opts.get('who', 'arm')
        # 打包成一个类似 argparse.Namespace 的对象，复用 dance_to_music 的参数命名
        A = _Args(
            music=opts['music_path'],
            name=opts.get('name'),
            who=who,
            beats_per_move=int(opts.get('beats_per_move', 1)),
            speed_thresh=float(opts.get('speed_thresh', 0.05)),
            min_move_duration=0.15, min_still_duration=0.15,
            no_loop=bool(opts.get('no_loop', False)),
            no_audio=bool(opts.get('no_audio', False)),
            dry_run=bool(opts.get('dry_run', False)),
            early_trigger_ms=float(opts.get('early_trigger_ms', 50.0)),
            max_speed_scale=float(opts.get('max_speed_scale', 2.0)),
            servo_rate=float(opts.get('servo_rate', 50.0)),
            move_ratio=float(opts.get('move_ratio', 0.6)),
            dance_speed=float(opts.get('dance_speed', 1.5)),
            start_delay=float(opts.get('start_delay', 0.0)),
            web_audio=bool(opts.get('web_audio', False)),
            url=ARM_URL, port=ARM_PORT,
            # D1 参数（与 dance_to_music 命令行同名）
            d1_namespace=opts.get('d1_namespace', 'd15019978'),
            d1_rate=float(opts.get('d1_rate', 20.0)),
            d1_loco_dur=float(opts.get('d1_loco_dur', 16.0)),
            d1_sway_dur=float(opts.get('d1_sway_dur', 16.0)),
            d1_dip_interval=float(opts.get('d1_dip_interval', 5.0)),
            d1_dip_count=int(opts.get('d1_dip_count', 1)),
            d1_loco_speed=float(opts.get('d1_loco_speed', 0.3)),
            d1_mode=opts.get('d1_mode', 'auto'),
            d1_sequence=opts.get('d1_sequence'),
        )

        self.log(f'分析音频: {os.path.basename(A.music)} ...')
        beat_times, duration, tempo = dtm.analyze_beats(A.music)
        self.log(f'BPM≈{tempo:.1f}  节拍数={len(beat_times)}  时长={duration:.1f}s')

        # 只让 D1 跳：不加载轨迹、不连机械臂
        if who == 'd1':
            self._play_d1_only(A, beat_times, duration)
            return

        meta = dtm.load_traj(A.name)
        is_keyframe = meta.get('type') == 'keyframe'

        if A.dry_run:
            self._play_dry_run(A, meta, beat_times, duration, is_keyframe)
            return

        try:
            from airbot_py.arm import AIRBOTPlay, RobotMode, SpeedProfile
        except Exception as e:
            self.log(f'无法导入 airbot_py: {e}')
            return

        # who == both 时，机械臂与 D1 共用同一音乐时钟一起跳
        d1 = self._make_d1_dancer(A, beat_times)
        with AIRBOTPlay(url=A.url, port=A.port) as robot:
            if is_keyframe:
                self._play_keyframe(A, robot, meta, beat_times, duration,
                                    RobotMode, SpeedProfile, d1)
            else:
                self._play_continuous(A, robot, meta, beat_times, duration,
                                      RobotMode, SpeedProfile, d1)

    # ---- 按 who 决定是否创建 D1 舞者（logger 接到网页日志） ----
    def _make_d1_dancer(self, A, beat_times):
        if A.who not in ('d1', 'both'):
            return None
        if getattr(A, 'd1_mode', 'auto') == 'sequence':
            return self._make_d1_sequence_dancer(A)
        try:
            from d1_dancer import D1Dancer
        except Exception as e:
            self.log(f'[D1] 无法导入 d1_dancer（需 ROS2/rclpy/ddt_msgs）: {e}')
            self.log('     将只运行机械臂部分。')
            return None
        bp = dtm._beat_period(beat_times)
        try:
            return D1Dancer(
                namespace=A.d1_namespace, beat_period=bp, rate=A.d1_rate,
                loco_dur=A.d1_loco_dur, sway_dur=A.d1_sway_dur,
                dip_interval=A.d1_dip_interval, dip_count=A.d1_dip_count,
                loco_speed=A.d1_loco_speed, beat_times=beat_times, logger=self.log)
        except Exception as e:
            self.log(f'[D1] 初始化失败: {e}')
            return None

    # ---- 自定义动作序列模式：加载已保存序列，构造 D1SequenceDancer ----
    def _make_d1_sequence_dancer(self, A):
        seq_name = getattr(A, 'd1_sequence', None)
        if not seq_name:
            self.log('[D1] 未选择自定义动作序列，将只运行机械臂部分。')
            return None
        try:
            seq = load_sequence(seq_name)
        except Exception as e:
            self.log(f'[D1] 加载序列 {seq_name} 失败: {e}')
            return None
        try:
            from d1_dancer import D1SequenceDancer
        except Exception as e:
            self.log(f'[D1] 无法导入 d1_dancer（需 ROS2/rclpy/ddt_msgs）: {e}')
            self.log('     将只运行机械臂部分。')
            return None
        try:
            return D1SequenceDancer(
                namespace=A.d1_namespace, steps=seq['steps'], rate=A.d1_rate,
                loco_speed=A.d1_loco_speed, logger=self.log)
        except Exception as e:
            self.log(f'[D1] 初始化失败: {e}')
            return None

    # ---- 只让 D1 跟节拍跳（不连机械臂） ----
    def _play_d1_only(self, A, beat_times, duration):
        dancer = self._make_d1_dancer(A, beat_times)
        if dancer is None:
            self.log('D1 舞者不可用（缺 ROS2/ddt_msgs 或初始化失败），退出。')
            return
        # D1 已就绪：等待启动延时，与网页出声时刻对齐
        self._wait_start_delay(A)
        if self.stop_event.is_set():
            return
        player_proc = None if A.no_audio else dtm._try_play_audio(A.music)
        try:
            t0 = time.time()
            dancer.start(t0=t0)
            while (time.time() - t0) < duration and not self.stop_event.is_set():
                time.sleep(0.1)
            self.log(f'[音乐结束 {duration:.1f}s] 停止。')
        finally:
            dancer.stop()
            if player_proc is not None:
                player_proc.terminate()

    # ---- dry-run：不连机械臂，只放音乐并打印时间线 ----
    def _play_dry_run(self, A, meta, beat_times, duration, is_keyframe):
        self.log('[DRY-RUN] 不连接/移动机械臂，仅模拟节拍触发时间线')
        player_proc = None if A.no_audio else dtm._try_play_audio(A.music)
        try:
            triggers = beat_times[::max(1, A.beats_per_move)]
            if is_keyframe:
                kfs = meta['keyframes']
                t0 = time.time()
                for beat_i, beat_t in enumerate(triggers):
                    if self.stop_event.is_set():
                        break
                    now = time.time() - t0
                    if beat_t > now:
                        time.sleep(min(beat_t - now, 5))
                    if A.no_loop and beat_i >= len(kfs):
                        break
                    self.log(f'[节拍 {beat_i+1}/{len(triggers)} t={beat_t:.2f}s] -> 关键帧 #{beat_i % len(kfs)}')
            else:
                moves = dtm.get_move_segments(
                    dtm.segment_trajectory(meta['frames'], A.speed_thresh,
                                           A.min_move_duration, A.min_still_duration))
                if not moves:
                    self.log('没有切出动作段，请调低 speed-thresh')
                    return
                move_idx = 0
                t0 = time.time()
                for beat_i, beat_t in enumerate(triggers):
                    if self.stop_event.is_set():
                        break
                    now = time.time() - t0
                    if beat_t > now:
                        time.sleep(min(beat_t - now, 5))
                    seg = moves[move_idx % len(moves)]
                    self.log(f'[节拍 {beat_i+1}/{len(triggers)} t={beat_t:.2f}s] -> 动作段 #{move_idx % len(moves)} ({seg["duration"]:.2f}s)')
                    move_idx += 1
                    if move_idx >= len(moves) and A.no_loop:
                        break
                    move_idx = move_idx % max(1, len(moves))
        finally:
            if player_proc is not None:
                player_proc.terminate()
        self.log('[DRY-RUN] 模拟结束')

    # ---- 机械臂/D1 就绪后与网页出声对齐（就绪握手；无网页出声时退化为固定延时） ----
    def _wait_start_delay(self, A):
        web_audio = getattr(A, 'web_audio', False)
        if web_audio:
            # 握手：告诉前端“机械臂已就位”，前端出声后回发 /api/play/go。
            # 这样无论前面分析节拍花了多久，服务器与网页都以“就位”为共同起点起跳。
            self.log('机械臂已就位，等待网页出声...')
            self._play_ready.set()
            waited = 0.0
            timeout = 20.0  # 兜底：前端一直没出声（比如浏览器拦截）也别永久卡住
            while not self._play_go.is_set() and not self.stop_event.is_set():
                if waited >= timeout:
                    self.log('等待网页出声超时，直接起跳（可能不同步）')
                    break
                time.sleep(0.02)
                waited += 0.02
            if self._play_go.is_set():
                self.log('网页已出声，起跳！')
            return
        # 非网页出声（服务器本地放音频）：用固定延时给机械臂就位缓冲。
        delay = getattr(A, 'start_delay', 0.0) or 0.0
        if delay <= 0:
            return
        self.log(f'机械臂已就位，等待 {delay:.1f}s 后起跳...')
        t_wait = time.time()
        while (time.time() - t_wait) < delay and not self.stop_event.is_set():
            time.sleep(0.05)

    # ---- 连续轨迹播放（搬自 dance_to_music.do_play，去交互 + 检查 stop_event） ----
    def _play_continuous(self, A, robot, meta, beat_times, duration,
                         RobotMode, SpeedProfile, d1=None):
        frames = meta['frames']
        has_eef = meta['has_eef']
        moves = dtm.get_move_segments(
            dtm.segment_trajectory(frames, A.speed_thresh,
                                   A.min_move_duration, A.min_still_duration))
        if not moves:
            self.log('没有切出任何动作段，请调低 speed-thresh 后重试')
            return
        triggers = beat_times[::max(1, A.beats_per_move)]
        self.log(f'动作段数={len(moves)} 触发节拍数={len(triggers)} 循环={"关" if A.no_loop else "开"}')

        self.log('移动到起始姿态...')
        robot.set_speed_profile(SpeedProfile.SLOW)
        robot.switch_mode(RobotMode.PLANNING_POS)
        robot.move_to_joint_pos(moves[0]['frames'][0]['joints'], blocking=True)
        if has_eef and moves[0]['frames'][0]['eef']:
            robot.move_eef_pos(moves[0]['frames'][0]['eef'], blocking=True)
        time.sleep(0.3)

        # 机械臂已就绪：等待启动延时，与网页出声时刻对齐（前端在发起播放后也等相同秒数才出声）
        self._wait_start_delay(A)

        player_proc = None if A.no_audio else dtm._try_play_audio(A.music)
        robot.switch_mode(RobotMode.SERVO_JOINT_POS)
        robot.set_speed_profile(SpeedProfile.FAST)

        move_idx = 0
        last_joints = moves[0]['frames'][0]['joints']
        last_eef = moves[0]['frames'][0]['eef']
        early = A.early_trigger_ms / 1000.0
        trigger_count = 0
        try:
            t_audio_start = time.time()
            if d1 is not None:
                d1.start(t0=t_audio_start)
            beat_i = 0
            while not self.stop_event.is_set():
                audio_now = time.time() - t_audio_start
                if audio_now >= duration:
                    self.log(f'[音乐结束 {audio_now:.1f}s] 停止播放')
                    break
                while beat_i < len(triggers) and triggers[beat_i] - early <= audio_now:
                    beat_i += 1
                if beat_i >= len(triggers):
                    self.log('[节拍已全部用完] 停止播放')
                    break
                beat_t = triggers[beat_i]
                trigger_t = beat_t - early
                beats_interval = (triggers[beat_i + 1] - beat_t) if beat_i + 1 < len(triggers) else 0.58
                seg = moves[move_idx % len(moves)]
                seg_duration = seg['duration']
                available_time = beats_interval - early
                speed_scale = seg_duration / available_time if available_time > 0.1 else 1.0
                speed_scale = max(1.0, min(speed_scale, A.max_speed_scale))

                # 悬停等待触发时刻
                while not self.stop_event.is_set():
                    now = time.time() - t_audio_start
                    if now >= trigger_t:
                        break
                    robot.servo_joint_pos(last_joints)
                    if has_eef and last_eef:
                        robot.servo_eef_pos(last_eef)
                    time.sleep(min(0.05, max(0.0, trigger_t - now)))
                if self.stop_event.is_set():
                    break

                trigger_count += 1
                self.log(f'[节拍 {beat_i+1}/{len(triggers)} 音乐{audio_now:.1f}s] 动作段 #{move_idx % len(moves)} @{speed_scale:.2f}x')
                seg_t0 = time.time()
                for fr in seg['frames']:
                    if self.stop_event.is_set():
                        break
                    target_time = fr['t'] / speed_scale
                    now = time.time() - seg_t0
                    if target_time > now:
                        time.sleep(target_time - now)
                    robot.servo_joint_pos(fr['joints'])
                    if has_eef and fr['eef']:
                        robot.servo_eef_pos(fr['eef'])
                    last_joints = fr['joints']
                    last_eef = fr['eef']
                move_idx += 1
                if move_idx >= len(moves) and A.no_loop:
                    self.log('动作段已全部播放完（no-loop），停止')
                    break
                move_idx = move_idx % len(moves)
                beat_i += 1
        finally:
            if d1 is not None:
                d1.stop()
            robot.switch_mode(RobotMode.PLANNING_POS)
            robot.set_speed_profile(SpeedProfile.DEFAULT)
            if player_proc is not None:
                player_proc.terminate()
        self.log(f'播放完成。共触发 {trigger_count} 个动作段')

    # ---- 关键帧播放（搬自 dance_to_music.do_play_keyframe） ----
    def _play_keyframe(self, A, robot, meta, beat_times, duration,
                       RobotMode, SpeedProfile, d1=None):
        kfs = meta['keyframes']
        has_eef = meta['has_eef']
        triggers = beat_times[::max(1, A.beats_per_move)]
        self.log(f'关键帧数={len(kfs)} 触发节拍数={len(triggers)} 循环={"关" if A.no_loop else "开"}')

        self.log('移动到起始姿态...')
        robot.set_speed_profile(SpeedProfile.SLOW)
        robot.switch_mode(RobotMode.PLANNING_POS)
        robot.move_to_joint_pos(kfs[0]['joints'], blocking=True)
        if has_eef and kfs[0]['eef']:
            robot.move_eef_pos(kfs[0]['eef'], blocking=True)
        time.sleep(0.3)

        # 机械臂已就绪：等待启动延时，与网页出声时刻对齐
        self._wait_start_delay(A)

        player_proc = None if A.no_audio else dtm._try_play_audio(A.music)
        robot.switch_mode(RobotMode.SERVO_JOINT_POS)
        robot.set_speed_profile(SpeedProfile.FAST)
        early = A.early_trigger_ms / 1000.0
        servo_dt = 1.0 / max(1.0, A.servo_rate)
        cur_joints = list(kfs[0]['joints'])
        cur_eef = list(kfs[0]['eef']) if (has_eef and kfs[0]['eef']) else None
        trigger_count = 0
        try:
            t_audio_start = time.time()
            if d1 is not None:
                d1.start(t0=t_audio_start)
            for beat_i, beat_t in enumerate(triggers):
                if self.stop_event.is_set():
                    break
                trigger_t = beat_t - early
                if (time.time() - t_audio_start) >= duration:
                    self.log('[音乐结束] 停止')
                    break
                idx = beat_i % len(kfs)
                if A.no_loop and beat_i >= len(kfs):
                    self.log('关键帧已走完一轮（no-loop），停止')
                    break
                kf = kfs[idx]
                tgt_joints = list(kf['joints'])
                tgt_eef = list(kf['eef']) if (has_eef and kf['eef']) else None
                seg_start = time.time() - t_audio_start
                full_time = max(servo_dt, trigger_t - seg_start)
                dj = max((abs(b - a) for a, b in zip(cur_joints, tgt_joints)), default=0.0)
                if A.dance_speed > 0:
                    needed = dj / A.dance_speed
                    max_seg = full_time * min(1.0, max(0.05, A.move_ratio))
                    seg_time = max(servo_dt, min(needed, max_seg))
                else:
                    seg_time = max(servo_dt, full_time * min(1.0, max(0.05, A.move_ratio)))
                audio_now = time.time() - t_audio_start
                self.log(f'[节拍 {beat_i+1}/{len(triggers)} 音乐{audio_now:.1f}s] -> 关键帧 #{idx} (Δ{dj:.2f}rad 走{seg_time:.2f}s)')
                start_j = cur_joints
                start_e = cur_eef
                while not self.stop_event.is_set():
                    now = time.time() - t_audio_start
                    frac = (now - seg_start) / seg_time
                    if frac > 1.0:
                        frac = 1.0
                    interp = [a + (b - a) * frac for a, b in zip(start_j, tgt_joints)]
                    robot.servo_joint_pos(interp)
                    if start_e is not None and tgt_eef is not None:
                        ie = [a + (b - a) * frac for a, b in zip(start_e, tgt_eef)]
                        robot.servo_eef_pos(ie)
                    if frac >= 1.0 and now >= trigger_t:
                        break
                    time.sleep(servo_dt)
                cur_joints = tgt_joints
                cur_eef = tgt_eef
                trigger_count += 1
        finally:
            if d1 is not None:
                d1.stop()
            robot.switch_mode(RobotMode.PLANNING_POS)
            robot.set_speed_profile(SpeedProfile.DEFAULT)
            if player_proc is not None:
                player_proc.terminate()
        self.log(f'播放完成。共切换 {trigger_count} 个关键帧姿态')


class _Args:
    """轻量命名空间，让复用 dance_to_music 逻辑时能用属性访问参数。"""
    def __init__(self, **kw):
        self.__dict__.update(kw)


CTRL = RobotController()


# =============================================================================
# 列表辅助
# =============================================================================
def list_trajectories():
    out = []
    if os.path.isdir(TRAJ_DIR):
        for fn in sorted(os.listdir(TRAJ_DIR)):
            if not fn.endswith('.json'):
                continue
            try:
                with open(os.path.join(TRAJ_DIR, fn)) as f:
                    m = json.load(f)
                if m.get('type') == 'keyframe':
                    out.append({'name': m.get('name', fn[:-5]), 'type': 'keyframe',
                                'info': f'{m.get("n_keyframes", "?")} 关键帧'})
                else:
                    out.append({'name': m.get('name', fn[:-5]), 'type': 'record',
                                'info': f'{m.get("n_frames", "?")} 帧 / {m.get("duration", 0):.1f}s'})
            except Exception:
                out.append({'name': fn[:-5], 'type': '?', 'info': '无法读取'})
    return out


def list_music():
    out = []
    for fn in sorted(os.listdir(MUSIC_DIR)):
        if fn.lower().endswith(AUDIO_EXTS) and os.path.isfile(os.path.join(MUSIC_DIR, fn)):
            size = os.path.getsize(os.path.join(MUSIC_DIR, fn))
            out.append({'name': fn, 'size': size})
    return out


# =============================================================================
# D1 自定义动作序列：存取（dance/d1_sequences/<name>.json）
# =============================================================================
def _seq_path(name):
    return os.path.join(SEQ_DIR, f'{name}.json')


def list_sequences():
    out = []
    if os.path.isdir(SEQ_DIR):
        for fn in sorted(os.listdir(SEQ_DIR)):
            if not fn.endswith('.json'):
                continue
            try:
                with open(os.path.join(SEQ_DIR, fn), encoding='utf-8') as f:
                    m = json.load(f)
                steps = m.get('steps', [])
                total = sum(float(s.get('seconds', 0)) for s in steps)
                out.append({'name': m.get('name', fn[:-5]), 'n_steps': len(steps),
                            'total_seconds': round(total, 1)})
            except Exception:
                out.append({'name': fn[:-5], 'n_steps': '?', 'total_seconds': '?'})
    return out


def load_sequence(name):
    path = _seq_path(name)
    if not os.path.exists(path):
        raise FileNotFoundError(f'找不到动作序列: {path}')
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def save_sequence(name, steps, force):
    if not steps:
        raise ValueError('序列至少需要 1 个步骤')
    clean = []
    for s in steps:
        action = s.get('action')
        if action not in D1_SEQUENCE_ACTIONS:
            raise ValueError(f'未知动作: {action}')
        seconds = float(s.get('seconds', 0))
        if seconds <= 0:
            raise ValueError(f'动作 {action} 的秒数必须大于 0')
        clean.append({'action': action, 'seconds': seconds})
    os.makedirs(SEQ_DIR, exist_ok=True)
    path = _seq_path(name)
    if os.path.exists(path) and not force:
        raise FileExistsError(f'序列 {name} 已存在，请勾选“覆盖”')
    with open(path, 'w', encoding='utf-8') as f:
        json.dump({'name': name, 'steps': clean}, f, ensure_ascii=False)
    return clean


# =============================================================================
# HTTP 处理
# =============================================================================
class Handler(BaseHTTPRequestHandler):
    server_version = 'AirbotDanceWeb/1.0'

    def log_message(self, *a):
        pass  # 静默默认访问日志（自有 CTRL.log）

    # ---------- 工具 ----------
    def _send_json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self):
        length = int(self.headers.get('Content-Length', 0))
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        try:
            return json.loads(raw.decode('utf-8'))
        except Exception:
            return {}

    # ---------- GET ----------
    def do_GET(self):
        path = urlparse(self.path).path
        if path == '/' or path == '/index.html':
            body = PAGE_HTML.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif path == '/api/status':
            self._send_json(CTRL.snapshot())
        elif path == '/api/trajectories':
            self._send_json({'items': list_trajectories()})
        elif path == '/api/music':
            self._send_json({'items': list_music()})
        elif path == '/api/d1_sequences':
            self._send_json({'items': list_sequences(), 'actions': list(D1_SEQUENCE_ACTIONS)})
        elif path.startswith('/api/d1_sequences/'):
            from urllib.parse import unquote
            name = os.path.basename(unquote(path[len('/api/d1_sequences/'):]))
            try:
                self._send_json(load_sequence(name))
            except Exception as e:
                self._send_json({'error': str(e)}, 404)
        elif path.startswith('/music/'):
            self._serve_music(path)
        else:
            self._send_json({'error': 'not found'}, 404)

    # ---------- 提供音乐文件给浏览器 <audio> 播放（支持 Range） ----------
    def _serve_music(self, path):
        from urllib.parse import unquote
        fn = os.path.basename(unquote(path[len('/music/'):]))
        if not fn.lower().endswith(AUDIO_EXTS):
            self._send_json({'error': 'bad type'}, 400)
            return
        fpath = os.path.join(MUSIC_DIR, fn)
        if not os.path.isfile(fpath):
            self._send_json({'error': 'not found'}, 404)
            return
        ctype = {
            '.mp3': 'audio/mpeg', '.wav': 'audio/wav', '.ogg': 'audio/ogg',
            '.flac': 'audio/flac', '.m4a': 'audio/mp4',
        }.get(os.path.splitext(fn)[1].lower(), 'application/octet-stream')
        fsize = os.path.getsize(fpath)

        # 解析 Range 请求头（浏览器音频拖动/分段加载会用到）
        rng = self.headers.get('Range')
        start, end = 0, fsize - 1
        is_partial = False
        if rng and rng.startswith('bytes='):
            try:
                s, e = rng[len('bytes='):].split('-', 1)
                start = int(s) if s else 0
                end = int(e) if e else fsize - 1
                start = max(0, start)
                end = min(end, fsize - 1)
                if start <= end:
                    is_partial = True
            except Exception:
                is_partial = False

        length = end - start + 1 if is_partial else fsize
        self.send_response(206 if is_partial else 200)
        self.send_header('Content-Type', ctype)
        self.send_header('Accept-Ranges', 'bytes')
        self.send_header('Content-Length', str(length))
        if is_partial:
            self.send_header('Content-Range', f'bytes {start}-{end}/{fsize}')
        self.end_headers()
        try:
            with open(fpath, 'rb') as f:
                if is_partial:
                    f.seek(start)
                remaining = length
                while remaining > 0:
                    chunk = f.read(min(65536, remaining))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    remaining -= len(chunk)
        except (BrokenPipeError, ConnectionResetError):
            pass  # 浏览器提前中断/seek 是正常现象

    # ---------- POST ----------
    def do_POST(self):
        path = urlparse(self.path).path
        try:
            if path == '/api/upload_music':
                self._handle_upload()
            elif path == '/api/record/start':
                self._handle_record_start()
            elif path == '/api/record/keyframe/capture':
                ok, msg = CTRL.keyframe_capture()
                self._send_json({'ok': ok, 'msg': msg}, 200 if ok else 400)
            elif path == '/api/record/keyframe/undo':
                ok, msg = CTRL.keyframe_undo()
                self._send_json({'ok': ok, 'msg': msg}, 200 if ok else 400)
            elif path == '/api/record/stop' or path == '/api/play/stop':
                ok, msg = CTRL.stop()
                self._send_json({'ok': ok, 'msg': msg}, 200 if ok else 400)
            elif path == '/api/play/start':
                self._handle_play_start()
            elif path == '/api/play/go':
                ok, msg = CTRL.play_go()
                self._send_json({'ok': ok, 'msg': msg}, 200 if ok else 400)
            elif path == '/api/d1_sequences/save':
                self._handle_d1_sequence_save()
            elif path == '/api/d1_sequences/delete':
                self._handle_d1_sequence_delete()
            else:
                self._send_json({'error': 'not found'}, 404)
        except Exception as e:
            self._send_json({'ok': False, 'msg': f'服务器错误: {e}'}, 500)

    def _handle_record_start(self):
        data = self._read_json()
        mode = data.get('mode', 'record')
        name = (data.get('name') or '').strip()
        if not name:
            self._send_json({'ok': False, 'msg': '请填写轨迹名'}, 400)
            return
        force = bool(data.get('force', False))
        if mode == 'keyframe':
            ok, msg = CTRL.start_keyframe(name, force)
        else:
            ok, msg = CTRL.start_record(name, data.get('rate', 10), force)
        self._send_json({'ok': ok, 'msg': msg}, 200 if ok else 409)

    def _handle_play_start(self):
        data = self._read_json()
        if not data.get('confirmed'):
            self._send_json({'ok': False, 'msg': '需要二次确认'}, 400)
            return
        # 只让 D1 跳时不需要轨迹；否则必须选轨迹
        if data.get('who') != 'd1' and not data.get('name'):
            self._send_json({'ok': False, 'msg': '请选择要播放的轨迹'}, 400)
            return
        # D1 走自定义序列时必须选一个序列
        if data.get('who') in ('d1', 'both') and data.get('d1_mode') == 'sequence' \
                and not data.get('d1_sequence'):
            self._send_json({'ok': False, 'msg': '请选择 D1 自定义动作序列'}, 400)
            return
        ok, msg = CTRL.start_play(data)
        self._send_json({'ok': ok, 'msg': msg}, 200 if ok else 409)

    def _handle_d1_sequence_save(self):
        data = self._read_json()
        name = (data.get('name') or '').strip()
        if not name:
            self._send_json({'ok': False, 'msg': '请填写序列名'}, 400)
            return
        try:
            clean = save_sequence(name, data.get('steps') or [], bool(data.get('force')))
        except Exception as e:
            self._send_json({'ok': False, 'msg': str(e)}, 400)
            return
        CTRL.log(f'保存 D1 动作序列: {name}（{len(clean)} 步）')
        self._send_json({'ok': True, 'msg': f'已保存 {name}（{len(clean)} 步）'})

    def _handle_d1_sequence_delete(self):
        data = self._read_json()
        name = os.path.basename((data.get('name') or '').strip())
        path = _seq_path(name)
        if not name or not os.path.exists(path):
            self._send_json({'ok': False, 'msg': '找不到该序列'}, 404)
            return
        os.remove(path)
        CTRL.log(f'删除 D1 动作序列: {name}')
        self._send_json({'ok': True, 'msg': f'已删除 {name}'})

    def _handle_upload(self):
        ctype = self.headers.get('Content-Type', '')
        if 'multipart/form-data' not in ctype:
            self._send_json({'ok': False, 'msg': '需要 multipart/form-data'}, 400)
            return
        # 解析 boundary
        boundary = None
        for part in ctype.split(';'):
            part = part.strip()
            if part.startswith('boundary='):
                boundary = part[len('boundary='):].strip('"')
        if not boundary:
            self._send_json({'ok': False, 'msg': '缺少 boundary'}, 400)
            return
        length = int(self.headers.get('Content-Length', 0))
        raw = self.rfile.read(length)
        filename, filedata = _parse_multipart_file(raw, boundary)
        if not filename or filedata is None:
            self._send_json({'ok': False, 'msg': '未找到上传文件'}, 400)
            return
        # 安全化文件名
        filename = os.path.basename(filename.replace('\\', '/'))
        if not filename.lower().endswith(AUDIO_EXTS):
            self._send_json({'ok': False, 'msg': f'仅支持 {",".join(AUDIO_EXTS)}'}, 400)
            return
        dest = os.path.join(MUSIC_DIR, filename)
        with open(dest, 'wb') as f:
            f.write(filedata)
        CTRL.log(f'上传音乐: {filename}（{len(filedata)} 字节）-> {MUSIC_DIR}')
        self._send_json({'ok': True, 'msg': f'已上传 {filename}', 'name': filename})


def _parse_multipart_file(raw, boundary):
    """从 multipart/form-data 原始 body 里取出第一个文件字段（文件名 + 二进制内容）。"""
    delim = ('--' + boundary).encode('latin-1')
    parts = raw.split(delim)
    for part in parts:
        if not part or part in (b'--\r\n', b'--', b'\r\n'):
            continue
        # part = headers \r\n\r\n body \r\n
        if part.startswith(b'\r\n'):
            part = part[2:]
        header_end = part.find(b'\r\n\r\n')
        if header_end < 0:
            continue
        header_blob = part[:header_end].decode('latin-1', 'ignore')
        body = part[header_end + 4:]
        # 去掉结尾的 \r\n
        if body.endswith(b'\r\n'):
            body = body[:-2]
        if 'filename=' not in header_blob:
            continue
        filename = None
        for line in header_blob.split('\r\n'):
            if 'Content-Disposition' in line and 'filename=' in line:
                for seg in line.split(';'):
                    seg = seg.strip()
                    if seg.startswith('filename='):
                        filename = seg[len('filename='):].strip().strip('"')
        if filename:
            return filename, body
    return None, None


# =============================================================================
# 前端页面（内嵌单页，纯原生 JS，无外部资源）
# =============================================================================
PAGE_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>AIRBOT 机械臂控制台</title>
<style>
  * { box-sizing: border-box; }
  :root {
    --neon-cyan: #4df3ff;
    --neon-purple: #b26bff;
    --neon-green: #4dffb0;
    --neon-amber: #ffb84d;
    --neon-red: #ff5470;
    --bg-deep: #05070f;
    --bg-panel: rgba(15, 20, 38, .78);
    --line: #2a3868;
  }
  html { scrollbar-color: var(--neon-cyan) #0a0d18; }
  body {
    font-family: -apple-system, "Segoe UI", "Microsoft YaHei", sans-serif;
    margin: 0; min-height: 100vh; color: #dce6ff;
    background: var(--bg-deep);
    background-image:
      radial-gradient(circle at 15% 0%, rgba(77,243,255,.14), transparent 40%),
      radial-gradient(circle at 85% 15%, rgba(178,107,255,.14), transparent 45%),
      linear-gradient(rgba(77,243,255,.06) 1px, transparent 1px),
      linear-gradient(90deg, rgba(77,243,255,.06) 1px, transparent 1px);
    background-size: auto, auto, 34px 34px, 34px 34px;
    background-attachment: fixed;
    position: relative;
  }
  body::before {
    content: ""; position: fixed; inset: 0; pointer-events: none; z-index: 0;
    background: repeating-linear-gradient(180deg, rgba(77,243,255,.035) 0px, transparent 2px, transparent 4px);
    animation: scan 9s linear infinite;
  }
  @keyframes scan { 0% { background-position: 0 0; } 100% { background-position: 0 400px; } }
  header {
    position: relative; z-index: 1;
    background: linear-gradient(90deg, rgba(13,18,36,.95), rgba(20,16,42,.95));
    padding: 16px 24px; font-size: 21px; font-weight: 700; letter-spacing: 1px;
    border-bottom: 1px solid var(--neon-cyan);
    box-shadow: 0 0 18px rgba(77,243,255,.35), 0 2px 24px rgba(0,0,0,.6);
    color: #eafcff; text-shadow: 0 0 8px rgba(77,243,255,.9), 0 0 20px rgba(77,243,255,.4);
    display: flex; align-items: center; gap: 10px;
  }
  header::after {
    content: "SYSTEM ONLINE"; margin-left: auto; font-size: 11px; letter-spacing: 2px;
    color: var(--neon-green); text-shadow: 0 0 6px rgba(77,255,176,.8);
    border: 1px solid rgba(77,255,176,.5); border-radius: 4px; padding: 3px 8px;
    animation: blink 2.4s ease-in-out infinite;
  }
  @keyframes blink { 0%, 100% { opacity: 1; } 50% { opacity: .45; } }
  .wrap { position: relative; z-index: 1; max-width: 1000px; margin: 0 auto; padding: 20px 16px 40px; }
  .card {
    background: var(--bg-panel);
    backdrop-filter: blur(6px);
    border: 1px solid var(--line);
    border-radius: 4px;
    padding: 18px 20px;
    margin-bottom: 18px;
    position: relative;
    box-shadow: 0 0 0 1px rgba(77,243,255,.05) inset, 0 8px 24px rgba(0,0,0,.35);
    transition: box-shadow .25s ease, border-color .25s ease;
  }
  .card:hover { border-color: rgba(77,243,255,.55); box-shadow: 0 0 22px rgba(77,243,255,.12), 0 8px 24px rgba(0,0,0,.4); }
  .card::before {
    content: ""; position: absolute; top: -1px; left: -1px; width: 16px; height: 16px;
    border-top: 2px solid var(--neon-cyan); border-left: 2px solid var(--neon-cyan);
    filter: drop-shadow(0 0 4px var(--neon-cyan));
  }
  .card::after {
    content: ""; position: absolute; bottom: -1px; right: -1px; width: 16px; height: 16px;
    border-bottom: 2px solid var(--neon-purple); border-right: 2px solid var(--neon-purple);
    filter: drop-shadow(0 0 4px var(--neon-purple));
  }
  .card h2 {
    margin: 0 0 14px; font-size: 15px; letter-spacing: 1px; font-weight: 700;
    color: #bfe9ff; text-transform: uppercase;
    text-shadow: 0 0 6px rgba(77,243,255,.55);
    padding-bottom: 8px; border-bottom: 1px solid rgba(77,243,255,.18);
  }
  label { display: inline-block; min-width: 88px; color: #8fa0d0; font-size: 13px; letter-spacing: .3px; }
  input, select {
    background: rgba(6,9,20,.85); border: 1px solid var(--line); color: #e6ecff;
    border-radius: 4px; padding: 7px 9px; font-size: 14px;
    transition: border-color .2s, box-shadow .2s;
  }
  input:focus, select:focus {
    outline: none; border-color: var(--neon-cyan);
    box-shadow: 0 0 0 1px rgba(77,243,255,.3), 0 0 10px rgba(77,243,255,.35);
  }
  input[type=text], input[type=number] { width: 160px; }
  input[type=checkbox] { accent-color: var(--neon-cyan); }
  .row { margin: 10px 0; display: flex; align-items: center; flex-wrap: wrap; gap: 8px; }
  button {
    border: 1px solid transparent; border-radius: 4px; padding: 8px 18px; font-size: 13px;
    font-weight: 600; letter-spacing: .5px; cursor: pointer; color: #fff;
    background: #1b2140; transition: transform .12s, box-shadow .2s, filter .2s;
    text-shadow: 0 0 6px rgba(0,0,0,.4);
  }
  button:hover { transform: translateY(-1px); filter: brightness(1.12); }
  button:active { transform: translateY(0); }
  .btn-green { background: linear-gradient(135deg,#0e7a4c,#17c47e); box-shadow: 0 0 12px rgba(23,196,126,.35); }
  .btn-green:hover { box-shadow: 0 0 18px rgba(23,196,126,.6); }
  .btn-red { background: linear-gradient(135deg,#8f2035,#ff4d6d); box-shadow: 0 0 12px rgba(255,77,109,.35); }
  .btn-red:hover { box-shadow: 0 0 18px rgba(255,77,109,.6); }
  .btn-blue { background: linear-gradient(135deg,#1c4fb0,#4da8ff); box-shadow: 0 0 12px rgba(77,168,255,.35); }
  .btn-blue:hover { box-shadow: 0 0 18px rgba(77,168,255,.6); }
  .btn-gray { background: linear-gradient(135deg,#3a4270,#5c689c); box-shadow: 0 0 10px rgba(92,104,156,.25); }
  .btn-gray:hover { box-shadow: 0 0 16px rgba(92,104,156,.5); }
  button:disabled { opacity: .35; cursor: not-allowed; filter: none; box-shadow: none; transform: none; }
  .pill {
    display: inline-block; padding: 4px 12px; border-radius: 3px; font-size: 12px;
    letter-spacing: 1px; text-transform: uppercase; font-weight: 700; border: 1px solid transparent;
  }
  .pill.idle {
    background: rgba(77,243,255,.08); color: var(--neon-cyan); border-color: rgba(77,243,255,.5);
    text-shadow: 0 0 6px rgba(77,243,255,.8); animation: pulse-cyan 2.2s ease-in-out infinite;
  }
  .pill.busy {
    background: rgba(255,184,77,.1); color: var(--neon-amber); border-color: rgba(255,184,77,.6);
    text-shadow: 0 0 6px rgba(255,184,77,.8); animation: pulse-amber 1.1s ease-in-out infinite;
  }
  @keyframes pulse-cyan { 0%,100% { box-shadow: 0 0 4px rgba(77,243,255,.3); } 50% { box-shadow: 0 0 12px rgba(77,243,255,.7); } }
  @keyframes pulse-amber { 0%,100% { box-shadow: 0 0 4px rgba(255,184,77,.3); } 50% { box-shadow: 0 0 14px rgba(255,184,77,.8); } }
  #logbox {
    background: #04060d; border: 1px solid rgba(77,243,255,.25); border-radius: 4px;
    height: 220px; overflow-y: auto; padding: 10px; font-family: "Consolas","Courier New",monospace;
    font-size: 12px; white-space: pre-wrap; color: #7ef6c4;
    box-shadow: inset 0 0 20px rgba(77,243,255,.08);
  }
  .hint { color: #6f7ba0; font-size: 12px; line-height: 1.6; }
  .kf-only { display: none; }
</style>
</head>
<body>
<header>🤖 AIRBOT · 机械臂控制台</header>
<div class="wrap">

  <div class="card">
    <div class="row">
      <span>当前状态：</span>
      <span id="statePill" class="pill idle">idle</span>
      <span id="opName" class="hint"></span>
      <button class="btn-red" style="margin-left:auto" onclick="stopAll()">■ 停止当前操作</button>
    </div>
  </div>

  <!-- 录制 -->
  <div class="card">
    <h2>① 录制机械臂动作</h2>
    <div class="row">
      <label>录制模式</label>
      <select id="recMode" onchange="onModeChange()">
        <option value="keyframe">关键帧姿态（推荐，卡点舞）</option>
        <option value="record">连续轨迹（完整拖动过程）</option>
      </select>
    </div>
    <div class="row">
      <label>轨迹名</label>
      <input type="text" id="recName" placeholder="如 dance1">
      <label><input type="checkbox" id="recForce"> 覆盖同名</label>
    </div>
    <div class="row" id="rateRow" style="display:none">
      <label>采样率(Hz)</label>
      <input type="number" id="recRate" value="30" min="1" max="100">
      <span class="hint">连续轨迹建议 30Hz</span>
    </div>
    <div class="row">
      <button class="btn-green" id="btnRecStart" onclick="recStart()">● 开始录制</button>
      <button class="btn-red" id="btnRecStop" onclick="stopAll()" disabled>■ 停止并保存</button>
    </div>
    <div class="row kf-only" id="kfControls">
      <button class="btn-blue" onclick="kfCapture()">📸 记录当前姿态</button>
      <button class="btn-gray" onclick="kfUndo()">↶ 撤销上一帧</button>
      <span class="hint">已记录 <b id="kfCount">0</b> 个关键帧（至少 2 个才能保存）</span>
    </div>
    <div class="hint">关键帧：摆好姿态→点“记录当前姿态”，重复攒姿态，最后点“停止并保存”。<br>
      连续轨迹：点“开始录制”→拖动机械臂→“停止并保存”（动作间停顿 0.5s 便于切段）。</div>
  </div>

  <!-- 音乐上传 -->
  <div class="card">
    <h2>② 上传音乐到 dance/ 目录</h2>
    <div class="row">
      <input type="file" id="musicFile" accept=".mp3,.wav,.ogg,.flac,.m4a">
      <button class="btn-blue" onclick="uploadMusic()">⬆ 上传</button>
      <span id="upMsg" class="hint"></span>
    </div>
    <div class="row"><span class="hint">已上传：</span></div>
    <div id="musicList" class="hint">加载中...</div>
  </div>

  <!-- 播放 -->
  <div class="card">
    <h2>③ 跟随音乐节拍播放</h2>
    <div class="row">
      <label>谁跳舞</label>
      <select id="playWho" onchange="onWhoChange()">
        <option value="arm">只机械臂</option>
        <option value="d1">只 D1（底盘，不连机械臂）</option>
        <option value="both">机械臂 + D1 一起</option>
      </select>
    </div>
    <div class="row" id="d1ModeRow" style="display:none">
      <label>D1 编舞方式</label>
      <select id="d1Mode" onchange="onD1ModeChange()">
        <option value="auto">自动编舞（卡音乐节拍）</option>
        <option value="sequence">自定义动作序列</option>
      </select>
      <select id="d1SeqSelect" style="display:none"><option value="">（加载中）</option></select>
    </div>
    <div class="row">
      <label>选择轨迹</label>
      <select id="playName"><option value="">（加载中）</option></select>
      <button class="btn-gray" onclick="refreshLists()">↻ 刷新列表</button>
    </div>
    <div class="row">
      <label>选择音乐</label>
      <select id="playMusic" onchange="onMusicChange()"><option value="">（加载中）</option></select>
    </div>
    <div class="row">
      <label style="min-width:auto"><input type="checkbox" id="webAudio" checked onchange="onMusicChange()"> 网页出声（本机浏览器播放，机器人跟这个节拍跳）</label>
    </div>
    <div class="row">
      <audio id="player" controls preload="none" style="width:100%; max-width:520px"></audio>
    </div>
    <div class="row">
      <label>每几拍触发</label>
      <input type="number" id="beatsPerMove" value="1" min="1" max="8" style="width:70px">
      <label style="min-width:auto">舞速(rad/s)</label>
      <input type="number" id="danceSpeed" value="1.5" step="0.1" style="width:70px">
      <label style="min-width:auto">出声微调(秒)</label>
      <input type="number" id="startDelay" value="0" min="-5" max="15" step="0.1" style="width:70px">
      <label style="min-width:auto"><input type="checkbox" id="noLoop"> 不循环</label>
      <label style="min-width:auto"><input type="checkbox" id="noAudio"> 不放音频</label>
      <label style="min-width:auto"><input type="checkbox" id="dryRun"> 预演(不动机械臂)</label>
    </div>
    <div class="row">
      <button class="btn-green" id="btnPlay" onclick="playStart()">▶ 播放</button>
      <button class="btn-red" onclick="stopAll()">■ 停止</button>
    </div>
    <div class="hint">⚠️ 点“播放”会真实移动机械臂/D1，会弹窗二次确认。先勾“预演”只放音乐+打印时间线验证节拍。<br>
      “只 D1”不需要选轨迹（D1 跳的是内置编舞，非录制回放），需要机器人上装有 ROS2/ddt_msgs。<br>
      网页出声时会<b>自动等机械臂就位后再出声</b>（分析节拍/移动耗时多久都会自动对齐）。「出声微调」一般填 0；<b>正数=音乐晚出声</b>（机器人先动），<b>负数=音乐早出声</b>（机器人后动）。<br>
      D1 编舞方式选“自定义动作序列”时，机器人严格按你在下面④卡片里编辑的动作+秒数顺序播放，<b>不跟音乐节拍换算</b>，播完一轮就循环下一轮。</div>
  </div>

  <!-- D1 动作编辑 -->
  <div class="card">
    <h2>④ D1 动作编辑（自定义动作顺序 + 每步秒数）</h2>
    <div class="row">
      <label>序列名</label>
      <input type="text" id="seqName" placeholder="如 seq1">
      <label><input type="checkbox" id="seqForce"> 覆盖同名</label>
      <label style="min-width:auto">加载已有</label>
      <select id="seqSelect" onchange="seqLoadSelected()"><option value="">（选择序列）</option></select>
    </div>
    <div id="seqSteps"></div>
    <div class="row">
      <button class="btn-blue" onclick="seqAddStep()">+ 添加一步</button>
      <span class="hint">总时长 <b id="seqTotal">0</b> 秒</span>
    </div>
    <div class="row">
      <button class="btn-green" onclick="seqSave()">💾 保存序列</button>
      <button class="btn-red" onclick="seqDelete()">🗑 删除已选序列</button>
    </div>
    <div class="hint">每一步选一个动作 + 填这个动作要做多少秒；保存后可在③播放区“D1 编舞方式”里选“自定义动作序列”播放。<br>
      “蹲下/起立”后紧接的下一步会自动补一帧平地模式激活底盘，无需手动加。</div>
  </div>

  <!-- 日志 -->
  <div class="card">
    <h2>运行日志</h2>
    <div id="logbox"></div>
  </div>

</div>

<script>
async function api(path, body) {
  const opt = { method: body ? 'POST' : 'GET' };
  if (body) { opt.headers = {'Content-Type':'application/json'}; opt.body = JSON.stringify(body); }
  const r = await fetch(path, opt);
  return await r.json();
}

function onModeChange() {
  const kf = document.getElementById('recMode').value === 'keyframe';
  document.getElementById('rateRow').style.display = kf ? 'none' : 'flex';
}

function onWhoChange() {
  const who = document.getElementById('playWho').value;
  // 只 D1 时不需要轨迹，禁用轨迹下拉
  document.getElementById('playName').disabled = (who === 'd1');
  document.getElementById('d1ModeRow').style.display = (who === 'd1' || who === 'both') ? 'flex' : 'none';
  onD1ModeChange();
}

function onD1ModeChange() {
  const seqMode = document.getElementById('d1Mode').value === 'sequence';
  document.getElementById('d1SeqSelect').style.display = seqMode ? 'inline-block' : 'none';
}

function onMusicChange() {
  const music = document.getElementById('playMusic').value;
  const web = document.getElementById('webAudio').checked;
  const player = document.getElementById('player');
  player.style.display = web ? 'inline-block' : 'none';
  if (web && music) {
    const url = '/music/' + encodeURIComponent(music);
    if (player.getAttribute('src') !== url) { player.src = url; }
  } else {
    player.removeAttribute('src'); player.load();
  }
}

// 让浏览器 <audio> 开始播放并等到真正出声，返回是否成功
function startWebAudio() {
  return new Promise((resolve) => {
    const player = document.getElementById('player');
    if (!player.src) { resolve(false); return; }
    player.currentTime = 0;
    const onPlaying = () => { player.removeEventListener('playing', onPlaying); resolve(true); };
    player.addEventListener('playing', onPlaying);
    const p = player.play();
    if (p && p.catch) {
      p.catch(err => {
        player.removeEventListener('playing', onPlaying);
        alert('浏览器无法自动播放音频：' + err + '\n请手动点一下播放器的播放键，或取消“网页出声”。');
        resolve(false);
      });
    }
    setTimeout(() => resolve(true), 1500); // 兜底：极端情况下也别卡死
  });
}

// 在用户点击的同步上下文里“解锁”音频：静音播一下再暂停，规避浏览器自动播放限制，
// 这样延时之后即使在 await 里再 play() 也不会被拦截。返回是否解锁成功。
function unlockWebAudio() {
  return new Promise((resolve) => {
    const player = document.getElementById('player');
    if (!player.src) { resolve(false); return; }
    const p = player.play();
    if (p && p.then) {
      p.then(() => { player.pause(); player.currentTime = 0; resolve(true); })
       .catch(err => {
         alert('浏览器无法自动播放音频：' + err + '\n请手动点一下播放器的播放键，或取消“网页出声”。');
         resolve(false);
       });
    } else {
      player.pause(); player.currentTime = 0; resolve(true);
    }
  });
}

function sleep(ms) { return new Promise(r => setTimeout(r, ms)); }

async function recStart() {
  const mode = document.getElementById('recMode').value;
  const name = document.getElementById('recName').value.trim();
  if (!name) { alert('请填写轨迹名'); return; }
  const r = await api('/api/record/start', {
    mode, name, force: document.getElementById('recForce').checked,
    rate: parseInt(document.getElementById('recRate').value) || 30,
  });
  if (!r.ok) alert(r.msg);
}

async function kfCapture() { const r = await api('/api/record/keyframe/capture', {}); if(!r.ok) alert(r.msg); }
async function kfUndo()    { const r = await api('/api/record/keyframe/undo', {});    if(!r.ok) alert(r.msg); }

async function stopAll() {
  const player = document.getElementById('player');
  if (player) { player.pause(); }
  await api('/api/record/stop', {});
}

async function uploadMusic() {
  const f = document.getElementById('musicFile').files[0];
  if (!f) { alert('请先选择音乐文件'); return; }
  const fd = new FormData(); fd.append('file', f);
  document.getElementById('upMsg').textContent = '上传中...';
  const r = await fetch('/api/upload_music', { method:'POST', body: fd });
  const j = await r.json();
  document.getElementById('upMsg').textContent = j.msg || '';
  refreshLists();
}

async function playStart() {
  const dry = document.getElementById('dryRun').checked;
  const who = document.getElementById('playWho').value;
  const name = document.getElementById('playName').value;
  const music = document.getElementById('playMusic').value;
  if (!music) { alert('请选择音乐'); return; }
  if (who !== 'd1' && !name) { alert('请选择要播放的轨迹'); return; }
  if (who === 'd1' && dry) { alert('“只 D1”不支持预演，请取消勾选预演'); return; }
  const d1Mode = (who === 'd1' || who === 'both') ? document.getElementById('d1Mode').value : 'auto';
  const d1Sequence = document.getElementById('d1SeqSelect').value;
  if (d1Mode === 'sequence' && !d1Sequence) { alert('请选择 D1 自定义动作序列'); return; }
  if (!dry) {
    const subj = who === 'd1' ? 'D1 底盘' : (who === 'both' ? '机械臂和 D1' : '机械臂');
    if (!confirm('⚠️ 安全确认\n\n即将真实移动'+subj+'并按节拍播放。\n请确认周围留足空间、无人靠近！\n\n确认开始？')) return;
  }

  const web = document.getElementById('webAudio').checked;
  const startDelay = Math.max(-5, Math.min(15, parseFloat(document.getElementById('startDelay').value) || 0));
  let serverNoAudio = document.getElementById('noAudio').checked;
  // dry-run 只放音乐不动机械臂，无需就绪握手（服务器不会置位 play_ready）
  const handshake = web && !dry;

  // 网页出声：先在点击的同步上下文里“解锁”音频（否则之后在 await 里 play() 会被浏览器拦截），
  // 之后不立即出声——等服务器分析完节拍、把机械臂移动到起始姿态并置位“就绪”后再出声，保证同步。
  if (web) {
    onMusicChange();  // 确保 src 已就绪
    const ok = await unlockWebAudio();
    if (!ok) return;  // 浏览器没能出声就不启动机器人，避免不同步
    serverNoAudio = true;  // 浏览器出声时，服务器端强制静音
  }

  const r = await api('/api/play/start', {
    confirmed: true, who, name, music,
    beats_per_move: parseInt(document.getElementById('beatsPerMove').value) || 1,
    dance_speed: parseFloat(document.getElementById('danceSpeed').value) || 1.5,
    no_loop: document.getElementById('noLoop').checked,
    no_audio: serverNoAudio,
    dry_run: dry,
    start_delay: startDelay,
    web_audio: handshake,   // 服务器据此决定是否走“就绪握手”
    d1_mode: d1Mode,
    d1_sequence: d1Sequence,
  });
  if (!r.ok) {
    alert(r.msg);
    if (web) document.getElementById('player').pause();
    return;
  }

  if (!web) return;

  if (handshake) {
    // 等服务器把机械臂移动到起始姿态并置位“就绪”（分析节拍耗时多久都不影响）
    const ready = await waitPlayReady();
    if (!ready) {
      // 服务器还没就绪就已退出/停止：别出声了
      document.getElementById('player').pause();
      return;
    }
    // 音画微调：只推迟其中一方，才会产生相对偏移。
    //   正数 = 晚出声：先通知服务器起跳节拍时钟，等 startDelay 秒后再出声
    //   负数 = 早出声：先出声，等 |startDelay| 秒后再通知服务器起跳
    if (startDelay > 0) {
      await api('/api/play/go', {});                 // 机器人先起跳
      await sleep(startDelay * 1000);
      const played = await startWebAudio();
      if (!played) { await api('/api/play/stop', {}); return; }
    } else {
      const played = await startWebAudio();           // 先出声
      if (!played) { await api('/api/play/stop', {}); return; }
      if (startDelay < 0) await sleep(-startDelay * 1000);
      await api('/api/play/go', {});                 // 通知服务器起跳节拍时钟
    }
  } else {
    // dry-run 等无握手场景：直接出声（服务器同步放音/不放音由其自身逻辑处理）
    const played = await startWebAudio();
    if (!played) { await api('/api/play/stop', {}); }
  }
}

// 轮询等待服务器置位 play_ready（机械臂就位）。返回 true=就绪，false=已退出/超时。
async function waitPlayReady() {
  const deadline = 60000;   // 最多等 60s（含分析节拍 + 移动到起始姿态）
  const t0 = performance.now();
  while (performance.now() - t0 < deadline) {
    let s;
    try { s = await api('/api/status'); } catch(e) { await sleep(200); continue; }
    if (s.state !== 'playing') return false;  // 播放线程已结束（出错/停止）
    if (s.play_ready) return true;
    await sleep(150);
  }
  return false;
}

async function refreshLists() {
  const t = await api('/api/trajectories');
  const sel = document.getElementById('playName');
  const cur = sel.value;
  sel.innerHTML = '<option value="">（选择轨迹）</option>';
  (t.items||[]).forEach(it => {
    const o = document.createElement('option');
    o.value = it.name; o.textContent = `${it.name}  [${it.type}] ${it.info}`;
    sel.appendChild(o);
  });
  sel.value = cur;

  const m = await api('/api/music');
  const ms = document.getElementById('playMusic');
  const mc = ms.value;
  ms.innerHTML = '<option value="">（选择音乐）</option>';
  const listDiv = document.getElementById('musicList');
  let names = [];
  (m.items||[]).forEach(it => {
    const o = document.createElement('option');
    o.value = it.name; o.textContent = it.name;
    ms.appendChild(o);
    names.push(`${it.name} (${(it.size/1024/1024).toFixed(2)} MB)`);
  });
  ms.value = mc;
  listDiv.textContent = names.length ? names.join('　|　') : '（暂无音乐，请先上传）';
  onMusicChange();

  await refreshSequences();
}

// ---- D1 自定义动作序列编辑 ----
let seqActions = [
  '头右移','头左移','头下移','头上移','左歪头','右歪头',
  '平移-左','平移-右','平移-停','蹲下','起立',
];

function seqRowHtml(action, seconds) {
  const opts = seqActions.map(a =>
    `<option value="${a}"${a===action?' selected':''}>${a}</option>`).join('');
  return `<div class="row seq-step">
    <select class="seqAction">${opts}</select>
    <input type="number" class="seqSeconds" value="${seconds}" min="0.05" step="0.1" style="width:80px"> 秒
    <button class="btn-gray" onclick="seqMoveStep(this,-1)">↑</button>
    <button class="btn-gray" onclick="seqMoveStep(this,1)">↓</button>
    <button class="btn-red" onclick="seqRemoveStep(this)">✕</button>
  </div>`;
}

function seqAddStep() {
  document.getElementById('seqSteps').insertAdjacentHTML('beforeend', seqRowHtml(seqActions[0], 1.0));
  seqUpdateTotal();
}

function seqRemoveStep(btn) {
  btn.closest('.seq-step').remove();
  seqUpdateTotal();
}

function seqMoveStep(btn, dir) {
  const row = btn.closest('.seq-step');
  if (dir < 0 && row.previousElementSibling) {
    row.parentNode.insertBefore(row, row.previousElementSibling);
  } else if (dir > 0 && row.nextElementSibling) {
    row.parentNode.insertBefore(row.nextElementSibling, row);
  }
}

function seqUpdateTotal() {
  let total = 0;
  document.querySelectorAll('#seqSteps .seq-step').forEach(row => {
    total += parseFloat(row.querySelector('.seqSeconds').value) || 0;
  });
  document.getElementById('seqTotal').textContent = total.toFixed(1);
}

function seqReadSteps() {
  const steps = [];
  document.querySelectorAll('#seqSteps .seq-step').forEach(row => {
    steps.push({
      action: row.querySelector('.seqAction').value,
      seconds: parseFloat(row.querySelector('.seqSeconds').value) || 0,
    });
  });
  return steps;
}

function seqRenderSteps(steps) {
  const box = document.getElementById('seqSteps');
  box.innerHTML = '';
  (steps || []).forEach(s => box.insertAdjacentHTML('beforeend', seqRowHtml(s.action, s.seconds)));
  seqUpdateTotal();
}

async function refreshSequences() {
  const r = await api('/api/d1_sequences');
  if (r.actions && r.actions.length) seqActions = r.actions;
  const fillSelect = (sel, placeholder) => {
    const cur = sel.value;
    sel.innerHTML = `<option value="">${placeholder}</option>`;
    (r.items || []).forEach(it => {
      const o = document.createElement('option');
      o.value = it.name; o.textContent = `${it.name}（${it.n_steps}步 ${it.total_seconds}s）`;
      sel.appendChild(o);
    });
    sel.value = cur;
  };
  fillSelect(document.getElementById('d1SeqSelect'), '（选择序列）');
  fillSelect(document.getElementById('seqSelect'), '（选择序列）');
}

async function seqLoadSelected() {
  const name = document.getElementById('seqSelect').value;
  if (!name) { seqRenderSteps([]); document.getElementById('seqName').value = ''; return; }
  const r = await api('/api/d1_sequences/' + encodeURIComponent(name));
  if (r.error) { alert(r.error); return; }
  document.getElementById('seqName').value = r.name || name;
  seqRenderSteps(r.steps || []);
}

async function seqSave() {
  const name = document.getElementById('seqName').value.trim();
  if (!name) { alert('请填写序列名'); return; }
  const steps = seqReadSteps();
  if (!steps.length) { alert('请至少添加一步'); return; }
  const r = await api('/api/d1_sequences/save', {
    name, steps, force: document.getElementById('seqForce').checked,
  });
  alert(r.msg);
  if (r.ok) await refreshSequences();
}

async function seqDelete() {
  const name = document.getElementById('seqSelect').value;
  if (!name) { alert('请先在“加载已有”里选择要删除的序列'); return; }
  if (!confirm(`确认删除序列 ${name}？`)) return;
  const r = await api('/api/d1_sequences/delete', { name });
  alert(r.msg);
  if (r.ok) { seqRenderSteps([]); document.getElementById('seqName').value = ''; await refreshSequences(); }
}

document.getElementById('seqSteps').addEventListener('input', (e) => {
  if (e.target.classList.contains('seqSeconds')) seqUpdateTotal();
});
if (!document.querySelectorAll('#seqSteps .seq-step').length) seqAddStep();


let lastState = '';
async function poll() {
  try {
    const s = await api('/api/status');
    const pill = document.getElementById('statePill');
    pill.textContent = s.state;
    pill.className = 'pill ' + (s.state === 'idle' ? 'idle' : 'busy');
    document.getElementById('opName').textContent = s.op_name ? ('→ ' + s.op_name) : '';
    document.getElementById('kfCount').textContent = s.keyframes || 0;

    const recording = (s.state === 'recording' || s.state === 'keyframe');
    document.getElementById('btnRecStart').disabled = (s.state !== 'idle');
    document.getElementById('btnRecStop').disabled = !recording;
    document.getElementById('btnPlay').disabled = (s.state !== 'idle');
    document.getElementById('kfControls').style.display = (s.state === 'keyframe') ? 'flex' : 'none';

    const box = document.getElementById('logbox');
    const atBottom = box.scrollTop + box.clientHeight >= box.scrollHeight - 20;
    box.textContent = (s.log||[]).join('\n');
    if (atBottom) box.scrollTop = box.scrollHeight;

    if (s.state !== lastState) {
      // 播放结束（回到 idle）时自动停掉浏览器音频
      if (lastState === 'playing' && s.state === 'idle') {
        const player = document.getElementById('player');
        if (player) player.pause();
      }
      lastState = s.state;
    }
  } catch(e) {}
}

onModeChange();
onWhoChange();
refreshLists();
poll();
setInterval(poll, 1000);
</script>
</body>
</html>
"""


def main():
    global ARM_URL, ARM_PORT
    p = argparse.ArgumentParser(description='AIRBOT 机械臂网页控制台')
    p.add_argument('--host', default='0.0.0.0', help='监听地址（默认 0.0.0.0 所有网卡）')
    p.add_argument('--port', type=int, default=8082, help='网页端口（默认 8082）')
    p.add_argument('--arm-url', default='localhost', help='机械臂地址（默认 localhost）')
    p.add_argument('--arm-port', type=int, default=50051, help='机械臂端口（默认 50051）')
    args = p.parse_args()
    ARM_URL = args.arm_url
    ARM_PORT = args.arm_port

    os.makedirs(TRAJ_DIR, exist_ok=True)
    os.makedirs(SEQ_DIR, exist_ok=True)
    httpd = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f'AIRBOT 网页控制台已启动：http://{args.host}:{args.port}')
    print(f'（监听所有网卡时，请用机器真实 IP 访问，例如 http://<机器IP>:{args.port}）')
    print(f'轨迹目录: {TRAJ_DIR}')
    print(f'音乐目录: {MUSIC_DIR}')
    print(f'机械臂: {ARM_URL}:{ARM_PORT}')
    print('按 Ctrl+C 停止服务。')
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print('\n正在关闭...')
        CTRL.stop_event.set()
        httpd.shutdown()


if __name__ == '__main__':
    main()
