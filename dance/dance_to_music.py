#!/usr/bin/env python3
"""
dance_to_music.py —— 从录制轨迹里自动切出"动作段"，按音乐节拍逐段触发播放

设计思路（完全不拉伸/压缩录制速度）：
  1. 分析已录制轨迹 (teach_record_replay.py record 得到的 xxx.json)：
     逐帧计算关节角速度，用阈值把轨迹自动切成交替的
       静止段(still) —— 你录制时暂停不动的部分，视为"节拍之间的等待"
       动作段(move)  —— 你录制时真正移动的部分，视为"一个节拍动作"
     即：长时间停在一个动作 = 没到节拍；机械臂动了 = 节拍触发的动作。
  2. 用 librosa 分析 MP3，得到节拍时间点序列。
  3. 播放时按音乐时钟等待节拍：
       - 节拍到达 且 上一个动作段已播完 -> 播放下一个动作段（原始录制速度，不缩放）
       - 节拍没到 -> 保持当前姿态原地悬停（不发新的伺服指令，机械臂会停在原地）
       - 若动作段还没播完但下一个节拍已到 -> 播完当前段再触发下一段（不打断、不加速）
  4. 动作段用完了，默认循环回到第一段（--no-loop 可关闭，播完就一直悬停）。

依赖：
  pip install librosa soundfile

用法：
  # 1. 纯预览：看轨迹被切成了几个动作段/静止段，和节拍数对不对得上（不连机械臂）
  python3 dance_to_music.py preview --music song.mp3 --name pick1

  # 2. 正式播放
  python3 dance_to_music.py play --music song.mp3 --name pick1

  # 每 N 个节拍才触发一次动作（歌曲节拍太密时）
  python3 dance_to_music.py play --music song.mp3 --name pick1 --beats-per-move 2

  # 调整"动/静"切分的灵敏度
  python3 dance_to_music.py preview --music song.mp3 --name pick1 --speed-thresh 0.08

  # 机械臂 + D1 一起随节拍跳（共享同一音乐时钟）
  python3 dance_to_music.py play --music song.mp3 --name dance1 --who both

  # 只让 D1 跟节拍跳（不连机械臂，无需 --name）
  python3 dance_to_music.py play --music song.mp3 --who d1
"""

import argparse
import json
import os
import sys
import time

import numpy as np

TRAJ_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        'airbot_trajectories')


def traj_path(name):
    return os.path.join(TRAJ_DIR, f'{name}.json')


def load_traj(name):
    path = traj_path(name)
    if not os.path.exists(path):
        print(f'找不到轨迹 {path}，先用 teach_record_replay.py record 录制')
        sys.exit(1)
    with open(path) as f:
        return json.load(f)


# ----------------------------------------------------------------------------- 节拍分析
def analyze_beats(music_path):
    try:
        import librosa
    except ImportError:
        print("请先安装: pip install librosa soundfile")
        sys.exit(1)
    print(f'分析音频: {music_path} ...')
    y, sr = librosa.load(music_path)
    tempo, beat_frames = librosa.beat.beat_track(y=y, sr=sr)
    beat_times = librosa.frames_to_time(beat_frames, sr=sr)
    duration = librosa.get_duration(y=y, sr=sr)
    tempo_val = float(tempo) if np.ndim(tempo) == 0 else float(tempo[0])
    print(f'BPM≈{tempo_val:.1f}  节拍数={len(beat_times)}  歌曲时长={duration:.1f}s')
    return beat_times, duration, tempo_val


# ----------------------------------------------------------------------------- 轨迹自动切段
def segment_trajectory(frames, speed_thresh=0.05,
                       min_move_duration=0.15, min_still_duration=0.15):
    """
    把录制轨迹按关节角速度切成交替的 move / still 段。

    frames: [{'t','joints','eef'}, ...]  原始录制帧(时间已是相对秒数)
    speed_thresh: 判定"在动"的角速度阈值(rad/s)，逐关节取最大值比较
    min_move_duration / min_still_duration: 太短的段会被合并，避免噪声抖动
                                            被误切成一堆碎段

    返回: segments = [{'type':'move'|'still', 'frames':[...] (相对时间从0开始),
                       'duration':float}, ...]
    """
    if len(frames) < 2:
        return []

    # 1) 逐帧判定 move/still
    is_move = [False] * len(frames)
    for i in range(1, len(frames)):
        dt = frames[i]['t'] - frames[i-1]['t']
        if dt <= 0:
            is_move[i] = is_move[i-1]
            continue
        dj = max(abs(a - b) for a, b in
                 zip(frames[i]['joints'], frames[i-1]['joints']))
        is_move[i] = (dj / dt) > speed_thresh
    is_move[0] = is_move[1] if len(is_move) > 1 else False

    # 2) 合并成连续段
    raw_segments = []
    seg_start = 0
    for i in range(1, len(frames) + 1):
        if i == len(frames) or is_move[i] != is_move[seg_start]:
            raw_segments.append((seg_start, i, is_move[seg_start]))
            seg_start = i

    # 3) 过滤太短的段：把太短的段并入相邻段（简单策略：并入前一段）
    merged = []
    for (s, e, mv) in raw_segments:
        dur = frames[e-1]['t'] - frames[s]['t']
        min_dur = min_move_duration if mv else min_still_duration
        if merged and dur < min_dur:
            # 并入上一段（沿用上一段的类型，避免产生极碎片段）
            ps, pe, pmv = merged[-1]
            merged[-1] = (ps, e, pmv)
        else:
            merged.append((s, e, mv))

    # 4) 生成输出结构，每段时间轴重置为从0开始（原速，不缩放）
    segments = []
    for (s, e, mv) in merged:
        seg_frames = frames[s:e]
        if not seg_frames:
            continue
        t0 = seg_frames[0]['t']
        rebased = [{'t': fr['t'] - t0, 'joints': fr['joints'], 'eef': fr['eef']}
                  for fr in seg_frames]
        segments.append({
            'type': 'move' if mv else 'still',
            'frames': rebased,
            'duration': rebased[-1]['t'] if rebased else 0.0,
        })
    return segments


def get_move_segments(segments):
    """只取动作段(move)，static 段仅用于分析展示，播放时靠悬停实现，不需要真的播放 still 段。"""
    return [s for s in segments if s['type'] == 'move' and s['duration'] > 0]


# ----------------------------------------------------------------------------- D1 联动
def _beat_period(beat_times):
    """由节拍时间点估计单拍时长(秒)。"""
    if beat_times is None or len(beat_times) < 2:
        return 0.5
    diffs = np.diff(np.asarray(beat_times, dtype=float))
    diffs = diffs[diffs > 0]
    return float(np.median(diffs)) if len(diffs) else 0.5


def make_d1_dancer(args, beat_times):
    """按 --who 决定是否创建 D1 舞者；返回 D1Dancer 实例或 None。"""
    if getattr(args, 'who', 'arm') not in ('d1', 'both'):
        return None
    try:
        from d1_dancer import D1Dancer
    except ImportError as e:
        print(f'\x1b[1;31m[D1] 无法导入 d1_dancer（需要 ROS2/rclpy/ddt_msgs）: {e}\x1b[0m')
        print('     将只运行机械臂部分。')
        return None
    bp = _beat_period(beat_times)
    return D1Dancer(
        namespace=args.d1_namespace, beat_period=bp, rate=args.d1_rate,
        loco_dur=args.d1_loco_dur, sway_dur=args.d1_sway_dur,
        dip_interval=args.d1_dip_interval, dip_count=args.d1_dip_count,
        loco_speed=args.d1_loco_speed, beat_times=beat_times)


def do_play_d1_only(args, beat_times, duration):
    """仅 D1 跟节拍跳舞，不连接机械臂。"""
    dancer = make_d1_dancer(args, beat_times)
    if dancer is None:
        print('D1 舞者不可用，退出。')
        return
    print('\n\x1b[1;33m即将让 D1 随节拍跳舞，请确认 D1 周围留足空间、无人靠近！\x1b[0m')
    input('\x1b[1;35m按回车开始，或 Ctrl+C 取消...\x1b[0m')
    player_proc = None if args.no_audio else _try_play_audio(args.music)
    try:
        t0 = time.time()
        dancer.start(t0=t0)
        while (time.time() - t0) < duration:
            time.sleep(0.1)
        print(f'\n[音乐结束 {duration:.1f}s] 停止。')
    except KeyboardInterrupt:
        print('\nD1 中断。')
    finally:
        dancer.stop()
        if player_proc is not None:
            player_proc.terminate()


# ----------------------------------------------------------------------------- preview
def do_preview(args):
    beat_times, duration, tempo = analyze_beats(args.music)

    # 仅 D1：没有轨迹可分析，打印编舞循环概览
    if getattr(args, 'who', 'arm') == 'd1' or not args.name:
        bp = _beat_period(beat_times)
        loco = getattr(args, 'd1_loco_dur', 16.0)
        sway = getattr(args, 'd1_sway_dur', 16.0)
        dip_iv = getattr(args, 'd1_dip_interval', 5.0)
        dip_n = getattr(args, 'd1_dip_count', 1)
        cycle = loco + sway + dip_iv * dip_n
        print(f'\n[D1 编舞预览] 单拍≈{bp:.2f}s')
        print(f'  阶段1 平移舞步 {loco:.0f}s -> 阶段2 机身摆动 {sway:.0f}s '
              f'-> 阶段3 蹲下 {dip_n}次/{dip_iv*dip_n:.0f}s，一轮 {cycle:.0f}s，循环')
        print(f'  歌曲 {duration:.0f}s 约可循环 {duration/cycle:.1f} 轮')
        print('（纯预览，不会连接机械臂或发布 D1 指令）')
        return

    meta = load_traj(args.name)

    # 关键帧轨迹：每拍一个定格姿态
    if meta.get('type') == 'keyframe':
        kfs = meta['keyframes']
        print(f'\n关键帧轨迹 "{args.name}"，共 {len(kfs)} 个定格姿态')
        n_triggers = len(beat_times) // max(1, args.beats_per_move)
        print(f'音乐节拍数={len(beat_times)}，每{args.beats_per_move}拍触发一次 '
             f'=> 约 {n_triggers} 次触发')
        if n_triggers > len(kfs):
            print(f'提示: 触发次数({n_triggers})多于姿态数({len(kfs)})，'
                 f'播放时会循环走这些姿态（可用 --no-loop 关闭）。')
        print('\n播放时：每到一拍，机械臂从当前姿态平滑运动到下一个关键帧姿态。')
        print('（纯预览，不会连接/移动机械臂）')
        return

    frames = meta['frames']

    segments = segment_trajectory(
        frames, args.speed_thresh, args.min_move_duration, args.min_still_duration)
    moves = get_move_segments(segments)

    print(f'\n轨迹 "{args.name}" 原时长 {meta["duration"]:.2f}s，共切出 {len(segments)} 段：')
    for i, s in enumerate(segments):
        tag = '动作' if s['type'] == 'move' else '静止'
        print(f'  [{i}] {tag}  时长={s["duration"]:.2f}s')

    print(f'\n有效动作段(move) 共 {len(moves)} 个')
    n_triggers = len(beat_times) // max(1, args.beats_per_move)
    print(f'音乐节拍数={len(beat_times)}，每{args.beats_per_move}拍触发一次 '
         f'=> 约 {n_triggers} 次触发')
    if len(moves) == 0:
        print('\n\x1b[1;31m警告: 没切出任何动作段！请调低 --speed-thresh 再试。\x1b[0m')
    elif n_triggers > len(moves) * 3:
        print(f'\n提示: 节拍触发次数({n_triggers})远多于动作段数({len(moves)})，'
             f'播放时会自动循环动作段（可用 --no-loop 关闭）。')
    print('\n（纯预览，不会连接/移动机械臂）')


# ----------------------------------------------------------------------------- play (dry-run: 不连机械臂)
def do_play_dry_run(args, moves, triggers):
    """
    仅打印节拍与动作段触发的时间线，配合音乐播放用耳朵/眼睛核对节奏，
    完全不导入/连接 airbot_py，对机械臂零风险。
    """
    print('\n\x1b[1;36m[DRY-RUN] 不会连接或移动机械臂，仅模拟节拍触发时间线。\x1b[0m')
    player_proc = None
    if not args.no_audio:
        player_proc = _try_play_audio(args.music)

    move_idx = 0
    try:
        t_audio_start = time.time()
        for beat_i, beat_t in enumerate(triggers):
            now = time.time() - t_audio_start
            if beat_t > now:
                time.sleep(beat_t - now)
            seg = moves[move_idx % len(moves)]
            print(f'[节拍 {beat_i+1}/{len(triggers)}  t={beat_t:6.2f}s] '
                 f'-> 动作段 #{move_idx % len(moves)}  (时长 {seg["duration"]:.2f}s)')
            # 模拟"播完这一段才算完成"，占用与真实播放同样的时长
            time.sleep(seg['duration'])
            move_idx += 1
            if move_idx >= len(moves):
                if args.no_loop:
                    print('[DRY-RUN] 动作段已播完一轮，之后只做悬停(不再打印新触发)。')
                    move_idx = len(moves) - 1
                else:
                    move_idx = 0
    except KeyboardInterrupt:
        print('\n[DRY-RUN] 中断。')
    finally:
        if player_proc is not None:
            player_proc.terminate()
    print('[DRY-RUN] 模拟结束。')


# ----------------------------------------------------------------------------- play
def do_play(args):
    beat_times, duration, tempo = analyze_beats(args.music)

    # 仅 D1：不加载轨迹、不连机械臂
    if getattr(args, 'who', 'arm') == 'd1':
        do_play_d1_only(args, beat_times, duration)
        return

    meta = load_traj(args.name)

    # 关键帧轨迹：每拍平滑运动到下一个定格姿态
    if meta.get('type') == 'keyframe':
        do_play_keyframe(args, meta, beat_times, duration)
        return

    frames = meta['frames']
    has_eef = meta['has_eef']

    segments = segment_trajectory(
        frames, args.speed_thresh, args.min_move_duration, args.min_still_duration)
    moves = get_move_segments(segments)
    if not moves:
        print('没有切出任何动作段，请调低 --speed-thresh 后重试（先用 preview 验证）')
        sys.exit(1)

    triggers = beat_times[::max(1, args.beats_per_move)]
    print(f'动作段数={len(moves)}  触发节拍数={len(triggers)}  '
         f'循环={"开" if not args.no_loop else "关"}')

    if args.dry_run:
        do_play_dry_run(args, moves, triggers)
        return

    from airbot_py.arm import AIRBOTPlay, RobotMode, SpeedProfile
    with AIRBOTPlay(url=args.url, port=args.port) as robot:
        print('\n\x1b[1;33m即将播放音乐并按节拍触发动作段，'
              '请确认机械臂周围留足空间、无人靠近！\x1b[0m')
        input('\x1b[1;35m按回车开始，或 Ctrl+C 取消...\x1b[0m')

        # 起始姿态：第一个动作段的第一帧
        print('移动到起始姿态...')
        robot.set_speed_profile(SpeedProfile.SLOW)
        robot.switch_mode(RobotMode.PLANNING_POS)
        robot.move_to_joint_pos(moves[0]['frames'][0]['joints'], blocking=True)
        if has_eef and moves[0]['frames'][0]['eef']:
            robot.move_eef_pos(moves[0]['frames'][0]['eef'], blocking=True)
        time.sleep(0.3)

        player_proc = None
        if not args.no_audio:
            player_proc = _try_play_audio(args.music)

        robot.switch_mode(RobotMode.SERVO_JOINT_POS)
        robot.set_speed_profile(SpeedProfile.FAST)

        move_idx = 0
        last_joints = moves[0]['frames'][0]['joints']
        last_eef = moves[0]['frames'][0]['eef']
        early = args.early_trigger_ms / 1000.0  # 提前触发秒数

        d1 = make_d1_dancer(args, beat_times)  # who==both 时非 None
        try:
            print('\n[等待 1 秒以同步播放器启动延迟...]')
            # time.sleep(1.5)
            t_audio_start = time.time()
            if d1 is not None:
                d1.start(t0=t_audio_start)

            beat_i = 0          # 当前节拍索引
            trigger_count = 0   # 已触发动作段计数
            while True:
                audio_now = time.time() - t_audio_start

                # 音乐放完 -> 停止
                if audio_now >= duration:
                    print(f'\n[音乐结束 {audio_now:.1f}s/{duration:.1f}s] 停止播放。')
                    break

                # 从当前节拍往后找到第一个还在未来的节拍（跳过播动作时流逝掉的节拍）
                while beat_i < len(triggers) and triggers[beat_i] - early <= audio_now:
                    beat_i += 1
                if beat_i >= len(triggers):
                    print(f'\n[节拍已全部用完] 停止播放。')
                    break

                beat_t = triggers[beat_i]
                trigger_t = beat_t - early
                # 下一拍间隔（用于动作加速使其在下一拍前播完）
                beats_interval = (triggers[beat_i + 1] - beat_t) if beat_i + 1 < len(triggers) else 0.58

                seg = moves[move_idx % len(moves)]
                seg_duration = seg['duration']
                available_time = beats_interval - early
                speed_scale = seg_duration / available_time if available_time > 0.1 else 1.0
                speed_scale = max(1.0, min(speed_scale, args.max_speed_scale))

                # --- 悬停等待到触发时刻 ---
                while True:
                    now = time.time() - t_audio_start
                    if now >= trigger_t:
                        break
                    time_to_trigger = trigger_t - now
                    robot.servo_joint_pos(last_joints)
                    if has_eef and last_eef:
                        robot.servo_eef_pos(last_eef)
                    print(f'  [悬停...  下一拍还剩 {time_to_trigger:.2f}s]', end='\r')
                    time.sleep(min(0.05, max(0.0, time_to_trigger)))

                # --- 触发：完整播放动作段（按 speed_scale 加速）---
                trigger_count += 1
                print(f'\n[节拍 {beat_i+1}/{len(triggers)}  t={beat_t:.1f}s  '
                     f'音乐{audio_now:.1f}s] 动作段 #{move_idx % len(moves)} '
                     f'(原{seg_duration:.2f}s→{seg_duration/speed_scale:.2f}s @{speed_scale:.2f}x)')
                seg_t0 = time.time()

                for frame_idx, fr in enumerate(seg['frames']):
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
                if move_idx >= len(moves) and args.no_loop:
                    print('\n动作段已全部播放完（--no-loop），停止。')
                    break
                move_idx = move_idx % len(moves)
                beat_i += 1  # 从下一个节拍继续找

        except KeyboardInterrupt:
            print('\n中断。')
        finally:
            if d1 is not None:
                d1.stop()
            robot.switch_mode(RobotMode.PLANNING_POS)
            robot.set_speed_profile(SpeedProfile.DEFAULT)
            if player_proc is not None:
                player_proc.terminate()
    print(f'播放完成。共触发 {trigger_count} 个动作段。')


# ----------------------------------------------------------------------------- play (关键帧)
def do_play_keyframe(args, meta, beat_times, duration):
    kfs = meta['keyframes']
    has_eef = meta['has_eef']
    triggers = beat_times[::max(1, args.beats_per_move)]
    print(f'关键帧数={len(kfs)}  触发节拍数={len(triggers)}  '
         f'循环={"开" if not args.no_loop else "关"}')

    if args.dry_run:
        print('\n\x1b[1;36m[DRY-RUN] 不连机械臂，仅模拟每拍切换姿态的时间线。\x1b[0m')
        player_proc = None if args.no_audio else _try_play_audio(args.music)
        try:
            t0 = time.time()
            for beat_i, beat_t in enumerate(triggers):
                now = time.time() - t0
                if beat_t > now:
                    time.sleep(beat_t - now)
                idx = beat_i % len(kfs)
                if args.no_loop and beat_i >= len(kfs):
                    break
                print(f'[节拍 {beat_i+1}/{len(triggers)}  t={beat_t:6.2f}s] -> 关键帧 #{idx}')
        except KeyboardInterrupt:
            print('\n[DRY-RUN] 中断。')
        finally:
            if player_proc is not None:
                player_proc.terminate()
        print('[DRY-RUN] 模拟结束。')
        return

    from airbot_py.arm import AIRBOTPlay, RobotMode, SpeedProfile
    with AIRBOTPlay(url=args.url, port=args.port) as robot:
        print('\n\x1b[1;33m即将按节拍逐个切换到关键帧姿态，'
              '请确认机械臂周围留足空间、无人靠近！\x1b[0m')
        input('\x1b[1;35m按回车开始，或 Ctrl+C 取消...\x1b[0m')

        print('移动到起始姿态...')
        robot.set_speed_profile(SpeedProfile.SLOW)
        robot.switch_mode(RobotMode.PLANNING_POS)
        robot.move_to_joint_pos(kfs[0]['joints'], blocking=True)
        if has_eef and kfs[0]['eef']:
            robot.move_eef_pos(kfs[0]['eef'], blocking=True)
        time.sleep(0.3)

        player_proc = None if args.no_audio else _try_play_audio(args.music)
        # 用伺服模式 + 关节插值：高频下发目标点，绝不会产生规划请求冲突
        robot.switch_mode(RobotMode.SERVO_JOINT_POS)
        robot.set_speed_profile(SpeedProfile.FAST)
        early = args.early_trigger_ms / 1000.0
        servo_dt = 1.0 / max(1.0, args.servo_rate)  # 插值下发周期

        cur_joints = list(kfs[0]['joints'])
        cur_eef = list(kfs[0]['eef']) if (has_eef and kfs[0]['eef']) else None

        d1 = make_d1_dancer(args, beat_times)  # who==both 时非 None
        trigger_count = 0
        try:
            t_audio_start = time.time()
            if d1 is not None:
                d1.start(t0=t_audio_start)
            for beat_i, beat_t in enumerate(triggers):
                trigger_t = beat_t - early
                if (time.time() - t_audio_start) >= duration:
                    print(f'\n[音乐结束] 停止。')
                    break

                idx = beat_i % len(kfs)
                if args.no_loop and beat_i >= len(kfs):
                    print('\n关键帧已走完一轮（--no-loop），停止。')
                    break
                kf = kfs[idx]
                tgt_joints = list(kf['joints'])
                tgt_eef = list(kf['eef']) if (has_eef and kf['eef']) else None

                seg_start = time.time() - t_audio_start
                full_time = max(servo_dt, trigger_t - seg_start)  # 本拍可用时间

                # 这段要转过的最大关节角度（rad）
                dj = max((abs(b - a) for a, b in zip(cur_joints, tgt_joints)),
                         default=0.0)

                if args.dance_speed > 0:
                    # --- 自动调速：以恒定角速度运动，远的姿态自动多花时间 ---
                    # 需要的时间 = 距离 / 目标角速度，并塞进本拍(最多占 max_ratio)
                    needed = dj / args.dance_speed
                    max_seg = full_time * min(1.0, max(0.05, args.move_ratio))
                    seg_time = max(servo_dt, min(needed, max_seg))
                    behind = ' \x1b[1;31m(距离大, 已用满本拍仍可能到不了位)\x1b[0m' \
                        if needed > max_seg + 1e-3 else ''
                else:
                    # --- 固定比例：用一拍的 move_ratio 比例时间走，剩余定住 ---
                    seg_time = max(servo_dt, full_time * min(1.0, max(0.05, args.move_ratio)))
                    behind = ''

                audio_now = time.time() - t_audio_start
                print(f'[节拍 {beat_i+1}/{len(triggers)}  t={beat_t:.1f}s  '
                     f'音乐{audio_now:.1f}s] -> 关键帧 #{idx} '
                     f'(Δ{dj:.2f}rad 走{seg_time:.2f}s 后定住){behind}')

                # 从 cur -> tgt 在 seg_time 内快速插值到位，然后保持定格直到本拍触发时刻
                start_j = cur_joints
                start_e = cur_eef
                while True:
                    now = time.time() - t_audio_start
                    frac = (now - seg_start) / seg_time
                    if frac > 1.0:
                        frac = 1.0
                    interp = [a + (b - a) * frac for a, b in zip(start_j, tgt_joints)]
                    robot.servo_joint_pos(interp)
                    if start_e is not None and tgt_eef is not None:
                        ie = [a + (b - a) * frac for a, b in zip(start_e, tgt_eef)]
                        robot.servo_eef_pos(ie)
                    # 到位且已过本拍触发时刻 -> 结束本拍，进入下一拍
                    if frac >= 1.0 and now >= trigger_t:
                        break
                    time.sleep(servo_dt)

                cur_joints = tgt_joints
                cur_eef = tgt_eef
                trigger_count += 1
        except KeyboardInterrupt:
            print('\n中断。')
        finally:
            if d1 is not None:
                d1.stop()
            robot.switch_mode(RobotMode.PLANNING_POS)
            robot.set_speed_profile(SpeedProfile.DEFAULT)
            if player_proc is not None:
                player_proc.terminate()
    print(f'播放完成。共切换 {trigger_count} 个关键帧姿态。')


def _try_play_audio(music_path):
    import subprocess, shutil
    tried = []
    for player in ('mpg123', 'ffplay', 'cvlc'):
        if shutil.which(player):
            try:
                a = [player, music_path]
                if player == 'ffplay':
                    a = [player, '-nodisp', '-autoexit', music_path]
                elif player == 'cvlc':
                    a = [player, '--play-and-exit', music_path]
                proc = subprocess.Popen(a, stdout=subprocess.DEVNULL,
                                        stderr=subprocess.DEVNULL)
                print(f'(使用 {player} 播放音频)')
                return proc
            except Exception as e:
                tried.append(f'{player}: {e}')
                continue
        else:
            tried.append(f'{player}: 未安装')
    print('(未找到可用的 MP3 播放器 mpg123/ffplay/cvlc，音乐不会自动播放)')
    print('  提示: aplay 不支持直接播放 mp3，需要装 mpg123: sudo apt install -y mpg123')
    for t in tried:
        print(f'  - {t}')
    return None


def main():
    p = argparse.ArgumentParser(description='从录制轨迹自动切段，按音乐节拍逐段触发播放')
    sub = p.add_subparsers(dest='cmd', required=True)

    common = argparse.ArgumentParser(add_help=False)
    common.add_argument('--music', required=True, help='mp3/wav 文件路径')
    common.add_argument('--name', default=None,
                        help='已录制的轨迹名（--who d1 时可省略）')
    common.add_argument('--speed-thresh', type=float, default=0.05,
                        help='动/静切分的角速度阈值 rad/s (默认0.05)')
    common.add_argument('--min-move-duration', type=float, default=0.15,
                        help='动作段最短时长(秒)，太短并入相邻段')
    common.add_argument('--min-still-duration', type=float, default=0.15,
                        help='静止段最短时长(秒)，太短并入相邻段')
    common.add_argument('--beats-per-move', type=int, default=1,
                        help='每几拍触发一次动作段(默认1，每拍都触发)')

    sub.add_parser('preview', parents=[common], help='仅分析切段与节拍匹配情况，不连机械臂')

    pl = sub.add_parser('play', parents=[common], help='连接机械臂按节拍播放')
    pl.add_argument('--url', default='localhost')
    pl.add_argument('--port', type=int, default=50051)
    pl.add_argument('--no-loop', action='store_true',
                    help='动作段播完后不循环，只保持悬停直到音乐结束')
    pl.add_argument('--no-audio', action='store_true', help='不自动播放音频')
    pl.add_argument('--dry-run', action='store_true',
                    help='仅模拟节拍触发时间线并播放音乐，不连接/移动机械臂')
    pl.add_argument('--early-trigger-ms', type=float, default=50.0,
                    help='提前多少毫秒触发动作（默认50ms，使动作在节拍声响时已开始）')
    pl.add_argument('--max-speed-scale', type=float, default=2.0,
                    help='动作最多加速到几倍速（默认2.0倍，防止过快）')
    pl.add_argument('--servo-rate', type=float, default=50.0,
                    help='关键帧插值的伺服下发频率Hz(默认50，越高越平滑)')
    pl.add_argument('--move-ratio', type=float, default=0.6,
                    help='关键帧模式：用一拍的多少比例时间走动作，剩余时间定住'
                         '(默认0.6，越小动作越快越有卡点感；1.0=铺满整拍最慢)。'
                         '当 --dance-speed>0 时，这里作为每拍运动时间的上限。')
    pl.add_argument('--dance-speed', type=float, default=1.5,
                    help='关键帧自动调速：目标关节角速度 rad/s。>0 时按姿态间距离'
                         '自动定速(远的多花时间、近的快走完)，0=关闭改用固定 --move-ratio')

    # --- 联动 D1：机械臂+D1 一起随节拍动 ---
    pl.add_argument('--who', choices=['arm', 'd1', 'both'], default='arm',
                    help='谁跳舞: arm=只机械臂(默认), d1=只D1, both=两者一起(共享节拍时钟)')
    pl.add_argument('--d1-namespace', default='d15019978', help='D1 的 ROS 命名空间')
    pl.add_argument('--d1-rate', type=float, default=20.0, help='D1 指令发布频率 Hz')
    pl.add_argument('--d1-loco-dur', type=float, default=16.0,
                    help='D1 编舞：平移舞步阶段时长(秒，一顿一顿左右移动)')
    pl.add_argument('--d1-sway-dur', type=float, default=16.0,
                    help='D1 编舞：机身摆动阶段时长(秒)')
    pl.add_argument('--d1-dip-interval', type=float, default=5.0,
                    help='D1 编舞：蹲下间隔(秒，默认5s一蹲)')
    pl.add_argument('--d1-dip-count', type=int, default=1,
                    help='D1 编舞：每轮蹲几次(默认2次，即蹲阶段共10s)')
    pl.add_argument('--d1-loco-speed', type=float, default=0.3,
                    help='D1 平移舞步速度 m/s')

    args = p.parse_args()
    if args.cmd == 'preview':
        do_preview(args)
    elif args.cmd == 'play':
        if args.who != 'd1' and not args.name:
            p.error('--name 是必填的（除非 --who d1 只让 D1 跳舞）')
        do_play(args)


if __name__ == '__main__':
    main()
