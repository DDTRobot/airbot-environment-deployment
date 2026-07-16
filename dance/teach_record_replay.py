#!/usr/bin/env python3
"""
teach_record_replay.py —— AIRBOT 拖动示教 / 轨迹录制 / 重放

功能：
  record  拖动示教录制：进入重力补偿(GRAVITY_COMP)，你手动拖动机械臂，
          程序按固定频率记录每个时刻的 6 关节角 + 夹爪开口，存成 .json 轨迹。
  replay  重放：进入 SERVO_JOINT_POS，按录制时的时间戳复现整条轨迹。
  list    列出已录制的轨迹文件。

原理（基于 airbot_py SDK 已验证接口）：
  录制： robot.switch_mode(GRAVITY_COMP)     # 自由拖动
         robot.get_joint_pos() / get_eef_pos()  # 循环采样
  重放： robot.switch_mode(SERVO_JOINT_POS)
         robot.servo_joint_pos(...) / servo_eef_pos(...)  # 循环下发

用法：
  # 录制一条名为 pick 的轨迹，10Hz 采样
  python3 teach_record_replay.py record --name pick --rate 10

  # 重放
  python3 teach_record_replay.py replay --name pick

  # 重放 2 次、0.5 倍速（更慢更安全）
  python3 teach_record_replay.py replay --name pick --loops 2 --speed 0.5

  # 列出所有轨迹
  python3 teach_record_replay.py list

安全：
  - 重放前务必确认机械臂周围无障碍、无人。
  - 重放起始会先用 PLANNING_POS 缓慢移动到轨迹第一个点，避免突然跳变。
  - 首次重放建议用 --speed 0.5 慢放观察。
"""

import argparse
import json
import os
import sys
import time

from airbot_py.arm import AIRBOTPlay, RobotMode, SpeedProfile

TRAJ_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        'airbot_trajectories')


def traj_path(name):
    return os.path.join(TRAJ_DIR, f'{name}.json')


# ----------------------------------------------------------------------------- 录制
def do_record(args):
    os.makedirs(TRAJ_DIR, exist_ok=True)
    path = traj_path(args.name)
    if os.path.exists(path) and not args.force:
        print(f'轨迹 {path} 已存在，用 --force 覆盖，或换个 --name')
        sys.exit(1)

    dt = 1.0 / args.rate
    frames = []  # 每帧: {t, joints:[6], eef:[...]}

    with AIRBOTPlay(url=args.url, port=args.port) as robot:
        print('\n\x1b[1;33m即将进入重力补偿(拖动示教)模式。\x1b[0m')
        print('进入后机械臂可自由拖动，请托住机械臂以防下坠。')
        input('\x1b[1;35m按回车进入拖动模式...\x1b[0m')

        robot.switch_mode(RobotMode.GRAVITY_COMP)
        print('\n\x1b[1;32m已进入拖动模式。\x1b[0m')
        input('\x1b[1;35m把机械臂摆到起始位置后，按回车开始录制...\x1b[0m')

        print(f'\n开始录制（{args.rate} Hz）。按 Ctrl+C 结束录制。')
        t0 = time.time()
        try:
            while True:
                loop_start = time.time()
                joints = robot.get_joint_pos()
                eef = robot.get_eef_pos()  # 可能为 [] 或 None
                if joints is None:
                    time.sleep(dt)
                    continue
                frames.append({
                    't': round(time.time() - t0, 4),
                    'joints': list(joints),
                    'eef': list(eef) if eef else [],
                })
                # 实时反馈
                if len(frames) % args.rate == 0:
                    print(f'\r已录制 {len(frames)} 帧 '
                          f'({frames[-1]["t"]:.1f}s)', end='', flush=True)
                # 维持采样频率
                elapsed = time.time() - loop_start
                if elapsed < dt:
                    time.sleep(dt - elapsed)
        except KeyboardInterrupt:
            print('\n录制结束。')
        finally:
            # 退出重力补偿，回到安全的规划模式（保持当前位置）
            robot.switch_mode(RobotMode.PLANNING_POS)

    if not frames:
        print('未录制到任何数据，未保存。')
        sys.exit(1)

    meta = {
        'name': args.name,
        'rate': args.rate,
        'n_frames': len(frames),
        'duration': frames[-1]['t'],
        'has_eef': bool(frames[0]['eef']),
        'frames': frames,
    }
    with open(path, 'w') as f:
        json.dump(meta, f)
    print(f'已保存 {len(frames)} 帧到 {path}  (时长 {meta["duration"]:.1f}s)')


# ----------------------------------------------------------------------------- 关键帧录制（一拍一个定格姿态）
def do_keyframe(args):
    """
    关键帧录制：进入重力补偿，你把机械臂摆到一个姿态后按回车，记录当前这一个
    静止姿态作为"一拍的定格"。重复摆姿态+回车，攒出一串关键帧。
    播放时(dance_to_music.py) 每到一拍就从上一个姿态平滑运动到下一个姿态。

    存储格式与连续轨迹不同：
      {'name','type':'keyframe','n_keyframes','has_eef',
       'keyframes':[{'joints':[6],'eef':[...]}, ...]}
    """
    os.makedirs(TRAJ_DIR, exist_ok=True)
    path = traj_path(args.name)
    if os.path.exists(path) and not args.force:
        print(f'轨迹 {path} 已存在，用 --force 覆盖，或换个 --name')
        sys.exit(1)

    keyframes = []
    with AIRBOTPlay(url=args.url, port=args.port) as robot:
        print('\n\x1b[1;33m即将进入重力补偿(拖动示教)模式。\x1b[0m')
        print('进入后机械臂可自由拖动，请托住机械臂以防下坠。')
        input('\x1b[1;35m按回车进入拖动模式...\x1b[0m')

        robot.switch_mode(RobotMode.GRAVITY_COMP)
        print('\n\x1b[1;32m已进入拖动模式（关键帧录制）。\x1b[0m')
        print('把机械臂摆到一个姿态 -> 回车记录该姿态为"一拍"。')
        print('输入 u + 回车 撤销上一个关键帧；输入 q + 回车（或 Ctrl+C）结束。')

        try:
            while True:
                cmd = input(f'\x1b[1;35m[已记录 {len(keyframes)} 个] '
                            f'摆好姿态后回车记录(u=撤销, q=结束): \x1b[0m').strip().lower()
                if cmd == 'q':
                    break
                if cmd == 'u':
                    if keyframes:
                        keyframes.pop()
                        print(f'  已撤销，现有 {len(keyframes)} 个关键帧')
                    else:
                        print('  没有可撤销的关键帧')
                    continue
                joints = robot.get_joint_pos()
                eef = robot.get_eef_pos()
                if joints is None:
                    print('  读取关节失败，重试...')
                    continue
                keyframes.append({
                    'joints': list(joints),
                    'eef': list(eef) if eef else [],
                })
                print(f'  \x1b[1;32m✓ 记录关键帧 #{len(keyframes)-1}\x1b[0m '
                      f'joints={[round(j,3) for j in joints]}')
        except KeyboardInterrupt:
            print('\n结束录制。')
        finally:
            robot.switch_mode(RobotMode.PLANNING_POS)

    if len(keyframes) < 2:
        print(f'只记录到 {len(keyframes)} 个关键帧，至少需要 2 个才有意义，未保存。')
        sys.exit(1)

    meta = {
        'name': args.name,
        'type': 'keyframe',
        'n_keyframes': len(keyframes),
        'has_eef': bool(keyframes[0]['eef']),
        'keyframes': keyframes,
    }
    with open(path, 'w') as f:
        json.dump(meta, f)
    print(f'已保存 {len(keyframes)} 个关键帧到 {path}')


# ----------------------------------------------------------------------------- 重放
def do_replay(args):
    path = traj_path(args.name)
    if not os.path.exists(path):
        print(f'找不到轨迹 {path}，先用 record 录制或检查 --name')
        sys.exit(1)

    with open(path) as f:
        meta = json.load(f)

    # 关键帧轨迹：逐个平滑移动到每个定格姿态
    if meta.get('type') == 'keyframe':
        do_replay_keyframe(args, meta)
        return

    frames = meta['frames']
    if not frames:
        print('轨迹为空'); sys.exit(1)

    print(f'轨迹 {args.name}: {len(frames)} 帧, 时长 {meta["duration"]:.1f}s, '
          f'含夹爪={meta["has_eef"]}, 重放速度={args.speed}x, 循环={args.loops}')

    with AIRBOTPlay(url=args.url, port=args.port) as robot:
        print('\n\x1b[1;33m即将重放轨迹，请确认机械臂周围无障碍、无人！\x1b[0m')
        input('\x1b[1;35m按回车开始，或 Ctrl+C 取消...\x1b[0m')

        # 1) 先缓慢移动到轨迹第一个点（规划模式，避免突跳）
        print('移动到轨迹起点...')
        robot.set_speed_profile(SpeedProfile.SLOW)
        robot.switch_mode(RobotMode.PLANNING_POS)
        robot.move_to_joint_pos(frames[0]['joints'], blocking=True)
        if meta['has_eef']:
            robot.move_eef_pos(frames[0]['eef'], blocking=True)
        time.sleep(0.5)

        # 2) 进入伺服模式，按时间戳复现
        robot.switch_mode(RobotMode.SERVO_JOINT_POS)
        robot.set_speed_profile(SpeedProfile.FAST)  # 伺服跟随需要较快响应

        try:
            for loop in range(args.loops):
                if args.loops > 1:
                    print(f'\n--- 第 {loop+1}/{args.loops} 次 ---')
                t_start = time.time()
                for i, fr in enumerate(frames):
                    # 目标时刻（考虑重放速度）
                    target_t = fr['t'] / args.speed
                    now = time.time() - t_start
                    if target_t > now:
                        time.sleep(target_t - now)
                    robot.servo_joint_pos(fr['joints'])
                    if meta['has_eef'] and fr['eef']:
                        robot.servo_eef_pos(fr['eef'])
                    if i % meta['rate'] == 0:
                        print(f'\r重放 {i+1}/{len(frames)} '
                              f'({fr["t"]:.1f}s)', end='', flush=True)
                print()
                # 循环之间回到起点
                if args.loops > 1 and loop < args.loops - 1:
                    robot.servo_joint_pos(frames[0]['joints'])
                    time.sleep(1.0)
        except KeyboardInterrupt:
            print('\n重放中断。')
        finally:
            robot.switch_mode(RobotMode.PLANNING_POS)
            robot.set_speed_profile(SpeedProfile.DEFAULT)
    print('重放完成。')


# ----------------------------------------------------------------------------- 关键帧重放
def do_replay_keyframe(args, meta):
    keyframes = meta['keyframes']
    print(f'关键帧轨迹 {args.name}: {len(keyframes)} 个姿态, '
          f'含夹爪={meta["has_eef"]}, 每姿态停留={args.hold}s, 循环={args.loops}')

    with AIRBOTPlay(url=args.url, port=args.port) as robot:
        print('\n\x1b[1;33m即将逐个移动到每个关键帧姿态，请确认机械臂周围无障碍、无人！\x1b[0m')
        input('\x1b[1;35m按回车开始，或 Ctrl+C 取消...\x1b[0m')

        robot.set_speed_profile(SpeedProfile.SLOW if args.speed <= 0.5 else SpeedProfile.DEFAULT)
        robot.switch_mode(RobotMode.PLANNING_POS)
        try:
            for loop in range(args.loops):
                if args.loops > 1:
                    print(f'\n--- 第 {loop+1}/{args.loops} 次 ---')
                for i, kf in enumerate(keyframes):
                    print(f'\r移动到关键帧 {i+1}/{len(keyframes)}', end='', flush=True)
                    robot.move_to_joint_pos(kf['joints'], blocking=True)
                    if meta['has_eef'] and kf['eef']:
                        robot.move_eef_pos(kf['eef'], blocking=True)
                    time.sleep(args.hold)
                print()
        except KeyboardInterrupt:
            print('\n重放中断。')
        finally:
            robot.switch_mode(RobotMode.PLANNING_POS)
            robot.set_speed_profile(SpeedProfile.DEFAULT)
    print('重放完成。')
    if not os.path.isdir(TRAJ_DIR):
        print(f'尚无轨迹目录 {TRAJ_DIR}')
        return
    files = [f for f in os.listdir(TRAJ_DIR) if f.endswith('.json')]
    if not files:
        print(f'{TRAJ_DIR} 下没有轨迹')
        return
    print(f'{TRAJ_DIR} 下的轨迹：')
    for fn in sorted(files):
        try:
            with open(os.path.join(TRAJ_DIR, fn)) as f:
                m = json.load(f)
            if m.get('type') == 'keyframe':
                print(f'  {m["name"]:<16} {m["n_keyframes"]:>5}关键帧  '
                      f'[关键帧]  夹爪={"有" if m["has_eef"] else "无"}')
            else:
                print(f'  {m["name"]:<16} {m["n_frames"]:>5}帧  '
                      f'{m["duration"]:>6.1f}s  {m["rate"]}Hz  '
                      f'夹爪={"有" if m["has_eef"] else "无"}')
        except Exception:
            print(f'  {fn} (无法读取)')


def main():
    p = argparse.ArgumentParser(description='AIRBOT 拖动示教录制/重放')
    sub = p.add_subparsers(dest='cmd', required=True)

    common = argparse.ArgumentParser(add_help=False)
    common.add_argument('--url', default='localhost')
    common.add_argument('--port', type=int, default=50000)

    pr = sub.add_parser('record', parents=[common], help='拖动示教录制(连续轨迹)')
    pr.add_argument('--name', required=True, help='轨迹名')
    pr.add_argument('--rate', type=int, default=10, help='采样频率Hz(默认10)')
    pr.add_argument('--force', action='store_true', help='覆盖同名轨迹')

    kf = sub.add_parser('keyframe', parents=[common],
                        help='关键帧录制：一拍一个定格姿态(推荐用于跟音乐节拍)')
    kf.add_argument('--name', required=True, help='轨迹名')
    kf.add_argument('--force', action='store_true', help='覆盖同名轨迹')

    pl = sub.add_parser('replay', parents=[common], help='重放轨迹(连续/关键帧均可)')
    pl.add_argument('--name', required=True, help='轨迹名')
    pl.add_argument('--loops', type=int, default=1, help='重放次数')
    pl.add_argument('--speed', type=float, default=1.0,
                    help='重放速度倍率，<1 更慢更安全(默认1.0)')
    pl.add_argument('--hold', type=float, default=0.5,
                    help='关键帧轨迹每个姿态停留秒数(默认0.5，仅关键帧类型有效)')

    sub.add_parser('list', parents=[common], help='列出轨迹')

    args = p.parse_args()
    if args.cmd == 'record':
        do_record(args)
    elif args.cmd == 'keyframe':
        do_keyframe(args)
    elif args.cmd == 'replay':
        do_replay(args)
    elif args.cmd == 'list':
        do_list(args)


if __name__ == '__main__':
    main()
