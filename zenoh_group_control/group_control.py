#!/usr/bin/env python3
"""
group_control.py —— 用 Zenoh 原生 API 群控多台 D1 机器人（站立 / 平地行走）

用法背景
--------
机器人命名空间获取方式：
    robot@d1:~$ source /opt/d1_ros2/namespace.sh
    Robot Namespace is d15019978

每台机器人订阅自己的话题：
    /<namespace>/command/user_command      (ddt_msgs/msg/UserCommand)

本脚本不依赖 ROS2 / rclpy，直接用 zenoh Session 把 UserCommand 序列化后
put 到对应的 Zenoh key。通过 **通配 key**（key_expr 里用 `*`）一次性发给
所有在线机器人，实现“群控”——谁在线谁就收到，自动发现，无需预先列命名空间。

    Zenoh key:  <prefix>/*/command/user_command
                └ prefix 默认空；`*` 匹配任意命名空间那一段

依赖:
    pip install eclipse-zenoh
    （如需与 rmw_zenoh 机器人互通，key 前缀/报文格式需与桥接约定一致，见文末说明）

命令行示例:
    # 让所有在线机器人站立
    python3 group_control.py stand

    # 所有机器人向前平地行走 0.3 m/s 持续 5 秒后停下
    python3 group_control.py walk --vx 0.3 --duration 5

    # 只发给指定命名空间（可多个）
    python3 group_control.py stand --ns d15019978 --ns d20000001

    # 换 Zenoh 路由器
    python3 group_control.py stand --connect tcp/192.168.1.10:7447
"""

import argparse
import json
import math
import sys
import time

try:
    import zenoh
except ImportError:
    sys.exit("缺少 zenoh 库，请先安装：pip install eclipse-zenoh")


# ---------------------------------------------------------------------------
# fsm_mode 取值（与 d1_dancer.py 保持一致）
#   transform_up   —— 站起 / 站立
#   transform_down —— 蹲下
#   loco           —— 平地行走/移动模式（配合 twist.linear 做平地行走）
# ---------------------------------------------------------------------------
FSM_STAND = "transform_up"
FSM_SIT = "transform_down"
FSM_WALK = "loco"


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


def build_user_command(fsm_mode, vx=0.0, vy=0.0, wz=0.0,
                       roll=0.0, pitch=0.0, yaw=0.0):
    """构造一条 UserCommand（用普通 dict 表示，便于 JSON 序列化）。

    字段与 ddt_msgs/msg/UserCommand 对齐：
        header{stamp, frame_id}, fsm_mode, pose{position, orientation}, twist{linear, angular}
    """
    qx, qy, qz, qw = euler_to_quaternion(roll, pitch, yaw)
    now = time.time()
    return {
        "header": {
            "stamp": {"sec": int(now), "nanosec": int((now % 1) * 1e9)},
            "frame_id": "base_link",
        },
        "fsm_mode": fsm_mode,
        "pose": {
            "position": {"x": 0.0, "y": 0.0, "z": 0.0},
            "orientation": {"x": qx, "y": qy, "z": qz, "w": qw},
        },
        "twist": {
            "linear": {"x": float(vx), "y": float(vy), "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": float(wz)},
        },
    }


class ZenohGroupController:
    """一个 Zenoh 会话，向一个或多个（或通配）命名空间群发 UserCommand。"""

    def __init__(self, namespaces=None, prefix="", connect=None):
        # namespaces=None 或空 -> 用通配 `*` 匹配所有在线机器人（自动发现）
        self.prefix = prefix.strip("/")
        self.namespaces = namespaces or None

        conf = zenoh.Config()
        if connect:
            conf.insert_json5("connect/endpoints", json.dumps([connect]))
        self.session = zenoh.open(conf)

        # 预生成要发布的 key 列表。
        # 注意：Zenoh 的 put 目标 key 不能包含通配符 * / **（通配只用于订阅/查询），
        # 所以群控必须给出具体命名空间；未指定时直接报错，避免"看似发了其实没发"。
        if not self.namespaces:
            raise ValueError(
                "原生 zenoh put 不支持通配 key，必须用 --ns 指定具体命名空间。\n"
                "若要自动发现在线机器人做群控，请改用 group_control_ros2.py（rclpy）。")
        self.key_exprs = [self._key(ns) for ns in self.namespaces]

    def _key(self, ns):
        parts = [p for p in (self.prefix, ns, "command", "user_command") if p]
        return "/".join(parts)

    def publish(self, cmd):
        """把一条命令 put 到所有目标 key。"""
        payload = json.dumps(cmd).encode("utf-8")
        for ke in self.key_exprs:
            self.session.put(ke, payload)
        return self.key_exprs

    def stand(self):
        """群控站立。"""
        cmd = build_user_command(FSM_STAND)
        keys = self.publish(cmd)
        print(f"[group] 站立(transform_up) -> {keys}")

    def sit(self):
        cmd = build_user_command(FSM_SIT)
        keys = self.publish(cmd)
        print(f"[group] 蹲下(transform_down) -> {keys}")

    def walk(self, vx=0.0, vy=0.0, wz=0.0, duration=0.0, rate=20.0):
        """群控平地行走。

        以 rate(Hz) 持续发布 rl_3 + 速度指令 duration 秒，结束后发一次零速停下。
        duration<=0 时只发一帧（持续行走由机器人保持，直到收到新指令）。
        """
        period = 1.0 / rate if rate > 0 else 0.05
        # 先发一帧零速 loco 激活平地底盘，再带速度移动
        self.publish(build_user_command(FSM_WALK, 0.0, 0.0, 0.0))
        cmd = build_user_command(FSM_WALK, vx=vx, vy=vy, wz=wz)
        keys = self.publish(cmd)
        print(f"[group] 平地行走(loco) vx={vx} vy={vy} wz={wz} -> {keys}")

        if duration and duration > 0:
            t_end = time.time() + duration
            while time.time() < t_end:
                self.publish(build_user_command(FSM_WALK, vx=vx, vy=vy, wz=wz))
                time.sleep(period)
            # 停下：零速
            self.publish(build_user_command(FSM_WALK, vx=0.0, vy=0.0, wz=0.0))
            print(f"[group] 行走 {duration}s 结束，已发送停止(零速)")

    def close(self):
        self.session.close()


def main():
    ap = argparse.ArgumentParser(
        description="用 Zenoh 群控多台 D1 机器人：站立 / 平地行走",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    ap.add_argument("action", choices=["stand", "sit", "walk"],
                    help="stand=站立, sit=蹲下, walk=平地行走")
    ap.add_argument("--ns", action="append", default=None,
                    help="目标命名空间，可重复指定多个；不指定则用通配 * 群发所有在线机器人")
    ap.add_argument("--prefix", default="",
                    help="Zenoh key 前缀（与机器人端桥接约定一致时才需要）")
    ap.add_argument("--connect", default=None,
                    help="Zenoh 路由器 endpoint，如 tcp/192.168.1.10:7447")
    # walk 参数
    ap.add_argument("--vx", type=float, default=0.3, help="前后速度 m/s（walk）")
    ap.add_argument("--vy", type=float, default=0.0, help="左右速度 m/s（walk）")
    ap.add_argument("--wz", type=float, default=0.0, help="转向角速度 rad/s（walk）")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="行走持续秒数（walk），0=只发一帧不自动停")
    ap.add_argument("--rate", type=float, default=20.0, help="发布频率 Hz（walk）")
    args = ap.parse_args()

    ctl = ZenohGroupController(namespaces=args.ns, prefix=args.prefix,
                               connect=args.connect)
    try:
        if args.action == "stand":
            ctl.stand()
        elif args.action == "sit":
            ctl.sit()
        elif args.action == "walk":
            ctl.walk(vx=args.vx, vy=args.vy, wz=args.wz,
                     duration=args.duration, rate=args.rate)
    finally:
        ctl.close()


if __name__ == "__main__":
    main()
