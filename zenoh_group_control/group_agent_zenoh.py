#!/usr/bin/env python3
"""
group_agent_zenoh.py —— 从机 zenoh 代理（无网页；不依赖主机与从机同一 ROS domain）

为什么需要它:
    各机器人 ROS_DOMAIN_ID 不同 -> ROS 图/DDS 互相隔离，主机查 ROS 图扫不到。
    改用 zenoh：zenoh 的发现(scouting/路由器)与 ROS_DOMAIN_ID 无关，能跨 domain/局域网。

它做两件事:
    1) 通过 zenoh 定时广播心跳 -> 主机网页据此发现本机、显示在线状态。
    2) 订阅 zenoh 上的群控命令 -> 收到后在【本机本地】用 rclpy 发布到
       /<ns>/command/user_command（本地 ROS domain 内，不跨网，正常工作）。

    主机侧完全不需要 ROS，只用 zenoh。ROS 只在每台机器人自己内部使用。

zenoh key 约定:
    心跳(本机发布):   group_ctrl/hb/<ns>
    命令(本机订阅):   group_ctrl/cmd/<ns>   和   group_ctrl/cmd/all（广播）

命名空间来源: --ns > 环境变量 ROBOT_NS(namespace.sh) > 本机ROS图反推 > 主机名

依赖: eclipse-zenoh + ROS2(rclpy) + ddt_msgs   （都在机器人本机上）

用法（每台从机）:
    source /opt/d1_ros2/namespace.sh
    python3 group_agent_zenoh.py
    python3 group_agent_zenoh.py --ns d15019978 --connect tcp/192.168.1.10:7447
"""

import argparse
import json
import math
import os
import socket
import threading
import time

try:
    import zenoh
except ImportError:
    raise SystemExit("缺少 zenoh：pip install eclipse-zenoh")

import rclpy
from rclpy.node import Node
from ddt_msgs.msg import UserCommand


FSM_STAND = "transform_up"
FSM_SIT = "transform_down"
FSM_WALK = "loco"
TOPIC_SUFFIX = "/command/user_command"


def detect_namespace(cli_ns):
    # 1) 命令行显式指定，最高优先
    if cli_ns:
        return cli_ns.strip("/")
    # 2) 环境变量（namespace.sh 设置的是 ROBOT_NS）
    for key in ("ROBOT_NS", "ROBOT_NAMESPACE", "NAMESPACE", "ROS_NAMESPACE",
                "ROS_DOMAIN_NAMESPACE", "D1_NAMESPACE"):
        val = os.environ.get(key)
        if val:
            return val.strip("/")
    # 3) 查本机 ROS 图：找 /<ns>/command/user_command 话题反推命名空间
    #    （机器人本机 domain 内一定能看到自己的这个话题，比主机名可靠）
    ns = _namespace_from_local_graph()
    if ns:
        return ns
    # 4) 兜底：主机名（会打警告，提示用 --ns 指定）
    return socket.gethostname()


def _namespace_from_local_graph(wait=2.0):
    """临时起一个 rclpy 节点，扫本机 ROS 图里 /<ns>/command/user_command，反推 ns。"""
    try:
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node("group_agent_ns_probe")
        deadline = time.time() + wait
        found = None
        while time.time() < deadline and found is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            for name, types in node.get_topic_names_and_types():
                if name.endswith(TOPIC_SUFFIX) and "ddt_msgs/msg/UserCommand" in types:
                    ns = name[: -len(TOPIC_SUFFIX)].strip("/")
                    if ns:
                        found = ns
                        break
        node.destroy_node()
        return found
    except Exception:
        return None


def euler_to_quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    w = cr * cp * cy + sr * sp * sy
    return x, y, z, w


def payload_bytes(sample):
    """兼容不同 zenoh-python 版本取 payload 的方式。"""
    p = sample.payload
    for attr in ("to_bytes", "get_payload"):
        if hasattr(p, attr):
            try:
                return getattr(p, attr)()
            except Exception:
                pass
    try:
        return bytes(p)
    except Exception:
        return str(p).encode("utf-8")


class LocalRobot(Node):
    """在本机本地把命令发到 /<ns>/command/user_command。"""

    def __init__(self, ns):
        super().__init__("group_agent_local")
        topic = f"/{ns}{TOPIC_SUFFIX}"
        self.pub = self.create_publisher(UserCommand, topic, 10)
        self.topic = topic
        self._drive_active = False   # 摇杆是否已激活底盘（避免每帧都发激活序列）
        self._last_drive = 0.0

    def _msg(self, fsm_mode, vx=0.0, vy=0.0, wz=0.0):
        m = UserCommand()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "base_link"
        m.fsm_mode = fsm_mode
        qx, qy, qz, qw = euler_to_quaternion(0.0, 0.0, 0.0)
        m.pose.orientation.x, m.pose.orientation.y = qx, qy
        m.pose.orientation.z, m.pose.orientation.w = qz, qw
        m.twist.linear.x = float(vx)
        m.twist.linear.y = float(vy)
        m.twist.angular.z = float(wz)
        return m

    def _repeat(self, msg, n, rate):
        period = 1.0 / rate if rate > 0 else 0.05
        for _ in range(max(1, n)):
            self.pub.publish(msg)
            if n > 1:
                time.sleep(period)

    def execute(self, cmd, log):
        action = cmd.get("action", "")
        vx = float(cmd.get("vx", 0.3)); vy = float(cmd.get("vy", 0.0))
        wz = float(cmd.get("wz", 0.0))
        distance = float(cmd.get("distance", 0.0))
        duration = float(cmd.get("duration", 0.0))
        rate = float(cmd.get("rate", 20.0))

        if action == "stand":
            self._drive_active = False
            self._repeat(self._msg(FSM_STAND), 10, rate); log("站立(transform_up)")
        elif action == "sit":
            self._drive_active = False
            self._repeat(self._msg(FSM_SIT), 10, rate); log("蹲下(transform_down)")
        elif action == "stop":
            self._drive_active = False
            self._repeat(self._msg(FSM_WALK, 0, 0, 0), 10, rate); log("停止(零速)")
        elif action == "drive":
            # 虚拟摇杆：网页按住时每隔约 200ms 发一帧速度，松手发 stop。
            # 第一帧先补几帧零速 loco 激活底盘，之后只发当前速度（保持低延迟）。
            if not self._drive_active:
                self._repeat(self._msg(FSM_WALK, 0, 0, 0), 3, rate)
                self._drive_active = True
                log("摇杆激活(loco)")
            self._repeat(self._msg(FSM_WALK, vx, vy, wz), 2, rate)
        elif action == "walk":
            self._repeat(self._msg(FSM_WALK, 0, 0, 0), 5, rate)  # 激活底盘
            # 距离支持正负（负=后退/反向）：用 |距离|/速度 折算时长，方向由 vx/vy 符号决定
            if abs(distance) > 0 and duration <= 0:
                speed = math.hypot(vx, vy)
                if speed > 1e-6:
                    duration = abs(distance) / speed
            if duration > 0:
                n = max(1, int(duration * rate))
                self._repeat(self._msg(FSM_WALK, vx, vy, wz), n, rate)
                self._repeat(self._msg(FSM_WALK, 0, 0, 0), 5, rate)
                log(f"平地行走 {duration:.1f}s 后停止")
            else:
                self._repeat(self._msg(FSM_WALK, 0, 0, 0), 10, rate)
                log("切平地模式(loco)原地待命")
        else:
            log(f"未知动作: {action}")


def main():
    ap = argparse.ArgumentParser(description="从机 zenoh 代理（无网页）")
    ap.add_argument("--ns", default=None, help="命名空间；默认读环境变量/主机名")
    ap.add_argument("--connect", default=os.environ.get("ZENOH_CONNECT"),
                    help="连接到 zenoh 会合点，如 tcp/192.168.1.10:7447（默认读环境变量 ZENOH_CONNECT）")
    ap.add_argument("--period", type=float, default=1.0, help="心跳周期(秒)")
    args = ap.parse_args()

    ns = detect_namespace(args.ns)
    host = socket.gethostname()

    if not rclpy.ok():
        rclpy.init()
    robot = LocalRobot(ns)

    conf = zenoh.Config()
    if args.connect:
        conf.insert_json5("connect/endpoints", json.dumps([args.connect]))
    session = zenoh.open(conf)

    def log(msg):
        print(f"[{ns}] {msg}")

    # 命令执行放到独立线程，避免阻塞 zenoh 回调
    def on_cmd(sample):
        try:
            cmd = json.loads(payload_bytes(sample).decode("utf-8"))
        except Exception as e:
            log(f"命令解析失败: {e}"); return
        threading.Thread(target=robot.execute, args=(cmd, log), daemon=True).start()

    sub1 = session.declare_subscriber(f"group_ctrl/cmd/{ns}", on_cmd)
    sub2 = session.declare_subscriber("group_ctrl/cmd/all", on_cmd)

    log(f"zenoh 代理启动 host={host}  订阅 group_ctrl/cmd/{ns} 和 /all  "
        f"本地话题 {robot.topic}")

    try:
        while True:
            beat = json.dumps({"namespace": ns, "host": host, "t": time.time(),
                               "cmd_topic": robot.topic})
            session.put(f"group_ctrl/hb/{ns}", beat.encode("utf-8"))
            time.sleep(args.period)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            sub1.undeclare(); sub2.undeclare()
        except Exception:
            pass
        session.close()
        robot.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
