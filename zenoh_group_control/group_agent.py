#!/usr/bin/env python3
"""
group_agent.py —— 从机心跳代理（无网页，纯后台运行）

作用:
    从机（机器人）上运行它，定时广播一个心跳，让主机的群控网页(group_web.py)
    能显示每台机器人的“在线/离线、主机名、命名空间、最后心跳时间”。

    ⚠ 注意：即使不运行本代理，主机网页也能通过 ROS 图发现机器人（只要机器人
    在订阅 /<ns>/command/user_command）。本代理只是为了提供更准确的“在线状态”。

    本程序没有任何网页，只有一个后台心跳发布节点。

命名空间来源（按优先级）:
    --ns 参数  >  环境变量 ROBOT_NAMESPACE / NAMESPACE / ROS_NAMESPACE  >  主机名

依赖: ROS2 (rclpy) + std_msgs

用法（在每台从机上）:
    source /opt/d1_ros2/namespace.sh     # 设置命名空间环境变量
    python3 group_agent.py               # 自动读命名空间并广播心跳
    python3 group_agent.py --ns d15019978
"""

import argparse
import json
import os
import socket
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


HEARTBEAT_TOPIC = "/group_ctrl/heartbeat"


def detect_namespace(cli_ns):
    if cli_ns:
        return cli_ns.strip("/")
    for key in ("ROBOT_NS", "ROBOT_NAMESPACE", "NAMESPACE", "ROS_NAMESPACE"):
        val = os.environ.get(key)
        if val:
            return val.strip("/")
    return socket.gethostname()


class HeartbeatAgent(Node):
    def __init__(self, namespace, period=1.0):
        super().__init__("group_agent")
        self.ns = namespace
        self.host = socket.gethostname()
        self.pub = self.create_publisher(String, HEARTBEAT_TOPIC, 10)
        self.timer = self.create_timer(period, self._beat)
        self.get_logger().info(
            f"从机心跳代理启动: namespace={self.ns} host={self.host} "
            f"-> {HEARTBEAT_TOPIC} (每 {period}s)")

    def _beat(self):
        msg = String()
        msg.data = json.dumps({
            "namespace": self.ns,
            "host": self.host,
            "cmd_topic": f"/{self.ns}/command/user_command",
            "t": time.time(),
        })
        self.pub.publish(msg)


def main():
    ap = argparse.ArgumentParser(description="从机心跳代理（无网页）")
    ap.add_argument("--ns", default=None,
                    help="命名空间；默认读环境变量或主机名")
    ap.add_argument("--period", type=float, default=1.0, help="心跳周期(秒)")
    args = ap.parse_args()

    ns = detect_namespace(args.ns)
    rclpy.init()
    node = HeartbeatAgent(ns, period=args.period)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
