#!/usr/bin/env python3
"""
group_control_ros2.py —— 用 rclpy(底层走 rmw_zenoh) 群控多台 D1 机器人（站立 / 平地行走）

为什么不用原生 zenoh.put:
    机器人是 ROS2 节点，话题 /<ns>/command/user_command 类型 ddt_msgs/UserCommand。
    在 rmw_zenoh 下 rclpy 的传输本来就走 Zenoh；直接用 zenoh.put 需要匹配
    rmw_zenoh 的 key 规则 + CDR 编码，且 put 不支持通配 *，很难对上。
    用 rclpy 发布最稳，"群控/自动发现"用 ROS 图列出所有 /*/command/user_command 话题实现。

依赖: ROS2 (rclpy) + ddt_msgs   （与 dance/d1_dancer.py 相同环境）

用法:
    # 自动发现所有在线机器人并让它们站立
    python3 group_control_ros2.py stand

    # 所有机器人向前平地行走 0.3 m/s 持续 5 秒后停下
    python3 group_control_ros2.py walk --vx 0.3 --duration 5

    # 只发给指定命名空间（可多个）
    python3 group_control_ros2.py stand --ns d15019978 --ns d20000001

    # 蹲下
    python3 group_control_ros2.py sit
"""

import argparse
import math
import time

import rclpy
from rclpy.node import Node
from ddt_msgs.msg import UserCommand


FSM_STAND = "transform_up"
FSM_SIT = "transform_down"
FSM_WALK = "loco"   # 平地行走/移动模式（带 twist.linear 速度）

TOPIC_SUFFIX = "/command/user_command"


def euler_to_quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    w = cr * cp * cy + sr * sp * sy
    return x, y, z, w


class GroupController(Node):
    def __init__(self, namespaces=None, discover_wait=1.5):
        super().__init__("zenoh_group_controller")
        self.pubs = {}

        if namespaces:
            topics = [f"/{ns.strip('/')}{TOPIC_SUFFIX}" for ns in namespaces]
        else:
            # 自动发现：等 ROS 图稳定后，列出所有 */command/user_command 话题
            self.get_logger().info("正在发现在线机器人...")
            deadline = time.time() + discover_wait
            found = set()
            while time.time() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)
                for name, types in self.get_topic_names_and_types():
                    if name.endswith(TOPIC_SUFFIX) and "ddt_msgs/msg/UserCommand" in types:
                        found.add(name)
            topics = sorted(found)
            if not topics:
                self.get_logger().warn(
                    "未发现任何 %s 话题；可用 --ns 手动指定命名空间" % TOPIC_SUFFIX)

        for t in topics:
            self.pubs[t] = self.create_publisher(UserCommand, t, 10)
        self.get_logger().info("目标话题: %s" % list(self.pubs.keys()))

    def _base_msg(self, fsm_mode, vx=0.0, vy=0.0, wz=0.0,
                  roll=0.0, pitch=0.0, yaw=0.0):
        qx, qy, qz, qw = euler_to_quaternion(roll, pitch, yaw)
        msg = UserCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.fsm_mode = fsm_mode
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.angular.z = float(wz)
        return msg

    def publish(self, msg, repeat=1, rate=20.0):
        """给所有目标话题发布 repeat 次。"""
        period = 1.0 / rate if rate > 0 else 0.05
        for _ in range(max(1, repeat)):
            for pub in self.pubs.values():
                pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.0)
            if repeat > 1:
                time.sleep(period)

    def stand(self):
        # 站立类指令多发几帧确保收到
        self.publish(self._base_msg(FSM_STAND), repeat=10)
        self.get_logger().info("已群发 站立(transform_up)")

    def sit(self):
        self.publish(self._base_msg(FSM_SIT), repeat=10)
        self.get_logger().info("已群发 蹲下(transform_down)")

    def walk(self, vx=0.0, vy=0.0, wz=0.0, duration=0.0, distance=0.0, rate=20.0):
        # 给了距离但没给时长：按 时长 = 距离 / 速度 折算（开环估算，无里程计反馈）
        if distance and distance > 0 and (not duration or duration <= 0):
            speed = math.hypot(vx, vy)
            if speed <= 1e-6:
                self.get_logger().warn("指定了 --distance 但速度为 0，无法折算时长")
            else:
                duration = distance / speed
                self.get_logger().info(
                    "距离 %.2fm / 速度 %.2fm/s -> 行走 %.1fs" % (distance, speed, duration))
        self.get_logger().info(
            "群发 平地行走(loco) vx=%s vy=%s wz=%s" % (vx, vy, wz))
        # 先发几帧零速 loco 激活平地底盘（对齐 d1_dancer：起立后需先激活再移动）
        self.publish(self._base_msg(FSM_WALK, 0.0, 0.0, 0.0), repeat=5, rate=rate)
        if duration and duration > 0:
            n = max(1, int(duration * rate))
            self.publish(self._base_msg(FSM_WALK, vx=vx, vy=vy, wz=wz),
                         repeat=n, rate=rate)
            self.publish(self._base_msg(FSM_WALK, 0.0, 0.0, 0.0), repeat=5, rate=rate)
            self.get_logger().info("行走结束，已发送停止(零速)")
        else:
            # 不给时长/距离：只切到 loco 模式、原地不动（零速），不移动任何距离
            self.publish(self._base_msg(FSM_WALK, 0.0, 0.0, 0.0), repeat=10)
            self.get_logger().info("已切到平地模式(loco)，原地待命，未移动")


def main():
    ap = argparse.ArgumentParser(
        description="用 rclpy(rmw_zenoh) 群控 D1 机器人：站立/平地行走",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("action", choices=["stand", "sit", "walk"])
    ap.add_argument("--ns", action="append", default=None,
                    help="目标命名空间，可重复；不指定则自动发现所有在线机器人")
    ap.add_argument("--vx", type=float, default=0.3)
    ap.add_argument("--vy", type=float, default=0.0)
    ap.add_argument("--wz", type=float, default=0.0)
    ap.add_argument("--duration", type=float, default=0.0,
                    help="行走持续秒数；不给则用 --distance 折算，两者都不给只发几帧不移动")
    ap.add_argument("--distance", type=float, default=0.0,
                    help="行走距离(米)，按 时长=距离/速度 折算持续时间(开环估算)")
    ap.add_argument("--rate", type=float, default=20.0)
    args = ap.parse_args()

    rclpy.init()
    ctl = GroupController(namespaces=args.ns)
    try:
        if args.action == "stand":
            ctl.stand()
        elif args.action == "sit":
            ctl.sit()
        elif args.action == "walk":
            ctl.walk(vx=args.vx, vy=args.vy, wz=args.wz,
                     duration=args.duration, distance=args.distance, rate=args.rate)
    finally:
        ctl.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
