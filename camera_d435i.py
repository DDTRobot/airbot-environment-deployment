#!/usr/bin/env python3
"""
camera_d435i.py —— 视觉抓取第 1 步：瓶子检测 + 3D 定位（纯视觉，不动机械臂）
窗口一直显示实时画面，检测到瓶子时画框并叠加相机坐标 (X,Y,Z)。

运行（有显示器）：
  python3 camera_d435i.py
  # Wayland 下窗口不弹时： QT_QPA_PLATFORM=xcb python3 camera_d435i.py
调阈值：  python3 camera_d435i.py --conf 0.2
"""

import argparse
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import message_filters
import cv2

try:
    from ultralytics import YOLO
    HAS_YOLO = True
except ImportError:
    HAS_YOLO = False
    print("警告: 未安装 ultralytics, 请先 pip install ultralytics")

COCO_BOTTLE_CLASS_ID = 39


class CameraD435iNode(Node):
    def __init__(self, args):
        super().__init__('camera_d435i')
        self.bridge = CvBridge()
        self.show_gui = not args.no_gui
        self.conf_thres = args.conf
        self.should_quit = False
        self.fx = self.fy = self.cx = self.cy = None
        self.depth_scale = args.depth_scale
        self.latest_frame = None  # 最新一帧待显示的画面

        color_topic = '/camera/camera/color/image_raw'
        depth_topic = '/camera/camera/aligned_depth_to_color/image_raw'
        info_topic  = '/camera/camera/color/camera_info'

        self.create_subscription(CameraInfo, info_topic,
                                 self.camera_info_callback, qos_profile_sensor_data)

        self.color_sub = message_filters.Subscriber(
            self, Image, color_topic, qos_profile=qos_profile_sensor_data)
        self.depth_sub = message_filters.Subscriber(
            self, Image, depth_topic, qos_profile=qos_profile_sensor_data)
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub], queue_size=30, slop=0.2)
        self.ts.registerCallback(self.image_callback)

        self._got = False

        if HAS_YOLO:
            self.get_logger().info(f'加载 YOLO: {args.model} ...')
            self.model = YOLO(args.model)
            self.get_logger().info('YOLO 加载完成')
        else:
            self.model = None
        self.get_logger().info(f'节点已启动, 等待图像... (conf阈值={self.conf_thres})')

    def camera_info_callback(self, msg):
        if self.fx is None:
            self.fx, self.fy = msg.k[0], msg.k[4]
            self.cx, self.cy = msg.k[2], msg.k[5]
            self.get_logger().info(
                f'内参: fx={self.fx:.1f} fy={self.fy:.1f} cx={self.cx:.1f} cy={self.cy:.1f}')

    def get_depth_at(self, d, u, v, win=5):
        h, w = d.shape[:2]
        u, v = int(round(u)), int(round(v))
        x0, x1 = max(0, u-win), min(w, u+win+1)
        y0, y1 = max(0, v-win), min(h, v+win+1)
        patch = d[y0:y1, x0:x1].astype(np.float32)
        valid = patch[patch > 0]
        if valid.size == 0:
            return None
        return float(np.median(valid)) * self.depth_scale

    def deproject(self, u, v, z):
        return (u-self.cx)*z/self.fx, (v-self.cy)*z/self.fy, z

    def image_callback(self, cmsg, dmsg):
        if not self._got:
            self._got = True
            self.get_logger().info('已收到第一对图像, 开始检测...')
        if self.model is None or self.fx is None:
            return
        try:
            color = self.bridge.imgmsg_to_cv2(cmsg, 'bgr8')
            depth = self.bridge.imgmsg_to_cv2(dmsg, 'passthrough')
        except Exception as e:
            self.get_logger().error(f'转换失败: {e}')
            return

        results = self.model(color, classes=[COCO_BOTTLE_CLASS_ID],
                             conf=self.conf_thres, verbose=False)
        best = None
        for r in results:
            for box in r.boxes:
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                conf = float(box.conf[0])
                u, v = (x1+x2)/2, (y1+y2)/2
                area = (x2-x1)*(y2-y1)
                if best is None or area > best[0]:
                    best = (area, u, v, x1, y1, x2, y2, conf)

        # 画面左上角状态栏
        status = 'no bottle'
        status_col = (0, 0, 255)

        if best is not None:
            _, u, v, x1, y1, x2, y2, conf = best
            z = self.get_depth_at(depth, u, v)
            if z and z > 0:
                X, Y, Z = self.deproject(u, v, z)
                self.get_logger().info(
                    f'瓶子(conf={conf:.2f}) 像素=({u:.0f},{v:.0f}) '
                    f'相机坐标[m]: X={X:+.3f} Y={Y:+.3f} Z={Z:+.3f}',
                    throttle_duration_sec=0.3)
                col = (0, 255, 0)
                cv2.rectangle(color, (int(x1), int(y1)), (int(x2), int(y2)), col, 2)
                cv2.circle(color, (int(u), int(v)), 5, (0, 0, 255), -1)
                cv2.putText(color, f'bottle {conf:.2f}', (int(x1), int(y1)-8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
                cv2.putText(color, f'X={X:+.3f}m', (int(x1), int(y2)+22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
                cv2.putText(color, f'Y={Y:+.3f}m', (int(x1), int(y2)+46),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
                cv2.putText(color, f'Z={Z:+.3f}m', (int(x1), int(y2)+70),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
                status = f'bottle Z={Z:.2f}m'
                status_col = (0, 255, 0)
            else:
                col = (0, 165, 255)
                cv2.rectangle(color, (int(x1), int(y1)), (int(x2), int(y2)), col, 2)
                cv2.putText(color, f'bottle {conf:.2f} no-depth', (int(x1), int(y1)-8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
                status = 'bottle but no depth'
                status_col = (0, 165, 255)

        cv2.putText(color, status, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, status_col, 2)
        # 无论是否检测到瓶子，都更新画面（保证窗口一直刷新）
        self.latest_frame = color


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--model', default='yolov8n.pt')
    p.add_argument('--conf', type=float, default=0.25)
    p.add_argument('--depth-scale', type=float, default=0.001)
    p.add_argument('--no-gui', action='store_true')
    args = p.parse_args()
    if not HAS_YOLO:
        print("pip install ultralytics")
        sys.exit(1)

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = CameraD435iNode(args)
    if node.show_gui:
        cv2.namedWindow('D435i bottle detection', cv2.WINDOW_NORMAL)
    try:
        while rclpy.ok() and not node.should_quit:
            rclpy.spin_once(node, timeout_sec=0.01)
            # 在主线程里显示，保证窗口一直刷新（即使没检测到瓶子）
            if node.show_gui and node.latest_frame is not None:
                cv2.imshow('D435i bottle detection', node.latest_frame)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
    except KeyboardInterrupt:
        print('\n退出...')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
