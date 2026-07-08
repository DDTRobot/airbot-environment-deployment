#!/usr/bin/env python3
"""
aruco_hand_eye_calib.py —— eye-in-hand 手眼标定（全自动）

原理：
  ArUco 码固定放桌上（放哪都行，不用量它的坐标）。
  机械臂带着相机从 HOME 附近的多个姿态去看同一个码，每个姿态记录：
    - get_end_pose()  -> 夹爪(末端)在基座系的位姿  (gripper2base)
    - ArUco solvePnP  -> 码在相机系的位姿          (target2cam)
  采 8~10 组后用 cv2.calibrateHandEye() 解出：
    - T_end_cam : 相机相对夹爪(末端)的固定变换
  最终保存到 hand_eye_result.npz，供抓取脚本使用。

安全：
  运动在 HOME 附近做 ±小角度关节微调，使用 SLOW 速度、PLANNING_POS 阻塞运动。
  运行前请确保机械臂周围无障碍。启动后有一次确认。

依赖：opencv (含 aruco)、numpy、rclpy、cv_bridge、airbot_py

用法：
  1. 打印 ArUco 码(DICT_4X4_50, ID=0)，量出黑块实际边长(米)
  2. 把码平放在桌面，确保 HOME 姿态下相机能看到它
  3. python3 aruco_hand_eye_calib.py --marker-length 0.048
"""

import argparse
import math
import time
import sys

import numpy as np
import cv2
import cv2.aruco as aruco

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge

from airbot_py.arm import AIRBOTPlay, RobotMode, SpeedProfile


# HOME 关节角（与 airbot_joy_D1.py 一致）
HOME_JOINT_POSITIONS = [
    0.0,
    -1.1840663267948965,
    1.1840663267948965,
    -math.pi / 2,
    math.pi / 2,
    0.0,
]

# 在 HOME 基础上叠加的关节偏移(rad)，用于产生多样的观测姿态。
# 主要动 base(关节1) 和腕部(关节4,5,6)，幅度小以保证码始终在视野内。
JOINT_OFFSETS = [
    [ 0.00,  0.00,  0.00,  0.00,  0.00,  0.00],  # HOME 本身
    [ 0.12,  0.00,  0.00,  0.00,  0.00,  0.00],
    [-0.12,  0.00,  0.00,  0.00,  0.00,  0.00],
    [ 0.00,  0.08, -0.08,  0.00,  0.00,  0.00],
    [ 0.00, -0.08,  0.08,  0.00,  0.00,  0.00],
    [ 0.00,  0.00,  0.00,  0.15,  0.00,  0.00],
    [ 0.00,  0.00,  0.00, -0.15,  0.00,  0.00],
    [ 0.00,  0.00,  0.00,  0.00,  0.15,  0.00],
    [ 0.00,  0.00,  0.00,  0.00, -0.15,  0.00],
    [ 0.10,  0.00,  0.00,  0.10,  0.12,  0.30],
    [-0.10,  0.05, -0.05, -0.10, -0.12, -0.30],
]


def quat_to_R(qx, qy, qz, qw):
    """四元数 -> 3x3 旋转矩阵。"""
    n = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    if n < 1e-9:
        return np.eye(3)
    qx, qy, qz, qw = qx/n, qy/n, qz/n, qw/n
    return np.array([
        [1-2*(qy*qy+qz*qz),   2*(qx*qy-qz*qw),   2*(qx*qz+qy*qw)],
        [2*(qx*qy+qz*qw),   1-2*(qx*qx+qz*qz),   2*(qy*qz-qx*qw)],
        [2*(qx*qz-qy*qw),     2*(qy*qz+qx*qw), 1-2*(qx*qx+qy*qy)],
    ])


class Calibrator(Node):
    def __init__(self, args):
        super().__init__('aruco_hand_eye_calib')
        self.bridge = CvBridge()
        self.marker_len = args.marker_length
        self.K = None          # 相机内参矩阵
        self.dist = None       # 畸变系数
        self.latest_color = None

        color_topic = '/camera/camera/color/image_raw'
        info_topic  = '/camera/camera/color/camera_info'
        self.create_subscription(CameraInfo, info_topic,
                                 self._info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, color_topic,
                                 self._color_cb, qos_profile_sensor_data)

        # ArUco 检测器（兼容新旧 OpenCV）
        self.adict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        try:
            self.aparams = aruco.DetectorParameters()
            self.detector = aruco.ArucoDetector(self.adict, self.aparams)
            self._new_api = True
        except AttributeError:
            self.aparams = aruco.DetectorParameters_create()
            self.detector = None
            self._new_api = False

        self.get_logger().info('标定节点已启动，等待相机内参与图像...')

    def _info_cb(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.dist = np.array(msg.d, dtype=np.float64)
            self.get_logger().info(f'已获取相机内参 fx={self.K[0,0]:.1f} fy={self.K[1,1]:.1f}')

    def _color_cb(self, msg):
        try:
            self.latest_color = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f'图像转换失败: {e}')

    def wait_ready(self, timeout=10.0):
        """等待内参和图像都就绪。"""
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.K is not None and self.latest_color is not None:
                return True
        return False

    def detect_marker_pose(self, n_avg=5):
        """
        多帧检测 ArUco，返回码在相机系的 (R_target2cam, t_target2cam)。
        取多帧平移平均以降噪；检测不到返回 None。
        """
        t_list = []
        rvec_last = None
        for _ in range(n_avg):
            rclpy.spin_once(self, timeout_sec=0.05)
            img = self.latest_color
            if img is None:
                continue
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            if self._new_api:
                corners, ids, _ = self.detector.detectMarkers(gray)
            else:
                corners, ids, _ = aruco.detectMarkers(gray, self.adict,
                                                      parameters=self.aparams)
            if ids is None or len(ids) == 0:
                time.sleep(0.03)
                continue
            # 用第一个检测到的码
            rvecs, tvecs, _ = aruco.estimatePoseSingleMarkers(
                corners, self.marker_len, self.K, self.dist)
            t_list.append(tvecs[0][0])
            rvec_last = rvecs[0][0]
            time.sleep(0.03)

        if not t_list or rvec_last is None:
            return None
        t = np.mean(np.array(t_list), axis=0).reshape(3, 1)
        R, _ = cv2.Rodrigues(rvec_last)
        return R, t


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--marker-length', type=float, required=True,
                   help='ArUco 黑块实际边长(米)，如打印后量得 48mm 则填 0.048')
    p.add_argument('--url', default='localhost')
    p.add_argument('--port', type=int, default=50000)
    p.add_argument('--out', default='hand_eye_result.npz')
    p.add_argument('--settle', type=float, default=1.0,
                   help='每次运动后等待稳定的秒数')
    args = p.parse_args()

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = Calibrator(args)

    if not node.wait_ready():
        node.get_logger().error('未能就绪：检查相机话题是否在发布')
        node.destroy_node(); rclpy.shutdown(); sys.exit(1)

    print('\n\x1b[1;33m即将自动移动机械臂做手眼标定。'
          '请确认周围无障碍！\x1b[0m')
    print(f'ArUco 边长 = {args.marker_length} m，采样姿态数 = {len(JOINT_OFFSETS)}')
    input('\x1b[1;35m按回车开始，或 Ctrl+C 取消...\x1b[0m')

    R_g2b_list, t_g2b_list = [], []   # gripper2base
    R_t2c_list, t_t2c_list = [], []   # target2cam

    try:
        with AIRBOTPlay(url=args.url, port=args.port) as robot:
            robot.set_speed_profile(SpeedProfile.SLOW)
            robot.switch_mode(RobotMode.PLANNING_POS)

            for i, off in enumerate(JOINT_OFFSETS):
                target = [HOME_JOINT_POSITIONS[j] + off[j] for j in range(6)]
                node.get_logger().info(f'[{i+1}/{len(JOINT_OFFSETS)}] 移动到采样姿态...')
                robot.move_to_joint_pos(target, blocking=True)
                time.sleep(args.settle)

                # 读末端(夹爪)在基座系的位姿
                pose = robot.get_end_pose()
                if pose is None:
                    node.get_logger().warn('  末端位姿读取失败，跳过')
                    continue
                (px, py, pz), (qx, qy, qz, qw) = pose[0], pose[1]
                R_g2b = quat_to_R(qx, qy, qz, qw)
                t_g2b = np.array([px, py, pz]).reshape(3, 1)

                # 检测码在相机系的位姿
                res = node.detect_marker_pose(n_avg=6)
                if res is None:
                    node.get_logger().warn('  未检测到 ArUco 码，跳过该姿态')
                    continue
                R_t2c, t_t2c = res

                R_g2b_list.append(R_g2b); t_g2b_list.append(t_g2b)
                R_t2c_list.append(R_t2c); t_t2c_list.append(t_t2c)
                node.get_logger().info(
                    f'  已记录 ({len(R_g2b_list)} 组)  码距相机 Z={t_t2c[2,0]:.3f}m')

            # 回到 HOME
            node.get_logger().info('采样完成，回到 HOME...')
            robot.move_to_joint_pos(HOME_JOINT_POSITIONS, blocking=True)

    except KeyboardInterrupt:
        print('\n用户取消')
        node.destroy_node(); rclpy.shutdown(); sys.exit(1)

    n = len(R_g2b_list)
    if n < 3:
        node.get_logger().error(f'有效样本太少({n}组)，无法标定。'
                                '请确认码在视野内、光照充足后重试。')
        node.destroy_node(); rclpy.shutdown(); sys.exit(1)

    # 手眼标定：eye-in-hand
    R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
        R_g2b_list, t_g2b_list, R_t2c_list, t_t2c_list,
        method=cv2.CALIB_HAND_EYE_TSAI)

    T_end_cam = np.eye(4)
    T_end_cam[:3, :3] = R_cam2gripper
    T_end_cam[:3, 3] = t_cam2gripper.reshape(3)

    print('\n' + '='*55)
    print(f'标定完成，使用 {n} 组样本')
    print('T_end_cam (相机 -> 末端/夹爪 的变换矩阵):')
    np.set_printoptions(precision=4, suppress=True)
    print(T_end_cam)
    print(f'\n相机相对夹爪的平移(米): '
          f'x={t_cam2gripper[0,0]:+.4f} '
          f'y={t_cam2gripper[1,0]:+.4f} '
          f'z={t_cam2gripper[2,0]:+.4f}')
    print('（你说相机≈夹爪位置，这里平移量应为几厘米级，可据此判断是否合理）')
    print('='*55)

    np.savez(args.out, T_end_cam=T_end_cam,
             R_cam2gripper=R_cam2gripper, t_cam2gripper=t_cam2gripper)
    print(f'已保存到 {args.out}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
