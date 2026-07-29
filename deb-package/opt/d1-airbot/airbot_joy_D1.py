      
#!/usr/bin/env python3
"""
机械臂摇杆控制节点 - 订阅sensor_msgs/msg/Joy话题控制机械臂
支持8轴Joy消息：前4轴为摇杆通道(-1到1)，后4轴为按钮通道(0或1)
可以直接运行：python3 joy_arm_control.py
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from rcl_interfaces.srv import GetParameters
import math
import time
import argparse
import sys
import os

try:
    from airbot_py.arm import AIRBOTPlay, RobotMode, SpeedProfile
    HAS_AIRBOT_SDK = True
except ImportError:
    HAS_AIRBOT_SDK = False
    print("警告: 未找到airbot_py SDK，将运行在模拟模式")

class JoyArmControlNode(Node):
    """
    机械臂摇杆控制节点 - 订阅Joy消息控制机械臂
    """

    def __init__(self,robot,namespace="tita3037207",port=50000,force_sdk=False):
        super().__init__('joy_arm_control')

        # 摇杆映射配置 - 8轴Joy消息
        # 前4轴(0-3): 摇杆通道，值范围-1到1
        # 后4轴(4-7): 按钮通道，值通常为0或1
        self.namespace = namespace
        # 轴映射配置
        self.AXIS_LINEAR_X = 1    # 前后平移 (默认:轴1)
        self.AXIS_LINEAR_Y = 0    # 左右平移 (默认:轴0)
        self.AXIS_LINEAR_Z = 2    # 升降平移 (默认:轴2)
        self.AXIS_ANGULAR_X = 3   # 绕X轴旋转 (默认:轴3)

        # 按钮映射
        self.BUTTON_GRIPPER = 6   # 夹爪控制按钮 (默认:轴4)
        self.BUTTON_MODE_SWITCH = 4 # 模式切换按钮 (默认:轴5)
        self.BUTTON_JOINT_SWITCH = 5  # 关节分组切换按钮 (默认:轴6)
        self.BUTTON_SPEED_SWITCH = 7  # 速度切换按钮 (默认:轴7)

        # 控制参数
        self.MAX_LINEAR_SPEED = 10.0/2   # 最大线速度 (mm/s)
        self.MAX_ANGULAR_SPEED = 10.0  # 最大角速度 (rad/s)
        self.MAX_JOINT_SPEED = 2    # 最大关节速度 (rad/s)

        self.DEADZONE = 0.1           # 摇杆死区
        self.BUTTON_THRESHOLD = 0.5   # 按钮触发阈值

        # 长按检测参数
        self.GRIPPER_LONG_PRESS_DURATION = 2.0  # 长按持续时间（秒）
        self.gripper_press_start_time = None  # 夹爪按键按下开始时间
        self.gripper_long_press_triggered = False  # 长按是否已触发

        # 规划位置（home位置）的关节角度
        self.HOME_JOINT_POSITIONS = [
            0.0,  # 关节1
            -1.1840663267948965,  # 关节2
            1.1840663267948965,   # 关节3
            -90 / 360.0 * 2 * math.pi,  # 关节4
            90 / 360.0 * 2 * math.pi,   # 关节5
            0.0   # 关节6
        ]

        # 机械臂连接参数
        self.ROBOT_URL = "localhost"
        self.ROBOT_PORT = port
        joy_topic = self.build_topic_name('joy')

        # 创建Joy消息订阅器
        self.joy_subscription = self.create_subscription(
            Joy,
            joy_topic,
            self.joy_callback,
            10
        )

        # 控制状态变量
        self.gripper_open = False
        self.last_button_state = False
        self.last_mode_button_state = False
        self.control_mode = 1  # 1: 笛卡尔空间控制, 0: 关节空间控制

        # use_sdk参数相关变量
        self.use_sdk = False  # 存储从其他节点获取的use_sdk参数值
            # 添加force_sdk参数处理[6](@ref)
        self.force_sdk = force_sdk
        self.param_update_interval = 1.0  # 参数更新间隔（秒）
        self.param_client = None  # 参数客户端
        self.param_timer = None  # 参数获取定时器

        if self.force_sdk:
            self.use_sdk = True
            self.get_logger().info('强制SDK模式已启用，将始终使用真实机械臂控制')
        else:
            # 初始化参数客户端
            self.init_parameter_client()

        # 关节分组状态 (-1: 关节1-2, 0: 关节3-4, 1: 关节5-6)
        self.joint_group = -1

        # 速度档位状态和映射
        self.speed_profile = SpeedProfile.SLOW  # 默认速度档位
        self.last_speed_switch_value = 0.0  # 记录上一次的速度切换按钮值
        self.speed_profile_mapping = {
            -1: SpeedProfile.FAST,    # -1 对应慢速
            0: SpeedProfile.DEFAULT,  # 0 对应默认速度
            1: SpeedProfile.SLOW     # 1 对应快速
        }
        self.speed_profile_names = {
            -1: "慢速模式(FAST)",
            0: "默认速度(DEFAULT)",
            1: "快速模式(SLOW)"
        }

        # 初始化机械臂连接
        self.robot = robot
        self.init_robot()

        self.get_logger().info('机械臂Joy控制节点已启动，等待Joy消息...')
        self.get_logger().info('前4轴为摇杆通道(-1到1)，后4轴为按钮通道(0或1)')
        self.get_logger().info('控制模式: 模式1-笛卡尔空间控制, 模式0-关节空间控制')
        self.get_logger().info('关节分组: -1=关节1-2, 0=关节3-4, 1=关节5-6')
        self.get_logger().info('速度切换: -1=SLOW, 0=DEFAULT, 1=FAST')
        self.get_logger().info('夹爪控制: 短按切换开关, 长按2秒回到规划位置')

    def build_topic_name(self, topic_name):
        """构建完整的话题名称"""
        if not self.namespace or self.namespace == '/':
            return topic_name  # 相对名称
        else:
            # 确保格式正确
            ns = self.namespace.strip('/')
            return f'/{ns}/{topic_name}'

    def init_parameter_client(self):
        """初始化参数客户端，用于获取其他节点的参数[1,4](@ref)"""
        try:
            # 创建参数客户端，连接到目标节点的参数服务
            param_service_name = self.build_topic_name('teleop_command/get_parameters')
            self.param_client = self.create_client(
                GetParameters,
                param_service_name
            )

            # 创建定时器，定期获取参数值
            self.param_timer = self.create_timer(
                self.param_update_interval,
                self.param_timer_callback
            )

            self.get_logger().info('参数客户端初始化成功，将定期获取use_sdk参数')

        except Exception as e:
            self.get_logger().error(f'初始化参数客户端失败: {e}')

    def param_timer_callback(self):
        """定时器回调函数，定期获取use_sdk参数值[4,5](@ref)"""
        if self.param_client is None or not self.param_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('参数服务不可用，无法获取use_sdk参数')
            return

        try:
            # 创建参数获取请求
            request = GetParameters.Request()
            request.names = ['use_sdk']  # 指定要获取的参数名称

            # 异步调用参数服务
            future = self.param_client.call_async(request)

            # 设置完成回调
            future.add_done_callback(self.param_response_callback)

        except Exception as e:
            self.get_logger().error(f'请求参数时发生错误: {e}')

    def param_response_callback(self, future):
        """参数服务响应回调函数"""
        try:
            response = future.result()
            if response is not None and response.values:
                # 获取参数值
                new_use_sdk = response.values[0].bool_value

                # 检查参数值是否发生变化
                if new_use_sdk != self.use_sdk:
                    self.use_sdk = new_use_sdk
                    self.get_logger().info(f'use_sdk参数已更新: {self.use_sdk}')

                    # 根据use_sdk参数值调整行为
                    self.on_use_sdk_changed()
            else:
                self.get_logger().warn('获取的参数响应为空')

        except Exception as e:
            self.get_logger().error(f'处理参数响应时发生错误: {e}')

    def on_use_sdk_changed(self):
        """当use_sdk参数发生变化时的处理函数"""
        if self.use_sdk:
            self.get_logger().info('use_sdk为True，使用SDK控制真实机械臂')
            # 这里可以添加SDK模式下的特殊处理逻辑
        else:
            self.get_logger().info('use_sdk为False，使用模拟模式')
            # 这里可以添加模拟模式下的特殊处理逻辑

    def init_robot(self):
        """初始化机械臂连接"""

        try:
            # 设置初始速度档位
            self.robot.set_speed_profile(self.speed_profile)
            if self.control_mode == 1:
                self.robot.switch_mode(RobotMode.SERVO_CART_TWIST)
            else:
                self.robot.switch_mode(RobotMode.SERVO_JOINT_VEL)
            self.get_logger().info(f'机械臂连接成功: {self.ROBOT_URL}:{self.ROBOT_PORT}')
            self.get_logger().info(f'初始速度档位: {self.speed_profile_names[self.get_speed_switch_state(-1)]}')
        except Exception as e:
            self.get_logger().error(f'机械臂连接失败: {e}')
            self.get_logger().info('将继续在模拟模式下运行')

    def apply_deadzone(self, value, deadzone):
        """应用死区处理"""
        if abs(value) < deadzone:
            return 0.0
        return value

    def get_joint_group(self, speed_slow_value):
        """根据BUTTON_JOINT_SWITCH的值确定关节分组"""
        if speed_slow_value < -0.5:
            return -1  # 关节1-2
        elif -0.5 <= speed_slow_value <= 0.5:
            return 0   # 关节3-4
        else:
            return 1   # 关节5-6

    def get_speed_switch_state(self, speed_switch_value):
        """根据BUTTON_SPEED_SWITCH的值确定速度档位"""
        if speed_switch_value < -0.5:
            return -1  # 慢速模式
        elif -0.5 <= speed_switch_value <= 0.5:
            return 0   # 默认速度
        else:
            return 1   # 快速模式

    def update_speed_profile(self, speed_switch_value):
        """更新速度档位"""
        new_speed_state = self.get_speed_switch_state(speed_switch_value)

        # 只有当速度档位发生变化时才更新
        current_speed_state = self.get_speed_switch_state(self.last_speed_switch_value)
        if new_speed_state != current_speed_state:
            self.speed_profile = self.speed_profile_mapping[new_speed_state]

            # 更新机械臂速度档位
            if self.robot is not None:
                try:
                    self.robot.set_speed_profile(self.speed_profile)
                    self.get_logger().info(f'速度档位切换: {self.speed_profile_names[new_speed_state]}')
                except Exception as e:
                    self.get_logger().error(f'设置速度档位失败: {e}')
            else:
                self.get_logger().info(f'模拟模式 - 速度档位: {self.speed_profile_names[new_speed_state]}')

            # 更新记录的上一次值
            self.last_speed_switch_value = speed_switch_value

    def return_to_planning_position(self):
        """回到规划位置（home位置）"""
        try:
            self.get_logger().info('执行回到规划位置操作...')

            if self.robot is not None:
                # 切换到规划模式
                self.robot.switch_mode(RobotMode.PLANNING_POS)

                # 移动到home位置
                self.robot.move_to_joint_pos(self.HOME_JOINT_POSITIONS)

                # 等待移动完成
                time.sleep(0.5)

                # 恢复之前的控制模式
                if self.control_mode == 1:
                    self.robot.switch_mode(RobotMode.SERVO_CART_TWIST)
                else:
                    self.robot.switch_mode(RobotMode.SERVO_JOINT_VEL)

                self.get_logger().info('已回到规划位置')
            else:
                self.get_logger().info('模拟模式: 回到规划位置')

        except Exception as e:
            self.get_logger().error(f'回到规划位置失败: {e}')

    def control_arm_simulation(self, linear_velocity, angular_velocity):
        """模拟机械臂控制 - 用于测试"""
        # 计算速度大小
        lin_speed = math.sqrt(sum(x**2 for x in linear_velocity))
        ang_speed = math.sqrt(sum(x**2 for x in angular_velocity))

        if lin_speed > 0 or ang_speed > 0:
            self.get_logger().info(
                f'控制命令: 线性[{linear_velocity[0]:.1f}, {linear_velocity[1]:.1f}, {linear_velocity[2]:.1f}] '
                f'角速度[{angular_velocity[0]:.2f}, {angular_velocity[1]:.2f}, {angular_velocity[2]:.2f}] '
                f'速度档位: {self.speed_profile}',
                throttle_duration_sec=1.0
            )

    def joy_callback(self, msg):
        """
        处理接收到的Joy消息
        """
        if self.use_sdk == False:
            return
        try:
            # 检查axes数组长度
            if len(msg.axes) < 8:
                self.get_logger().warn(f'期望8个轴，但收到{len(msg.axes)}个轴')
                return

            # 处理速度档位切换
            speed_switch_value = msg.axes[self.BUTTON_SPEED_SWITCH]
            self.update_speed_profile(speed_switch_value)

            # 处理控制模式切换
            current_mode_button_state = msg.axes[self.BUTTON_MODE_SWITCH] > self.BUTTON_THRESHOLD
            if current_mode_button_state != self.last_mode_button_state:
                self.control_mode = 1 - self.control_mode  # 切换模式
                if self.control_mode == 1:
                    if self.robot is not None:
                        self.robot.switch_mode(RobotMode.SERVO_CART_TWIST)
                    self.get_logger().info('切换到笛卡尔空间控制模式')
                else:
                    if self.robot is not None:
                        self.robot.switch_mode(RobotMode.SERVO_JOINT_VEL)
                    self.get_logger().info('切换到关节空间控制模式')

            self.last_mode_button_state = current_mode_button_state

            # 确定当前关节分组
            speed_slow_value = msg.axes[self.BUTTON_JOINT_SWITCH]
            new_joint_group = self.get_joint_group(speed_slow_value)
            if new_joint_group != self.joint_group:
                self.joint_group = new_joint_group
                if self.control_mode == 1:
                    group_names = { -1: "绕x轴旋转", 0: "绕y轴旋转", 1: "绕z轴旋转" }
                else:
                    group_names = { -1: "关节1-2", 0: "关节3-4", 1: "关节5-6" }
                self.get_logger().info(f'切换到{group_names[self.joint_group]}控制')

            # 读取摇杆值并应用死区
            lin_x = self.apply_deadzone(msg.axes[self.AXIS_LINEAR_X], self.DEADZONE) * self.MAX_LINEAR_SPEED
            lin_y = self.apply_deadzone(msg.axes[self.AXIS_LINEAR_Y], self.DEADZONE) * self.MAX_LINEAR_SPEED
            lin_z = self.apply_deadzone(msg.axes[self.AXIS_LINEAR_Z], self.DEADZONE) * self.MAX_LINEAR_SPEED
            ang = self.apply_deadzone(msg.axes[self.AXIS_ANGULAR_X], self.DEADZONE) * self.MAX_ANGULAR_SPEED

            # 处理夹爪控制 - 支持短按和长按
            current_gripper_state = msg.axes[self.BUTTON_GRIPPER] < self.BUTTON_THRESHOLD

            # 检测按键按下开始
            if current_gripper_state and not self.last_button_state:
                self.gripper_press_start_time = time.time()
                self.gripper_long_press_triggered = False

            # 检测长按（持续按下超过设定时间）
            if current_gripper_state and self.gripper_press_start_time is not None:
                press_duration = time.time() - self.gripper_press_start_time

                # 长按检测（2秒）
                if press_duration >= self.GRIPPER_LONG_PRESS_DURATION and not self.gripper_long_press_triggered:
                    self.gripper_long_press_triggered = True
                    self.return_to_planning_position()

            # 检测按键释放
            if not current_gripper_state and self.last_button_state:
                # 如果是短按（按下时间小于长按阈值）
                if self.gripper_press_start_time is not None:
                    press_duration = time.time() - self.gripper_press_start_time

                    if press_duration < self.GRIPPER_LONG_PRESS_DURATION and not self.gripper_long_press_triggered:
                        # 短按逻辑：切换夹爪状态
                        self.gripper_open = not self.gripper_open
                        gripper_pos = 0.07 if self.gripper_open else 0.00
                        if self.robot is not None:
                            self.robot.servo_eef_pos([gripper_pos])
                        self.get_logger().info(f'夹爪: {"打开" if self.gripper_open else "关闭"}')

                # 重置长按状态
                self.gripper_press_start_time = None
                self.gripper_long_press_triggered = False

            self.last_button_state = current_gripper_state

            # 根据控制模式发送控制命令
            if self.control_mode == 1:
                # 笛卡尔空间控制
                # 根据关节分组设置不同的关节映射
                if self.joint_group == -1:  # 关节1-2
                    ang_x = ang
                    ang_y = 0.0
                    ang_z = 0.0
                elif self.joint_group == 0:  # 关节3-4
                    ang_y = ang
                    ang_x = 0.0
                    ang_z = 0.0
                else:  # 关节5-6
                    ang_z = ang
                    ang_x = 0.0
                    ang_y = 0.0

                linear_velocity = [-lin_x, lin_y, lin_z]
                angular_velocity = [ang_x, ang_y, ang_z]

                if self.robot is not None:
                    self.robot.servo_cart_twist([linear_velocity, angular_velocity])
                else:
                    self.control_arm_simulation(linear_velocity, angular_velocity)
            else:
                # 关节空间控制 - 根据关节分组映射不同的关节
                joint_velocities = [0.0] * 6

                # 根据关节分组设置不同的关节映射
                if self.joint_group == -1:  # 关节1-2
                    joint_velocities[1] = lin_x * self.MAX_JOINT_SPEED  # 左摇杆X -> 关节1
                    joint_velocities[0] = lin_y * self.MAX_JOINT_SPEED  # 左摇杆Y -> 关节2
                elif self.joint_group == 0:  # 关节3-4
                    joint_velocities[2] = -lin_x * self.MAX_JOINT_SPEED  # 左摇杆X -> 关节3
                    joint_velocities[3] = lin_y * self.MAX_JOINT_SPEED  # 左摇杆Y -> 关节4
                else:  # 关节5-6
                    joint_velocities[4] = lin_x * self.MAX_JOINT_SPEED  # 左摇杆X -> 关节5
                    joint_velocities[5] = lin_y * self.MAX_JOINT_SPEED  # 左摇杆Y -> 关节6

                if self.robot is not None:
                    self.robot.servo_joint_vel(joint_velocities)
                else:
                    # 模拟模式下显示关节控制信息
                    active_joints = []
                    if self.joint_group == -1:
                        active_joints = ["关节1", "关节2"]
                    elif self.joint_group == 0:
                        active_joints = ["关节3", "关节4"]
                    else:
                        active_joints = ["关节5", "关节6"]

                    self.get_logger().info(
                        f'关节控制[{active_joints[0]}, {active_joints[1]}]: '
                        f'[{joint_velocities[0]:.2f}, {joint_velocities[1]:.2f}, '
                        f'{joint_velocities[2]:.2f}, {joint_velocities[3]:.2f}, '
                        f'{joint_velocities[4]:.2f}, {joint_velocities[5]:.2f}] '
                        f'速度档位: {self.speed_profile}',
                        throttle_duration_sec=1.0
                    )

        except Exception as e:
            self.get_logger().error(f'处理Joy消息时出错: {e}')
            exit(1)


def detect_namespace(cli_namespace):
    """确定ROS命名空间: 命令行显式指定 > 环境变量(source /opt/d1_ros2/namespace.sh设置的ROBOT_NS) > 默认值"""
    if cli_namespace:
        return cli_namespace
    for key in ("ROBOT_NS", "ROBOT_NAMESPACE"):
        val = os.environ.get(key)
        if val:
            return val.strip('/')
    return 'tita3037207'


def main(args=None):
    parser = argparse.ArgumentParser(description='机械臂摇杆控制节点')
    parser.add_argument('--namespace', nargs='?', default=None,
                       help='ROS命名空间 (默认: 自动读取环境变量ROBOT_NS，'
                            '需先 source /opt/d1_ros2/namespace.sh；未设置时兜底为tita3037207)')
    parser.add_argument('--port', type=int, default=50000,
                    help='机械臂连接端口 (默认: 50000)')
    # 添加强制使用SDK的参数[1,6](@ref)
    parser.add_argument('--force-sdk', action='store_true',
                    help='强制使用SDK模式，忽略参数服务器设置')

    # 解析命令行参数
    args = parser.parse_args()
    namespace = detect_namespace(args.namespace)
    port = args.port
    print(f"命名空间: {namespace}")
    print(f"强制SDK模式: {args.force_sdk}")
    print("启动机械臂Joy控制节点...")
    rclpy.init(args=sys.argv)

    # 在with语句内创建节点并运行
    with AIRBOTPlay(url="localhost", port=port) as robot:  # 将连接对象命名为robot
        joy_arm_control_node = JoyArmControlNode(robot, namespace, port=port, force_sdk=args.force_sdk)  # 将force_sdk参数传递给节点
        print("机械臂连接成功，节点开始运行...")

        try:
            rclpy.spin(joy_arm_control_node)
        except KeyboardInterrupt:
            print("\n接收到中断信号，退出...")
        finally:
            joy_arm_control_node.destroy_node()
            rclpy.shutdown()
    # 退出with块后，连接会自动关闭
    print("机械臂控制节点已关闭")

if __name__ == '__main__':
    main()

    
