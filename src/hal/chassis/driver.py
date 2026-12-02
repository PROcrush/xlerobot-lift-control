"""
底盘驱动 - 基于飞特 ST3215 舵机
实现三轮全向底盘的运动控制

从 configs.config.ChassisConfig 读取配置
"""
import math
import time
from typing import Dict, List, Optional, Tuple

from ..ftservo_driver import FTServoBus, ServoMode
from configs import ChassisConfig


class ChassisDriver:
    """
    底盘驱动器
    控制全向轮底盘的运动
    """

    def __init__(self, config: Optional[ChassisConfig] = None, bus: Optional[FTServoBus] = None):
        """
        初始化底盘驱动

        Args:
            config: 底盘配置，使用默认配置如果为None
            bus: 外部传入的舵机总线实例（用于共享串口），为None则自己创建
        """
        self.config = config or ChassisConfig()

        # 舵机总线 - 支持外部传入（共享模式）或自己创建（独立模式）
        if bus is not None:
            self.bus = bus
            self._shared_bus = True
        else:
            # 兼容 serial_port 和 port 两种属性名
            port = getattr(self.config, 'serial_port', None) or getattr(self.config, 'port', 'COM3')
            self.bus = FTServoBus(port, self.config.baudrate)
            self._shared_bus = False

        # ID映射 (XLeRobot 0.4 双轮差速: [left_wheel, right_wheel])
        self.wheel_ids = [
            self.config.left_wheel_id,
            self.config.right_wheel_id,
        ]

        # 当前速度状态
        self._current_vx = 0.0
        self._current_vy = 0.0
        self._current_omega = 0.0

        self._initialized = False

    def initialize(self) -> bool:
        """
        初始化底盘
        - 连接串口（仅独立模式）
        - 设置轮式模式
        - 使能扭矩
        """
        print("[Chassis] Initializing...")

        # 如果是共享总线模式，检查总线是否已连接
        if self._shared_bus:
            if not self.bus.is_connected():
                print("[Chassis] Shared bus not connected")
                return False
            print("[Chassis] Using shared servo bus")
        else:
            # 独立模式，自己连接串口
            if not self.bus.connect():
                print("[Chassis] Failed to connect to servo bus")
                return False

        # 设置所有舵机为轮式模式
        for servo_id in self.wheel_ids:
            if not self.bus.set_wheel_mode(servo_id):
                print(f"[Chassis] Failed to set wheel mode for servo {servo_id}")
                return False
            time.sleep(0.01)  # 短暂延时

        # 使能扭矩
        self.bus.torque_enable()
        time.sleep(0.1)

        # 停止所有轮子
        self.stop()

        self._initialized = True
        print(f"[Chassis] Initialized with wheels: {self.wheel_ids}")
        return True

    def stop(self) -> None:
        """停止底盘运动"""
        self._current_vx = 0.0
        self._current_vy = 0.0
        self._current_omega = 0.0

        for servo_id in self.wheel_ids:
            self.bus.write_speed(servo_id, 0)

    def set_velocity(self, vx: float, vy: float, omega: float) -> bool:
        """
        设置底盘速度（全向轮逆运动学）

        Args:
            vx: X方向速度（前进为正）(m/s)
            vy: Y方向速度（左移为正）(m/s)
            omega: Z方向角速度（逆时针为正）(rad/s)

        Returns:
            是否设置成功
        """
        if not self._initialized:
            print("[Chassis] Not initialized")
            return False

        # 限制速度范围
        vx = max(-self.config.max_linear_speed, min(self.config.max_linear_speed, vx))
        vy = max(-self.config.max_linear_speed, min(self.config.max_linear_speed, vy))
        omega = max(-self.config.max_angular_speed, min(self.config.max_angular_speed, omega))

        # 保存当前速度
        self._current_vx = vx
        self._current_vy = vy
        self._current_omega = omega

        # XLeRobot 0.4 双轮差速运动学 (对齐 xlerobot_2wheels._body_to_wheel_raw，忽略横向 vy)
        left_raw, right_raw = self._body_to_wheel_raw(vx, omega)
        self.bus.write_speed(self.config.left_wheel_id, left_raw)
        self.bus.write_speed(self.config.right_wheel_id, right_raw)

        return True

    def _body_to_wheel_raw(self, vx: float, omega_rad: float) -> Tuple[int, int]:
        """
        对齐 Vector-Wangel/XLeRobot xlerobot_2wheels._body_to_wheel_raw:
        - Left wheel speed (rad/s)  = (vx - omega * L / 2) / r，左轮电机镜像安装取反
        - Right wheel speed (rad/s) = (vx + omega * L / 2) / r
        - 转换为编码器步速 (steps/s = deg/s * 4096 / 360)，超过 max_raw 按比例缩放
        """
        r = self.config.wheel_radius
        L = self.config.wheelbase
        max_raw = self.config.default_wheel_speed

        left_wheel_speed = -(vx - omega_rad * L / 2.0) / r
        right_wheel_speed = (vx + omega_rad * L / 2.0) / r

        left_degps = left_wheel_speed * (180.0 / math.pi)
        right_degps = right_wheel_speed * (180.0 / math.pi)

        steps_per_deg = 4096.0 / 360.0
        max_raw_computed = max(abs(left_degps) * steps_per_deg, abs(right_degps) * steps_per_deg)
        if max_raw_computed > max_raw and max_raw_computed > 0:
            scale = max_raw / max_raw_computed
            left_degps *= scale
            right_degps *= scale

        left_raw = max(-32767, min(32767, int(round(left_degps * steps_per_deg))))
        right_raw = max(-32767, min(32767, int(round(right_degps * steps_per_deg))))
        return left_raw, right_raw

    def move_forward(self, distance: float, speed: float = 0.2) -> bool:
        """
        前进指定距离

        Args:
            distance: 距离 (m)，正数前进，负数后退
            speed: 速度 (m/s)
        """
        if distance == 0:
            return True

        direction = 1 if distance > 0 else -1
        duration = abs(distance) / speed

        self.set_velocity(direction * speed, 0, 0)
        time.sleep(duration)
        self.stop()

        return True

    def rotate(self, angle_deg: float, angular_speed: float = 90.0) -> bool:
        """
        旋转指定角度

        Args:
            angle_deg: 角度（度），正数逆时针
            angular_speed: 角速度（度/s）
        """
        if angle_deg == 0:
            return True

        direction = 1 if angle_deg > 0 else -1
        omega_rad = math.radians(angular_speed)
        duration = abs(angle_deg) / angular_speed

        self.set_velocity(0, 0, direction * omega_rad)
        time.sleep(duration)
        self.stop()

        return True

    def get_current_velocity(self) -> Tuple[float, float, float]:
        """获取当前速度 (vx, vy, omega)"""
        return (self._current_vx, self._current_vy, self._current_omega)

    def close(self) -> None:
        """关闭底盘驱动"""
        if not self._initialized:
            return  # 已经关闭，避免重复操作
        self.stop()
        time.sleep(0.1)
        self.bus.torque_disable()
        time.sleep(0.1)
        self.bus.disconnect()
        self._initialized = False
        print("[Chassis] Closed")


class OmniWheelKinematics:
    """
    全向轮运动学工具类
    用于速度计算和坐标转换
    """

    @staticmethod
    def world_to_robot(vx_world: float, vy_world: float, theta: float) -> Tuple[float, float]:
        """
        将世界坐标系速度转换为机器人坐标系速度

        Args:
            vx_world: 世界坐标系X速度
            vy_world: 世界坐标系Y速度
            theta: 机器人当前朝向（弧度）

        Returns:
            (vx_robot, vy_robot)
        """
        vx_robot = vx_world * math.cos(theta) + vy_world * math.sin(theta)
        vy_robot = -vx_world * math.sin(theta) + vy_world * math.cos(theta)
        return vx_robot, vy_robot

    @staticmethod
    def robot_to_world(vx_robot: float, vy_robot: float, theta: float) -> Tuple[float, float]:
        """
        将机器人坐标系速度转换为世界坐标系速度
        """
        vx_world = vx_robot * math.cos(theta) - vy_robot * math.sin(theta)
        vy_world = vx_robot * math.sin(theta) + vy_robot * math.cos(theta)
        return vx_world, vy_world
