# -*- coding: utf-8 -*-
"""硬件与运动服务配置管理（升降平台 + 机械臂 + XLeRobot 0.4 双轮差速底盘）"""
from typing import Optional
from dataclasses import dataclass, field, asdict


@dataclass
class LiftPlatformConfig:
    """升降平台配置 (HomeBot Plus 丝杆双舵机方案)

    坐标系定义:
    - 最高点设为 0.0 mm
    - 向下为负方向
    - 最低点为 -stroke_length mm (50cm T10 丝杆实测有效行程约 -340.0 mm)
    """
    # 舵机 ID（避开机械臂 1~6、云台 7~8、0.4 双轮底座 9~10）
    servo_id_1: int = 11          # 升降舵机 1
    servo_id_2: int = 12          # 升降舵机 2

    # 机械参数（T10 丝杆，导程 20mm）
    lead: float = 20.0            # 丝杆导程 (mm/转)
    gear_ratio: float = 1.0       # 传动比 (电机转数:丝杆转数)
    angle_resolution: float = 4.0 # 对应舵机 EEPROM 寄存器 30 (Angular_Resolution = 4)

    # 行程范围 (mm)
    stroke_length: float = 340.0  # 总有效行程
    min_height: float = -340.0    # 最低位置坐标
    max_height: float = 0.0       # 最高位置坐标

    # 运动参数
    default_speed: int = 0        # 0 = 最大速度，也可设为 1000~2500 平滑运行
    default_acc: int = 0          # 0 = 默认加速度
    servo_offset: int = 0         # 舵机2相对于舵机1的步数偏移

    # 步进模式方向控制: 1 或 -1
    step_direction: int = -1      # -1: 正步数向上, 负步数向下

    # 零点初始化（电流检测自动找零）参数
    auto_homing_on_startup: bool = True
    homing_direction: str = "up"          # "up"(向上找最高点 0mm) 或 "down"(向下找最低点)
    homing_speed: int = 2500              # 找零速度
    homing_current_threshold: int = 80    # 堵转电流阈值 (ST3215 原始单位, 1 单位 ≈ 6.5mA)
    homing_timeout: float = 60.0          # 找零超时时间 (秒)
    homing_backoff_steps: int = 200       # 触碰限位后回退步数 (约 3.9mm，释放丝杆压力)


@dataclass
class ArmConfig:
    """单臂配置 (1~6 号关节，可与升降/底盘共享同一条飞特串口总线)"""
    serial_port: str = "/dev/cu.usbmodem5B910432931"  # Linux 示例: /dev/ttyACM0, Windows: COM3
    baudrate: int = 1000000

    base_id: int = 1
    shoulder_id: int = 2
    elbow_id: int = 3
    wrist_flex_id: int = 4
    wrist_roll_id: int = 5
    gripper_id: int = 6

    upper_arm_length: float = 115.0
    forearm_length: float = 130.0
    joint_limits: dict = field(default_factory=lambda: {
        "base": (-180, 180),
        "shoulder": (0, 180),
        "elbow": (0, 180),
        "wrist_flex": (-90, 90),
        "wrist_roll": (-180, 180),
        "gripper": (0, 90),
    })
    default_speed: int = 1000
    default_acc: int = 50
    rest_position: dict = field(default_factory=lambda: {
        "base": -90,
        "shoulder": 0,
        "elbow": 150,
        "wrist_flex": 30,
        "wrist_roll": 0,
        "gripper": 45,
    })
    lift_platform: LiftPlatformConfig = field(default_factory=LiftPlatformConfig)


@dataclass
class ChassisConfig:
    """底盘配置 - 对齐 XLeRobot 0.4 双轮差速底座"""
    serial_port: str = "/dev/cu.usbmodem5B910432931"
    baudrate: int = 1000000

    left_wheel_id: int = 9
    right_wheel_id: int = 10

    wheel_radius: float = 0.05       # 轮子半径 (m)
    wheelbase: float = 0.25          # 左右轮距 (m)
    max_linear_speed: float = 0.5    # 最大线速度 (m/s)
    max_angular_speed: float = 1.57  # 最大角速度 (rad/s)
    default_wheel_speed: int = 3000  # 舵机最大速度原始值

    service_addr: str = "tcp://*:5556"


@dataclass
class ZMQConfig:
    """ZeroMQ 服务端口配置"""
    chassis_service_addr: str = "tcp://*:5556"
    arm_service_addr: str = "tcp://*:5557"


@dataclass
class Config:
    """全局配置"""
    lift_platform: LiftPlatformConfig = field(default_factory=LiftPlatformConfig)
    arm: ArmConfig = field(default_factory=ArmConfig)
    chassis: ChassisConfig = field(default_factory=ChassisConfig)
    zmq: ZMQConfig = field(default_factory=ZMQConfig)

    def to_dict(self) -> dict:
        return asdict(self)


_config_instance: Optional[Config] = None


def get_config() -> Config:
    global _config_instance
    if _config_instance is None:
        _config_instance = Config()
    return _config_instance


def set_config(config: Config):
    global _config_instance
    _config_instance = config
