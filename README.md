# XLeRobot / HomeBot Plus 丝杆升降结构控制包

本仓库整理自 `choco-robot/HomeBot` (`homebot-plus` 分支) 与 `Vector-Wangel/XLeRobot` (`v0.4` 双轮差速底座)，实测适配 **XLeRobot 单/双臂 + 双飞特 ST3215 丝杆升降结构 + 0.4 双轮差速底座**。

仅依赖 `pyserial` 和 `pyzmq`，开箱即用，包含：
- **升降平台控制与堵转电流自动找零（Homing）核心代码** (`src/services/motion_service/arm_service.py`)
- **飞特 ST3215 底层协议与总线驱动** (`src/hal/ftservo_driver.py`, `src/hal/scservo_sdk/`)
- **XLeRobot 0.4 双轮差速底座驱动对齐** (`src/hal/chassis/driver.py`)
- **舵机只读扫描与一键固化 `Mode 3` 步进模式工具** (`tools/`)
- **升降结构 3D 打印件 STL** (`hardware/STL/elevator/`)

---

## 一、硬件规格与必看避坑说明

### 1. 机械与传动参数
- **电机**：飞特 `STS3215` (12V, 1Mbps) × 2 颗同步驱动
- **丝杆**：`T10` 梯形丝杆，直径 `Φ10mm`，**导程 `20mm/转`**，长度 `50cm`（实测有效行程约 **`340 mm`**）
- **联轴器选型避坑（重要！）**：
  - ❌ **切勿使用一体线切割螺旋切缝铝合金弹簧联轴器**（受机械臂重力或限位堵转会瞬间拉长拧变形）。
  - ✅ **请使用 `6mm × 10mm` 夹紧式三爪梅花联轴器**（外径 `D20×L25` 或 `D25×L30`），兼顾微偏心补偿与抗扭刚度。

### 2. 整车总线舵机 ID 规划（无冲突方案）
在 XLeRobot 双臂架构中，两块 USB 转接板各自独立串口：
- **转接板 A（右臂 + 底盘 + 升降共用一条总线）**：
  - `ID 1 ~ 6`：右机械臂 (`Mode 0` 位置伺服)
  - `ID 9, 10`：XLeRobot 0.4 双轮差速底座 (`Mode 1` 恒速轮式，左轮 `9`，右轮 `10`)
  - **`ID 11, 12`：双舵机升降平台 (`Mode 3` 步进多圈模式)** *(注：原版 HomeBot Plus 默认用 `10/11` 会与 0.4 双轮底座的 `ID 10` 冲突，故统一改为 `11/12`)*
- **转接板 B（左臂 + 头部云台）**：
  - `ID 1 ~ 6`：左机械臂 (`Mode 0`)
  - `ID 7, 8`：头部云台 (`Mode 0`，即使接到转接板 A 也无 ID 冲突)

### 3. 舵机 EEPROM 关键参数（`Angular_Resolution = 4`）
新买的飞特 ST3215 出厂默认均为 `ID = 1`、`Mode = 0`、`Angular_Resolution = 1`。上线前**必须**写入以下 EEPROM 参数（本仓库 `tools/configure_lift_servo.py` 一键完成）：
- `Operating_Mode` (地址 33) = **`3`**（步进多圈相对位置模式）
- `Min/Max_Position_Limit` (地址 9, 11) = **`0, 0`**
- `Angular_Resolution` (地址 30) = **`4`**（每圈 `4096 / 4 = 1024` 步，对应 `51.2 步/mm`；保证 `340mm` 满行程约 `17408` 步，不会溢出 15-bit 符号位上限 `32767`）

---

## 二、快速上手

### 1. 安装依赖
```bash
pip install -r requirements.txt
```

### 2. 给两颗新升降舵机写入 ID (11 / 12) 与 Mode 3
> ⚠️ **注意**：不要带 12V 电热插拔 3Pin 舵机线！因为新舵机出厂都是 `ID = 1`，请先断电拔开机械臂和第 2 颗升降舵机，**每次只接 1 颗待改号的升降舵机**，逐颗改号：

```bash
# 第一颗设为 ID 11
python tools/configure_lift_servo.py --port /dev/cu.usbmodemXXXX --new-id 11

# 断电接上第二颗，设为 ID 12
python tools/configure_lift_servo.py --port /dev/cu.usbmodemXXXX --new-id 12

# 断电插回所有舵机，上电执行全量只读扫描确认 10 颗舵机全部在线
python tools/ping_all_servos.py --port /dev/cu.usbmodemXXXX
```

### 3. 修改串口与行程配置
编辑 `src/configs/config.py`：
```python
# 修改为你电脑实际的串口名 (macOS: /dev/cu.usbmodem*, Linux: /dev/ttyACM0, Windows: COMx)
serial_port: str = "/dev/cu.usbmodem5B910432931"
```
若升降运动上下方向与预期相反，切换 `LiftPlatformConfig.step_direction`（`1` 或 `-1`）即可。

---

## 三、测试与控制调用

以下命令均在 `src/` 目录下运行：
```bash
cd src

# 1. 离线验证配置与坐标步数换算
python -m tests.verify_lift_integration

# 2. 实时读取升降舵机电流/位置
python -m tests.test_lift_homing --read

# 3. 执行堵转电流自动找零测试 (默认向上找最高点设为 0.0mm，触碰限位后自动回退 200 步释放应力)
python -m tests.test_lift_homing --test

# 4. 启动运动控制服务 (ZeroMQ REP 监听 tcp://*:5557，启动时自动找零)
python -m services.motion_service.arm_service
```

### 通过 ZeroMQ 控制升降高度（坐标系：最高点 `0 mm`，向下为负，最低 `-340 mm`）
```python
import zmq

ctx = zmq.Context()
sock = ctx.socket(zmq.REQ)
sock.connect("tcp://localhost:5557")

# 移动到距顶部向下 150mm 处
sock.send_json({
    "source": "web",
    "priority": 1,
    "lift": -150.0,
    "speed": 2000,
})
print(sock.recv_json())
```

更详细的协议与故障排查参见 [`docs/升降平台集成说明.md`](docs/升降平台集成说明.md)。
