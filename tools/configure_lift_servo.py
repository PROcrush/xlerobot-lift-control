#!/usr/bin/env python3
"""
飞特 ST3215 升降舵机一键改号与步进模式固化工具 (写入舵机 EEPROM，断电保存)

功能:
1. 检查目标新 ID 是否已被占用，并保护已有角度限位标定的机械臂舵机不被误改
2. 解锁 EEPROM (Lock = 0)
3. 写入升降平台所需固件参数:
   - Min_Position_Limit (addr 9)  = 0
   - Max_Position_Limit (addr 11) = 0
   - Angular_Resolution (addr 30) = 4  (关键: 使单次相对步数支持 ±32 圈/±640mm 而不溢出 15-bit 符号位)
   - Operating_Mode     (addr 33) = 3  (Mode 3: 步进多圈模式)
   - ID                 (addr 5)  = <new_id> (推荐升降双舵机设为 11 和 12)
4. 重新上锁 EEPROM (Lock = 1) 并回读校验

注意: 新舵机出厂默认均为 ID=1。改号时请先断电，每次只在总线上接 1 颗待改号的升降舵机（拔开机械臂和第2颗未改号升降舵机），逐颗执行！

用法:
    python tools/configure_lift_servo.py --port /dev/cu.usbmodemXXXX --new-id 11
    python tools/configure_lift_servo.py --port /dev/cu.usbmodemXXXX --new-id 12
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from hal.scservo_sdk import PortHandler, sms_sts, COMM_SUCCESS

ADDR_ID = 5
ADDR_MIN_LIMIT = 9
ADDR_MAX_LIMIT = 11
ADDR_ANGULAR_RES = 30
ADDR_HOMING_OFS = 31
ADDR_MODE = 33
ADDR_TORQUE_ENABLE = 40
ADDR_LOCK = 55


def dump_servo(pkt: sms_sts, sid: int, tag: str):
    model, r0, _ = pkt.ping(sid)
    if r0 != COMM_SUCCESS:
        print(f"[{tag}] ID {sid} 未响应 ping!")
        return None
    min_lim, _, _ = pkt.read2ByteTxRx(sid, ADDR_MIN_LIMIT)
    max_lim, _, _ = pkt.read2ByteTxRx(sid, ADDR_MAX_LIMIT)
    ang_res, _, _ = pkt.read1ByteTxRx(sid, ADDR_ANGULAR_RES)
    ofs_raw, _, _ = pkt.read2ByteTxRx(sid, ADDR_HOMING_OFS)
    ofs = pkt.scs_tohost(ofs_raw, 11)
    mode, _, _ = pkt.read1ByteTxRx(sid, ADDR_MODE)
    tq, _, _ = pkt.read1ByteTxRx(sid, ADDR_TORQUE_ENABLE)
    lock, _, _ = pkt.read1ByteTxRx(sid, ADDR_LOCK)
    pos, _, _ = pkt.ReadPos(sid)
    info = {
        "id": sid,
        "model": model,
        "min_lim": min_lim,
        "max_lim": max_lim,
        "ang_res": ang_res,
        "ofs": ofs,
        "mode": mode,
        "torque": tq,
        "lock": lock,
        "pos": pos,
    }
    print(
        f"[{tag}] ID={sid} | Model={model} | Mode={mode} | Limits=[{min_lim},{max_lim}] | "
        f"AngRes={ang_res} | OFS={ofs} | Torque={tq} | Lock={lock} | Pos={pos}"
    )
    return info


def configure_lift_servo(port_name: str, baudrate: int, old_id: int, new_id: int, ang_res: int = 4):
    port = PortHandler(port_name)
    if not port.openPort() or not port.setBaudRate(baudrate):
        print(f"[ERROR] 无法打开串口 {port_name} @ {baudrate}")
        sys.exit(1)

    pkt = sms_sts(port)

    if old_id != new_id:
        _, r_new, _ = pkt.ping(new_id)
        if r_new == COMM_SUCCESS:
            print(f"[ABORT] 目标 ID {new_id} 在总线上已存在！停止写入以防冲突。")
            port.closePort()
            sys.exit(1)

    before = dump_servo(pkt, old_id, "修改前")
    if before is None:
        port.closePort()
        sys.exit(1)

    if before["min_lim"] != 0 or before["max_lim"] not in (4095, 0):
        print(
            f"[ABORT] ID {old_id} 存在非出厂角度限位 [{before['min_lim']}, {before['max_lim']}]，"
            "疑似已校准的机械臂关节！拒绝修改！"
        )
        port.closePort()
        sys.exit(1)

    pkt.write1ByteTxRx(old_id, ADDR_TORQUE_ENABLE, 0)
    time.sleep(0.02)
    res, err = pkt.write1ByteTxRx(old_id, ADDR_LOCK, 0)
    if res != COMM_SUCCESS:
        print(f"[ERROR] 解锁 EEPROM 失败: res={res}, err={err}")
        port.closePort()
        sys.exit(1)
    time.sleep(0.02)

    steps = [
        ("Min_Position_Limit=0", lambda: pkt.write2ByteTxRx(old_id, ADDR_MIN_LIMIT, 0)),
        ("Max_Position_Limit=0", lambda: pkt.write2ByteTxRx(old_id, ADDR_MAX_LIMIT, 0)),
        (f"Angular_Resolution={ang_res}", lambda: pkt.write1ByteTxRx(old_id, ADDR_ANGULAR_RES, ang_res)),
        ("Operating_Mode=3(步进)", lambda: pkt.write1ByteTxRx(old_id, ADDR_MODE, 3)),
    ]
    if old_id != new_id:
        steps.append((f"ID={new_id}", lambda: pkt.write1ByteTxRx(old_id, ADDR_ID, new_id)))

    for name, fn in steps:
        res, err = fn()
        if res != COMM_SUCCESS:
            print(f"[ERROR] 写入 {name} 失败: res={res}, err={err}")
            port.closePort()
            sys.exit(1)
        time.sleep(0.03)

    pkt.write1ByteTxRx(new_id, ADDR_LOCK, 1)
    time.sleep(0.05)

    if old_id != new_id:
        _, r_old, _ = pkt.ping(old_id)
        print(f"[校验] 原 ID {old_id} ping 状态: {'已释放(无响应)' if r_old != COMM_SUCCESS else '仍存在?!'}")
    after = dump_servo(pkt, new_id, "修改后")
    port.closePort()

    if (
        after
        and after["id"] == new_id
        and after["mode"] == 3
        and after["min_lim"] == 0
        and after["max_lim"] == 0
        and after["ang_res"] == ang_res
    ):
        print(f"\n✅ 升降舵机成功配置为 ID={new_id}, Mode=3 (步进模式), Angular_Resolution={ang_res}, Limits=[0, 0]！")
    else:
        print("\n❌ 校验未完全通过，请检查上方输出！")
        sys.exit(1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="配置飞特 ST3215 升降舵机 ID 与 Mode 3 步进模式")
    parser.add_argument("--port", required=True, help="串口路径，如 /dev/cu.usbmodemXXXX, /dev/ttyACM0, COM5")
    parser.add_argument("--baud", type=int, default=1000000, help="波特率 (默认 1000000)")
    parser.add_argument("--old-id", type=int, default=1, help="当前舵机 ID (出厂默认为 1)")
    parser.add_argument("--new-id", type=int, required=True, help="目标新 ID (推荐 11 和 12)")
    parser.add_argument("--ang-res", type=int, default=4, help="角度分辨率寄存器值 (默认 4)")
    args = parser.parse_args()
    configure_lift_servo(args.port, args.baud, args.old_id, args.new_id, args.ang_res)
