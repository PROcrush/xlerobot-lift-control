#!/usr/bin/env python3
"""
只读扫描 USB 串口上的所有飞特 (Feetech STS/SMS) 总线舵机
读取: ID、型号、工作模式(Mode)、角度限位、角度分辨率(AngRes)、零位偏移(OFS)、扭矩、当前位置、电压、温度、电流
全程只读，不写入任何寄存器，不触发任何电机运动。

用法:
    python tools/ping_all_servos.py
    python tools/ping_all_servos.py --port /dev/ttyACM0
    python tools/ping_all_servos.py --port COM5
"""
import argparse
import glob
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

import hal.scservo_sdk.port_handler as ph
from hal.scservo_sdk import (
    PortHandler,
    sms_sts,
    COMM_SUCCESS,
    SMS_STS_MODE,
    SMS_STS_MIN_ANGLE_LIMIT_L,
    SMS_STS_MAX_ANGLE_LIMIT_L,
    SMS_STS_OFS_L,
    SMS_STS_TORQUE_ENABLE,
)

ADDR_ANGULAR_RES = 30

MODE_NAMES = {
    0: "Mode 0 (位置伺服)",
    1: "Mode 1 (恒速轮式)",
    2: "Mode 2 (PWM开环)",
    3: "Mode 3 (步进多圈)",
}


def find_candidate_ports() -> list[str]:
    patterns = [
        "/dev/cu.usbmodem*",
        "/dev/cu.usbserial*",
        "/dev/cu.wchusbserial*",
        "/dev/ttyACM*",
        "/dev/ttyUSB*",
    ]
    ports = []
    for pat in patterns:
        ports.extend(glob.glob(pat))
    return sorted(set(ports))


def scan_port(port_name: str, baudrate: int = 1000000, max_id: int = 253):
    print(f"\n{'=' * 86}")
    print(f"扫描串口: {port_name} @ {baudrate} bps (ID 1..{max_id})")
    print(f"{'=' * 86}")

    ph.LATENCY_TIMER = 8
    port = PortHandler(port_name)
    if not port.openPort() or not port.setBaudRate(baudrate):
        print(f"  [ERROR] 无法打开串口 {port_name} @ {baudrate}")
        return []

    pkt = sms_sts(port)
    found = []

    for sid in range(1, max_id + 1):
        model_num, res, _ = pkt.ping(sid)
        if res != COMM_SUCCESS:
            continue

        ph.LATENCY_TIMER = 25
        mode, r_m, _ = pkt.read1ByteTxRx(sid, SMS_STS_MODE)
        ang_res, r_ar, _ = pkt.read1ByteTxRx(sid, ADDR_ANGULAR_RES)
        min_lim, r_min, _ = pkt.read2ByteTxRx(sid, SMS_STS_MIN_ANGLE_LIMIT_L)
        max_lim, r_max, _ = pkt.read2ByteTxRx(sid, SMS_STS_MAX_ANGLE_LIMIT_L)
        ofs_raw, r_ofs, _ = pkt.read2ByteTxRx(sid, SMS_STS_OFS_L)
        ofs = pkt.scs_tohost(ofs_raw, 11) if r_ofs == COMM_SUCCESS else None
        torque, r_tq, _ = pkt.read1ByteTxRx(sid, SMS_STS_TORQUE_ENABLE)
        pos, r_pos, _ = pkt.ReadPos(sid)
        volt_raw, r_v, _ = pkt.ReadVoltage(sid)
        temp, r_t, _ = pkt.ReadTemperature(sid)
        curr_raw, r_c, _ = pkt.ReadCurrent(sid)
        ph.LATENCY_TIMER = 8

        deg = (pos - 2048) * 360.0 / 4096.0 if r_pos == COMM_SUCCESS else None
        volt = volt_raw / 10.0 if r_v == COMM_SUCCESS else None
        curr_ma = curr_raw * 6.5 if r_c == COMM_SUCCESS else None
        mode_str = MODE_NAMES.get(mode, f"Mode {mode}") if r_m == COMM_SUCCESS else "N/A"
        ar_str = str(ang_res) if r_ar == COMM_SUCCESS else "?"
        lim_s = f"[{min_lim if r_min == COMM_SUCCESS else '?'}, {max_lim if r_max == COMM_SUCCESS else '?'}]"
        deg_s = f"{deg:+7.1f}°" if deg is not None else "    N/A"
        volt_s = f"{volt:4.1f}V" if volt is not None else " N/A"
        temp_s = f"{temp:2d}°C" if r_t == COMM_SUCCESS else "N/A"
        curr_s = f"{curr_ma:5.0f}mA(raw={curr_raw})" if curr_ma is not None else "N/A"

        print(
            f"  ID {sid:3d} | 型号:{model_num:4d} | {mode_str:<16} | Res:{ar_str} | "
            f"限位:{lim_s:<12} | OFS:{str(ofs):>6} | 扭矩:{torque if r_tq == COMM_SUCCESS else '?'} | "
            f"位置:{str(pos if r_pos == COMM_SUCCESS else 'N/A'):>6} ({deg_s}) | {volt_s} | {temp_s} | 电流:{curr_s}"
        )
        found.append(sid)

    port.closePort()
    print(f"{'-' * 86}")
    print(f"串口 {port_name} @ {baudrate} bps 共发现 {len(found)} 颗在线舵机")
    return found


def main():
    parser = argparse.ArgumentParser(description="飞特总线舵机全量只读扫描工具")
    parser.add_argument("--port", help="指定串口路径 (不指定则自动扫描常见 USB 串口)")
    parser.add_argument("--baud", type=int, default=1000000, help="波特率 (默认 1000000)")
    parser.add_argument("--max-id", type=int, default=30, help="最大扫描 ID (默认 30，可设 253)")
    args = parser.parse_args()

    ports = [args.port] if args.port else find_candidate_ports()
    if not ports:
        print("[WARN] 未自动发现 USB 串口，请使用 --port 指定（如 COM3 或 /dev/ttyACM0）")
        return

    for p in ports:
        scan_port(p, args.baud, args.max_id)


if __name__ == "__main__":
    main()
