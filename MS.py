#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
多电机 + 舵机 协同控制示例

功能:
  - 打开两个串口:
      1) ser_motor : 因时电机 (RS-485 总线, F2/F3 广播)
      2) ser_servo : 舵机 Arduino (串口文本协议: "S a1 a2 a3\\n")
  - 根据预设字典 (sequence) + period + dt 生成协同轨迹
  - 在一个 while 循环中, 每 dt 秒:
      * 给 5 个因时电机发送 CMD=F3 随动广播
      * 给 3 个舵机发送 "S a1 a2 a3" 指令

使用方式 (示例):
  python ms_sync_control.py

你可以根据自己实际的串口名和波特率修改:
  MOTOR_PORT, MOTOR_BAUD
  SERVO_PORT, SERVO_BAUD
"""

import time
import math
import serial
from typing import List, Tuple, Dict, Any, Optional
import threading


# ================== 串口打开 ==================

def open_serial(port: str, baudrate: int) -> serial.Serial:
    """打开串口并返回 serial.Serial 实例。"""
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baudrate
    ser.bytesize = 8
    ser.parity = 'N'
    ser.stopbits = 1
    ser.timeout = 0.02
    ser.open()
    print(f"[INFO] Open serial: {port} @ {baudrate}")
    return ser


# ================== 因时电机广播协议 ==================

def _checksum(arr: List[int]) -> int:
    """简单校验和: 所有字节求和后 & 0xFF。"""
    return sum(arr) & 0xFF


def broadcast_positions(
    ser: serial.Serial,
    id_pos_pairs: List[Tuple[int, int]],
    mode: str = "follow"
):
    """
    因时电机广播: 一次发送多个 (ID, pos)。

    参数:
      id_pos_pairs : [(id, pos), ...]  其中 pos 范围建议 [0,2000]
      mode         : 'pos'   -> CMD = 0xF2 (定位)
                     'follow'-> CMD = 0xF3 (随动)

    帧格式 (简化):
      55 AA LEN  FF CMD  (id1 lo1 hi1) (id2 lo2 hi2) ... CS
    """
    assert 1 <= len(id_pos_pairs) <= 15

    cmd = 0xF2 if mode == "pos" else 0xF3

    payload = [0xFF, cmd]
    for mid, p in id_pos_pairs:
        p = max(0, min(2000, int(p)))
        lo, hi = p & 0xFF, (p >> 8) & 0xFF
        payload += [int(mid) & 0xFF, lo, hi]

    length = 1 + 3 * len(id_pos_pairs)
    frame = [0x55, 0xAA, length] + payload + [0x00]
    frame[-1] = _checksum(frame[2:-1])

    ser.write(bytearray(frame))


# ================== 轨迹生成: S 曲线包络 ==================

def s_curve(x: float) -> float:
    """
    S 曲线插值: x∈[0,1] -> [0,1], 起停更平滑.
    s(x) = 0.5 - 0.5 * cos(pi * clamp(x,0,1))
    """
    x = max(0.0, min(1.0, x))
    return 0.5 - 0.5 * math.cos(math.pi * x)


# ================== 核心函数: ms_sequence_generation ==================

def ms_sequence_generation(
    ser_motor: serial.Serial,
    ser_servo: serial.Serial,
    motor_seq: List[Dict[str, Any]],
    servo_seq: List[Dict[str, Any]],
    period: float,
    dt: float,
    stop_evt: Optional[threading.Event] = None,
):
    """
    多电机 + 舵机协同控制 (带 phase 的往返匀速版本)

    对每个电机 i:
        - 使用 motor_seq[i]["phase"] 作为相位偏移 (0~1)
        - 一个周期内 high -> low -> high 匀速往返

    对舵机:
        - 使用“基准相位”（不加偏移），整体跟着做同样的往返动作
        - 如果以后也想加相位，可以给 servo_seq 也加 phase 字段，按 motor 的方式处理。
    """

    if period <= 0:
        period = 1e-6

    # 记录起始时间
    t0 = time.monotonic()

    while stop_evt is None or not stop_evt.is_set():

        # 归一化时间 [0,1) ，表示在一个 period 内的位置
        t = time.monotonic() - t0
        u_base = (t / period) % 1.0  # 0~1

        # ======== 1) 因时电机 ========
        motor_pairs = []
        for cfg in motor_seq:
            lo = cfg["low"]
            hi = cfg["high"]
            phase = cfg.get("phase", 0.0)  # 建议 0~1
            # 为该电机添加相位偏移
            u_i = (u_base + phase) % 1.0

            # 三角波: high->low->high 往返匀速
            if u_i < 0.5:
                s_i = 1.0 - 2.0 * u_i     # 1 -> 0
            else:
                s_i = 2.0 * (u_i - 0.5)   # 0 -> 1

            pos = int(round(lo + (hi - lo) * s_i))
            motor_pairs.append((int(cfg["id"]), pos))

        # ======== 2) 舵机 ========
        # 舵机暂时使用“基准相位” u_base，同样的三角波
        if u_base < 0.5:
            s_servo = 1.0 - 2.0 * u_base
        else:
            s_servo = 2.0 * (u_base - 0.5)

        angle_map = {}
        for cfg in servo_seq:
            lo = cfg["low"]
            hi = cfg["high"]
            angle = lo + (hi - lo) * s_servo
            angle_map[int(cfg["id"])] = angle

        a1 = angle_map.get(1, 0.0)
        a2 = angle_map.get(2, 0.0)
        a3 = angle_map.get(3, 0.0)

        # ======== 3) 下发指令 ========
        broadcast_positions(ser_motor, motor_pairs, mode="follow")
        cmd = f"S {a1:.2f} {a2:.2f} {a3:.2f}\n"
        ser_servo.write(cmd.encode("ascii"))

        time.sleep(dt)




# ================== 示例 main: 演示如何调用 ==================

MOTOR_PORT = "/dev/ttyUSB0"   # 因时电机 RS-485 串口
MOTOR_BAUD = 921600

SERVO_PORT = "/dev/ttyUSB1"   # Arduino 串口
SERVO_BAUD = 115200


def main_demo():
    # 1. 打开两个串口
    ser_m = open_serial(MOTOR_PORT, MOTOR_BAUD)
    ser_s = open_serial(SERVO_PORT, SERVO_BAUD)
    time.sleep(2.0)  # 等待 Arduino 重启

    # 2. 定义 5 个因时电机的轨迹配置
    #    这里只是示例, 你可以根据实际 low/high/phase 修改

    motor_seq = [
                {"id": 1, "low": 1300, "high": 0, "phase": 0},
                {"id": 2, "low": 200, "high": 1500, "phase": 0.6},
                {"id": 3, "low": 400, "high": 1500, "phase": 0.4},
                {"id": 4, "low": 400, "high": 1500, "phase": 0.15},
                {"id": 5, "low": 300, "high": 1500, "phase": 0.0},
            ]

    # 3. 定义 3 个舵机的轨迹配置 (单位: 角度°)
    #    例如三个舵机都在 0° ~ 60° 内一起做张开/闭合
    servo_seq = [
        {"id": 1, "low":70.0, "high": 70.0},   # phase 默认 0
        {"id": 2, "low": 0.0, "high": 50.0},
        {"id": 3, "low": 100.0, "high": 100.0},
    ]

    period = 4.0   # 完整 低->高->低 周期: 4 秒
    dt = 0.02      # 50Hz 更新

    stop_evt = threading.Event()
    try:
        print("[INFO] Start multi-sync motion, Ctrl+C to stop.")
        ms_sequence_generation(
            ser_motor=ser_m,
            ser_servo=ser_s,
            motor_seq=motor_seq,
            servo_seq=servo_seq,
            period=period,
            dt=dt,
            stop_evt=stop_evt,
        )
    except KeyboardInterrupt:
        stop_evt.set()
        print("\n[INFO] Stopped by user.")
    finally:
        ser_m.close()
        ser_s.close()
        print("[INFO] Serial closed.")

if __name__ == "__main__":
    main_demo()
# done by me , 14:28