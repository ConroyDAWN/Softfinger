"""
多电机 + 舵机 + 气囊 协同控制示例

功能:
  - 打开两个串口:
      1) ser_motor : 因时电机 (RS-485 总线, F2/F3 广播)
      2) ser_servo : Arduino (控制舵机 + 气囊)
  - 根据预设字典 (sequence) + period + dt 生成协同轨迹
  - 在一个 while 循环中, 每 dt 秒:
      * 给 5 个因时电机发送 CMD=F3 随动广播
      * 给 Arduino 发送 "S ..." 舵机指令
      * 给 Arduino 发送 "A ..." 气囊指令 (三段式离散控制)

使用方式 (示例):
  python MS.py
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
    """
    if not id_pos_pairs:
        return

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


# ================== 核心函数: ms_sequence_generation ==================

def ms_sequence_generation(
    ser_motor: serial.Serial,
    ser_servo: serial.Serial,
    motor_seq: List[Dict[str, Any]],
    servo_seq: List[Dict[str, Any]],
    airbag_seq: List[Dict[str, Any]],  # 新增气囊序列
    period: float,
    dt: float,
    stop_evt: Optional[threading.Event] = None,
):
    """
    多电机 + 舵机 + 气囊 协同控制
    """

    if period <= 0:
        period = 1e-6

    # 记录起始时间
    t0 = time.monotonic()

    while stop_evt is None or not stop_evt.is_set():

        # 归一化时间 [0,1) ，表示在一个 period 内的位置
        t = time.monotonic() - t0
        u_base = (t / period) % 1.0  # 0~1

        # ======== 1) 因时电机 (支持 phase) ========
        motor_pairs = []
        for cfg in motor_seq:
            lo = cfg["low"]
            hi = cfg["high"]
            phase = cfg.get("phase", 0.0)
            
            u_i = (u_base + phase) % 1.0

            # 三角波: high->low->high 往返匀速
            # s_i: 1.0 (High) -> 0.0 (Low) -> 1.0 (High)
            if u_i < 0.5:
                s_i = 1.0 - 2.0 * u_i     # 1 -> 0
            else:
                s_i = 2.0 * (u_i - 0.5)   # 0 -> 1

            pos = int(round(lo + (hi - lo) * s_i))
            motor_pairs.append((int(cfg["id"]), pos))

        # ======== 2) 舵机 (目前使用统一相位) ========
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

        # ======== 3) 气囊 (支持 phase, 三段式离散控制) ========
        # 构造指令: "A 1 0.5 2 0.8 ..."
        airbag_cmd_parts = ["A"]
        has_airbag_data = False
        for cfg in airbag_seq:
            phase = cfg.get("phase", 0.0)
            u_i = (u_base + phase) % 1.0

            # 三角波归一化行程 s_i: 1 -> 0 -> 1
            if u_i < 0.5:
                s_i = 1.0 - 2.0 * u_i
            else:
                s_i = 2.0 * (u_i - 0.5)

            lo, hi = cfg["low"], cfg["high"]
            level = lo + (hi - lo) * s_i
            level = max(0.0, min(1.0, level))  # 保证在 [0,1]

            airbag_cmd_parts.append(f"{int(cfg['id'])} {level:.2f}")
            has_airbag_data = True
            
        # for cfg in airbag_seq:
        #     # 这里 low/high 仅作为配置参考，实际逻辑强制使用 0.2/0.5/0.8
        #     # 如果你想让 low/high 生效，可以将 0.2 换成 cfg['low']，0.8 换成 cfg['high']
        #     phase = cfg.get("phase", 0.0)
            
        #     u_i = (u_base + phase) % 1.0
            
        #     # 计算当前的归一化行程 s_i (0.0=Low, 1.0=High)
        #     if u_i < 0.5:
        #         s_i = 1.0 - 2.0 * u_i     # 1 -> 0 (High -> Low)
        #     else:
        #         s_i = 2.0 * (u_i - 0.5)   # 0 -> 1 (Low -> High)
            
        #     === 三段式离散逻辑 (均匀划分) ===
        #     if s_i > 0.666:
        #         level = cfg['high']  # 接近 High (最大行程)
        #     elif s_i > 0.333:
        #         level = (cfg["high"] + cfg["low"]) / 2  # 中间过渡
        #     else:
        #         level = cfg['low']  # 接近 Low (最小行程)
        #     if s_i > 0.5:
        #         level = cfg['high']  # 接近 High (最大行程)
        #     else:
        #         level = cfg['low']  # 接近 Low (最小行程)
        #     airbag_cmd_parts.append(f"{int(cfg['id'])} {level:.2f}")
        #     has_airbag_data = True

        # ======== 4) 下发指令 ========
        
        # 4.1 因时电机
        if motor_pairs:
            broadcast_positions(ser_motor, motor_pairs, mode="follow")
        
        # 4.2 舵机 (Arduino)
        servo_cmd = f"S {a1:.2f} {a2:.2f} {a3:.2f}\n"
        ser_servo.write(servo_cmd.encode("ascii"))
        
        # 4.3 气囊 (Arduino) - 紧接着发送
        if has_airbag_data:
            airbag_cmd_str = " ".join(airbag_cmd_parts) + "\n"
            ser_servo.write(airbag_cmd_str.encode("ascii"))

        time.sleep(dt)


# ================== 示例 main: 演示如何调用 ==================

MOTOR_PORT = "/dev/ttyUSB0"   # 因时电机 RS-485 串口
MOTOR_BAUD = 921600

SERVO_PORT = "/dev/ttyUSB1"   # Arduino 串口 (舵机+气囊)
SERVO_BAUD = 115200


def main_demo():
    # 1. 打开两个串口
    # 注意：请确认端口号是否正确，Windows下通常是 COMx
    ser_m = open_serial(MOTOR_PORT, MOTOR_BAUD)
    ser_s = open_serial(SERVO_PORT, SERVO_BAUD)
    time.sleep(2.0)  # 等待 Arduino 重启

    # 2. 定义 5 个因时电机的轨迹配置
    motor_seq = [ # ~~~
        {"id": 1, "low": 1300, "high": 0, "phase": 0},
        {"id": 2, "low": 200, "high": 1500, "phase": 0.2},
        {"id": 3, "low": 400, "high": 1500, "phase": 0.4},
        {"id": 4, "low": 400, "high": 1500, "phase": 0.4},
        {"id": 5, "low": 300, "high": 1500, "phase": 0.2},
    ]
    motor_seq1 = [
        {"id": 1, "low": 1300, "high": 0, "phase": 0},
        {"id": 2, "low": 200, "high": 1500, "phase": 0.2},
        {"id": 3, "low": 400, "high": 1500, "phase": 0.4},
        {"id": 4, "low": 400, "high": 1500, "phase": 0.4},
        {"id": 5, "low": 300, "high": 1500, "phase": 0.2},
    ]
    motor_seq2 = [
        {"id": 1, "low": 1300, "high": 0, "phase": 0},
        {"id": 2, "low": 200, "high": 1500, "phase": 0.2},
        {"id": 3, "low": 400, "high": 1500, "phase": 0.4},
        {"id": 4, "low": 400, "high": 1500, "phase": 0.4},
        {"id": 5, "low": 300, "high": 1500, "phase": 0.2},
    ]
    # 3. 定义 3 个舵机的轨迹配置 (单位: 角度°)
    servo_seq = [
        {"id": 1, "low": -80.0, "high": -80.0},
        {"id": 2, "low": 0.0, "high": 0.0},
        {"id": 3, "low": -60.0, "high": -60.0},
    ]

    # 4. 定义 3 个气囊通道的轨迹配置
    #    注意：这里的 low/high 仅占位，实际逻辑已硬编码为 0.2/0.5/0.8
    airbag_seq = [
        {"id": 1, "low": 0.2, "high": 0.8, "phase": 0.4},
        {"id": 2, "low": 0.2, "high": 0.2, "phase": 0.0},
        {"id": 3, "low": 0.2, "high": 0.8, "phase": 0.4},
    ]

    period = 4.0   # 完整周期: 4 秒
    dt = 0.02      # 50Hz 更新

    stop_evt = threading.Event()
    try:
        print("[INFO] Start multi-sync motion (Motor + Servo + Airbag), Ctrl+C to stop.")
        ms_sequence_generation(
            ser_motor=ser_m,
            ser_servo=ser_s,
            motor_seq=motor_seq,
            servo_seq=servo_seq,
            airbag_seq=airbag_seq,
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
  # show some details about ~  
    
    
    
    