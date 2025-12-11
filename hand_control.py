# -*- coding: utf-8 -*-
# 树莓派 Linux 版：去除 msvcrt；默认串口 /dev/ttyUSB1；命令行参数控制
# 用法示例：
#   1) 上使能（1~5）：      python hand_control.py enable
#   2) 急停（1~5）：        python hand_control.py estop
#   3) 定位到 1800：        python hand_control.py origin --target 1800
#   4) 编舞随动（抓握）：   python hand_control.py dance --mode catch --period 1.0
#   5) 单次广播定位：       python hand_control.py pos 1:1200 2:1500 3:800
#   6) 单次随动广播：       python hand_control.py follow 1:900 2:1200 3:1500
#
# 运行时 Ctrl+C 可中断 dance 循环；退出自动关闭串口。

import serial, time, math, threading, sys, argparse
from typing import List, Tuple
from typing import List, Tuple, Dict, Any, Optional

# =========== 基础串口与工具 ===========
def openSerial(port: str, baudrate: int):
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baudrate
    ser.bytesize = 8
    ser.parity   = 'N'
    ser.stopbits = 1
    ser.timeout  = 0.02
    ser.open()
    return ser

def _checksum(arr: List[int]) -> int:
    return sum(arr) & 0xFF  # 除帧头外的所有字节低8位和

def _send(ser: serial.Serial, arr: List[int]):
    ser.write(bytearray(arr))

# =========== 单控常用命令 ===========
def enable(ser: serial.Serial, id: int = 1):
    """上使能：55 AA 03 ID 04 00 04 CS"""
    f = [0x55,0xAA,0x03,id,0x04,0x00,0x04,0x00]
    f[-1] = _checksum(f[2:-1])
    _send(ser, f)

def estop(ser: serial.Serial, id: int = 1):
    """急停：55 AA 03 ID 04 00 23 CS"""
    f = [0x55,0xAA,0x03,id,0x04,0x00,0x23,0x00]
    f[-1] = _checksum(f[2:-1])
    _send(ser, f)

def pause(ser: serial.Serial, id: int = 1):
    """暂停：55 AA 03 ID 04 00 14 CS"""
    f = [0x55,0xAA,0x03,id,0x04,0x00,0x14,0x00]
    f[-1] = _checksum(f[2:-1])
    _send(ser, f)

def move_pos(ser: serial.Serial, id: int = 1, pos: int = 1000):
    """单控-定位模式(无反馈)：CMD=0x03, Index=0x37, pos(0~2000,小端)"""
    pos = max(0, min(2000, int(pos)))
    lo, hi = pos & 0xFF, (pos>>8) & 0xFF
    f = [0x55,0xAA,0x04,id,0x03,0x37,lo,hi,0x00]
    f[-1] = _checksum(f[2:-1])
    _send(ser, f)

# =========== 广播封装 ===========
def broadcast_positions(ser: serial.Serial, id_pos_pairs: List[Tuple[int,int]], mode='pos'):
    """
    广播N个电机的目标位置。
    mode='pos' -> 广播定位 CMD=0xF2
    mode='follow' -> 广播随动 CMD=0xF3（需固定周期反复发送）
    id_pos_pairs: [(id, pos), ...]  0<=pos<=2000
    """
    assert 1 <= len(id_pos_pairs) <= 15
    cmd = 0xF2 if mode=='pos' else 0xF3
    payload = [0xFF, cmd]
    for mid, p in id_pos_pairs:
        p = max(0, min(2000, int(p)))
        lo, hi = p & 0xFF, (p>>8) & 0xFF
        payload += [int(mid) & 0xFF, lo, hi]
    length = 1 + 3*len(id_pos_pairs)  # Len=1+3*N
    frame = [0x55,0xAA, length] + payload + [0x00]
    frame[-1] = _checksum(frame[2:-1])
    _send(ser, frame)

# =========== 协同随动：五电机同步循环 ===========

def play_broadcast_loop(
    ser: serial.Serial,
    sequence: List[Dict[str, Any]],
    period_s: float = 2.0,
    dt: float = 0.02,
    dwell_s: float = 0.0,  # 先保留这个参数，但本版不使用
    stop_evt: Optional[threading.Event] = None,
):
    """
    只控制因时电机的循环:
      - 轨迹与 ms_sequence_generation 中 motor 部分保持一致
      - period_s: 完整一次 high -> low -> high 的周期时间 (秒)
      - 每个电机可设置 phase ∈ [0,1)，表示在整个周期中的相位偏移
      - 轨迹为三角波匀速往返 (不再使用 S 曲线 / sin / going_up 标志)

    sequence: 列表，每个元素形如:
        {
            "id":   1,        # 电机 ID
            "low":  1200,     # low 位置
            "high": 1800,     # high 位置
            "phase": 0.0,     # 可选, 0~1, 相位偏移
        }
    """

    if period_s <= 0:
        period_s = 1e-6

    t0 = time.monotonic()

    while stop_evt is None or not stop_evt.is_set():
        # 归一化时间 [0,1)，表示在一个 period_s 内的位置
        t = time.monotonic() - t0
        u_base = (t / period_s) % 1.0  # 0~1

        pairs: List[Tuple[int, int]] = []

        for cfg in sequence:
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
            pairs.append((int(cfg["id"]), pos))

        # 广播随动命令
        broadcast_positions(ser, pairs, mode="follow")

        time.sleep(dt)


# def s_curve(phase: float) -> float:
#     """光滑S形：0->1"""
#     return 0.5 - 0.5 * math.cos(math.pi * max(0.0, min(1.0, phase)))

# def play_broadcast_loop(ser, sequence, period_s=1.5, dt=0.02, dwell_s=0.0, stop_evt: threading.Event=None):
#     """
#     统一三角波相位：所有电机同频(由 period_s 决定)，相位仅做平移(phase)，
#     往返由三角波 tri=0→1→0 实现，不再使用 going_up/端点翻转。
#     注：此版不做端点停留；如需每指独立的端点停留，可再加“逐指 dwell”逻辑。
#     """
#     t = 0.0
#     while stop_evt is None or not stop_evt.is_set():
#         pairs = []
#         for cfg in sequence:
#             lo, hi = cfg["low"], cfg["high"]
#             phase_off = cfg.get("phase", 0.0) % 1.0   # 0~1 相位平移

#             # 统一三角波相位（周期=2*period_s）：u∈[0,2)
#             u   = (t / period_s + phase_off+1) % 2.0
#             tri = 1.0 - abs(1.0 - u)                 # 0→1→0

#             # 用S形包络平滑速度起止（可直接用 tri 替换成线性插值：s=tri）
#             s = s_curve(tri)

#             pos = int(round(lo + (hi - lo) * s))
#             pairs.append((cfg["id"], pos))

#         broadcast_positions(ser, pairs, mode='follow')
#         time.sleep(dt)
#         t += dt

low_value= 100
high_value=2000
def dance(ser, mode="catch", period=0.5, dt=0.02, dwell=0.10, stop_evt: threading.Event=None):
    """
    五指“编舞”示例
    mode="catch" 抓握；mode="run" 跑动(两侧小幅摆)；mode="wave" 波浪(依次错峰)
    """
    if mode == "catch":
        seq = [
            # {"id":1, "low":low_value, "high":high_value, "phase":0.00},
            # {"id":2, "low":low_value, "high":high_value, "phase":0.00},
            # {"id":3, "low":low_value, "high":high_value, "phase":0.00},\8                                                                                 s
    
            {"id":4, "low":low_value, "high":high_value, "phase":0.00},
            # {"id":5, "low":low_value, "high":high_value, "phase":0.00},
        ]
    elif mode == "run0":
        seq = [
                {"id": 1, "low": 700, "high": 700, "phase": 0.0},
                {"id": 2, "low": 200, "high": 1500, "phase": 0.6},
                {"id": 3, "low": 400, "high": 1500, "phase": 0.4},
                {"id": 4, "low": 400, "high": 1500, "phase": 0.15},
                {"id": 5, "low": 300, "high": 1500, "phase": 0.0},
            ]
    elif mode =="run1":
        seq = [
                {"id": 1, "low": 0, "high": 1300, "phase": 0},
                {"id": 2, "low": 200, "high": 1500, "phase": 0.6},
                {"id": 3, "low": 400, "high": 1500, "phase": 0.4},
                {"id": 4, "low": 400, "high": 1500, "phase": 0.15},
                {"id": 5, "low": 300, "high": 1500, "phase": 0.0},
            ]
    elif mode == "run2":
        seq = [
                {"id": 1, "low": 700, "high": 700, "phase": 0.0},
                {"id": 2, "low": 200, "high": 1300, "phase": 0.7},
                {"id": 3, "low": 400, "high": 1300, "phase": 0.0},
                {"id": 4, "low": 400, "high": 1300, "phase": 0.0},
                {"id": 5, "low": 300, "high": 1300, "phase": 0.7},
            ]
    elif mode == "wave":
        seq = [ 
            {"id":1, "low":200, "high":1200, "phase":0.5},
            {"id":2, "low":200, "high":1200, "phase":0.4},
            {"id":3, "low":200, "high":1200, "phase":0.3},
            {"id":4, "low":200, "high":1200, "phase":0.2},
            {"id":5, "low":200, "high":1200, "phase":0.1},
        ]
    else:
        print("[dance] unknown mode:", mode)
        return

    print(f"[dance] mode={mode}, period={period}s", flush=True)
    # 关键：把 stop_evt 传给播放循环，这样按 's'/'q' 才能即时停
    play_broadcast_loop(ser, seq, period_s=period, dt=dt, dwell_s=dwell, stop_evt=stop_evt)


def origin(ser: serial.Serial, ids=(1,2,3,4,5), target=2000):
    """广播定位：把指定 IDs 统一定位到 target"""
    id_pos = [(i, target) for i in ids]
    broadcast_positions(ser, id_pos, mode='pos')  # CMD=0xF2

# =========== CLI 入口 ===========
def parse_id_pos_list(items: List[str]) -> List[Tuple[int,int]]:
    """
    解析形如 ["1:1200", "2:900"] 的列表为 [(1,1200),(2,900)]
    """
    out = []
    for it in items:
        if ':' not in it:
            raise ValueError(f"格式错误：{it}（应为 ID:POS）")
        sid, spos = it.split(':', 1)
        out.append((int(sid), int(spos)))
    return out

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Hand controller (Linux/Raspberry Pi)")
    ap.add_argument("--port", default="/dev/ttyUSB0", help="串口设备路径，默认 /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=921600, help="波特率，D型默认 921600（RS-485 常用 115200）")

    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("enable", help="逐个上使能（ID 1~5）")
    sub.add_parser("estop", help="逐个急停（ID 1~5）")

    p_origin = sub.add_parser("origin", help="广播定位到同一位置（默认1800）")
    p_origin.add_argument("--target", type=int, default=2000)

    p_pos = sub.add_parser("pos", help="一次性广播定位（CMD=F2）")
    p_pos.add_argument("pairs", nargs="+", help="形如 ID:POS，例如 1:1200 2:900")

    p_follow = sub.add_parser("follow", help="一次性广播随动（CMD=F3），需循环调用才会动")
    p_follow.add_argument("pairs", nargs="+", help="形如 ID:POS，例如 1:900 2:1200")

    p_dance = sub.add_parser("dance", help="编舞随动循环（Ctrl+C 停止）")
    p_dance.add_argument("--mode", choices=["catch","run0","run1","run2","wave"], default="catch")
    p_dance.add_argument("--period", type=float, default=1.0)
    p_dance.add_argument("--dt", type=float, default=0.02)
    p_dance.add_argument("--dwell", type=float, default=0.0)

    args = ap.parse_args()

    ser = openSerial(args.port, args.baud)
    try:
        if args.cmd == "enable":
            for mid in [1,2,3,4,5]:
                enable(ser, mid); time.sleep(0.01)
            print("[enable] done for IDs 1~5")

        elif args.cmd == "estop":
            for mid in [1,2,3,4,5]:
                estop(ser, mid); time.sleep(0.005)
            print("[estop] sent for IDs 1~5")

        elif args.cmd == "origin":
            origin(ser, ids=(1,2,3,4,5), target=args.target)
            print(f"[origin] broadcast pos={args.target} for IDs 1~5")

        elif args.cmd == "pos":
            pairs = parse_id_pos_list(args.pairs)
            broadcast_positions(ser, pairs, mode='pos')
            print(f"[pos] sent: {pairs}")

        elif args.cmd == "follow":
            pairs = parse_id_pos_list(args.pairs)
            broadcast_positions(ser, pairs, mode='follow')
            print(f"[follow] sent once: {pairs}  (提示：随动需循环发送才有动作)")

        elif args.cmd == "dance":
            stop_evt = threading.Event()
            try:
                print("[dance] start… (Ctrl+C 停止)")
                dance(ser, mode=args.mode, period=args.period, dt=args.dt, dwell=args.dwell, stop_evt=stop_evt)
            except KeyboardInterrupt:
                stop_evt.set()
                print("\n[dance] stopped by user")

    finally:
        ser.close()
        print(">> Serial closed.")
