#!/usr/bin/env python3
# sync_coordinated_motion.py
#
# 一键同步：先把 3 个气囊目标值固定到 0.1，
# 然后让因时电机 2/4 与舵机 2 同步往返（3s 下行 2000->0 / 200->0，3s 上行 0->2000 / 0->200）。
# 因时电机 1/3/5 与舵机 1/3 保持不动（舵机固定 0°，电机不发命令）。
#
# 用法示例：
#   python sync_coordinated_motion.py               # 使用默认串口 & 做 1 个来回
#   python sync_coordinated_motion.py --cycles -1   # 持续往返，Ctrl+C 停止
#   python sync_coordinated_motion.py --hand-port COM7 --servo-port COM3 --airbag-port COM8
#
# 依赖：pyserial；需与 hand_control.py / three_servo_control.py 同目录。

import argparse
import time
import serial

import hand_control as hc
import three_servo_control as tsc


def set_airbags_once(port: str, baud: int, level: float = 0.1, timeout: float = 2.0):
    """
    将 3 路气囊目标值设为同一个 level（默认 0.3），发送一次即可。
    协议沿用 set_airbag_targets.py：`1 lvl 2 lvl 3 lvl\\n`
    """
    tokens = ["1", f"{level:.3f}", "2", f"{level:.3f}", "3", f"{level:.3f}"]
    cmd = " ".join(tokens) + "\n"
    print(f"[AIRBAG] open {port} @ {baud}, set all -> {level:.3f}")
    ser = serial.Serial(port, baud, timeout=timeout)
    time.sleep(2.0)  # 给 Arduino Mega 复位时间

    ser.reset_input_buffer()
    ser.write(cmd.encode("ascii"))
    ser.flush()

    # 读一行反馈（如果有）
    try:
        reply = ser.readline().decode("ascii", errors="ignore").strip()
        if reply:
            print("[AIRBAG] reply:", reply)
    except Exception as e:
        print("[AIRBAG] read error:", e)

    ser.close()
    print("[AIRBAG] done.")


def linear_phase(t: float, period: float) -> float:
    """
    返回 [0,1] 线性相位，t>=period 时钳制为 1.0。
    """
    return min(1.0, max(0.0, t / period))


def ramp_once(hand_ser, servo_ser, period: float, dt: float):
    """
    以 period 秒完成一次下行（2000->0 / 200->0），再以 period 秒完成上行（0->2000 / 0->200）。
    hand_ser: RS485 因时电机串口；只发 2/4 两路的广播随动。
    servo_ser: Arduino 舵机串口；舵机 1/3 固定 0°，舵机 2 随动。
    """
    # 下行：2000->0, 200->0
    t0 = time.time()
    while True:
        phase = linear_phase(time.time() - t0, period)
        motor_pos = int(round(2000 * (1.0 - phase)))
        servo_ang = 200.0 * (1.0 - phase)
        hc.broadcast_positions(hand_ser, [(2, motor_pos), (4, motor_pos)], mode="follow")
        tsc.send_angles(servo_ser, 0.0, servo_ang, 0.0)
        if phase >= 1.0:
            break
        time.sleep(dt)

    # 上行：0->2000, 0->200
    t0 = time.time()
    while True:
        phase = linear_phase(time.time() - t0, period)
        motor_pos = int(round(2000 * phase))
        servo_ang = 200.0 * phase
        hc.broadcast_positions(hand_ser, [(2, motor_pos), (4, motor_pos)], mode="follow")
        tsc.send_angles(servo_ser, 0.0, servo_ang, 0.0)
        if phase >= 1.0:
            break
        time.sleep(dt)


def main():
    ap = argparse.ArgumentParser(description="同步驱动：气囊固定 0.1，因时 2/4 与舵机 2 同步往返。")
    ap.add_argument("--hand-port", default="/dev/ttyUSB1", help="因时电机串口，默认 /dev/ttyUSB1")
    ap.add_argument("--hand-baud", type=int, default=921600, help="因时电机波特率，默认 921600")
    ap.add_argument("--servo-port", default="/dev/ttyUSB0", help="3 舵机串口 (Arduino)，默认 /dev/ttyACM1")
    ap.add_argument("--servo-baud", type=int, default=115200, help="3 舵机波特率，默认 115200")
    ap.add_argument("--airbag-port", default=None, help="气囊 Arduino 串口，默认同 --servo-port；如需独立，显式填写")
    ap.add_argument("--airbag-baud", type=int, default=115200, help="气囊波特率，默认 115200")
    ap.add_argument("--period", type=float, default=3.0, help="单程时间（秒），默认 3.0（下行 3s + 上行 3s 共 6s）")
    ap.add_argument("--dt", type=float, default=0.02, help="发送周期（秒），默认 0.02")
    ap.add_argument("--cycles", type=int, default=1, help="往返次数，-1 表示无限循环")
    ap.add_argument("--skip-enable", action="store_true", help="跳过对因时电机 1~5 的上使能")
    ap.add_argument("--skip-airbag", action="store_true", help="跳过气囊固定 0.1")
    args = ap.parse_args()

    # 补上 airbag_port 缺省=servo_port 的逻辑
    airbag_port = args.airbag_port or args.servo_port

    # 1) 气囊固定到 0.1
    if not args.skip_airbag:
        try:
            set_airbags_once(airbag_port, args.airbag_baud, level=0.8)
        except Exception as e:
            print("[AIRBAG] error:", e)

    # 2) 打开因时电机串口
    hand_ser = hc.openSerial(args.hand_port, args.hand_baud)
    print(f"[HAND] opened {args.hand_port} @ {args.hand_baud}")
    if not args.skip_enable:
        for mid in [1, 2, 3, 4, 5]:
            hc.enable(hand_ser, mid)
            time.sleep(0.01)
        print("[HAND] enable done for 1~5")

    # 3) 打开舵机 Arduino 串口
    servo_ser = tsc.open_arduino(port=args.servo_port, baudrate=args.servo_baud)

    # 4) 预置到起始姿态：电机 3/4=2000，舵机 (0,200,0)
    hc.broadcast_positions(hand_ser, [(3, 2000), (4, 2000)], mode="pos")
    tsc.send_angles(servo_ser, 0.0, 200.0, 0.0)
    print("[SYNC] preset: motor3/4=2000, servo=(0,200,0)")

    # 5) 同步循环
    cycle = 0
    try:
        while args.cycles < 0 or cycle < args.cycles:
            cycle += 1
            print(f"[SYNC] cycle {cycle}")
            ramp_once(hand_ser, servo_ser, period=args.period, dt=args.dt)
    except KeyboardInterrupt:
        print("\n[SYNC] stopped by user")
    finally:
        try:
            hand_ser.close()
            print("[HAND] serial closed.")
        except Exception:
            pass
        try:
            tsc.close_arduino(servo_ser)
        except Exception:
            pass


if __name__ == "__main__":
    main()
