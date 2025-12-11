#!/usr/bin/env python3
# set_airbag_targets.py
#
# Send target level commands from Raspberry Pi to Arduino Mega
# controlling 3 airbag channels.

import sys
import time
import serial
import argparse

def main():
    ap = argparse.ArgumentParser(
        description="Set target levels for 3-channel airbag controller (Arduino)."
    )
    ap.add_argument(
        "args",
        nargs="+",
        help="Pairs of <ch> <level>, e.g. 1 0.5 2 0.3 3 0.4",
    )
    ap.add_argument(
        "--port",
        default="/dev/ttyUSB0",   # 如果你的板子是 /dev/ttyACM0 就改这里
        help="Serial device for Arduino (default: /dev/ttyUSB0)",
    )
    ap.add_argument(
        "--baud",
        type=int,
        default=115200,
        help="Baudrate (default: 115200)",
    )
    ap.add_argument(
        "--timeout",
        type=float,
        default=2.0,
        help="Serial read timeout (seconds, default: 2.0)",
    )

    args_ns = ap.parse_args()

    # 检查参数数量：必须是偶数个（ch level ch level ...）
    if len(args_ns.args) % 2 != 0:
        print("[ERROR] You must provide an even number of arguments: <ch> <level> ...")
        print("Example: 1 0.5 2 0.3 3 0.4")
        sys.exit(1)

    pairs = []
    for i in range(0, len(args_ns.args), 2):
        ch_str = args_ns.args[i]
        lvl_str = args_ns.args[i+1]
        try:
            ch = int(ch_str)
            lvl = float(lvl_str)
        except ValueError:
            print(f"[ERROR] Invalid pair: {ch_str} {lvl_str}")
            sys.exit(1)
        if ch < 1 or ch > 3:
            print(f"[WARN] Channel out of range (1~3): {ch}, skipping")
            continue
        if not (0.0 <= lvl <= 1.0):
            print(f"[WARN] Level out of range (0.0~1.0): {lvl}, clipping")
            lvl = max(0.0, min(1.0, lvl))
        pairs.append((ch, lvl))

    if not pairs:
        print("[ERROR] No valid channel/level pairs to send.")
        sys.exit(1)

    # 组装命令行
    tokens = []
    for ch, lvl in pairs:
        tokens.append(str(ch))
        tokens.append(f"{lvl:.3f}")
    cmd = " ".join(tokens) + "\n"

    print(f"[INFO] Opening serial: {args_ns.port} @ {args_ns.baud}")
    ser = serial.Serial(args_ns.port, args_ns.baud, timeout=args_ns.timeout)

    # 关键：给 Arduino 足够时间完成 reset + setup()
    time.sleep(2.0)

    # 尝试读取几行启动信息（非必须，但有助于确认连通性）
    print("[INFO] Reading boot messages (if any)...")
    boot_lines = []
    t_start = time.time()
    while time.time() - t_start < 1.0:  # 读 1s 左右
        try:
            line = ser.readline().decode("ascii", errors="ignore").strip()
            if line:
                boot_lines.append(line)
        except Exception:
            break

    for line in boot_lines:
        print("[BOOT]", line)

    print(f"[SEND] {cmd.strip()}")
    ser.write(cmd.encode("ascii"))

    # 这时 Arduino 应该已经在 loop() 里，handleSerialCommand 会回一行 [CMD] ...
    try:
        reply = ser.readline().decode("ascii", errors="ignore").strip()
        if reply:
            print(f"[REPLY] {reply}")
        else:
            print("[REPLY] (no data)")
    except Exception as e:
        print("[ERROR] reading reply:", e)

    ser.close()
    print("[INFO] Serial closed.")

if __name__ == "__main__":
    main()
