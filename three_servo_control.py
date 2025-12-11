#!/usr/bin/env python3
# three_servo_control.py
# Function:
#   1) Can be imported as a module and used by teleop_main.py:
#        open_arduino / send_angles / close_arduino
#   2) Can be executed as a standalone script from the command line
#      to control the 3 servos directly.
#
# Examples:
#   1) One-shot send three angles:
#        python three_servo_control.py set -30 40 -100
#
#   2) Use preset gestures (consistent with teleop_main.py):
#        python three_servo_control.py gesture OPEN
#        python three_servo_control.py gesture FIST
#        python three_servo_control.py gesture PINCH
#
#   3) Simple sweep test (sinusoidal motion for one servo):
#        python three_servo_control.py sweep --which 1 --amin -30 --amax 30 --period 2.0
#
#   4) Interactive console (keep serial open, recommended):
#        python three_servo_control.py console  --port /dev/ttyUSB0
#
# Notes:
#   - Default serial port: /dev/ttyACM0, baudrate: 115200.
#     You can override with --port / --baud.
#   - The Arduino sketch (ThreeServo_2.ino) must be able to parse
#     commands in the format: "a1 a2 a3\n".

import serial
import time
import argparse
import math
from typing import Tuple

# ---------- Preset angles for the three servos (per gesture) ----------
# Keep this consistent with SERVO_ANGLES in teleop_main.py.
SERVO_ANGLES = {  # required to be calibrated again
    "FIST":  (-30, 40, -100),
    "OPEN":  (0,   70, -110),
    "PINCH": (-30, 40, -80),
}

# Direction for each servo:
#   +1 means "logical angle increases" = current physical direction.
#   -1 means the servo rotates in the opposite physical direction,
#      so we flip the sign before sending.
# Adjust these based on your actual installation and rotation direction.
DIR = {
    1: -1,   # Servo 1
    2: +1,   # Servo 2
    3: -1,   # Servo 3 (change to -1 if you want to reverse it)
}


# ---------- Basic serial API (for other scripts to use) ----------

def open_arduino(port: str = "/dev/ttyACM1",
                 baudrate: int = 115200,
                 timeout: float = 2.0) -> serial.Serial:
    """
    Open the Arduino serial port for controlling 3 servos.

    Parameters
    ----------
    port : str
        Serial device name, e.g. "/dev/ttyACM0" or "COM3".
    baudrate : int
        Baudrate. Must match the setting in ThreeServo_2.ino.
    timeout : float
        Read timeout in seconds.

    Returns
    -------
    ser : serial.Serial
        Opened serial port object.
    """
    ser = serial.Serial(port=port, baudrate=baudrate, timeout=timeout)
    # Arduino usually resets when the serial port is opened.
    # Wait a bit to let it reboot and print its banner, if any.
    time.sleep(2.0)
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    print(f"[Arduino] opened {port} @ {baudrate}")
    return ser


def _format_angles(a1: float, a2: float, a3: float) -> Tuple[int, int, int]:
    """
    Convert float angles to integer angles (you can add clipping if needed).
    """
    a1i = int(round(a1))
    a2i = int(round(a2))
    a3i = int(round(a3))
    return a1i, a2i, a3i


def send_angles(ser: serial.Serial, a1: float, a2: float, a3: float):
    """
    Send three servo angles to Arduino.

    Logical input (a1, a2, a3) are high-level angles in degrees.
    The actual per-servo direction is determined by DIR.

    Protocol:
        A single line of ASCII text:
            "<a1> <a2> <a3>\\n"
        Example:
            "-30 40 -100\\n"

    The mapping to servo pulses / internal ticks is handled by
    ThreeServo_2.ino on the Arduino side.
    """
    if ser is None or not ser.is_open:
        raise RuntimeError("Serial is not opened. Please call open_arduino() first.")

    # Apply direction correction based on DIR
    a1_corr = DIR[1] * a1
    a2_corr = DIR[2] * a2
    a3_corr = DIR[3] * a3

    a1i, a2i, a3i = _format_angles(a1_corr, a2_corr, a3_corr)
    cmd = f"{a1i} {a2i} {a3i}\n"
    try:
        ser.write(cmd.encode("ascii"))
        ser.flush()
        print(f"[Arduino] send: {cmd.strip()}")
    except Exception as e:
        print("[Arduino] write error:", e)
        return

    # Optional: read back one line as feedback (if Arduino prints something)
    try:
        reply = ser.readline().decode("ascii", errors="ignore").strip()
        if reply:
            print("[Arduino] Reply:", reply)
    except Exception as e:
        print("[Arduino] read error:", e)


def close_arduino(ser: serial.Serial):
    """
    Close the serial port.
    """
    if ser is None:
        return
    try:
        ser.close()
        print("[Arduino] closed.")
    except Exception as e:
        print("[Arduino] close error:", e)


# ---------- Command-line subcommands (for standalone usage) ----------

def _cmd_set(ser: serial.Serial, args):
    """
    Directly set the three servo angles.
    Angles are given as positional arguments: a1 a2 a3.
    """
    send_angles(ser, args.a1, args.a2, args.a3)


def _cmd_gesture(ser: serial.Serial, args):
    """
    Use a preset gesture (FIST / OPEN / PINCH).
    The mapping from gesture name to angles is defined in SERVO_ANGLES.
    """
    name = args.name.upper()
    if name not in SERVO_ANGLES:
        print(f"[gesture] unknown preset: {name}. "
              f"Available: {list(SERVO_ANGLES.keys())}")
        return
    a1, a2, a3 = SERVO_ANGLES[name]
    print(f"[gesture] {name} -> ({a1}, {a2}, {a3})")
    send_angles(ser, a1, a2, a3)


def _cmd_sweep(ser: serial.Serial, args):
    """
    Simple sweep test:
      - One selected servo (which=1/2/3) moves sinusoidally between [amin, amax].
      - The other two servos stay at base1 / base2 / base3.
    Press Ctrl+C to stop.
    """
    which = args.which
    amin = args.amin
    amax = args.amax
    period = max(0.1, args.period)
    dt = max(0.01, args.dt)

    base1, base2, base3 = args.base1, args.base2, args.base3

    print(f"[sweep] which={which}, range=[{amin}, {amax}], "
          f"period={period}, dt={dt}")
    print("[sweep] Press Ctrl+C to stop.")

    t0 = time.time()
    try:
        while True:
            t = time.time() - t0
            # Sinusoidal value in [-1, 1]
            s = math.sin(2 * math.pi * t / period)
            val = (amin + amax) / 2.0 + (amax - amin) / 2.0 * s

            a1, a2, a3 = base1, base2, base3
            if which == 1:
                a1 = val
            elif which == 2:
                a2 = val
            elif which == 3:
                a3 = val

            send_angles(ser, a1, a2, a3)
            time.sleep(dt)
    except KeyboardInterrupt:
        print("\n[sweep] stopped by user.")


# ---------- Interactive console (keep serial open) ----------

def interactive_console(port: str, baud: int):
    """
    Open serial ONCE and provide an interactive console:

        set a1 a2 a3
        gesture OPEN
        gesture FIST
        gesture PINCH
        quit / exit
    """
    try:
        ser = open_arduino(port=port, baudrate=baud)
    except Exception as e:
        print("[ERROR] failed to open serial:", e)
        return

    print()
    print("=== Three-servo Console ===")
    print("Type commands:")
    print("  set a1 a2 a3        -> set 3 servo angles (degrees)")
    print("  gesture NAME        -> FIST / OPEN / PINCH")
    print("  quit / exit         -> close serial and exit")
    print("===========================")

    try:
        while True:
            try:
                line = input("cmd> ").strip()
            except EOFError:
                print()
                break

            if not line:
                continue

            lower = line.lower()
            if lower in ("quit", "exit", "q"):
                print("[INFO] exiting console...")
                break

            # gesture NAME
            if lower.startswith("gesture"):
                parts = line.split()
                if len(parts) != 2:
                    print("Usage: gesture FIST|OPEN|PINCH")
                    continue
                name = parts[1].upper()
                if name not in SERVO_ANGLES:
                    print("Unknown gesture:", name,
                          "Available:", list(SERVO_ANGLES.keys()))
                    continue
                a1, a2, a3 = SERVO_ANGLES[name]
                print(f"[CMD] gesture {name} -> ({a1}, {a2}, {a3})")
                send_angles(ser, a1, a2, a3)
                continue

            # set a1 a2 a3
            if lower.startswith("set"):
                parts = line.split()
                if len(parts) != 4:
                    print("Usage: set a1 a2 a3")
                    continue
                try:
                    a1 = float(parts[1])
                    a2 = float(parts[2])
                    a3 = float(parts[3])
                except ValueError:
                    print("Angles must be numbers.")
                    continue
                print(f"[CMD] set -> ({a1}, {a2}, {a3})")
                send_angles(ser, a1, a2, a3)
                continue

            print("Unknown command. Use: set / gesture / quit")

    finally:
        close_arduino(ser)


def main():
    parser = argparse.ArgumentParser(
        description="Three-servo controller for Arduino (ThreeServo_2.ino)"
    )
    parser.add_argument(
        "--port",
        default="/dev/ttyACM1",
        help="Arduino serial port (default: /dev/ttyACM0)",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=115200,
        help="Baudrate (default: 115200)",
    )

    sub = parser.add_subparsers(dest="cmd", required=True)

    # Subcommand: set (one-shot)
    p_set = sub.add_parser(
        "set",
        help="Set three servo angles directly: set a1 a2 a3",
    )
    p_set.add_argument("a1", type=float, help="Angle for servo 1 (degrees)")
    p_set.add_argument("a2", type=float, help="Angle for servo 2 (degrees)")
    p_set.add_argument("a3", type=float, help="Angle for servo 3 (degrees)")
    p_set.set_defaults(func=_cmd_set)

    # Subcommand: gesture (one-shot)
    p_g = sub.add_parser(
        "gesture",
        help="Use preset gesture angles (FIST / OPEN / PINCH)",
    )
    p_g.add_argument(
        "name",
        type=str,
        help="Gesture name: FIST, OPEN, PINCH (case-insensitive)",
    )
    p_g.set_defaults(func=_cmd_gesture)

    # Subcommand: sweep (one-shot, but long-running)
    p_sw = sub.add_parser(
        "sweep",
        help="Sweep one servo between [amin, amax] in a sine wave",
    )
    p_sw.add_argument(
        "--which",
        type=int,
        choices=[1, 2, 3],
        default=1,
        help="Which servo to sweep (1/2/3)",
    )
    p_sw.add_argument(
        "--amin",
        type=float,
        default=-30.0,
        help="Minimum angle for sweep",
    )
    p_sw.add_argument(
        "--amax",
        type=float,
        default=30.0,
        help="Maximum angle for sweep",
    )
    p_sw.add_argument(
        "--period",
        type=float,
        default=2.0,
        help="Full sweep period in seconds",
    )
    p_sw.add_argument(
        "--dt",
        type=float,
        default=0.05,
        help="Send interval in seconds",
    )
    p_sw.add_argument(
        "--base1",
        type=float,
        default=0.0,
        help="Base angle for servo 1",
    )
    p_sw.add_argument(
        "--base2",
        type=float,
        default=0.0,
        help="Base angle for servo 2",
    )
    p_sw.add_argument(
        "--base3",
        type=float,
        default=0.0,
        help="Base angle for servo 3",
    )
    p_sw.set_defaults(func=_cmd_sweep)

    # Subcommand: console (persistent connection)
    p_console = sub.add_parser(
        "console",
        help="Interactive console, keep serial open (recommended)",
    )
    # console 子命令不需要额外参数，直接使用全局的 --port / --baud

    args = parser.parse_args()

    # console 模式单独处理（内部自己打开/关闭串口）
    if args.cmd == "console":
        interactive_console(args.port, args.baud)
        return

    # 其他子命令：保持原有 one-shot 行为
    ser = None
    try:
        ser = open_arduino(port=args.port, baudrate=args.baud)
        # Dispatch to the corresponding subcommand function
        args.func(ser, args)
    finally:
        close_arduino(ser)


if __name__ == "__main__":
    main()
