# using single serial connection to Arduino Mega to control both servos and airbags
# usage:
# running "python airbag_servo_connection.py", until the UI shows "cmd>" 
# you can input commands like, for example:
#   s 0 0 0          (to set all servos to 0 degree)
#   a 1 0.5 2 0.3    (to set airbag channel 1 to 0.5 level, channel 2 to 0.3 level)
#   show             (to read current status)
#   quit             (to exit)
# note: you can use " ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null "  to find your Arduino port, you can change it in 32 line below if needed.



import serial
import time
import sys

# Logical->physical direction for servos (flip sign if installed reversed)
# +1: keep as-is; -1: invert logical angle before sending
DIR = {
    1: +1,  # Servo 1
    2: +1,  # Servo 2
    3: +1,  # Servo 3
}

PORT = "/dev/ttyUSB0"   # change if your Mega shows as /dev/ttyUSB0
BAUD = 115200
TIMEOUT = 0.5           # read timeout


def open_serial():
    print(f"[INFO] Opening serial: {PORT} @ {BAUD}")
    ser = serial.Serial(PORT, BAUD, timeout=TIMEOUT)

    # Mega resets when USB serial is opened; wait for it to boot.
    time.sleep(2.0)

    # Read boot messages from setup()
    print("[INFO] Reading boot messages (1s)...")
    t_start = time.time()
    while time.time() - t_start < 1.0:
        try:
            line = ser.readline().decode("ascii", errors="ignore").strip()
            if line:
                print("[BOOT]", line)
        except Exception:
            break

    print("[INFO] Serial ready.")
    return ser


def send_and_read(ser, line_to_send):
    """
    Send one line (without newline) and read all replies
    for about 0.5s, printing them.
    """
    # Clear old buffered lines
    ser.reset_input_buffer()

    cmd = line_to_send + "\n"
    try:
        ser.write(cmd.encode("ascii"))
        ser.flush()
        print(f"[SEND] {line_to_send}")
    except Exception as e:
        print("[ERROR] write failed:", e)
        return

    t_start = time.time()
    got_any = False
    while time.time() - t_start < 0.5:
        try:
            reply = ser.readline().decode("ascii", errors="ignore").strip()
        except Exception as e:
            print("[ERROR] reading:", e)
            break
        if reply:
            got_any = True
            print("[REPLY]", reply)

    if not got_any:
        print("[REPLY] (no data)")


def main():
    try:
        ser = open_serial()
    except Exception as e:
        print("[ERROR] Failed to open serial:", e)
        sys.exit(1)

    print()
    print("=== Mega Console (Servo + Airbag) ===")
    print("Commands:")
    print("  servo a1 a2 a3            -> control 3 servos (deg)")
    print("  air ch1 lvl1 [ch2 lvl2]   -> control airbags, lvl in [0,1]")
    print("  show                      -> read one line of current status")
    print("  quit / exit               -> close serial and exit")
    print("=====================================")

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
                print("[INFO] Exiting console...")
                break

            if lower == "show":
                send_and_read(ser,"SHOW")
                continue

            # servo command
            if lower.startswith("servo") or lower.startswith("s"):
            # if lower.startswith("servo") :
                parts = line.split()
                # if parts[0].lower()=="s":
                #     parts=["servo"]+parts[1:]
                if len(parts) != 4:
                    print("Usage: servo a1 a2 a3")
                    continue
                try:
                    a1 = float(parts[1])
                    a2 = float(parts[2])
                    a3 = float(parts[3])
                except ValueError:
                    print("Angles must be numbers.")
                    continue
                # Apply direction mapping so logical angles can be flipped per servo
                a1 = DIR.get(1, 1) * a1
                a2 = DIR.get(2, 1) * a2
                a3 = DIR.get(3, 1) * a3
                # protocol: S a1 a2 a3
                proto = f"S {a1:.2f} {a2:.2f} {a3:.2f}"
                send_and_read(ser, proto)
                continue

            # air command
            # if lower.startswith("air") :
            if lower.startswith("air") or lower.startswith("a"):
                parts = line.split()
                # if parts[0].lower()=="a":
                #     parts=["air"]+parts[1:]
                if len(parts) < 3 or len(parts[1:]) % 2 != 0:
                    print("Usage: air ch1 lvl1 [ch2 lvl2 ...]")
                    continue

                tokens = []
                # parts[1:] are ch,lvl,ch,lvl...
                ok = True
                for i in range(1, len(parts), 2):
                    try:
                        ch = int(parts[i])
                        lvl = float(parts[i+1])
                    except (ValueError, IndexError):
                        print("Channel must be int, level must be float.")
                        ok = False
                        break
                    if ch < 1 or ch > 3:
                        print(f"Channel out of range: {ch}")
                        ok = False
                        break
                    if lvl < 0.0 or lvl > 1.0:
                        print(f"Level out of [0,1], clipping: {lvl}")
                        lvl = max(0.0, min(1.0, lvl))
                    tokens.append(str(ch))
                    tokens.append(f"{lvl:.3f}")

                if not ok:
                    continue

                # protocol: A ch1 lvl1 ch2 lvl2 ...
                proto = "A " + " ".join(tokens)
                send_and_read(ser, proto)
                continue

            print("Unknown command. Use: servo / air / show / quit")

    finally:
        try:
            ser.close()
            print("[INFO] Serial closed.")
        except Exception:
            pass


if __name__ == "__main__":
    main()
