# teleop_main.py
import cv2
import mediapipe as mp
import time
from collections import deque

import hand_control as hc          # 你原来的五指因时电机控制
from gestures import classify_gesture
import new_handpostrue.three_servo_control as tsc  # 刚才新建的 3 舵机控制


# ---------- 五指电机预设姿态 ----------

MOTOR_IDS = [1, 2, 3, 4, 5]

# 手势 -> 每根手指的“绝对位置值”
# 你给出的需求：
#   OPEN : 所有指 = 2000（完全伸直）
#   FIST : 所有指 = 200  （完全弯曲/安全极限）
#   PINCH: 这里示例：1,2,3 = 840，4,5 = 2000（你可以按需要调整）
POSE_TABLE = {
    "OPEN":  [2000, 2000, 2000, 2000, 2000],
    "FIST":  [200, 200, 200, 200, 200],
    "PINCH": [200, 2000, 200, 2000, 2000],
}


def pose_to_positions(pose_name):
    """
    直接从 POSE_TABLE 中取出绝对位置。
    返回: [(id, pos), ...]
    """
    positions = POSE_TABLE.get(pose_name)
    if positions is None:
        return []
    pairs = []
    for mid, pos in zip(MOTOR_IDS, positions):
        pairs.append((mid, int(pos)))
    return pairs


def send_pose(ser, pose_name):
    """
    向五指因时电机发送某个预设姿态
    """
    pairs = pose_to_positions(pose_name)
    if not pairs:
        return
    hc.broadcast_positions(ser, pairs, mode='pos')
    print(f"[ROBOT] -> {pose_name}: {pairs}", flush=True)


# ---------- 三个舵机的预设角度 ----------

# 手势 -> (angle1, angle2, angle3)
# 你给出的需求：
# FIST  -> -30   40   -100
# OPEN  -> 0     70   -110
# PINCH -> -30   40   -80
SERVO_ANGLES = {
    "FIST":  (-30, 40, -100),
    "OPEN":  (0, 70, -110),
    "PINCH": (-30, 40, -80),
}


# ---------- 手势平滑（状态机） ----------

class GestureSmoother:
    def __init__(self, window_size=7, min_ratio=0.7):
        self.window = deque(maxlen=window_size)
        self.stable_gesture = "UNKNOWN"
        self.min_ratio = min_ratio

    def update(self, g):
        self.window.append(g)
        if len(self.window) < self.window.maxlen:
            return self.stable_gesture, False

        # 统计出现次数
        counts = {}
        for x in self.window:
            counts[x] = counts.get(x, 0) + 1

        # 找最多的手势
        gesture_major = max(counts, key=counts.get)
        ratio = counts[gesture_major] / len(self.window)

        changed = False
        if ratio >= self.min_ratio and gesture_major != self.stable_gesture:
            self.stable_gesture = gesture_major
            changed = True

        return self.stable_gesture, changed


# ---------- 主程序 ----------

def main():
    # 1. 打开五指驱动板串口 & 上使能
    hand_port = "/dev/ttyUSB1"   # 如有需要改成你的 RS485 设备名
    hand_baud = 921600
    hand_ser = hc.openSerial(hand_port, hand_baud)
    print(f"[SERIAL] Hand opened {hand_port} @ {hand_baud}")

    print("[SERIAL] enabling motors 1~5 ...")
    for mid in MOTOR_IDS:
        hc.enable(hand_ser, mid)
        time.sleep(0.01)
    print("[SERIAL] enable done")

    # 可选：初始张开手
    send_pose(hand_ser, "OPEN")

    # 2. 打开 Arduino 串口（3 个舵机）
    arduino_port = "/dev/ttyUSB0"   # 根据实际情况修改
    arduino_baud = 115200
    arduino_ser = tsc.open_arduino(arduino_port, arduino_baud)

    # 3. 初始化 MediaPipe Hands 和 OpenCV
    mp_hands = mp.solutions.hands
    mp_drawing = mp.solutions.drawing_utils

    hands = mp_hands.Hands(
        static_image_mode=False,
        max_num_hands=1,
        min_detection_confidence=0.5,
        min_tracking_confidence=0.5
    )

    cap = cv2.VideoCapture(0)  # 默认 /dev/video0，若有多个摄像头可改 1、2
    if not cap.isOpened():
        print("[ERROR] Cannot open camera")
        return

    smoother = GestureSmoother(window_size=7, min_ratio=0.7)

    print("[INFO] Press 'q' to quit.")

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                print("[WARN] Failed to grab frame")
                break

            # 水平翻转让画面更像镜子
            frame = cv2.flip(frame, 1)

            # BGR -> RGB
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

            # 送入 MediaPipe
            result = hands.process(rgb)

            current_gesture = "UNKNOWN"
            if result.multi_hand_landmarks:
                hand_landmarks = result.multi_hand_landmarks[0]

                # 可视化关键点
                mp_drawing.draw_landmarks(
                    frame,
                    hand_landmarks,
                    mp_hands.HAND_CONNECTIONS
                )

                # 转成 2D 归一化坐标列表
                norm_lms = [(lm.x, lm.y) for lm in hand_landmarks.landmark]

                # 分类手势
                current_gesture = classify_gesture(norm_lms)

            # 更新平滑器
            stable_gesture, changed = smoother.update(current_gesture)

            # 若稳定手势发生变化且是我们关心的三种之一，就驱动机械手和3舵机
            if changed and stable_gesture in ["OPEN", "FIST", "PINCH"]:
                print(f"[GESTURE] Stable -> {stable_gesture}")
                # 五指线驱动
                send_pose(hand_ser, stable_gesture)
                # 三个舵机
                if stable_gesture in SERVO_ANGLES:
                    a1, a2, a3 = SERVO_ANGLES[stable_gesture]
                    tsc.send_angles(arduino_ser, a1, a2, a3)

            # 在画面上显示
            text = f"Gesture: {current_gesture} | Stable: {stable_gesture}"
            cv2.putText(frame, text, (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

            cv2.imshow("Hand Teleop", frame)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break

    finally:
        cap.release()
        cv2.destroyAllWindows()

        # 急停并关闭串口
        print("[SERIAL] estop all motors...")
        for mid in MOTOR_IDS:
            try:
                hc.estop(hand_ser, mid)
                time.sleep(0.005)
            except Exception as e:
                print("[SERIAL] estop error:", e)

        try:
            hand_ser.close()
            print("[SERIAL] Hand serial closed.")
        except Exception as e:
            print("[SERIAL] hand close error:", e)

        tsc.close_arduino(arduino_ser)


if __name__ == "__main__":
    main()
