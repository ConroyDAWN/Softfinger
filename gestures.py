# gestures.py
import numpy as np

# ---------- ���ߺ���������н� ----------

def angle_3pts(p1, p2, p3):
    """
    �������� p1-p2-p3 �ļнǣ�������0~180��
    p1,p2,p3: (x,y)
    """
    v1 = np.array(p1) - np.array(p2)
    v2 = np.array(p3) - np.array(p2)
    denom = (np.linalg.norm(v1) * np.linalg.norm(v2) + 1e-6)
    cosang = np.dot(v1, v2) / denom
    cosang = np.clip(cosang, -1.0, 1.0)
    angle = np.degrees(np.arccos(cosang))
    return float(angle)

def is_straight(angle, th=160):
    """�ǶȽӽ� 180�� ��Ϊ��ֱ"""
    return angle > th

def is_bent(angle, th=100):
    """�ǶȽ�С��Ϊ��������"""
    return angle < th

# ---------- �ֳߴ� & ���� ----------

def get_hand_size(norm_lms):
    """
    ����(0)����ָMCP(9)�ľ�����Ϊ�ֵĳ߶ȣ��ڹ�һ�������
    norm_lms: [(x,y), ...]  21��
    """
    wrist = np.array(norm_lms[0])
    mid_mcp = np.array(norm_lms[9])
    return float(np.linalg.norm(mid_mcp - wrist) + 1e-6)

# ---------- �Ƕ���ȡ ----------

def compute_finger_angles(norm_lms):
    """
    ���룺21���ؼ���� 2D ��һ�����꣨[(x,y), ...]��
    �����һ�� dict:
      {
        "thumb": angle_thumb,
        "index": angle_index,
        "middle": angle_middle,
        "ring": angle_ring,
        "pinky": angle_pinky,
      }
    �Ƕȵ�λ����
    """
    l = norm_lms
    if len(l) < 21:
        return None

    angles = {}
    # MediaPipe ���:
    # Ĵָ: 1,2,3,4��ʳָ: 5,6,7,8����ָ:9,10,11,12������:13,14,15,16��Сָ:17,18,19,20

    # Ĵָ: �� 2-3-4
    angles["thumb"]  = angle_3pts(l[2],  l[3],  l[4])
    # ʳָ: 5-6-7
    angles["index"]  = angle_3pts(l[5],  l[6],  l[7])
    # ��ָ: 9-10-11
    angles["middle"] = angle_3pts(l[9],  l[10], l[11])
    # ����: 13-14-15
    angles["ring"]   = angle_3pts(l[13], l[14], l[15])
    # Сָ: 17-18-19
    angles["pinky"]  = angle_3pts(l[17], l[18], l[19])

    return angles

# ---------- �����ж� ----------

def classify_gesture(norm_lms):
    """
    ���룺21��2D��һ������ [(x,y), ...]
    ������ַ��� "OPEN" / "FIST" / "PINCH" / "UNKNOWN"
    """
    if norm_lms is None or len(norm_lms) < 21:
        return "UNKNOWN"

    angles = compute_finger_angles(norm_lms)
    if angles is None:
        return "UNKNOWN"

    thumb  = angles["thumb"]
    index  = angles["index"]
    middle = angles["middle"]
    ring   = angles["ring"]
    pinky  = angles["pinky"]

    # �ִ�С & Ĵָ-ʳָ����
    hand_size = get_hand_size(norm_lms)
    thumb_tip = np.array(norm_lms[4])
    index_tip = np.array(norm_lms[8])
    dist_thumb_index = float(np.linalg.norm(thumb_tip - index_tip))
    norm_dist = dist_thumb_index / hand_size

    # --------- ���� PINCH ---------

    cond_thumb_active = thumb < 160      # Ĵָ��Ҫ��ȫ�쿪
    cond_index_active = index < 150      # ʳָҲ��΢��һ��
    cond_pinch_distance = norm_dist < 0.3  # Ĵָʳָָ��ܽ�

    # ������ָ��Ҫ��ȭͷ��ô��
    not_fist_others = (middle > 110 and ring > 110 and pinky > 110)

    if cond_thumb_active and cond_index_active and cond_pinch_distance and not_fist_others:
        return "PINCH"

    # --------- ���� FIST ---------

    bent_count = sum([
        is_bent(index),
        is_bent(middle),
        is_bent(ring),
        is_bent(pinky),
    ])
    cond_fingers_fist = bent_count >= 3
    cond_thumb_fist = thumb < 120

    if cond_fingers_fist and cond_thumb_fist:
        return "FIST"

    # --------- ���� OPEN ---------

    straight_count = sum([
        is_straight(index),
        is_straight(middle),
        is_straight(ring),
        is_straight(pinky),
    ])
    cond_fingers_open = straight_count >= 3
    cond_thumb_open = thumb > 150

    if cond_fingers_open and cond_thumb_open:
        return "OPEN"

    return "UNKNOWN"
