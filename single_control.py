import time
from hand_control import openSerial, broadcast_positions

ser = openSerial("/dev/ttyUSB0", 921600)  # 按你的串口修改

# step=[2000]
# try:
#     for pos in step:
#         broadcast_positions(ser, [(2, pos)], mode="pos")
#         time.sleep(1)  # 两步之间间隔，按需要调

steps1 = [2000, 1750, 1500, 1250, 1000, 750, 500, 250, 200, 250, 500, 750, 1000, 1250, 1500, 1750, 2000]
try:
    for pos in steps1:
        broadcast_positions(ser, [(2, pos)], mode="pos")
        time.sleep(1)  # 两步之间间隔，按需要调

# steps2 = [2000,1600,1200,800,400,0,400,800,1200,1600,2000]
# try:
#     for pos in steps2:
#         broadcast_positions(ser, [(1, pos)], mode="pos")
#         time.sleep(1)  # 两步之间间隔，按需要调      
finally:
    ser.close()
