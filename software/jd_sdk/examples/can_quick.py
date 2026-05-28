#!/usr/bin/env python3
"""Quick CAN test: 发 CAN 到 CAN1，看上行是否有 CAN_STD 帧"""
import serial, struct, time, sys

dev = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
ser = serial.Serial(dev, 115200, timeout=0.5)
ser.reset_input_buffer()
time.sleep(1)
ser.reset_input_buffer()

print("发送 5 帧 CAN1...")
for i in range(5):
    cid = 0x100 + i
    data = bytes([(cid + j) & 0xFF for j in range(8)])
    # SOF + TYPE(0x20) + PORT(1) + ID(4B) + DLC(1B) + DATA(8B) + EOF
    f = bytes([0x81, 0x20, 1]) + struct.pack('<I', cid) + bytes([8]) + data + bytes([0xAF])
    ser.write(f)
    time.sleep(0.05)

time.sleep(0.3)
raw = ser.read(4096)

# 统计 TYPE
from collections import Counter
cts = Counter()
pos = 0
while pos + 4 <= len(raw):
    if raw[pos] == 0xAE:  # SOF_UP
        t = raw[pos+1]
        eof = raw.find(0xAF, pos+3)
        if eof == -1: break
        cts[t] += 1
        # 解析 CAN_STD (0x20)
        if t == 0x20:
            payload = raw[pos+3:eof]
            if len(payload) >= 9:
                rx_id = struct.unpack('<I', payload[0:4])[0]
                dlc = payload[4]
                rx_data = payload[5:5+min(dlc,8)]
                ts = struct.unpack('<I', payload[5+dlc:9+dlc])[0] if len(payload) >= 9+dlc else 0
                print(f"  CAN_STD: ID=0x{rx_id:03X} DLC={dlc} DATA={rx_data.hex()} TS={ts}")
        pos = eof + 1
    else:
        pos += 1

print(f"\n上行统计:")
names = {0x00:"HB",0x10:"ACC",0x11:"GYR",0x20:"CAN_STD",0x21:"CAN_EXT",0x30:"UART",0x04:"ERR",0x02:"STATUS",0x03:"VER"}
for t, c in sorted(cts.items()):
    print(f"  TYPE=0x{t:02X} {names.get(t,'?')}: {c} 帧")

ser.close()
