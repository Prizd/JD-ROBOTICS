#!/usr/bin/env python3
"""CAN loopback 压力测试 — 持续发 CAN 帧，统计上行"""
import serial, struct, time, sys, collections

SOF_UP, SOF_DOWN, EOF = 0xAE, 0x81, 0xAF

dev = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
ser = serial.Serial(dev, 115200, timeout=0.2)
ser.reset_input_buffer()
time.sleep(1)
ser.reset_input_buffer()

counts = collections.Counter()
can_rx = []

print("发送 50 帧 CAN (ID=0x100~0x131, 间隔 10ms)...")
for i in range(50):
    cid = 0x100 + i
    data = bytes([(cid + j) & 0xFF for j in range(8)])
    frame = bytes([SOF_DOWN, 0x20, 0]) + struct.pack('<I', cid) + bytes([8]) + data + bytes([EOF])
    ser.write(frame)
    time.sleep(0.01)

print("等待上行...")
time.sleep(0.5)

# 读所有上行
raw = b""
for _ in range(20):
    raw += ser.read(4096)

# 统计 TYPE
pos = 0
while pos + 4 <= len(raw):
    if raw[pos] == SOF_UP:
        t = raw[pos+1]
        eof = raw.find(EOF, pos+3)
        if eof == -1: break
        counts[t] += 1
        if t in (0x20, 0x21):
            p = raw[pos+3:eof]
            if len(p) >= 5:
                rx_id = struct.unpack('<I', p[0:4])[0]
                dlc = p[4]
                rx_data = p[5:5+min(dlc,8)]
                can_rx.append((rx_id, dlc, rx_data))
        pos = eof + 1
    else:
        pos += 1

print(f"\n上行帧统计:")
for t, c in sorted(counts.items()):
    names = {0x00:"HEARTBEAT",0x10:"IMU_ACC",0x11:"IMU_GYRO",0x20:"CAN_STD",0x21:"CAN_EXT",0x02:"STATUS",0x03:"VERSION",0x04:"ERROR"}
    print(f"  TYPE=0x{t:02X} ({names.get(t,'?')}): {c} 帧")

print(f"\nCAN 帧接收: {len(can_rx)}")
for rx_id, dlc, rx_data in can_rx[:10]:
    print(f"  CAN ID=0x{rx_id:03X} DLC={dlc} DATA={rx_data.hex()}")

ser.close()
if len(can_rx) == 0:
    print("\n⚠️  固件 CAN 内部回环没有产生上行 CAN 帧 — INTERNAL_LOOPBACK 不工作")
else:
    ok = sum(1 for r in can_rx if r[0] >= 0x100 and r[0] <= 0x131)
    print(f"\n匹配的测试帧: {ok}/{len(can_rx)}")
