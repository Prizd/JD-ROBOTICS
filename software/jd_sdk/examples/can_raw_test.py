#!/usr/bin/env python3
"""
CAN Loopback Test — 直接串口操作
绕过 SDK 帧解析问题，直接收发验证
"""
import serial
import struct
import time
import sys

SOF_UP   = 0xAE
SOF_DOWN = 0x81
EOF_BYTE = 0xAF

TYPE_CAN_STD = 0x20
TYPE_CAN_EXT = 0x21

def build_downlink_can(id_val, data):
    """SOF TYPE(0x20) PORT(0) id(4B LE) dlc(1B) data(N) EOF"""
    dlc = len(data)
    buf = bytes([SOF_DOWN, TYPE_CAN_STD, 0x00]) + struct.pack('<I', id_val) + bytes([dlc]) + bytes(data) + bytes([EOF_BYTE])
    return buf

def main():
    dev = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
    count = int(sys.argv[2]) if len(sys.argv) > 2 else 10
    timeout = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0

    ser = serial.Serial(dev, 115200, timeout=0.5)
    ser.reset_input_buffer()
    time.sleep(0.5)
    ser.reset_input_buffer()
    print(f"✅ {dev} 已连接\n")

    # 等心跳（有上行数据就行）
    raw = ser.read(4096)
    print(f"收到启动数据: {raw[:64].hex()}...\n" if raw else "无心跳\n")
    time.sleep(0.2)
    ser.reset_input_buffer()

    passed = 0
    failed = 0

    print(f"{'='*50}")
    print(f"  CAN Loopback Test ({count} frames)")
    print(f"{'='*50}\n")

    for i in range(count):
        can_id = 0x100 + i
        data = bytes([(can_id + j) & 0xFF for j in range(8)])

        frame = build_downlink_can(can_id, data)
        ser.reset_input_buffer()
        ser.write(frame)

        print(f"  TX: ID=0x{can_id:03X} DATA={' '.join(f'{b:02X}' for b in data)}")

        # 收上行，找 CAN_STD 帧
        t0 = time.time()
        buf = b""
        found = False
        rx_id = None
        rx_data = None

        while time.time() - t0 < timeout:
            chunk = ser.read(256)
            if not chunk:
                continue
            buf += chunk

            # Scan for CAN_STD (0xAE ... 0x20 ... 0xAF) or CAN_EXT (0xAE ... 0x21 ... 0xAF)
            for j in range(len(buf)):
                if buf[j] == SOF_UP and j + 4 < len(buf):
                    t = buf[j + 1]
                    if t in (TYPE_CAN_STD, TYPE_CAN_EXT):
                        # Found SOF + CAN type, find EOF
                        eof = buf.find(EOF_BYTE, j + 2)
                        if eof == -1:
                            continue
                        payload = buf[j + 3 : eof]  # skip SOF + TYPE + PORT
                        if len(payload) < 5:
                            continue
                        rx_id = struct.unpack('<I', payload[0:4])[0]
                        dlc = payload[4]
                        rx_data = payload[5 : 5 + min(dlc, 8)]
                        found = True
                        break

        if not found:
            print(f"  ❌ TIMEOUT — 上行数据: {buf[:32].hex() if buf else 'none'}")
            failed += 1
            continue

        match = (rx_id == can_id and rx_data == data)
        if match:
            print(f"  ✅ PASS (ID=0x{rx_id:03X})")
            passed += 1
        else:
            print(f"  ❌ MISMATCH — 期望 ID=0x{can_id:03X} 收到 ID=0x{rx_id:03X} DATA={' '.join(f'{b:02X}' for b in rx_data)}")
            failed += 1

        time.sleep(0.02)

    print(f"\n{'='*50}")
    print(f"  Results: {passed}/{count} PASS, {failed}/{count} FAIL")
    print(f"  {'🎉 ALL PASSED!' if passed == count else '⚠️  FAILED'}")
    print(f"{'='*50}")

    ser.close()
    return 0 if passed == count else 1

if __name__ == "__main__":
    sys.exit(main())
