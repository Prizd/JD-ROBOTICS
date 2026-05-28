#!/usr/bin/env python3
"""Dump all uplink frames from device, then send CAN and see what comes back."""
import serial
import struct
import time
import sys

SOF_UP   = 0xAE
SOF_DOWN = 0x81
EOF_BYTE = 0xAF

TYPE_NAMES = {0x00:"HEARTBEAT",0x01:"RESET",0x02:"STATUS",0x03:"VERSION",0x04:"ERROR",
              0x0F:"ESTOP",0x10:"IMU_ACC",0x11:"IMU_GYRO",0x12:"IMU_TEMP",
              0x20:"CAN_STD",0x21:"CAN_EXT",0x30:"UART_DATA",0x40:"GPIO_DIN_L",
              0x41:"GPIO_DIN_H",0x42:"GPIO_ADC",0x44:"GPIO_DOUT",0x45:"GPIO_PWM",
              0x80:"GPIO_CFG",0x81:"UART_CFG",0x82:"CAN_CFG"}

dev = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
ser = serial.Serial(dev, 115200, timeout=0.5)
ser.reset_input_buffer()
time.sleep(0.5)
ser.reset_input_buffer()

print("=== 1. Dumping existing uplink traffic ===")
for _ in range(5):
    raw = ser.read(4096)
    if not raw:
        print("  (no data)")
        continue
    # Parse frames
    pos = 0
    while pos + 4 <= len(raw):
        if raw[pos] == SOF_UP:
            t = raw[pos+1]
            port = raw[pos+2]
            eof = raw.find(EOF_BYTE, pos+3)
            if eof == -1:
                break
            name = TYPE_NAMES.get(t, f"0x{t:02X}")
            plen = eof - pos - 3
            phex = raw[pos+3:eof].hex() if plen <= 16 else raw[pos+3:pos+19].hex() + "..."
            print(f"  {name:12s} port={port} len={plen} data={phex}")
            pos = eof + 1
        else:
            pos += 1
    time.sleep(0.2)

print("\n=== 2. Sending CAN frame (ID=0x123, data=AA BB CC DD EE FF 00 11) ===")
can_frame = bytes([SOF_DOWN, 0x20, 0x00])  # CAN_STD, port 0
can_frame += struct.pack('<I', 0x123)       # ID
can_frame += bytes([8])                      # DLC=8
can_frame += bytes([0xAA,0xBB,0xCC,0xDD,0xEE,0xFF,0x00,0x11])
can_frame += bytes([EOF_BYTE])
ser.write(can_frame)
time.sleep(0.1)

print("=== 3. Reading uplink after CAN send ===")
for _ in range(10):
    raw = ser.read(4096)
    if not raw:
        continue
    pos = 0
    while pos + 4 <= len(raw):
        if raw[pos] == SOF_UP:
            t = raw[pos+1]
            port = raw[pos+2]
            eof = raw.find(EOF_BYTE, pos+3)
            if eof == -1: break
            name = TYPE_NAMES.get(t, f"0x{t:02X}")
            plen = eof - pos - 3
            payload = raw[pos+3:eof]
            phex = payload.hex() if plen <= 32 else payload[:16].hex() + "..."
            print(f"  {name:12s} port={port} len={plen}")
            if t in (0x20, 0x21):
                if len(payload) >= 5:
                    rx_id = struct.unpack('<I', payload[0:4])[0]
                    dlc = payload[4]
                    rx_data = payload[5:5+min(dlc,8)]
                    print(f"    → CAN ID=0x{rx_id:03X} DLC={dlc} DATA={rx_data.hex()}")
                else:
                    print(f"    → payload too short: {phex}")
            pos = eof + 1
        else:
            pos += 1
    time.sleep(0.1)

ser.close()
