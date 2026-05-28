#!/usr/bin/env python3
"""
CAN1↔CAN2 外部回环测试脚本
===============================
前提:
  1. 固件 DM-H7-FIFO 已烧录（can1=NORMAL TX, can2=NORMAL RX）
  2. CAN1 TX(D1) ↔ CAN2 RX(B5) 物理跳线
  3. CAN1 RX(D0) ↔ CAN2 TX(B6) 物理跳线
  4. USB 线连接，设备在 /dev/ttyACM0

测试流程:
  1. 打开串口，收心跳确认连接
  2. 通过 USB 发送 CAN 帧 (TYPE=0x20/0x21) 到 can1
  3. can1 在 CAN 总线上发送 → can2 收到 → USB 上行
  4. 验证发送和接收一致
"""

import serial
import struct
import time
import sys
import argparse
from dataclasses import dataclass
from typing import Optional

# ── JD Protocol constants ───────────────────────────────────
SOF_DOWN = 0x81
SOF_UP   = 0xAE
EOF_BYTE = 0xAF

TYPE_HEARTBEAT = 0x00
TYPE_CAN_STD   = 0x20
TYPE_CAN_EXT   = 0x21

@dataclass
class CanRxFrame:
    id: int
    is_extended: bool
    dlc: int
    data: bytes
    can_port: int  # 1 or 2 (from uplink port byte)

def build_can_frame(id: int, is_extended: bool, data: bytes, port: int = 0) -> bytes:
    """Build a JD Protocol downlink CAN frame.
    
    Format: SOF TYPE PORT id(4B) dlc(1B) data(dlc B) EOF
    """
    dlc = len(data)
    assert dlc <= 8, "DLC must be <= 8"
    
    frame = bytearray()
    frame.append(SOF_DOWN)
    frame.append(TYPE_CAN_EXT if is_extended else TYPE_CAN_STD)
    frame.append(port)  # CAN port (0/1=can1, 2=can2)
    frame.extend(struct.pack('<I', id))  # little-endian 4 bytes
    frame.append(dlc)
    frame.extend(data)
    frame.append(EOF_BYTE)
    return bytes(frame)

def parse_uplink_frame(data: bytes) -> Optional[CanRxFrame]:
    """Parse a JD Protocol uplink CAN frame.
    
    Uplink format (from can.cpp process()):
      SOF TYPE can_port id(4B) dlc(1B) can_port(1B) data(dlc B) EOF
    
    Note: can_port appears twice — once in PORT field, once in data[5].
    The PORT field in uplink is the can_port from UplinkWriter::write_frame.
    """
    if len(data) < 2:
        return None
    
    # Find SOF_UP
    pos = 0
    while pos < len(data) and data[pos] != SOF_UP:
        pos += 1
    if pos >= len(data):
        return None
    
    pos += 1  # skip SOF
    if pos + 3 > len(data):
        return None
    
    frame_type = data[pos]
    can_port = data[pos + 1]  # port byte
    
    if frame_type not in (TYPE_CAN_STD, TYPE_CAN_EXT):
        return None
    
    pos += 2  # skip type + port
    
    # Find EOF
    eof = pos
    while eof < len(data) and data[eof] != EOF_BYTE:
        eof += 1
    if eof >= len(data):
        return None
    
    payload = data[pos:eof]
    if len(payload) < 6:  # id(4) + dlc(1) + can_port(1)
        return None
    
    can_id = struct.unpack('<I', payload[0:4])[0]
    dlc = payload[4]
    rx_can_port = payload[5]  # which CAN port received (1 or 2)
    can_data = bytes(payload[6:6 + min(dlc, 8)])
    
    return CanRxFrame(
        id=can_id,
        is_extended=(frame_type == TYPE_CAN_EXT),
        dlc=dlc,
        data=can_data,
        can_port=rx_can_port
    )

def main():
    parser = argparse.ArgumentParser(description="CAN1↔CAN2 loopback test")
    parser.add_argument("-d", "--device", default="/dev/ttyACM0", help="Serial device")
    parser.add_argument("-b", "--baudrate", type=int, default=115200)
    parser.add_argument("-n", "--count", type=int, default=20, help="Number of test frames")
    parser.add_argument("--id-start", type=int, default=0x100, help="Starting CAN ID")
    parser.add_argument("--id-step", type=int, default=1, help="CAN ID increment")
    parser.add_argument("--timeout", type=float, default=3.0, help="Receive timeout per frame (s)")
    args = parser.parse_args()

    print(f"🔌 Opening {args.device} @ {args.baudrate}...")
    ser = serial.Serial(args.device, args.baudrate, timeout=0.5)
    print(f"✅ Connected: {ser.name}")

    # Drain any stale data
    ser.reset_input_buffer()
    time.sleep(0.5)
    ser.reset_input_buffer()

    # Wait for first uplink (heartbeat or status) to confirm device is alive
    print("⏳ Waiting for device heartbeat...")
    start = time.time()
    got_heartbeat = False
    while time.time() - start < 5.0:
        raw = ser.read(4096)
        if raw and SOF_UP in raw:
            got_heartbeat = True
            break
    if not got_heartbeat:
        print("⚠️  No heartbeat received in 5s — device may not be connected or firmware not running")
        print("   Continuing anyway...")
    else:
        print("✅ Device is alive!")

    # ── Test: Standard ID frames ─────────────────────────────
    print(f"\n{'='*60}")
    print(f"CAN1 → CAN2 Loopback Test ({args.count} frames)")
    print(f"{'='*60}")
    
    passed = 0
    failed = 0
    timeout_count = 0
    
    for i in range(args.count):
        can_id = args.id_start + i * args.id_step
        data = bytes([(can_id + j) & 0xFF for j in range(8)])  # pattern: id-based
        
        frame = build_can_frame(can_id, is_extended=False, data=data)
        
        # Flush RX buffer before sending
        ser.reset_input_buffer()
        
        # Send
        ser.write(frame)
        print(f"  TX: ID=0x{can_id:03X} DLC=8 DATA={' '.join(f'{b:02X}' for b in data)}")
        
        # Wait for RX
        rx = None
        t0 = time.time()
        buf = bytearray()
        while time.time() - t0 < args.timeout:
            chunk = ser.read(256)
            if chunk:
                buf.extend(chunk)
                # Try to parse
                rx = parse_uplink_frame(bytes(buf))
                if rx is not None and rx.can_port == 2:
                    break
        else:
            if rx is not None and rx.can_port != 2:
                print(f"  ⚠️  Received on CAN{rx.can_port} instead of CAN2 (internal loopback?)")
                failed += 1
            else:
                print(f"  ❌ TIMEOUT — no response on CAN2")
                timeout_count += 1
                failed += 1
            continue
        
        # Verify
        ok = True
        if rx.id != can_id:
            print(f"  ❌ ID mismatch: expected 0x{can_id:03X}, got 0x{rx.id:03X}")
            ok = False
        if rx.dlc != 8:
            print(f"  ❌ DLC mismatch: expected 8, got {rx.dlc}")
            ok = False
        if rx.data != data:
            print(f"  ❌ DATA mismatch: expected {' '.join(f'{b:02X}' for b in data)}")
            print(f"                  got      {' '.join(f'{b:02X}' for b in rx.data)}")
            ok = False
        
        if ok:
            print(f"  ✅ PASS (CAN2, ID=0x{rx.id:03X}, {' '.join(f'{b:02X}' for b in rx.data)})")
            passed += 1
        else:
            failed += 1
        
        time.sleep(0.02)  # small gap between frames
    
    # ── Summary ──────────────────────────────────────────────
    print(f"\n{'='*60}")
    print(f"Results: {passed}/{args.count} PASS, {failed}/{args.count} FAIL (timeouts: {timeout_count})")
    if passed == args.count:
        print("🎉 ALL TESTS PASSED — CAN1 ↔ CAN2 loopback OK!")
    else:
        print("⚠️  Some tests failed. Check:")
        print("   1. Physical wiring: CAN1_TX(D1) ↔ CAN2_RX(B5), CAN1_RX(D0) ↔ CAN2_TX(B6)")
        print("   2. Both CAN buses are in NORMAL mode (not loopback)")
        print("   3. Termination resistors are present (120Ω)")
        print(f"{'='*60}")
    
    ser.close()
    return 0 if passed == args.count else 1

if __name__ == "__main__":
    sys.exit(main())
