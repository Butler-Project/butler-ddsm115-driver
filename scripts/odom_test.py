#!/usr/bin/env python3
"""
ODOM Controller Test Script

Sends velocity commands and logs received status messages.
"""

import argparse
import serial
import struct
import time
from dataclasses import dataclass

# Protocol constants
PACKET_START = 0xAA

# Command types
CMD_SET_MODE = 0x01
CMD_POS = 0x02
CMD_VEL = 0x03

# Status type
STATUS_TYPE = 0x81

# Control modes
MODE_IDLE = 0
MODE_POSITION = 1
MODE_VELOCITY = 2

# CRC8 Maxim table
CRC8_TABLE = bytes([
    0x00, 0x5E, 0xBC, 0xE2, 0x61, 0x3F, 0xDD, 0x83, 0xC2, 0x9C, 0x7E, 0x20,
    0xA3, 0xFD, 0x1F, 0x41, 0x9D, 0xC3, 0x21, 0x7F, 0xFC, 0xA2, 0x40, 0x1E,
    0x5F, 0x01, 0xE3, 0xBD, 0x3E, 0x60, 0x82, 0xDC, 0x23, 0x7D, 0x9F, 0xC1,
    0x42, 0x1C, 0xFE, 0xA0, 0xE1, 0xBF, 0x5D, 0x03, 0x80, 0xDE, 0x3C, 0x62,
    0xBE, 0xE0, 0x02, 0x5C, 0xDF, 0x81, 0x63, 0x3D, 0x7C, 0x22, 0xC0, 0x9E,
    0x1D, 0x43, 0xA1, 0xFF, 0x46, 0x18, 0xFA, 0xA4, 0x27, 0x79, 0x9B, 0xC5,
    0x84, 0xDA, 0x38, 0x66, 0xE5, 0xBB, 0x59, 0x07, 0xDB, 0x85, 0x67, 0x39,
    0xBA, 0xE4, 0x06, 0x58, 0x19, 0x47, 0xA5, 0xFB, 0x78, 0x26, 0xC4, 0x9A,
    0x65, 0x3B, 0xD9, 0x87, 0x04, 0x5A, 0xB8, 0xE6, 0xA7, 0xF9, 0x1B, 0x45,
    0xC6, 0x98, 0x7A, 0x24, 0xF8, 0xA6, 0x44, 0x1A, 0x99, 0xC7, 0x25, 0x7B,
    0x3A, 0x64, 0x86, 0xD8, 0x5B, 0x05, 0xE7, 0xB9, 0x8C, 0xD2, 0x30, 0x6E,
    0xED, 0xB3, 0x51, 0x0F, 0x4E, 0x10, 0xF2, 0xAC, 0x2F, 0x71, 0x93, 0xCD,
    0x11, 0x4F, 0xAD, 0xF3, 0x70, 0x2E, 0xCC, 0x92, 0xD3, 0x8D, 0x6F, 0x31,
    0xB2, 0xEC, 0x0E, 0x50, 0xAF, 0xF1, 0x13, 0x4D, 0xCE, 0x90, 0x72, 0x2C,
    0x6D, 0x33, 0xD1, 0x8F, 0x0C, 0x52, 0xB0, 0xEE, 0x32, 0x6C, 0x8E, 0xD0,
    0x53, 0x0D, 0xEF, 0xB1, 0xF0, 0xAE, 0x4C, 0x12, 0x91, 0xCF, 0x2D, 0x73,
    0xCA, 0x94, 0x76, 0x28, 0xAB, 0xF5, 0x17, 0x49, 0x08, 0x56, 0xB4, 0xEA,
    0x69, 0x37, 0xD5, 0x8B, 0x57, 0x09, 0xEB, 0xB5, 0x36, 0x68, 0x8A, 0xD4,
    0x95, 0xCB, 0x29, 0x77, 0xF4, 0xAA, 0x48, 0x16, 0xE9, 0xB7, 0x55, 0x0B,
    0x88, 0xD6, 0x34, 0x6A, 0x2B, 0x75, 0x97, 0xC9, 0x4A, 0x14, 0xF6, 0xA8,
    0x74, 0x2A, 0xC8, 0x96, 0x15, 0x4B, 0xA9, 0xF7, 0xB6, 0xE8, 0x0A, 0x54,
    0xD7, 0x89, 0x6B, 0x35,
])


@dataclass
class Status:
    left_cmd_rpm: int
    left_actual_rpm: int
    right_cmd_rpm: int
    right_actual_rpm: int
    flow_vel_x: int
    flow_vel_y: int
    flow_quality: int
    flow_status: int


def crc8(data: bytes) -> int:
    """Calculate CRC8 Maxim."""
    crc = 0
    for b in data:
        crc = CRC8_TABLE[crc ^ b]
    return crc


def build_packet(pkt_type: int, payload: bytes) -> bytes:
    """Build a protocol packet."""
    header = bytes([PACKET_START, pkt_type, len(payload)])
    packet = header + payload
    crc = crc8(packet)
    return packet + bytes([crc])


def send_mode(ser: serial.Serial, mode: int):
    """Send SET_MODE command."""
    payload = struct.pack('<B', mode)
    packet = build_packet(CMD_SET_MODE, payload)
    ser.write(packet)
    print(f"[TX] SET_MODE: {mode}")


def send_velocity(ser: serial.Serial, left_rpm: int, right_rpm: int):
    """Send VEL_CMD command."""
    payload = struct.pack('<hh', left_rpm, right_rpm)
    packet = build_packet(CMD_VEL, payload)
    ser.write(packet)
    print(f"[TX] VEL_CMD: L={left_rpm}, R={right_rpm}")


def parse_status(payload: bytes) -> Status:
    """Parse status payload."""
    if len(payload) < 16:
        raise ValueError(f"Status payload too short: {len(payload)}")
    
    fields = struct.unpack('<hhhhhhBBH', payload[:16])
    return Status(
        left_cmd_rpm=fields[0],
        left_actual_rpm=fields[1],
        right_cmd_rpm=fields[2],
        right_actual_rpm=fields[3],
        flow_vel_x=fields[4],
        flow_vel_y=fields[5],
        flow_quality=fields[6],
        flow_status=fields[7],
    )


class PacketParser:
    """State machine packet parser."""
    
    def __init__(self):
        self.state = 'WAIT_START'
        self.pkt_type = 0
        self.pkt_length = 0
        self.payload = bytearray()
        self.buffer = bytearray()
    
    def feed(self, data: bytes) -> list:
        """Feed data and return parsed packets."""
        packets = []
        self.buffer.extend(data)
        
        while self.buffer:
            b = self.buffer[0]
            
            if self.state == 'WAIT_START':
                if b == PACKET_START:
                    self.state = 'WAIT_TYPE'
                self.buffer.pop(0)
                
            elif self.state == 'WAIT_TYPE':
                self.pkt_type = b
                self.state = 'WAIT_LENGTH'
                self.buffer.pop(0)
                
            elif self.state == 'WAIT_LENGTH':
                self.pkt_length = b
                self.payload = bytearray()
                if self.pkt_length == 0:
                    self.state = 'WAIT_CRC'
                else:
                    self.state = 'WAIT_PAYLOAD'
                self.buffer.pop(0)
                
            elif self.state == 'WAIT_PAYLOAD':
                self.payload.append(b)
                self.buffer.pop(0)
                if len(self.payload) >= self.pkt_length:
                    self.state = 'WAIT_CRC'
                    
            elif self.state == 'WAIT_CRC':
                # Check CRC
                check_data = bytes([PACKET_START, self.pkt_type, self.pkt_length]) + bytes(self.payload)
                calc_crc = crc8(check_data)
                if calc_crc == b:
                    packets.append((self.pkt_type, bytes(self.payload)))
                self.state = 'WAIT_START'
                self.buffer.pop(0)
                
        return packets


def main():
    parser = argparse.ArgumentParser(description='ODOM Controller Test')
    parser.add_argument('--port', '-p', required=True, help='Serial port')
    parser.add_argument('--baud', '-b', type=int, default=115200, help='Baud rate')
    args = parser.parse_args()

    print(f"Connecting to {args.port} at {args.baud} baud...")
    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    time.sleep(0.5)

    # Test velocity sequence
    rpm_sequence = [50, -50, 100, -100]
    seq_idx = 0

    pkt_parser = PacketParser()

    # Set velocity mode
    send_mode(ser, MODE_VELOCITY)
    time.sleep(0.1)

    last_cmd_time = time.time()
    CMD_INTERVAL = 3.0  # Change RPM every 3 seconds

    print("\nRunning test sequence (Ctrl+C to stop)...\n")

    try:
        while True:
            # Change velocity periodically
            now = time.time()
            if now - last_cmd_time >= CMD_INTERVAL:
                left_rpm = rpm_sequence[seq_idx % len(rpm_sequence)]
                right_rpm = rpm_sequence[(seq_idx + 1) % len(rpm_sequence)]
                send_velocity(ser, left_rpm, right_rpm)
                seq_idx += 1
                last_cmd_time = now

            # Read and parse incoming data
            data = ser.read(64)
            if data:
                packets = pkt_parser.feed(data)
                for pkt_type, payload in packets:
                    if pkt_type == STATUS_TYPE:
                        try:
                            status = parse_status(payload)
                            print(f"[RX] STATUS: L={status.left_actual_rpm:4d}/{status.left_cmd_rpm:4d}  "
                                  f"R={status.right_actual_rpm:4d}/{status.right_cmd_rpm:4d}")
                        except Exception as e:
                            print(f"[RX] Status parse error: {e}")
                    else:
                        print(f"[RX] Unknown type 0x{pkt_type:02X}")

            time.sleep(0.01)

    except KeyboardInterrupt:
        print("\n\nStopping...")
        # Set idle mode
        send_mode(ser, MODE_IDLE)
        time.sleep(0.1)
        ser.close()
        print("Done.")


if __name__ == '__main__':
    main()
