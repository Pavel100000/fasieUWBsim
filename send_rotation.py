import socket
import struct


HOST = "127.0.0.1"
PORT = 5005


def crc16_ccitt(data: bytes, init=0x0000):
    crc = init
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_packet(seq, cmd, payload=b"", ctrl=0x01):
    header = struct.pack("<H B H H B", 0x6655, ctrl, len(payload), seq, cmd)
    crc = crc16_ccitt(header + payload)
    return header + payload + struct.pack("<H", crc)


sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# yaw=50, pitch=0
payload = struct.pack("<bb", 50, 0)

packet = build_packet(1, 0x07, payload)

sock.sendto(packet, (HOST, PORT))

print("rotation command sent")