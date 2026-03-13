import socket
import struct


HOST = "192.168.222.11"   # IP симуляции
PORT = 5005               # порт симуляции


def crc16_ccitt(data: bytes, init: int = 0x0000) -> int:
    crc = init
    for byte in data:
        crc ^= (byte << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_packet(seq: int, cmd: int, payload: bytes = b"", ctrl: int = 0x01) -> bytes:
    stx = 0x6655
    data_len = len(payload)
    header = struct.pack("<H B H H B", stx, ctrl, data_len, seq, cmd)
    crc = crc16_ccitt(header + payload)
    return header + payload + struct.pack("<H", crc)


def send_stream_request(sock: socket.socket) -> None:
    seq = 1
    data_type = 1   # attitude data
    data_freq = 1   # 2 Hz
    payload = struct.pack("<BB", data_type, data_freq)
    packet = build_packet(seq, 0x25, payload, ctrl=0x01)
    sock.sendto(packet, (HOST, PORT))
    print("sent telemetry request 0x25")


def parse_packet(data: bytes):
    if len(data) < 10:
        return None

    stx, ctrl, length, seq, cmd = struct.unpack("<H B H H B", data[:8])
    payload = data[8:8 + length]
    crc_recv = struct.unpack("<H", data[8 + length:10 + length])[0]
    crc_calc = crc16_ccitt(data[:8 + length])

    return stx, ctrl, length, seq, cmd, payload, crc_recv, crc_calc


def decode_attitude(payload: bytes):
    yaw, pitch, roll, yaw_v, pitch_v, roll_v = struct.unpack("<hhhhhh", payload)
    return (
        yaw / 10.0,
        pitch / 10.0,
        roll / 10.0,
        yaw_v / 10.0,
        pitch_v / 10.0,
        roll_v / 10.0,
    )


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(5.0)

    send_stream_request(sock)
    print("waiting for packets...\n")

    while True:
        data, addr = sock.recvfrom(1024)
        parsed = parse_packet(data)
        if not parsed:
            continue

        stx, ctrl, length, seq, cmd, payload, crc_recv, crc_calc = parsed

        print(
            f"from={addr} cmd=0x{cmd:02X} seq={seq} ctrl=0x{ctrl:02X} "
            f"len={length} crc_ok={crc_recv == crc_calc}"
        )

        if cmd == 0x25:
            print("received ACK for telemetry request")
            continue

        if cmd == 0x0D and len(payload) == 12:
            yaw, pitch, roll, yaw_v, pitch_v, roll_v = decode_attitude(payload)
            print(
                f"yaw={yaw:7.2f} pitch={pitch:7.2f} roll={roll:7.2f} "
                f"yaw_rate={yaw_v:7.2f} pitch_rate={pitch_v:7.2f} roll_rate={roll_v:7.2f}"
            )


if __name__ == "__main__":
    main()