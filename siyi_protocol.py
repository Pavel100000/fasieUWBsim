from __future__ import annotations

from dataclasses import dataclass
import struct


class SiyiProtocolError(ValueError):
    pass


@dataclass
class SiyiPacket:
    ctrl: int
    seq: int
    cmd_id: int
    data: bytes
    crc_received: int
    crc_calculated: int

    @property
    def need_ack(self) -> bool:
        return bool(self.ctrl & 0x01)

    @property
    def is_ack(self) -> bool:
        return bool(self.ctrl & 0x02)

    @property
    def crc_ok(self) -> bool:
        return self.crc_received == self.crc_calculated


class SiyiProtocol:
    STX = 0x6655

    @staticmethod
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

    @classmethod
    def parse(cls, raw: bytes, check_crc: bool = True) -> SiyiPacket:
        if len(raw) < 10:
            raise SiyiProtocolError(f"packet too short: {len(raw)}")

        stx, ctrl, data_len, seq, cmd_id = struct.unpack_from("<H B H H B", raw, 0)
        if stx != cls.STX:
            raise SiyiProtocolError(f"invalid STX: 0x{stx:04X}")

        expected_len = 8 + data_len + 2
        if len(raw) != expected_len:
            raise SiyiProtocolError(
                f"invalid length: got={len(raw)} expected={expected_len}"
            )

        data = raw[8:8 + data_len]
        crc_received = struct.unpack_from("<H", raw, 8 + data_len)[0]
        crc_calculated = cls.crc16_ccitt(raw[:8 + data_len])

        packet = SiyiPacket(
            ctrl=ctrl,
            seq=seq,
            cmd_id=cmd_id,
            data=data,
            crc_received=crc_received,
            crc_calculated=crc_calculated,
        )

        if check_crc and not packet.crc_ok:
            raise SiyiProtocolError(
                f"crc mismatch: recv=0x{crc_received:04X} calc=0x{crc_calculated:04X}"
            )

        return packet

    @classmethod
    def build(cls, ctrl: int, seq: int, cmd_id: int, data: bytes = b"") -> bytes:
        header = struct.pack("<H B H H B", cls.STX, ctrl, len(data), seq, cmd_id)
        crc = cls.crc16_ccitt(header + data)
        return header + data + struct.pack("<H", crc)

    @classmethod
    def build_ack(cls, seq: int, cmd_id: int, data: bytes = b"") -> bytes:
        # bit1 = ack_pack
        return cls.build(ctrl=0x02, seq=seq, cmd_id=cmd_id, data=data)