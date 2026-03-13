from __future__ import annotations

import json
import socket
import threading
import time
from typing import Any, Dict, Optional

from model import VCam
from protocol import ProtocolError, vec3_from_dict
from siyi_adapter import SiyiCameraAdapter
from siyi_protocol import SiyiProtocol, SiyiProtocolError


class UdpCameraReceiver(threading.Thread):
    def __init__(self, vcam: VCam, host: str, port: int) -> None:
        super().__init__(daemon=True)
        self.vcam = vcam
        self.host = host
        self.port = port
        self._stop_event = threading.Event()
        self._siyi = SiyiCameraAdapter(vcam)

        self._telemetry_addr: Optional[tuple[str, int]] = None
        self._telemetry_last_sent: float = 0.0
        self._telemetry_seq: int = 0

    def stop(self) -> None:
        self._stop_event.set()

    def run(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((self.host, self.port))
        sock.settimeout(0.02)

        try:
            while not self._stop_event.is_set():
                self._send_periodic_telemetry(sock)

                try:
                    payload, addr = sock.recvfrom(65535)
                except socket.timeout:
                    continue

                try:
                    if self._looks_like_siyi(payload):
                        self._handle_siyi(sock, payload, addr)
                    else:
                        message = json.loads(payload.decode("utf-8"))
                        self._handle_json(message)
                except (
                    json.JSONDecodeError,
                    UnicodeDecodeError,
                    ProtocolError,
                    ValueError,
                    SiyiProtocolError,
                ) as exc:
                    print(f"[camera-rx] ignore invalid packet: {exc}")
        finally:
            sock.close()

    def _looks_like_siyi(self, payload: bytes) -> bool:
        return len(payload) >= 2 and payload[0] == 0x55 and payload[1] == 0x66

    def _handle_siyi(self, sock: socket.socket, payload: bytes, addr: tuple[str, int]) -> None:
        packet = SiyiProtocol.parse(payload, check_crc=True)
        response = self._siyi.handle_packet(packet)

        print(
            f"[camera-rx][siyi] from={addr} cmd=0x{packet.cmd_id:02X} "
            f"seq={packet.seq} len={len(packet.data)} ack={packet.is_ack}"
        )
        print(f"[camera-rx][siyi] {self.vcam.debug_state()}")

        if packet.cmd_id == 0x25:
            self._telemetry_addr = addr
            self._telemetry_last_sent = 0.0

        if response is not None:
            sock.sendto(response, addr)

    def _send_periodic_telemetry(self, sock: socket.socket) -> None:
        telemetry = self._siyi.telemetry

        if not telemetry.enabled:
            return

        if telemetry.data_type != 1:
            return

        if self._telemetry_addr is None:
            return

        if telemetry.freq_hz <= 0.0:
            return

        now = time.perf_counter()
        period = 1.0 / telemetry.freq_hz

        if (now - self._telemetry_last_sent) < period:
            return

        payload = self._siyi.build_attitude_payload()

        # Это исходящий data packet 0x0D.
        # Не ACK. Просто пакет данных.
        packet = SiyiProtocol.build(
            ctrl=0x00,
            seq=self._telemetry_seq,
            cmd_id=0x0D,
            data=payload,
        )

        sock.sendto(packet, self._telemetry_addr)
        self._telemetry_last_sent = now
        self._telemetry_seq = (self._telemetry_seq + 1) % 65536

    def _handle_json(self, message: Dict[str, Any]) -> None:
        cmd = str(message.get("cmd", "")).strip()

        if cmd == "start":
            self.vcam.start()
            print("[camera-rx][json] start")
            return

        if cmd == "stop":
            self.vcam.stop()
            print("[camera-rx][json] stop")
            return

        if cmd == "set_mode":
            mode = str(message["mode"])
            self.vcam.set_mode(mode)
            print(f"[camera-rx][json] set_mode -> {mode}")
            return

        if cmd == "set_aim_direction":
            direction = vec3_from_dict(message["dir"])
            self.vcam.set_aim_direction(direction)
            print(f"[camera-rx][json] set_aim_direction -> {direction}")
            return

        raise ProtocolError(f"unknown command: {cmd}")