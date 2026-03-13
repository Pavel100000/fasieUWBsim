from __future__ import annotations

import json
import socket
from typing import Any, Dict


class UdpAimTransmitter:
    def __init__(self, host: str, port: int) -> None:
        self.host = host
        self.port = port
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send_aim(self, packet: Dict[str, Any]) -> None:
        payload = json.dumps(packet).encode("utf-8")
        self._socket.sendto(payload, (self.host, self.port))