from __future__ import annotations

from model import Drone, ObservedObject, VCam
from protocol import make_aim_packet
from udp_aim_transmitter import UdpAimTransmitter


class SimulationCore:
    def __init__(self, aim_tx: UdpAimTransmitter) -> None:
        self.drone = Drone()
        self.target = ObservedObject()
        self.vcam = VCam()
        self.aim_tx = aim_tx
        self.seq = 0

    def update(self, dt: float) -> None:
        self.drone.update(dt)
        self.target.update(dt)
        self.vcam.update(dt)

        aim_direction = (
            self.target.pose.position - self.drone.pose.position
        ).normalized()

        packet = make_aim_packet(self.seq, aim_direction)
        self.aim_tx.send_aim(packet)
        self.seq += 1