from __future__ import annotations

import argparse
import time

from core import SimulationCore
from udp_aim_transmitter import UdpAimTransmitter
from udp_camera_receiver import UdpCameraReceiver


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Python Simulation MVP")
    parser.add_argument("--camera-host", default="0.0.0.0")
    parser.add_argument("--camera-port", type=int, default=5005)
    parser.add_argument("--aim-host", default="127.0.0.1")
    parser.add_argument("--aim-port", type=int, default=5001)
    parser.add_argument("--hz", type=float, default=20.0)
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    aim_tx = UdpAimTransmitter(host=args.aim_host, port=args.aim_port)
    sim = SimulationCore(aim_tx=aim_tx)

    camera_rx = UdpCameraReceiver(
        vcam=sim.vcam,
        host=args.camera_host,
        port=args.camera_port,
    )
    camera_rx.start()

    dt = 1.0 / args.hz
    print(
        f"[sim] started: camera_rx={args.camera_host}:{args.camera_port}, "
        f"aim_tx={args.aim_host}:{args.aim_port}, hz={args.hz}"
    )

    try:
        while True:
            started_at = time.perf_counter()
            sim.update(dt)

            sleep_time = dt - (time.perf_counter() - started_at)
            if sleep_time > 0:
                time.sleep(sleep_time)
    except KeyboardInterrupt:
        print("\n[sim] stopping")
    finally:
        camera_rx.stop()
        camera_rx.join(timeout=1.0)


if __name__ == "__main__":
    main()