from __future__ import annotations

from typing import Any, Dict

from model import Vec3, Direction


class ProtocolError(ValueError):
    pass


def vec3_to_dict(v: Vec3) -> Dict[str, float]:
    return {"x": v.x, "y": v.y, "z": v.z}


def vec3_from_dict(data: Dict[str, Any]) -> Vec3:
    try:
        return Vec3(
            x=float(data["x"]),
            y=float(data["y"]),
            z=float(data["z"]),
        )
    except (KeyError, TypeError, ValueError) as exc:
        raise ProtocolError(f"invalid Vec3 payload: {data}") from exc


def make_aim_packet(seq: int, direction: Direction) -> Dict[str, Any]:
    return {
        "type": "aim",
        "seq": seq,
        "dir": vec3_to_dict(direction.normalized()),
    }


# Поддерживаемый минимальный camera protocol:
# {"cmd": "start"}
# {"cmd": "stop"}
# {"cmd": "set_mode", "mode": "track"}
# {"cmd": "set_aim_direction", "dir": {"x": 1, "y": 0, "z": 0}}