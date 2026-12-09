"""Decoding AWSIM ground truth (/awsim/ground_truth/actors) into plain actors.

Kept free of ROS node machinery so it can be unit-tested directly.

Identity. AWSIM's ActorStatePublisher encodes object_id as byte 0 = kind
(1 ego, 2 NPC) and bytes 12..15 = id (big-endian uint32). Ego and the first NPC
are both id 0, so V2X needs a single flat namespace: the *station id*
``kind << 24 | id``. Station ids are what V2X messages carry and what the
channel emulator routes by.
"""
from dataclasses import dataclass
import math

KIND_EGO = 1
KIND_NPC = 2
KIND_GHOST = 3          # Sybil identities forged by the attack injector; no physical vehicle
_KIND_NAMES = {KIND_EGO: "ego", KIND_NPC: "npc", KIND_GHOST: "ghost"}
_ID_MASK = 0xFFFFFF


def station_id(kind: int, actor_id: int) -> int:
    if not 0 <= actor_id <= _ID_MASK:
        raise ValueError(f"actor id {actor_id} does not fit in 24 bits")
    return (kind << 24) | actor_id


def split_station_id(sid: int):
    return sid >> 24, sid & _ID_MASK


def station_name(sid: int) -> str:
    """Human-readable, topic-safe name: 'ego' for the ego, 'npc<id>' otherwise."""
    kind, actor_id = split_station_id(sid)
    if kind == KIND_EGO:
        return "ego"
    return f"{_KIND_NAMES.get(kind, f'kind{kind}')}{actor_id}"


def parse_station_name(name: str) -> int:
    if name == "ego":
        return station_id(KIND_EGO, 0)
    for kind, prefix in ((KIND_NPC, "npc"), (KIND_GHOST, "ghost")):
        if name.startswith(prefix) and name[len(prefix):].isdigit():
            return station_id(kind, int(name[len(prefix):]))
    raise ValueError(f"unrecognised station name {name!r} (expected 'ego', 'npc<N>' or 'ghost<N>')")


def decode_object_id(uuid_bytes) -> int:
    b = bytes(uuid_bytes)
    return station_id(b[0], int.from_bytes(b[12:16], "big"))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Yaw (rotation about +z) of a ROS quaternion, in (-pi, pi]."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


@dataclass
class Actor:
    station_id: int
    stamp: float            # simulation seconds
    x: float                # map frame, m
    y: float
    z: float
    heading: float          # rad, map frame, CCW positive
    speed: float            # m/s, >= 0
    acceleration: float     # m/s^2, longitudinal
    yaw_rate: float         # rad/s, left turn positive
    length: float           # m
    width: float            # m


def actor_from_tracked_object(obj, stamp: float) -> Actor:
    k = obj.kinematics
    p = k.pose_with_covariance.pose
    v = k.twist_with_covariance.twist
    a = k.acceleration_with_covariance.accel
    return Actor(
        station_id=decode_object_id(obj.object_id.uuid),
        stamp=stamp,
        x=p.position.x, y=p.position.y, z=p.position.z,
        heading=yaw_from_quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w),
        speed=math.hypot(v.linear.x, v.linear.y),
        acceleration=a.linear.x,
        yaw_rate=v.angular.z,
        length=obj.shape.dimensions.x,
        width=obj.shape.dimensions.y,
    )


def distance(a: Actor, b: Actor) -> float:
    return math.hypot(a.x - b.x, a.y - b.y)
