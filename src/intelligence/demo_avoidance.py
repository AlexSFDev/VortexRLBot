from dataclasses import dataclass

from rlbot.flat import GamePacket

from util.orientation import Orientation
from util.vec import Vec3

WARNING_TIME = 0.8
DANGER_RADIUS = 200.0
SWERVE_SIDEWAYS = 800.0
SWERVE_FORWARD = 500.0


@dataclass(slots=True)
class DemoThreat:
    time: float
    escape_target: Vec3


def find_demo_threat(packet: GamePacket, index: int) -> DemoThreat | None:
    car = packet.players[index]
    location = Vec3(car.physics.location)
    velocity = Vec3(car.physics.velocity)
    forward = Orientation(car.physics.rotation).forward
    soonest = None

    for opponent in packet.players:
        if (
            opponent.team == car.team
            or opponent.demolished_timeout > 0
            or not opponent.is_supersonic
        ):
            continue

        opponent_velocity = Vec3(opponent.physics.velocity)
        offset = Vec3(opponent.physics.location) - location
        closing = opponent_velocity - velocity
        closing_squared = closing.dot(closing)

        if closing_squared < 1 or opponent_velocity.dot(offset) >= 0:
            continue

        time = -offset.dot(closing) / closing_squared
        miss = offset + closing * time

        if not 0 < time < WARNING_TIME or miss.length() > DANGER_RADIUS:
            continue

        if soonest is not None and time >= soonest.time:
            continue

        line = opponent_velocity.flat().normalized()
        side = Vec3(-line.y, line.x, 0)
        if side.dot(offset) > 0:
            side = -side
        escape = location + side * SWERVE_SIDEWAYS + forward * SWERVE_FORWARD
        soonest = DemoThreat(time, escape)

    return soonest
