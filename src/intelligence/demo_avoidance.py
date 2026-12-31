from dataclasses import dataclass

from rlbot.flat import GamePacket

from util.orientation import Orientation
from util.vec import Vec3

WARNING_TIME = 0.8
DANGER_RADIUS = 200.0
SWERVE_SIDEWAYS = 800.0
SWERVE_FORWARD = 500.0
MAX_FIELD_X = 3900.0
MAX_FIELD_Y = 5000.0


@dataclass(slots=True)
class DemoThreat:
    time: float
    escape_target: Vec3


def find_demo_threat(packet: GamePacket, index: int) -> DemoThreat | None:
    car = packet.players[index]
    location = Vec3(car.physics.location)
    velocity = Vec3(car.physics.velocity)
    forward = Orientation(car.physics.rotation).forward.flat().normalized()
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

        if closing_squared < 1 or offset.dot(closing) >= 0:
            continue

        time = -offset.dot(closing) / closing_squared

        if not 0 < time < WARNING_TIME:
            continue

        miss = offset + closing * time

        if miss.length() > DANGER_RADIUS:
            continue

        if soonest is not None and time >= soonest.time:
            continue

        line = opponent_velocity.flat().normalized()

        if line.length() < 1e-8:
            continue

        side = Vec3(-line.y, line.x, 0)

        left = _inside_field(
            location + side * SWERVE_SIDEWAYS + forward * SWERVE_FORWARD
        )

        right = _inside_field(
            location - side * SWERVE_SIDEWAYS + forward * SWERVE_FORWARD
        )

        collision_point = location + velocity * time
        opponent_point = Vec3(opponent.physics.location) + opponent_velocity * time

        def clearance(target: Vec3) -> float:
            movement = (target - location).flat().normalized()
            escape_position = collision_point + movement * SWERVE_SIDEWAYS
            return (escape_position - opponent_point).flat().length()

        escape = left if clearance(left) >= clearance(right) else right

        soonest = DemoThreat(time, escape)

    return soonest


def _inside_field(target: Vec3) -> Vec3:
    return Vec3(
        max(-MAX_FIELD_X, min(MAX_FIELD_X, target.x)),
        max(-MAX_FIELD_Y, min(MAX_FIELD_Y, target.y)),
        0,
    )
