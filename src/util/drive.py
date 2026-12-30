import math

from rlbot.flat import PlayerInfo

from util.orientation import Orientation, relative_location
from util.vec import Vec3

CURVATURE_BY_SPEED = (
    (0.0, 0.0069),
    (500.0, 0.00398),
    (1000.0, 0.00235),
    (1500.0, 0.001375),
    (1750.0, 0.0011),
    (2300.0, 0.00088),
)


def limit_to_safe_range(value: float) -> float:
    return max(-1.0, min(1.0, value))


def max_speed_for_curvature(curvature: float) -> float:
    if curvature <= CURVATURE_BY_SPEED[-1][1]:
        return CURVATURE_BY_SPEED[-1][0]
    for (low_speed, high_curve), (high_speed, low_curve) in zip(
        CURVATURE_BY_SPEED, CURVATURE_BY_SPEED[1:]
    ):
        if curvature >= low_curve:
            ratio = max(0.0, (high_curve - curvature) / (high_curve - low_curve))
            return low_speed + ratio * (high_speed - low_speed)
    return 0.0


def steer_toward_target(car: PlayerInfo, target: Vec3) -> float:
    orientation = Orientation(car.physics.rotation)
    relative = relative_location(Vec3(car.physics.location), orientation, target)
    angle = math.atan2(relative.y, relative.x)
    yaw_rate = Vec3(car.physics.angular_velocity).dot(orientation.up)
    return limit_to_safe_range(angle * 3.5 - yaw_rate * 0.25)
