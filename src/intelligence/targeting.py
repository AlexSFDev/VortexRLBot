from rlbot.flat import BallPrediction, PlayerInfo

from intelligence.arrival import UNREACHABLE, drive_time, find_reachable
from util.vec import Vec3

MAX_TARGET_X = 3900.0
MAX_TARGET_Y = 5000.0
REACHABLE_HEIGHT = 150.0
MAX_SPEED = 2300.0
MIN_TIMED_SPEED = 500.0
EARLY_MARGIN = 0.25
UPFIELD_MARGIN = 350.0


def find_intercept(
    car: PlayerInfo, prediction: BallPrediction, ball: Vec3, now: float
) -> tuple[Vec3, float]:
    location, time_left = find_reachable(car, prediction, now, REACHABLE_HEIGHT)
    if location is None:
        return ball, UNREACHABLE
    return location, time_left


def choose_target(
    car: PlayerInfo, intercept: Vec3, goal: Vec3, time_left: float
) -> tuple[Vec3, str, float]:
    car_location = Vec3(car.physics.location)
    attack = 1.0 if car.team == 0 else -1.0

    if (car_location.y - intercept.y) * attack > UPFIELD_MARGIN:
        side = 1.0 if car_location.x >= intercept.x else -1.0
        retreat = Vec3(intercept.x + side * 800, intercept.y - attack * 1500, 0)
        return _inside_field(retreat), "ROTATE BACK", MAX_SPEED

    shot_direction = (goal - intercept).flat().normalized()
    distance = (intercept - car_location).flat().length()
    offset = max(120.0, min(distance * 0.4, 1000.0))
    target = _inside_field(intercept - shot_direction * offset)
    speed = MAX_SPEED

    if time_left < UNREACHABLE and drive_time(car, intercept) < time_left - EARLY_MARGIN:
        path = (target - car_location).flat().length()
        path += (intercept - target).flat().length()
        speed = max(MIN_TIMED_SPEED, min(MAX_SPEED, path / time_left))

    return target, "ATTACK", speed


def _inside_field(target: Vec3) -> Vec3:
    return Vec3(
        max(-MAX_TARGET_X, min(MAX_TARGET_X, target.x)),
        max(-MAX_TARGET_Y, min(MAX_TARGET_Y, target.y)),
        target.z,
    )
