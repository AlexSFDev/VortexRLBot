import math

from rlbot.flat import BallPrediction, PlayerInfo

from mechanics.flip import angle_to
from util.orientation import Orientation
from util.vec import Vec3

UNREACHABLE = 6.0
REACH_HEIGHT = 300.0
CONTACT_REACH = 150.0
BOOSTED_TOP_SPEED = 2300.0
THROTTLE_TOP_SPEED = 1410.0
BOOSTED_ACCELERATION = 1500.0
THROTTLE_ACCELERATION = 800.0
TURN_SECONDS_PER_RADIAN = 0.45
SLICE_STEP = 4


def drive_time(car: PlayerInfo, point: Vec3) -> float:
    angle = abs(angle_to(car, point))
    location = Vec3(car.physics.location)
    distance = max(0.0, (point - location).flat().length() - CONTACT_REACH)
    forward = Orientation(car.physics.rotation).forward
    speed = max(0.0, Vec3(car.physics.velocity).dot(forward))
    boosted = car.boost > 20
    top = BOOSTED_TOP_SPEED if boosted else THROTTLE_TOP_SPEED
    acceleration = BOOSTED_ACCELERATION if boosted else THROTTLE_ACCELERATION
    start = min(speed * max(0.0, 1 - angle / math.pi), top)
    ramp_time = (top - start) / acceleration
    ramp_distance = (start + top) / 2 * ramp_time

    if distance <= ramp_distance:
        root = math.sqrt(start**2 + 2 * acceleration * distance)
        travel = (root - start) / acceleration
    else:
        travel = ramp_time + (distance - ramp_distance) / top

    return angle * TURN_SECONDS_PER_RADIAN + travel


def find_reachable(
    car: PlayerInfo, prediction: BallPrediction, now: float, max_height: float
) -> tuple[Vec3 | None, float]:
    for index in range(0, len(prediction.slices), SLICE_STEP):
        ball_slice = prediction.slices[index]
        ball = Vec3(ball_slice.physics.location)
        time_left = ball_slice.game_seconds - now
        if time_left <= 0 or ball.z > max_height:
            continue
        if drive_time(car, ball) <= time_left:
            return ball, time_left

    return None, UNREACHABLE


def time_to_reach(car: PlayerInfo, prediction: BallPrediction, now: float) -> float:
    return find_reachable(car, prediction, now, REACH_HEIGHT)[1]
