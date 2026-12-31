import math

from rlbot.flat import BallPrediction, PlayerInfo

from mechanics.flip import angle_to
from util.orientation import Orientation
from util.vec import Vec3

UNREACHABLE = 6.0
REACH_HEIGHT = 150.0
CONTACT_REACH = 150.0
BOOSTED_TOP_SPEED = 2300.0
THROTTLE_TOP_SPEED = 1410.0
BOOSTED_ACCELERATION = 1500.0
THROTTLE_ACCELERATION = 800.0
BOOST_CONSUMPTION = 33.3
TURN_SECONDS_PER_RADIAN = 0.45
SLICE_STEP = 4


def drive_time(car: PlayerInfo, point: Vec3) -> float:
    location = Vec3(car.physics.location)
    distance = max(
        0.0,
        (point - location).flat().length() - CONTACT_REACH,
    )

    angle = abs(angle_to(car, point))
    forward = Orientation(car.physics.rotation).forward
    speed = max(0.0, Vec3(car.physics.velocity).dot(forward))
    speed = min(speed, BOOSTED_TOP_SPEED)

    start = speed * max(0.0, 1.0 - angle / math.pi)
    turn_time = angle * TURN_SECONDS_PER_RADIAN
    boost_time = max(0.0, car.boost) / BOOST_CONSUMPTION

    travel = 0.0

    if boost_time > 0 and start < BOOSTED_TOP_SPEED:
        ramp_time = min(
            boost_time,
            (BOOSTED_TOP_SPEED - start) / BOOSTED_ACCELERATION,
        )

        end_speed = start + BOOSTED_ACCELERATION * ramp_time
        ramp_distance = (start + end_speed) * 0.5 * ramp_time

        if distance <= ramp_distance:
            return turn_time + (
                math.sqrt(
                    start**2 + 2.0 * BOOSTED_ACCELERATION * distance
                ) - start
            ) / BOOSTED_ACCELERATION

        distance -= ramp_distance
        travel += ramp_time
        start = end_speed

    if start < THROTTLE_TOP_SPEED:
        ramp_time = (
            THROTTLE_TOP_SPEED - start
        ) / THROTTLE_ACCELERATION

        ramp_distance = (
            start + THROTTLE_TOP_SPEED
        ) * 0.5 * ramp_time

        if distance <= ramp_distance:
            return turn_time + travel + (
                math.sqrt(
                    start**2 + 2.0 * THROTTLE_ACCELERATION * distance
                ) - start
            ) / THROTTLE_ACCELERATION

        distance -= ramp_distance
        travel += ramp_time
        start = THROTTLE_TOP_SPEED

    return turn_time + travel + distance / max(start, 1.0)


def find_reachable(
    car: PlayerInfo,
    prediction: BallPrediction,
    now: float,
    max_height: float,
) -> tuple[Vec3 | None, float]:
    for index in range(0, len(prediction.slices), SLICE_STEP):
        ball_slice = prediction.slices[index]
        time_left = ball_slice.game_seconds - now

        if time_left <= 0:
            continue

        if time_left >= UNREACHABLE:
            break

        ball = Vec3(ball_slice.physics.location)

        if ball.z > max_height:
            continue

        if drive_time(car, ball) <= time_left:
            return ball, time_left

    return None, UNREACHABLE


def time_to_reach(
    car: PlayerInfo,
    prediction: BallPrediction,
    now: float,
) -> float:
    return find_reachable(car, prediction, now, REACH_HEIGHT)[1]
