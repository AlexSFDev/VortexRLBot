import math

from rlbot.flat import BallPrediction, ControllerState, PlayerInfo

from mechanics.pinch import find_pinch
from util.orientation import Orientation, relative_location
from util.sequence import ControlStep, Sequence
from util.vec import Vec3

MIN_CONTACT_TIME = 0.18
MAX_CONTACT_TIME = 0.48
CONTACT_DISTANCE = 165.0
MAX_JUMP_BALL_HEIGHT = 230.0
LOW_BALL_HEIGHT = 150.0
MAX_AIM_ANGLE = 0.35
MIN_SPEED = 350.0
MIN_FORWARD_ALIGNMENT = 0.65
MIN_SHOT_ALIGNMENT = 0.35
DODGE_ACCELERATION = 500.0
SLICE_STEP = 2


def angle_to(car: PlayerInfo, target: Vec3) -> float:
    relative = relative_location(
        Vec3(car.physics.location),
        Orientation(car.physics.rotation),
        target,
    )
    return math.atan2(relative.y, relative.x)


def dodge(angle: float, jump_time: float) -> Sequence:
    return Sequence(
        [
            ControlStep(
                jump_time,
                ControllerState(jump=True, throttle=1.0),
            ),
            ControlStep(
                0.04,
                ControllerState(throttle=1.0),
            ),
            ControlStep(
                0.05,
                ControllerState(
                    jump=True,
                    pitch=-math.cos(angle),
                    yaw=math.sin(angle),
                    throttle=1.0,
                ),
            ),
            ControlStep(
                0.65,
                ControllerState(throttle=1.0),
            ),
        ]
    )


def dodge_into_ball(
    car: PlayerInfo,
    prediction: BallPrediction,
    attack: float,
) -> Sequence | None:
    location = Vec3(car.physics.location)
    velocity = Vec3(car.physics.velocity).flat()
    orientation = Orientation(car.physics.rotation)
    forward = orientation.forward.flat().normalized()

    if (
        velocity.length() < MIN_SPEED
        or forward.length() < 0.9
        or orientation.up.z < 0.9
        or not prediction.slices
    ):
        return None

    pinch, waiting = find_pinch(car, prediction, attack)

    if pinch is not None or waiting:
        return pinch

    prediction_start = prediction.slices[0].game_seconds

    best_angle = None
    best_jump_time = 0.08
    best_score = float("inf")

    for index in range(0, len(prediction.slices), SLICE_STEP):
        ball_slice = prediction.slices[index]
        time_left = ball_slice.game_seconds - prediction_start

        if time_left < MIN_CONTACT_TIME:
            continue

        if time_left > MAX_CONTACT_TIME:
            break

        ball = Vec3(ball_slice.physics.location)

        if ball.z > MAX_JUMP_BALL_HEIGHT:
            continue

        to_ball = (ball - location).flat()
        distance = to_ball.length()

        if distance < 1.0:
            continue

        direction = to_ball.normalized()
        forward_alignment = forward.dot(direction)
        shot_alignment = direction.y * attack
        angle = angle_to(car, ball)

        if (
            abs(angle) > MAX_AIM_ANGLE
            or forward_alignment < MIN_FORWARD_ALIGNMENT
            or shot_alignment < MIN_SHOT_ALIGNMENT
        ):
            continue

        jump_time = (
            0.08 if ball.z <= LOW_BALL_HEIGHT else 0.2
        )

        dodge_start = jump_time + 0.04

        if time_left < dodge_start:
            continue

        dodge_duration = time_left - dodge_start

        future_car = (
            location.flat()
            + velocity * time_left
            + direction
            * (0.5 * DODGE_ACCELERATION * dodge_duration**2)
        )

        miss_distance = (ball.flat() - future_car).length()

        if miss_distance > CONTACT_DISTANCE:
            continue

        score = (
            miss_distance
            + abs(angle) * 100.0
            + time_left * 30.0
        )

        if score < best_score:
            best_score = score
            best_angle = angle
            best_jump_time = jump_time

    if best_angle is None:
        return None

    return dodge(best_angle, best_jump_time)
