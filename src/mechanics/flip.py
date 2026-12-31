import math

from rlbot.flat import BallPrediction, ControllerState, PlayerInfo

from mechanics.pinch import find_pinch
from util.orientation import Orientation, relative_location
from util.sequence import ControlStep, Sequence
from util.vec import Vec3

CONTACT_SLICES = (18, 27, 36)
CONTACT_DISTANCE = 220.0
MAX_JUMP_BALL_HEIGHT = 280.0
LOW_BALL_HEIGHT = 150.0
MAX_AIM_ANGLE = 0.5
MIN_SPEED = 300.0
MIN_FORWARD_ALIGNMENT = 0.1


def angle_to(car: PlayerInfo, target: Vec3) -> float:
    relative = relative_location(
        Vec3(car.physics.location), Orientation(car.physics.rotation), target
    )
    return math.atan2(relative.y, relative.x)


def dodge(angle: float, jump_time: float) -> Sequence:
    return Sequence(
        [
            ControlStep(jump_time, ControllerState(jump=True, throttle=1.0)),
            ControlStep(0.04, ControllerState(throttle=1.0)),
            ControlStep(
                0.05,
                ControllerState(
                    jump=True,
                    pitch=-math.cos(angle),
                    yaw=math.sin(angle),
                    throttle=1.0,
                ),
            ),
            ControlStep(0.65, ControllerState(throttle=1.0)),
        ]
    )


def dodge_into_ball(
    car: PlayerInfo, prediction: BallPrediction, attack: float
) -> Sequence | None:
    pinch, waiting = find_pinch(car, prediction, attack)
    if pinch is not None or waiting:
        return pinch

    location = Vec3(car.physics.location)
    velocity = Vec3(car.physics.velocity)

    if velocity.length() < MIN_SPEED:
        return None

    for index in CONTACT_SLICES:
        if index >= len(prediction.slices):
            break

        ball = Vec3(prediction.slices[index].physics.location)
        future_car = location + velocity * (index / 120)
        to_ball = (ball - location).flat()
        angle = angle_to(car, ball)

        if (
            ball.z <= MAX_JUMP_BALL_HEIGHT
            and abs(angle) <= MAX_AIM_ANGLE
            and (ball - future_car).flat().length() <= CONTACT_DISTANCE
            and to_ball.length() >= 1
            and to_ball.normalized().y * attack >= MIN_FORWARD_ALIGNMENT
        ):
            return dodge(angle, 0.08 if ball.z <= LOW_BALL_HEIGHT else 0.2)

    return None
