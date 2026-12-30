from typing import Callable

from rlbot.flat import AirState, BallPrediction, GamePacket

from intelligence.shot_selector import pick_goal_point
from mechanics.aerial import (
    BOOST_ACCELERATION,
    BOOST_PER_SECOND,
    CONTACT_OFFSET,
    Aerial,
    required_acceleration,
)
from util.vec import Vec3

BACKBOARD_DEPTH = 4800.0
MIN_BOUNCE_HEIGHT = 650.0
MIN_CAR_HEIGHT = 200.0
MIN_BALL_HEIGHT = 350.0
MAX_BALL_HEIGHT = 1800.0
MIN_FIELD_DEPTH = 2500.0
MIN_TIME = 0.35
MAX_TIME = 2.5
MAX_ACCELERATION = 950.0
MIN_BOOST = 10
AIRBORNE_HEAD_START = 10.0
SLICE_STEP = 4


def find_rebound(prediction: BallPrediction, attack: float) -> int | None:
    slices = prediction.slices

    for index in range(SLICE_STEP, len(slices), SLICE_STEP):
        before = slices[index - SLICE_STEP].physics
        after = slices[index].physics
        if (
            before.velocity.y * attack > 0
            and after.velocity.y * attack < 0
            and before.location.y * attack > BACKBOARD_DEPTH
            and before.location.z > MIN_BOUNCE_HEIGHT
        ):
            return index

    return None


def find_double_tap(
    packet: GamePacket, index: int, prediction: Callable[[], BallPrediction]
) -> Aerial | None:
    car = packet.players[index]
    location = Vec3(car.physics.location)

    if (
        car.air_state == AirState.OnGround
        or location.z < MIN_CAR_HEIGHT
        or car.boost < MIN_BOOST
    ):
        return None

    attack = 1.0 if car.team == 0 else -1.0
    rebound = find_rebound(prediction(), attack)

    if rebound is None:
        return None

    now = packet.match_info.seconds_elapsed
    slices = prediction().slices

    for i in range(rebound, len(slices), SLICE_STEP):
        ball_slice = slices[i]
        time_left = ball_slice.game_seconds - now
        if time_left > MAX_TIME:
            break

        ball = Vec3(ball_slice.physics.location)
        if (
            time_left < MIN_TIME
            or not MIN_BALL_HEIGHT < ball.z < MAX_BALL_HEIGHT
            or ball.y * attack < MIN_FIELD_DEPTH
        ):
            continue

        aim = pick_goal_point(packet, index, ball)
        target = ball - (aim - ball).normalized() * CONTACT_OFFSET
        acceleration = required_acceleration(
            car,
            target,
            time_left,
            AIRBORNE_HEAD_START,
            packet.match_info.world_gravity_z,
            False,
        ).length()
        boost_needed = acceleration / BOOST_ACCELERATION * time_left * BOOST_PER_SECOND

        if acceleration < MAX_ACCELERATION and car.boost >= boost_needed:
            return Aerial(
                index,
                prediction,
                target,
                ball,
                ball_slice.game_seconds,
                False,
                head_start=AIRBORNE_HEAD_START,
            )

    return None
