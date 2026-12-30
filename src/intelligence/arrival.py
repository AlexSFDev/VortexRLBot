from rlbot.flat import BallPrediction, PlayerInfo

from mechanics.flip import angle_to
from util.vec import Vec3

UNREACHABLE = 6.0
REACH_HEIGHT = 300.0
CONTACT_REACH = 150.0
CRUISE_SPEED = 1400.0
BOOSTED_SPEED = 1800.0
TURN_SECONDS_PER_RADIAN = 0.4
SLICE_STEP = 6


def time_to_reach(car: PlayerInfo, prediction: BallPrediction, now: float) -> float:
    location = Vec3(car.physics.location)
    base_speed = BOOSTED_SPEED if car.boost > 20 else CRUISE_SPEED
    speed = max(Vec3(car.physics.velocity).length(), base_speed)

    for index in range(0, len(prediction.slices), SLICE_STEP):
        ball_slice = prediction.slices[index]
        ball = Vec3(ball_slice.physics.location)
        time_left = ball_slice.game_seconds - now
        if time_left <= 0 or ball.z > REACH_HEIGHT:
            continue
        driving_time = time_left - abs(angle_to(car, ball)) * TURN_SECONDS_PER_RADIAN
        distance = (ball - location).flat().length() - CONTACT_REACH
        if distance <= speed * driving_time:
            return time_left

    return UNREACHABLE
