from rlbot.flat import AirState, BallPrediction, ControllerState, PlayerInfo

from util.sequence import ControlStep, Sequence
from util.vec import Vec3

MIN_HEIGHT = 150.0
MAX_HEIGHT = 320.0
DOUBLE_JUMP_HEIGHT = 230.0
CONTACT_DISTANCE = 160.0
FIRST_SLICE = 30
LAST_SLICE = 72
SLICE_STEP = 6


def find_jump_save(car: PlayerInfo, prediction: BallPrediction) -> Sequence | None:
    if car.air_state != AirState.OnGround or car.physics.location.z > 25:
        return None

    location = Vec3(car.physics.location)
    velocity = Vec3(car.physics.velocity)
    last = min(LAST_SLICE + 1, len(prediction.slices))

    for index in range(FIRST_SLICE, last, SLICE_STEP):
        ball = Vec3(prediction.slices[index].physics.location)
        future_car = location + velocity * (index / 120)

        if (
            MIN_HEIGHT < ball.z < MAX_HEIGHT
            and (ball - future_car).flat().length() < CONTACT_DISTANCE
        ):
            jump = ControllerState(jump=True, throttle=1.0)
            steps = [ControlStep(0.2, jump)]
            if ball.z > DOUBLE_JUMP_HEIGHT:
                steps.append(ControlStep(0.04, ControllerState(throttle=1.0)))
                steps.append(ControlStep(0.05, jump))
            return Sequence(steps)

    return None
