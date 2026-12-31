import math

from rlbot.flat import AirState, BallPrediction, ControllerState, PlayerInfo

from util.orientation import Orientation, relative_location
from util.sequence import ControlStep, Sequence
from util.vec import Vec3

GOAL_Y = 5120.0
MAX_BALL_HEIGHT = 115.0
MAX_BALL_BOUNCE = 150.0
MIN_CLOSING_SPEED = 700.0
CONTACT_GAP = 170.0
EARLIEST_CONTACT = 0.28
LATEST_CONTACT = 0.2
MAX_AIM_ANGLE = 0.1
MIN_GOAL_ALIGNMENT = 0.9
OWN_HALF_LIMIT = -2000.0


def find_ground_pinch(
    car: PlayerInfo, prediction: BallPrediction, attack: float
) -> Sequence | None:
    if car.air_state != AirState.OnGround or car.physics.location.z > 25:
        return None

    if not prediction.slices:
        return None

    ball_physics = prediction.slices[0].physics
    ball = Vec3(ball_physics.location)
    location = Vec3(car.physics.location)
    offset = (ball - location).flat()

    if (
        ball.z > MAX_BALL_HEIGHT
        or abs(ball_physics.velocity.z) > MAX_BALL_BOUNCE
        or ball.y * attack < OWN_HALF_LIMIT
        or offset.length() < 1
    ):
        return None

    direction = offset.normalized()
    closing = (Vec3(car.physics.velocity) - Vec3(ball_physics.velocity)).dot(direction)

    if closing < MIN_CLOSING_SPEED:
        return None

    contact_time = (offset.length() - CONTACT_GAP) / closing
    relative = relative_location(location, Orientation(car.physics.rotation), ball)
    goal = Vec3(0, attack * GOAL_Y, 0)

    if (
        not LATEST_CONTACT <= contact_time <= EARLIEST_CONTACT
        or abs(math.atan2(relative.y, relative.x)) > MAX_AIM_ANGLE
        or direction.dot((goal - ball).flat().normalized()) < MIN_GOAL_ALIGNMENT
    ):
        return None

    print("VORTEX: ground pinch")
    return Sequence(
        [
            ControlStep(0.08, ControllerState(jump=True, throttle=1.0)),
            ControlStep(0.08, ControllerState(throttle=1.0)),
            ControlStep(0.05, ControllerState(jump=True, pitch=-1.0, throttle=1.0)),
            ControlStep(0.65, ControllerState(throttle=1.0)),
        ]
    )
