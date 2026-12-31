import math

from rlbot.flat import AirState, BallPrediction, ControllerState, PlayerInfo

from util.orientation import Orientation, relative_location
from util.sequence import ControlStep, Sequence
from util.vec import Vec3

GOAL_Y = 5120.0
CONTACT_GAP = 170.0
EARLIEST_CONTACT = 0.3
LATEST_CONTACT = 0.18
WAIT_CONTACT = 0.6
OWN_HALF_LIMIT = -2000.0
GROUND_MAX_HEIGHT = 120.0
GROUND_MAX_BOUNCE = 180.0
GROUND_MIN_CLOSING = 600.0
GROUND_MAX_AIM = 0.15
GROUND_MIN_ALIGNMENT = 0.85
WALL_NEAR_X = 3820.0
WALL_MAX_HEIGHT = 220.0
WALL_MAX_BOUNCE = 250.0
WALL_MAX_DEPTH = 4000.0
WALL_MIN_CLOSING = 900.0
WALL_MAX_AIM = 0.25
APPROACH_ANGLE = 0.5
APPROACH_MIN_TIME = 0.4
APPROACH_MAX_TIME = 3.0
APPROACH_SPEED = 1500.0
APPROACH_MAX_X = 3900.0
SLICE_STEP = 6


def find_pinch(
    car: PlayerInfo, prediction: BallPrediction, attack: float
) -> tuple[Sequence | None, bool]:
    if car.air_state != AirState.OnGround or car.physics.location.z > 25:
        return None, False

    if not prediction.slices:
        return None, False

    ball_physics = prediction.slices[0].physics
    ball = Vec3(ball_physics.location)
    location = Vec3(car.physics.location)
    offset = (ball - location).flat()

    if ball.y * attack < OWN_HALF_LIMIT or offset.length() < 1:
        return None, False

    direction = offset.normalized()
    closing = (Vec3(car.physics.velocity) - Vec3(ball_physics.velocity)).dot(direction)
    relative = relative_location(location, Orientation(car.physics.rotation), ball)
    aim = abs(math.atan2(relative.y, relative.x))

    if abs(ball.x) > WALL_NEAR_X:
        kind = "wall"
        side = math.copysign(1.0, ball.x)
        ready = (
            ball.z < WALL_MAX_HEIGHT
            and abs(ball_physics.velocity.z) < WALL_MAX_BOUNCE
            and abs(ball.y) < WALL_MAX_DEPTH
            and closing > WALL_MIN_CLOSING
            and aim < WALL_MAX_AIM
            and 0.2 < direction.x * side < 0.85
            and direction.y * attack > 0.4
        )
    else:
        kind = "ground"
        goal = Vec3(0, attack * GOAL_Y, 0)
        ready = (
            ball.z < GROUND_MAX_HEIGHT
            and abs(ball_physics.velocity.z) < GROUND_MAX_BOUNCE
            and closing > GROUND_MIN_CLOSING
            and aim < GROUND_MAX_AIM
            and direction.dot((goal - ball).flat().normalized()) > GROUND_MIN_ALIGNMENT
        )

    if not ready:
        return None, False

    contact_time = (offset.length() - CONTACT_GAP) / closing

    if EARLIEST_CONTACT < contact_time <= WAIT_CONTACT:
        return None, True

    if not LATEST_CONTACT <= contact_time <= EARLIEST_CONTACT:
        return None, False

    print(f"VORTEX: {kind} pinch")
    dodge_angle = math.atan2(relative.y, relative.x)
    hop_time = 0.12 if ball.z > 150 else 0.07
    flip = ControllerState(
        jump=True,
        pitch=-math.cos(dodge_angle),
        yaw=math.sin(dodge_angle),
        throttle=1.0,
    )
    sequence = Sequence(
        [
            ControlStep(hop_time, ControllerState(jump=True, throttle=1.0)),
            ControlStep(0.06, ControllerState(throttle=1.0)),
            ControlStep(0.05, flip),
            ControlStep(0.65, ControllerState(throttle=1.0)),
        ]
    )
    return sequence, False


def find_pinch_approach(
    car: PlayerInfo, prediction: BallPrediction, now: float
) -> Vec3 | None:
    if car.air_state != AirState.OnGround or car.physics.location.z > 25:
        return None

    location = Vec3(car.physics.location)
    attack = 1.0 if car.team == 0 else -1.0

    for index in range(0, len(prediction.slices), SLICE_STEP):
        ball_slice = prediction.slices[index]
        time_left = ball_slice.game_seconds - now
        if time_left > APPROACH_MAX_TIME:
            break

        ball = Vec3(ball_slice.physics.location)
        side = math.copysign(1.0, ball.x)
        distance = (ball - location).flat().length()

        if (
            time_left < APPROACH_MIN_TIME
            or abs(ball.x) < WALL_NEAR_X
            or ball.z > WALL_MAX_HEIGHT
            or abs(ball_slice.physics.velocity.z) > WALL_MAX_BOUNCE
            or abs(ball.y) > WALL_MAX_DEPTH
            or ball.y * attack < OWN_HALF_LIMIT
            or (ball.y - location.y) * attack < 300
            or (ball.x - location.x) * side < 150
            or distance - CONTACT_GAP > APPROACH_SPEED * time_left
        ):
            continue

        direction = Vec3(
            side * math.sin(APPROACH_ANGLE), attack * math.cos(APPROACH_ANGLE), 0
        )
        offset = min(distance * 0.45, 1000.0) if distance > 500 else 0.0
        target = ball - direction * offset
        return Vec3(
            max(-APPROACH_MAX_X, min(APPROACH_MAX_X, target.x)), target.y, 0
        )

    return None
