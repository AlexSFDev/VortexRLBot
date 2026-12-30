import math

from rlbot.flat import AirState, BallPrediction, PlayerInfo

from util.orientation import Orientation
from util.vec import Vec3

SIDE_WALL_X = 4096.0
NEAR_WALL = 3800.0
MIN_HEIGHT = 200.0
MAX_HEIGHT = 1500.0
MAX_DEPTH = 4500.0
MIN_TIME = 0.6
MAX_TIME = 3.5
DRIVE_SPEED = 1400.0
CONTACT_REACH = 150.0
SLICE_STEP = 6


def is_on_wall(car: PlayerInfo) -> bool:
    return (
        car.air_state == AirState.OnGround
        and Orientation(car.physics.rotation).up.z < 0.5
        and car.physics.location.z > 100
    )


def find_wall_target(
    car: PlayerInfo,
    prediction: BallPrediction,
    now: float,
    plan: str,
    target: Vec3,
) -> tuple[Vec3, str] | None:
    on_wall = is_on_wall(car)

    if plan == "ATTACK":
        point = _find_wall_ball(car, prediction, now, on_wall)
        if point is not None:
            return point, "WALL"

    if not on_wall:
        return None

    location = Vec3(car.physics.location)
    if abs(location.x) > NEAR_WALL:
        return Vec3(location.x, target.y, 0), "LEAVE WALL"
    return Vec3(target.x, location.y, 0), "LEAVE WALL"


def _find_wall_ball(
    car: PlayerInfo, prediction: BallPrediction, now: float, on_wall: bool
) -> Vec3 | None:
    location = Vec3(car.physics.location)
    attack = 1.0 if car.team == 0 else -1.0

    for index in range(0, len(prediction.slices), SLICE_STEP):
        ball_slice = prediction.slices[index]
        time_left = ball_slice.game_seconds - now
        if time_left > MAX_TIME:
            break

        ball = Vec3(ball_slice.physics.location)
        if (
            time_left < MIN_TIME
            or abs(ball.x) < NEAR_WALL
            or not MIN_HEIGHT < ball.z < MAX_HEIGHT
            or abs(ball.y) > MAX_DEPTH
            or (ball.y - location.y) * attack < -500
        ):
            continue

        wall_x = math.copysign(SIDE_WALL_X, ball.x)
        point = Vec3(wall_x, ball.y, ball.z)

        if on_wall:
            if location.x * wall_x < 0 or abs(location.x) < NEAR_WALL:
                continue
            distance = location.dist(point)
        else:
            base = Vec3(wall_x, ball.y, 0)
            distance = (base - location).flat().length() + ball.z

        if distance - CONTACT_REACH <= DRIVE_SPEED * time_left:
            return point

    return None
