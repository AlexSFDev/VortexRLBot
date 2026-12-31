from rlbot.flat import BallPrediction, PlayerInfo

from intelligence.arrival import UNREACHABLE, find_reachable
from util.vec import Vec3

MAX_TARGET_X = 3900.0
MAX_TARGET_Y = 5000.0
MAX_SPEED = 2300.0
UPFIELD_MARGIN = 350.0

CONTACT_OFFSET = 100.0
FOLLOW_THROUGH = 230.0
SETUP_DISTANCE = 650.0
PATH_CLEARANCE = 300.0
SIDE_CLEARANCE = 600.0

CLOSE_DISTANCE = 450.0
MIN_ALIGNMENT = 0.75


def find_intercept(
    car: PlayerInfo,
    prediction: BallPrediction,
    ball: Vec3,
    now: float,
) -> tuple[Vec3, float]:
    location, time_left = find_reachable(
        car, prediction, now, 150.0
    )

    if location is None:
        return ball, UNREACHABLE

    return location, time_left


def choose_target(
    car: PlayerInfo,
    intercept: Vec3,
    goal: Vec3,
    time_left: float,
) -> tuple[Vec3, str, float]:
    location = Vec3(car.physics.location).flat()
    ball = intercept.flat()
    attack = 1.0 if car.team == 0 else -1.0

    shot_direction = (goal - intercept).flat().normalized()

    if shot_direction.length() < 1e-8:
        shot_direction = Vec3(0, attack, 0)

    to_ball = ball - location
    distance = to_ball.length()

    if (location.y - ball.y) * attack > UPFIELD_MARGIN:
        side = 1.0 if location.x >= ball.x else -1.0

        retreat = Vec3(
            ball.x + side * SIDE_CLEARANCE,
            ball.y - attack * 1500.0,
            0,
        )

        retreat = _avoid_ball(
            location, retreat, ball, shot_direction
        )

        return _inside_field(retreat), "ROTATE BACK", MAX_SPEED

    approach = to_ball.normalized()

    alignment = (
        approach.dot(shot_direction)
        if distance > 1.0
        else 0.0
    )

    velocity = Vec3(car.physics.velocity).flat()
    speed = velocity.length()

    velocity_alignment = (
        velocity.normalized().dot(shot_direction)
        if speed > 200.0
        else alignment
    )

    behind_ball = (
        (ball - location).dot(shot_direction) > 0
    )

    lined_up = (
        behind_ball
        and alignment >= MIN_ALIGNMENT
        and velocity_alignment > 0.5
    )

    if lined_up:
        target = ball + shot_direction * FOLLOW_THROUGH

    else:
        offset = min(SETUP_DISTANCE, distance * 0.5)

        setup = (
            ball - shot_direction * max(CONTACT_OFFSET, offset)
        )

        target = _avoid_ball(
            location, setup, ball, shot_direction
        )

        if distance < CLOSE_DISTANCE and behind_ball:
            target = ball - shot_direction * CONTACT_OFFSET

    return _inside_field(target), "ATTACK", MAX_SPEED


def _avoid_ball(
    location: Vec3,
    target: Vec3,
    ball: Vec3,
    shot_direction: Vec3,
) -> Vec3:
    route = (target - location).flat()
    length_squared = route.dot(route)

    if length_squared < 1.0:
        return target

    fraction = max(
        0.0,
        min(1.0, (ball - location).dot(route) / length_squared),
    )

    closest = location + route * fraction
    clearance = (closest - ball).length()

    if clearance >= PATH_CLEARANCE:
        return target

    if (location - ball).length() < CONTACT_OFFSET:
        return target

    lateral = Vec3(-shot_direction.y, shot_direction.x, 0)

    side = 1.0 if (location - ball).dot(lateral) >= 0 else -1.0

    waypoint = (
        ball
        - shot_direction * SETUP_DISTANCE
        + lateral * side * SIDE_CLEARANCE
    )

    return waypoint


def _inside_field(target: Vec3) -> Vec3:
    return Vec3(
        max(-MAX_TARGET_X, min(MAX_TARGET_X, target.x)),
        max(-MAX_TARGET_Y, min(MAX_TARGET_Y, target.y)),
        0,
    )
