from dataclasses import dataclass

from rlbot.flat import BallPrediction, GamePacket, PlayerInfo

from intelligence.arrival import drive_time
from util.vec import Vec3

GOAL_Y = 5120.0
GOAL_HALF_WIDTH = 800.0
GOAL_HEIGHT = 642.0
BALL_RADIUS = 92.75
MAX_SPEED = 2300.0
SAVE_HEIGHT = 250.0
SAVE_SLICE_STEP = 3
CONTACT_MARGIN = 0.05
CORNER_X = 3500.0
CORNER_DEPTH = 2000.0
CLEAR_OFFSET = 110.0
SHADOW_GAP = 1800.0
GOAL_BUFFER = 300.0
MIN_DEFENCE_SPEED = 300.0
MAX_TARGET_X = 3900.0
MAX_TARGET_Y = 5000.0
SHADOW_LOOKAHEAD = 0.3


@dataclass(slots=True)
class DefencePlan:
    name: str
    target: Vec3
    speed: float


def _goal_threat(
    prediction: BallPrediction,
    attack: float,
    now: float,
) -> tuple[Vec3, float] | None:
    goal_line = -attack * (GOAL_Y + BALL_RADIUS)

    previous = None

    for ball_slice in prediction.slices:
        if ball_slice.game_seconds < now:
            continue

        position = Vec3(ball_slice.physics.location)

        if previous is not None:
            previous_position, previous_time = previous

            before = (previous_position.y - goal_line) * attack
            after = (position.y - goal_line) * attack

            if before > 0 and after <= 0:
                fraction = before / (before - after)
                crossing = previous_position + (
                    position - previous_position
                ) * fraction

                crossing_time = previous_time + (
                    ball_slice.game_seconds - previous_time
                ) * fraction

                if (
                    abs(crossing.x) <= GOAL_HALF_WIDTH
                    and crossing.z <= GOAL_HEIGHT
                ):
                    return crossing, crossing_time

        previous = position, ball_slice.game_seconds

    return None


def _inside_field(target: Vec3) -> Vec3:
    return Vec3(
        max(-MAX_TARGET_X, min(MAX_TARGET_X, target.x)),
        max(-MAX_TARGET_Y, min(MAX_TARGET_Y, target.y)),
        0,
    )


def _clear_target(ball: Vec3, location: Vec3, attack: float) -> Vec3:
    side = ball.x

    if abs(side) < 200:
        side = ball.x - location.x

    corner = Vec3(
        CORNER_X if side >= 0 else -CORNER_X,
        max(
            -MAX_TARGET_Y,
            min(MAX_TARGET_Y, ball.y + attack * CORNER_DEPTH),
        ),
        0,
    )

    direction = (corner - ball).flat().normalized()

    return _inside_field(ball - direction * CLEAR_OFFSET)


def save_plan(
    packet: GamePacket,
    car: PlayerInfo,
    prediction: BallPrediction,
) -> DefencePlan | None:
    if not packet.balls:
        return None

    attack = 1.0 if car.team == 0 else -1.0
    now = packet.match_info.seconds_elapsed
    threat = _goal_threat(prediction, attack, now)

    if threat is None:
        return None

    crossing, goal_time = threat
    location = Vec3(car.physics.location)

    best_target = None
    best_score = float("-inf")

    for index in range(0, len(prediction.slices), SAVE_SLICE_STEP):
        ball_slice = prediction.slices[index]

        if ball_slice.game_seconds >= goal_time:
            break

        time_left = ball_slice.game_seconds - now

        if time_left <= 0:
            continue

        ball = Vec3(ball_slice.physics.location)

        if ball.z > SAVE_HEIGHT:
            continue

        arrival = drive_time(car, ball)
        slack = time_left - arrival

        if slack < 0:
            continue

        target = _clear_target(ball, location, attack)
        alignment = (
            (ball - location).flat().normalized()
            .dot((ball - target).flat().normalized())
        )

        goal_side = (ball.y - location.y) * attack >= 0

        score = (
            min(slack, 0.5) * 2.0
            + alignment
            + (0.5 if goal_side else 0.0)
            - time_left * 0.5
        )

        if score > best_score:
            best_score = score
            best_target = target

    if best_target is not None:
        return DefencePlan("SAVE", best_target, MAX_SPEED)

    block_x = max(
        -GOAL_HALF_WIDTH,
        min(GOAL_HALF_WIDTH, crossing.x),
    )

    block = Vec3(
        block_x,
        -attack * (GOAL_Y - GOAL_BUFFER),
        0,
    )

    return DefencePlan("SAVE", block, MAX_SPEED)


def shadow_plan(packet: GamePacket, car: PlayerInfo) -> DefencePlan:
    attack = 1.0 if car.team == 0 else -1.0

    ball = Vec3(packet.balls[0].physics.location)
    velocity = Vec3(packet.balls[0].physics.velocity)
    location = Vec3(car.physics.location)

    projected = _inside_field(
        ball + velocity.flat() * SHADOW_LOOKAHEAD
    )

    own_goal = Vec3(0, -attack * (GOAL_Y - GOAL_BUFFER), 0)
    to_goal = (own_goal - projected).flat()

    gap = min(
        SHADOW_GAP,
        max(0.0, to_goal.length() - GOAL_BUFFER),
    )

    target = _inside_field(
        projected + to_goal.normalized() * gap
    )

    distance = (target - location).flat().length()
    ball_speed = velocity.flat().length()

    speed = max(
        MIN_DEFENCE_SPEED,
        min(MAX_SPEED, ball_speed + (distance - 200.0) * 1.5),
    )

    return DefencePlan("SHADOW", target, speed)
