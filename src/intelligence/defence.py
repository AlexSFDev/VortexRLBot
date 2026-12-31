from dataclasses import dataclass

from rlbot.flat import BallPrediction, GamePacket, PlayerInfo

from intelligence.arrival import drive_time
from util.vec import Vec3

GOAL_Y = 5120.0
GOAL_HALF_WIDTH = 892.0
GOAL_HEIGHT = 642.0
BALL_RADIUS = 92.75

MAX_SPEED = 2300.0
SAVE_HEIGHT = 220.0

DANGER_DEPTH = 3600.0
DANGER_WIDTH = 2400.0
DANGER_LOOKAHEAD = 3.0

CONTACT_DISTANCE = 180.0
CONTACT_MARGIN = 0.08
CLEAR_DISTANCE = 220.0

BLOCK_DEPTH = 900.0
BLOCK_MARGIN = 120.0
SHADOW_DISTANCE = 1700.0
SHADOW_LOOKAHEAD = 0.35

MIN_DEFENCE_SPEED = 400.0
FIELD_X = 3900.0
FIELD_Y = 5000.0

SLICE_STEP = 3


@dataclass(slots=True)
class DefencePlan:
    name: str
    target: Vec3
    speed: float


@dataclass(slots=True)
class GoalThreat:
    position: Vec3
    time: float
    scored: bool


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _field_target(target: Vec3) -> Vec3:
    return Vec3(
        _clamp(target.x, -FIELD_X, FIELD_X),
        _clamp(target.y, -FIELD_Y, FIELD_Y),
        0,
    )


def _goal_side_target(target: Vec3, attack: float) -> Vec3:
    target = _field_target(target)

    if target.y * attack < -GOAL_Y + 150:
        return Vec3(
            target.x,
            -attack * (GOAL_Y - 150),
            0,
        )

    return target


def _find_goal_threat(
    prediction: BallPrediction,
    attack: float,
    now: float,
) -> GoalThreat | None:
    goal_line = -attack * (GOAL_Y + BALL_RADIUS)
    previous_position = None
    previous_time = None

    for ball_slice in prediction.slices:
        if ball_slice.game_seconds < now:
            continue

        position = Vec3(ball_slice.physics.location)
        time_left = ball_slice.game_seconds - now

        if time_left > DANGER_LOOKAHEAD:
            break

        if previous_position is not None:
            before = (
                previous_position.y - goal_line
            ) * attack

            after = (
                position.y - goal_line
            ) * attack

            if before > 0 and after <= 0:
                fraction = before / (before - after)

                crossing = previous_position + (
                    position - previous_position
                ) * fraction

                crossing_time = previous_time + (
                    time_left - previous_time
                ) * fraction

                if (
                    abs(crossing.x)
                    <= GOAL_HALF_WIDTH + BALL_RADIUS
                    and crossing.z
                    <= GOAL_HEIGHT + BALL_RADIUS
                ):
                    return GoalThreat(
                        crossing,
                        crossing_time,
                        True,
                    )

        previous_position = position
        previous_time = time_left

    return None


def _find_close_threat(
    packet: GamePacket,
    car: PlayerInfo,
    prediction: BallPrediction,
    attack: float,
    now: float,
) -> GoalThreat | None:
    ball = Vec3(packet.balls[0].physics.location)
    velocity = Vec3(packet.balls[0].physics.velocity)

    depth = ball.y * attack
    moving_toward_goal = velocity.y * attack < 100

    if (
        depth > -DANGER_DEPTH
        or abs(ball.x) > DANGER_WIDTH
        or not moving_toward_goal
    ):
        return None

    location = Vec3(car.physics.location)

    if ball.z > 450:
        return None

    goal_distance = max(
        0.0,
        GOAL_Y + depth,
    )

    toward_goal_speed = max(
        100.0,
        -velocity.y * attack,
    )

    urgency_time = _clamp(
        goal_distance / toward_goal_speed,
        0.1,
        DANGER_LOOKAHEAD,
    )

    if (ball - location).flat().length() > 4500:
        return None

    return GoalThreat(
        ball,
        urgency_time,
        False,
    )


def _clear_direction(
    ball: Vec3,
    location: Vec3,
    attack: float,
) -> Vec3:
    if abs(ball.x) > 250:
        side = 1.0 if ball.x > 0 else -1.0
    else:
        side = 1.0 if location.x >= 0 else -1.0

    return Vec3(
        side * 0.8,
        attack,
        0,
    ).normalized()


def _save_target(
    ball: Vec3,
    location: Vec3,
    attack: float,
) -> Vec3:
    ball = ball.flat()
    location = location.flat()

    approach = ball - location
    distance = approach.length()

    clear = _clear_direction(
        ball,
        location,
        attack,
    )

    if distance < 1:
        return _goal_side_target(
            ball + clear * CLEAR_DISTANCE,
            attack,
        )

    approach = approach.normalized()
    alignment = approach.dot(clear)

    goal_side = (
        (ball.y - location.y) * attack >= 0
    )

    if goal_side and alignment > 0.45:
        target = ball + clear * CLEAR_DISTANCE
    else:
        target = ball + approach * CLEAR_DISTANCE

    return _goal_side_target(target, attack)


def _block_target(
    ball: Vec3,
    crossing: Vec3,
    attack: float,
) -> Vec3:
    goal_y = -attack * GOAL_Y

    block_x = _clamp(
        crossing.x,
        -GOAL_HALF_WIDTH + BLOCK_MARGIN,
        GOAL_HALF_WIDTH - BLOCK_MARGIN,
    )

    if abs(ball.y - goal_y) > BLOCK_DEPTH:
        fraction = (
            BLOCK_DEPTH / abs(ball.y - goal_y)
        )

        block_x += (
            ball.x - block_x
        ) * fraction

    block_x = _clamp(
        block_x,
        -FIELD_X,
        FIELD_X,
    )

    return Vec3(
        block_x,
        goal_y + attack * BLOCK_DEPTH,
        0,
    )


def save_plan(
    packet: GamePacket,
    car: PlayerInfo,
    prediction: BallPrediction,
) -> DefencePlan | None:
    if not packet.balls:
        return None

    attack = 1.0 if car.team == 0 else -1.0
    now = packet.match_info.seconds_elapsed

    threat = _find_goal_threat(
        prediction,
        attack,
        now,
    )

    if threat is None:
        threat = _find_close_threat(
            packet,
            car,
            prediction,
            attack,
            now,
        )

    if threat is None:
        return None

    location = Vec3(car.physics.location).flat()
    current_ball = Vec3(
        packet.balls[0].physics.location
    )

    best_target = None
    best_score = float("-inf")

    for index in range(
        0,
        len(prediction.slices),
        SLICE_STEP,
    ):
        ball_slice = prediction.slices[index]
        time_left = ball_slice.game_seconds - now

        if time_left <= 0:
            continue

        if time_left > min(
            DANGER_LOOKAHEAD,
            threat.time,
        ):
            break

        ball = Vec3(ball_slice.physics.location)

        if ball.z > SAVE_HEIGHT:
            continue

        if ball.y * attack < -GOAL_Y + 50:
            continue

        arrival = drive_time(car, ball)
        slack = time_left - arrival

        if slack < -CONTACT_MARGIN:
            continue

        target = _save_target(
            ball,
            location,
            attack,
        )

        approach = (ball - location).flat()
        distance = approach.length()

        clear = _clear_direction(
            ball,
            location,
            attack,
        )

        if distance > 1:
            alignment = (
                approach.normalized().dot(clear)
            )
        else:
            alignment = 1.0

        goal_side = (
            (ball.y - location.y) * attack >= 0
        )

        score = (
            alignment * 0.7
            + min(max(slack, 0.0), 0.5)
            - time_left * 0.8
            + (0.4 if goal_side else 0.0)
        )

        if score > best_score:
            best_score = score
            best_target = target

    if best_target is not None:
        return DefencePlan(
            "SAVE",
            best_target,
            MAX_SPEED,
        )

    distance = (
        current_ball - location
    ).flat().length()

    if not threat.scored and distance < 2500:
        return DefencePlan(
            "SAVE",
            _save_target(
                current_ball,
                location,
                attack,
            ),
            MAX_SPEED,
        )

    block = _block_target(
        current_ball,
        threat.position,
        attack,
    )

    distance = (block - location).flat().length()

    speed = _clamp(
        distance * 2.5,
        MIN_DEFENCE_SPEED,
        MAX_SPEED,
    )

    return DefencePlan(
        "SAVE",
        block,
        speed,
    )


def shadow_plan(
    packet: GamePacket,
    car: PlayerInfo,
) -> DefencePlan:
    attack = 1.0 if car.team == 0 else -1.0

    ball = Vec3(packet.balls[0].physics.location)
    velocity = Vec3(packet.balls[0].physics.velocity)
    location = Vec3(car.physics.location).flat()

    projected = _field_target(
        ball + velocity.flat() * SHADOW_LOOKAHEAD
    )

    own_goal = Vec3(
        0,
        -attack * (GOAL_Y - BLOCK_DEPTH),
        0,
    )

    direction = (own_goal - projected).flat()
    distance = direction.length()

    gap = min(
        SHADOW_DISTANCE,
        max(0.0, distance - 300),
    )

    if distance > 1:
        target = (
            projected
            + direction.normalized() * gap
        )
    else:
        target = own_goal

    target = _goal_side_target(
        target,
        attack,
    )

    gap_to_target = (
        target - location
    ).flat().length()

    ball_speed = velocity.flat().length()

    speed = _clamp(
        ball_speed * 0.6 + gap_to_target * 1.5,
        MIN_DEFENCE_SPEED,
        MAX_SPEED,
    )

    return DefencePlan(
        "SHADOW",
        target,
        speed,
    )
