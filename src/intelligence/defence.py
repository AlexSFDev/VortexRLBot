from dataclasses import dataclass

from rlbot.flat import BallPrediction, GamePacket, PlayerInfo

from util.ball_prediction_analysis import predict_future_goal
from util.vec import Vec3

GOAL_Y = 5120.0
GOAL_HALF_WIDTH = 800.0
MAX_SPEED = 2300.0
SAVE_HEIGHT = 250.0
CONTACT_REACH = 150.0
MIN_ASSUMED_SPEED = 1400.0
SLICE_STEP = 6
CORNER_X = 3500.0
CORNER_DEPTH = 2000.0
POSSESSION_DISTANCE = 500.0
POSSESSION_MARGIN = 300.0
SHADOW_GAP = 1800.0
CHALLENGE_DISTANCE = 2200.0
MIN_DEFENCE_SPEED = 300.0


@dataclass(slots=True)
class DefencePlan:
    name: str
    target: Vec3
    speed: float


def plan_defence(
    packet: GamePacket, index: int, prediction: BallPrediction
) -> DefencePlan | None:
    car = packet.players[index]
    attack = 1.0 if car.team == 0 else -1.0
    shot = predict_future_goal(prediction)

    if shot is not None and shot.physics.location.y * attack < 0:
        return _save(packet, car, prediction, shot, attack)

    return _shadow(packet, car, attack)


def _save(
    packet: GamePacket, car: PlayerInfo, prediction, shot, attack: float
) -> DefencePlan:
    now = packet.match_info.seconds_elapsed
    location = Vec3(car.physics.location)
    speed = max(Vec3(car.physics.velocity).length(), MIN_ASSUMED_SPEED)

    for index in range(0, len(prediction.slices), SLICE_STEP):
        ball_slice = prediction.slices[index]
        if ball_slice.game_seconds > shot.game_seconds:
            break

        ball = Vec3(ball_slice.physics.location)
        time_left = ball_slice.game_seconds - now
        distance = (ball - location).flat().length()

        if (
            time_left <= 0
            or ball.z > SAVE_HEIGHT
            or distance - CONTACT_REACH > speed * time_left
            or (location.y - ball.y) * attack > 0
        ):
            continue

        side = ball.x if abs(ball.x) > 200 else ball.x - location.x
        corner = Vec3(
            CORNER_X if side >= 0 else -CORNER_X,
            ball.y + attack * CORNER_DEPTH,
            0,
        )
        clear_direction = (corner - ball).flat().normalized()
        offset = min(distance * 0.3, 500.0)
        return DefencePlan("SAVE", ball - clear_direction * offset, MAX_SPEED)

    current_ball = Vec3(packet.balls[0].physics.location)

    if (location.y - current_ball.y) * attack > 0:
        block_x = -GOAL_HALF_WIDTH if current_ball.x > 0 else GOAL_HALF_WIDTH
    else:
        block_x = max(
            -GOAL_HALF_WIDTH, min(GOAL_HALF_WIDTH, float(shot.physics.location.x))
        )

    block = Vec3(block_x, -attack * (GOAL_Y - 100), 0)
    block_speed = (block - location).flat().length() * 2
    block_speed = max(MIN_DEFENCE_SPEED, min(MAX_SPEED, block_speed))
    return DefencePlan("SAVE", block, block_speed)


def _shadow(packet: GamePacket, car: PlayerInfo, attack: float) -> DefencePlan | None:
    ball = Vec3(packet.balls[0].physics.location)
    location = Vec3(car.physics.location)
    own_goal = Vec3(0, -attack * GOAL_Y, 0)
    my_distance = (ball - location).flat().length()

    opponent_distances = [
        (Vec3(other.physics.location) - ball).flat().length()
        for other in packet.players
        if other.team != car.team and other.demolished_timeout <= 0
    ]

    if not opponent_distances:
        return None

    nearest = min(opponent_distances)
    goal_distance = (own_goal - ball).flat().length()

    if (
        nearest > POSSESSION_DISTANCE
        or nearest + POSSESSION_MARGIN > my_distance
        or ball.z > 300
        or ball.y * attack > 2000
        or goal_distance < CHALLENGE_DISTANCE
        or (location.y - ball.y) * attack > 0
    ):
        return None

    target = ball.flat() + (own_goal - ball).flat().normalized() * SHADOW_GAP
    gap = (target - location).flat().length()
    ball_speed = Vec3(packet.balls[0].physics.velocity).flat().length()
    speed = ball_speed + (gap - 200) * 1.5
    speed = max(MIN_DEFENCE_SPEED, min(MAX_SPEED, speed))
    return DefencePlan("SHADOW", target, speed)
