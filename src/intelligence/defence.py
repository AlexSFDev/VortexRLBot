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
SHADOW_GAP = 1800.0
GOAL_BUFFER = 300.0
MIN_DEFENCE_SPEED = 300.0


@dataclass(slots=True)
class DefencePlan:
    name: str
    target: Vec3
    speed: float


def save_plan(
    packet: GamePacket, car: PlayerInfo, prediction: BallPrediction
) -> DefencePlan | None:
    attack = 1.0 if car.team == 0 else -1.0
    shot = predict_future_goal(prediction)

    if shot is None or shot.physics.location.y * attack >= 0:
        return None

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


def shadow_plan(packet: GamePacket, car: PlayerInfo) -> DefencePlan:
    attack = 1.0 if car.team == 0 else -1.0
    ball = Vec3(packet.balls[0].physics.location)
    location = Vec3(car.physics.location)
    to_goal = (Vec3(0, -attack * GOAL_Y, 0) - ball).flat()
    gap_from_ball = max(0.0, min(SHADOW_GAP, to_goal.length() - GOAL_BUFFER))
    target = ball.flat() + to_goal.normalized() * gap_from_ball
    gap = (target - location).flat().length()
    ball_speed = Vec3(packet.balls[0].physics.velocity).flat().length()
    speed = ball_speed + (gap - 200) * 1.5
    speed = max(MIN_DEFENCE_SPEED, min(MAX_SPEED, speed))
    return DefencePlan("SHADOW", target, speed)
