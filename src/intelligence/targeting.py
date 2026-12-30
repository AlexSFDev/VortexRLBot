from rlbot.flat import BallPrediction, PlayerInfo

from util.vec import Vec3

GOAL_Y = 5120.0
MAX_TARGET_X = 3900.0
MAX_TARGET_Y = 5000.0
REACHABLE_HEIGHT = 150.0
CONTACT_REACH = 150.0
MIN_ASSUMED_SPEED = 1400.0
SLICE_STEP = 6


def find_intercept(
    car: PlayerInfo, prediction: BallPrediction, ball: Vec3, now: float
) -> Vec3:
    car_location = Vec3(car.physics.location)
    speed = max(Vec3(car.physics.velocity).length(), MIN_ASSUMED_SPEED)

    for index in range(0, len(prediction.slices), SLICE_STEP):
        ball_slice = prediction.slices[index]
        location = Vec3(ball_slice.physics.location)
        time_left = ball_slice.game_seconds - now
        if time_left <= 0 or location.z > REACHABLE_HEIGHT:
            continue
        if (location - car_location).flat().length() - CONTACT_REACH <= speed * time_left:
            return location

    return ball


def choose_target(car: PlayerInfo, intercept: Vec3) -> tuple[Vec3, str]:
    car_location = Vec3(car.physics.location)
    attack = 1.0 if car.team == 0 else -1.0

    if abs(intercept.x) < 1 and abs(intercept.y) < 1:
        return intercept, "KICKOFF"

    if (car_location.y - intercept.y) * attack > 0:
        side = 1.0 if car_location.x >= intercept.x else -1.0
        retreat = Vec3(intercept.x + side * 800, intercept.y - attack * 1500, 0)
        return _inside_field(retreat), "ROTATE BACK"

    goal = Vec3(0, attack * GOAL_Y, 0)
    shot_direction = (goal - intercept).flat().normalized()
    distance = (intercept - car_location).flat().length()
    offset = max(120.0, min(distance * 0.4, 1000.0))
    return _inside_field(intercept - shot_direction * offset), "ATTACK"


def _inside_field(target: Vec3) -> Vec3:
    return Vec3(
        max(-MAX_TARGET_X, min(MAX_TARGET_X, target.x)),
        max(-MAX_TARGET_Y, min(MAX_TARGET_Y, target.y)),
        target.z,
    )
