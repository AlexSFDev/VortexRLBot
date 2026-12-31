from rlbot.flat import GamePacket

from util.vec import Vec3

GOAL_Y = 5120.0
GOAL_AIM_HEIGHT = 220.0
AIM_POINTS = (-700.0, -500.0, -250.0, 0.0, 250.0, 500.0, 700.0)
SHOT_SPEED = 2200.0
MAX_CLEARANCE = 1200.0
ALIGNMENT_WEIGHT = 900.0
EDGE_PENALTY = 0.15
REACTION_TIME = 0.15
DEFENDER_SPEED = 1600.0


def pick_goal_point(packet: GamePacket, index: int, ball: Vec3) -> Vec3:
    car = packet.players[index]
    attack = 1.0 if car.team == 0 else -1.0
    location = Vec3(car.physics.location)

    approach = (ball - location).flat().normalized()

    if approach.length() < 1e-8:
        approach = Vec3(0, attack, 0)

    opponents = [
        other
        for other in packet.players
        if other.team != car.team and other.demolished_timeout <= 0
    ]

    best_point = Vec3(0, attack * GOAL_Y, GOAL_AIM_HEIGHT)
    best_score = float("-inf")

    for x in AIM_POINTS:
        point = Vec3(x, attack * GOAL_Y, GOAL_AIM_HEIGHT)
        line = (point - ball).flat()
        length = line.length()

        if length < 1.0:
            continue

        direction = line.normalized()
        clearance = MAX_CLEARANCE

        for opponent in opponents:
            position = Vec3(opponent.physics.location).flat()
            velocity = Vec3(opponent.physics.velocity).flat()

            offset = position - ball.flat()
            along = max(0.0, min(length, offset.dot(direction)))

            shot_position = ball.flat() + direction * along
            shot_time = along / SHOT_SPEED

            predicted_position = position + velocity * shot_time
            reaction_time = max(0.0, shot_time - REACTION_TIME)

            gap = predicted_position.dist(shot_position)
            movement = DEFENDER_SPEED * reaction_time

            effective_gap = max(0.0, gap - movement)
            clearance = min(clearance, effective_gap)

        alignment = approach.dot(direction)

        score = (
            clearance
            + alignment * ALIGNMENT_WEIGHT
            - abs(x) * EDGE_PENALTY
        )

        if score > best_score:
            best_score = score
            best_point = point

    return best_point
