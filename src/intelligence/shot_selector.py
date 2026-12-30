from rlbot.flat import GamePacket

from util.vec import Vec3

GOAL_Y = 5120.0
GOAL_AIM_HEIGHT = 320.0
AIM_POINTS = (-700.0, -350.0, 0.0, 350.0, 700.0)
MAX_CLEARANCE = 1000.0
ALIGNMENT_WEIGHT = 800.0
EDGE_PENALTY = 0.2


def pick_goal_point(packet: GamePacket, index: int, ball: Vec3) -> Vec3:
    car = packet.players[index]
    attack = 1.0 if car.team == 0 else -1.0
    approach = (ball - Vec3(car.physics.location)).flat()
    approach = approach.normalized() if approach.length() > 1 else Vec3(0, attack, 0)
    opponents = [
        Vec3(other.physics.location)
        for other in packet.players
        if other.team != car.team and other.demolished_timeout <= 0
    ]

    best_point = Vec3(0, attack * GOAL_Y, GOAL_AIM_HEIGHT)
    best_score = float("-inf")

    for x in AIM_POINTS:
        point = Vec3(x, attack * GOAL_Y, GOAL_AIM_HEIGHT)
        line = (point - ball).flat()
        length = line.length()
        if length < 1:
            continue
        direction = line.normalized()
        clearance = MAX_CLEARANCE

        for opponent in opponents:
            offset = (opponent - ball).flat()
            along = offset.dot(direction)
            if 0 < along < length:
                gap = (offset - direction * along).length()
                clearance = min(clearance, gap)

        score = (
            clearance
            + approach.dot(direction) * ALIGNMENT_WEIGHT
            - abs(x) * EDGE_PENALTY
        )
        if score > best_score:
            best_point = point
            best_score = score

    return best_point
