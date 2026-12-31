from dataclasses import dataclass

from rlbot.flat import BallPrediction, GamePacket

from intelligence.arrival import UNREACHABLE, time_to_reach
from intelligence.defence import save_plan, shadow_plan
from intelligence.shot_selector import pick_goal_point
from intelligence.targeting import choose_target, find_intercept
from util.vec import Vec3

COMMIT_MARGIN = 0.15
STAY_COMMITTED_MARGIN = 0.40
ATTACKING_MARGIN = 0.30
DEFENSIVE_MARGIN = 0.05
TEAMMATE_MARGIN = 0.25
GOAL_Y = 5120.0
DANGER_DISTANCE = 2500.0
ATTACKING_DEPTH = 1000.0


@dataclass(slots=True)
class Decision:
    name: str
    target: Vec3
    speed: float
    intercept: Vec3
    ground_time: float
    opponent_time: float


class Brain:
    def __init__(self):
        self.previous = ""

    def decide(
        self,
        packet: GamePacket,
        index: int,
        prediction: BallPrediction,
    ) -> Decision:
        decision = self._evaluate(packet, index, prediction)
        self.previous = decision.name
        return decision

    def _evaluate(
        self,
        packet: GamePacket,
        index: int,
        prediction: BallPrediction,
    ) -> Decision:
        car = packet.players[index]
        attack = 1.0 if car.team == 0 else -1.0
        now = packet.match_info.seconds_elapsed
        ball = Vec3(packet.balls[0].physics.location)
        location = Vec3(car.physics.location)

        intercept, ground_time = find_intercept(
            car, prediction, ball, now
        )

        def result(
            state: str,
            destination: Vec3,
            speed: float,
        ) -> Decision:
            return Decision(
                state,
                destination,
                speed,
                intercept,
                ground_time,
                theirs,
            )

        theirs = UNREACHABLE

        save = save_plan(packet, car, prediction)

        if save is not None:
            return result(save.name, save.target, save.speed)

        teammate_time = UNREACHABLE

        for other_index, other in enumerate(packet.players):
            if other_index == index or other.demolished_timeout > 0:
                continue

            arrival = time_to_reach(other, prediction, now)

            if other.team == car.team:
                teammate_time = min(teammate_time, arrival)
            else:
                theirs = min(theirs, arrival)

        goal = pick_goal_point(packet, index, intercept)

        target, name, speed = choose_target(
            car, intercept, goal, ground_time
        )

        own_goal = Vec3(0, -attack * GOAL_Y, 0)

        defensive_distance = (
            own_goal - ball
        ).flat().length()

        near_own_goal = defensive_distance < DANGER_DISTANCE
        attacking = ball.y * attack > ATTACKING_DEPTH

        if self.previous == "ATTACK":
            margin = STAY_COMMITTED_MARGIN
        else:
            margin = COMMIT_MARGIN

        if attacking:
            margin = max(margin, ATTACKING_MARGIN)

        if near_own_goal:
            margin = min(margin, DEFENSIVE_MARGIN)

        reachable = ground_time < UNREACHABLE

        teammate_first = (
            teammate_time + TEAMMATE_MARGIN < ground_time
        )

        winning_challenge = ground_time <= theirs + margin

        goal_side = (location.y - intercept.y) * attack <= 0

        if (
            name != "ROTATE BACK"
            and reachable
            and winning_challenge
            and not teammate_first
            and (goal_side or self.previous == "ATTACK")
        ):
            return result("ATTACK", target, speed)

        if name == "ROTATE BACK":
            return result(name, target, speed)

        shadow = shadow_plan(packet, car)

        return result(shadow.name, shadow.target, shadow.speed)
