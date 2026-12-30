from dataclasses import dataclass

from rlbot.flat import BallPrediction, GamePacket

from intelligence.arrival import UNREACHABLE, time_to_reach
from intelligence.defence import save_plan, shadow_plan
from intelligence.shot_selector import pick_goal_point
from intelligence.targeting import choose_target, find_intercept
from util.vec import Vec3

GOAL_Y = 5120.0
MAX_SPEED = 2300.0
DANGER_DISTANCE = 2200.0
STAY_COMMITTED_MARGIN = 0.4
COMMIT_MARGIN = 0.1
PRESSURE_DEPTH = 2000.0
PRESSURE_ALLOWANCE = 0.6


@dataclass(slots=True)
class Decision:
    name: str
    target: Vec3
    speed: float
    intercept: Vec3


class Brain:
    def __init__(self):
        self.previous = ""

    def decide(
        self, packet: GamePacket, index: int, prediction: BallPrediction
    ) -> Decision:
        decision = self._evaluate(packet, index, prediction)
        self.previous = decision.name
        return decision

    def _evaluate(
        self, packet: GamePacket, index: int, prediction: BallPrediction
    ) -> Decision:
        car = packet.players[index]
        attack = 1.0 if car.team == 0 else -1.0
        now = packet.match_info.seconds_elapsed
        ball = Vec3(packet.balls[0].physics.location)
        intercept = find_intercept(car, prediction, ball, now)
        goal = pick_goal_point(packet, index, intercept)
        target, name = choose_target(car, intercept, goal)

        save = save_plan(packet, car, prediction)
        if save is not None:
            return Decision(save.name, save.target, save.speed, intercept)

        if name == "ROTATE BACK":
            return Decision(name, target, MAX_SPEED, intercept)

        mine = time_to_reach(car, prediction, now)
        theirs = min(
            (
                time_to_reach(other, prediction, now)
                for other in packet.players
                if other.team != car.team and other.demolished_timeout <= 0
            ),
            default=UNREACHABLE,
        )
        own_goal = Vec3(0, -attack * GOAL_Y, 0)
        margin = STAY_COMMITTED_MARGIN if self.previous == "ATTACK" else COMMIT_MARGIN

        commit = (
            mine <= theirs + margin
            or (own_goal - ball).flat().length() < DANGER_DISTANCE
            or (
                ball.y * attack > PRESSURE_DEPTH
                and mine <= theirs + PRESSURE_ALLOWANCE
            )
        )
        if commit:
            return Decision("ATTACK", target, MAX_SPEED, intercept)

        shadow = shadow_plan(packet, car)
        return Decision(shadow.name, shadow.target, shadow.speed, intercept)
