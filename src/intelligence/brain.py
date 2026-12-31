from dataclasses import dataclass

from rlbot.flat import BallPrediction, GamePacket

from intelligence.arrival import UNREACHABLE, time_to_reach
from intelligence.defence import save_plan, shadow_plan
from intelligence.shot_selector import pick_goal_point
from intelligence.targeting import choose_target, find_intercept
from util.vec import Vec3

COMMIT_MARGIN = 0.20
STAY_COMMITTED_MARGIN = 0.50
PRESSURE_DEPTH = 1000.0
PRESSURE_ALLOWANCE = 0.35
DANGER_DISTANCE = 2200.0
GOAL_Y = 5120.0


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

        intercept, ground_time = find_intercept(
            car, prediction, ball, now
        )

        goal = pick_goal_point(packet, index, intercept)

        target, name, speed = choose_target(
            car, intercept, goal, ground_time
        )

        theirs = min(
            (
                time_to_reach(other, prediction, now)
                for other in packet.players
                if other.team != car.team
                and other.demolished_timeout <= 0
            ),
            default=UNREACHABLE,
        )

        def result(
            state: str,
            destination: Vec3,
            state_speed: float,
        ) -> Decision:
            return Decision(
                state,
                destination,
                state_speed,
                intercept,
                ground_time,
                theirs,
            )

        save = save_plan(packet, car, prediction)

        if save is not None:
            return result(save.name, save.target, save.speed)

        if name == "ROTATE BACK":
            return result(name, target, speed)

        mine = ground_time

        own_goal = Vec3(0, -attack * GOAL_Y, 0)
        near_own_goal = (
            own_goal - ball
        ).flat().length() < DANGER_DISTANCE

        margin = (
            STAY_COMMITTED_MARGIN
            if self.previous == "ATTACK"
            else COMMIT_MARGIN
        )

        if ball.y * attack > PRESSURE_DEPTH:
            margin = max(margin, PRESSURE_ALLOWANCE)

        if near_own_goal:
            margin = min(margin, 0.10)

        if mine < UNREACHABLE and mine <= theirs + margin:
            return result("ATTACK", target, speed)

        shadow = shadow_plan(packet, car)

        return result(shadow.name, shadow.target, shadow.speed)
