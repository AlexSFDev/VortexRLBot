from typing import override

from rlbot.flat import CarAnchor, ControllerState, GamePacket, MatchPhase
from rlbot.managers import Bot

from controllers.ground_controller import GroundController
from controllers.recovery_controller import RecoveryController
from intelligence.boost_manager import choose_boost_pad
from intelligence.brain import Brain, Decision
from intelligence.demo_avoidance import find_demo_threat
from intelligence.shot_selector import pick_goal_point
from mechanics.aerial import CONTACT_OFFSET, Aerial, find_aerial
from mechanics.double_tap import find_double_tap
from mechanics.flip import dodge_into_ball
from mechanics.jump_save import find_jump_save
from mechanics.kickoff import Kickoff
from mechanics.pinch import find_pinch_approach
from mechanics.wall_play import find_wall_target, is_on_wall
from mechanics.wavedash import Wavedash, should_land_wavedash, should_wavedash
from util.boost_pad_tracker import BoostPadTracker
from util.sequence import ControlStep, Sequence
from util.vec import Vec3

DEMO_JUMP_TIME = 0.4
MAX_SPEED = 2300.0
AERIAL_DELAY_ALLOWANCE = 0.3
PINCH_OPPONENT_LEAD = 0.7
SETUP_MIN_WIDTH = 1800.0


class VortexBot(Bot):
    boost_pad_tracker: BoostPadTracker
    ground_controller: GroundController
    recovery_controller: RecoveryController
    brain: Brain
    kickoff: Kickoff
    sequence: Sequence | None

    @override
    def initialize(self):
        self.boost_pad_tracker = BoostPadTracker()
        self.boost_pad_tracker.initialize_boosts(self.field_info)
        self.ground_controller = GroundController()
        self.recovery_controller = RecoveryController()
        self.brain = Brain()
        self.kickoff = Kickoff()
        self.sequence = None

    @override
    def get_output(self, packet: GamePacket) -> ControllerState:
        self.boost_pad_tracker.update_boost_status(packet)

        if not packet.balls or self.index >= len(packet.players):
            self.sequence = None
            return ControllerState()

        my_car = packet.players[self.index]
        phase = packet.match_info.match_phase

        if phase != MatchPhase.Kickoff:
            self.kickoff.reset()

        if my_car.demolished_timeout > 0 or phase not in (
            MatchPhase.Active,
            MatchPhase.Kickoff,
        ):
            self.sequence = None
            return ControllerState()

        if self.sequence is not None and not self.sequence.done:
            return self.sequence.tick(packet)

        if phase == MatchPhase.Kickoff:
            return self._kickoff(packet)

        decision = self.brain.decide(packet, self.index, self.ball_prediction)
        now = packet.match_info.seconds_elapsed
        plan = decision.name
        target = decision.target
        speed = decision.speed
        threat = None

        wall = find_wall_target(my_car, self.ball_prediction, now, plan, target)
        if wall is not None:
            target, plan = wall
            speed = MAX_SPEED
        elif (
            plan == "ATTACK"
            and decision.opponent_time - decision.ground_time > PINCH_OPPONENT_LEAD
        ):
            approach = find_pinch_approach(my_car, self.ball_prediction, now)
            if approach is not None:
                target, plan = approach, "PINCH"
                speed = MAX_SPEED

        if phase == MatchPhase.Active and decision.name != "SAVE":
            threat = find_demo_threat(packet, self.index)

        if (
            self.recovery_controller.needs_recovery(my_car)
            and decision.name in ("ATTACK", "SAVE")
        ):
            aerial = find_aerial(
                packet,
                self.index,
                lambda: self.ball_prediction,
                decision.name == "SAVE",
            )

            if aerial is not None:
                self.sequence = Sequence([aerial])

                self._render(
                    my_car,
                    aerial.target,
                    aerial.ball,
                    "AIR AERIAL",
                )

                return self.sequence.tick(packet)

        if self.recovery_controller.needs_recovery(my_car):
            if phase == MatchPhase.Active and decision.name != "SAVE":
                tap = find_double_tap(
                    packet, self.index, lambda: self.ball_prediction
                )
                if tap is not None:
                    self.sequence = Sequence([tap])
                    self._render(my_car, tap.target, tap.ball, "DOUBLE TAP")
                    return self.sequence.tick(packet)
            if should_land_wavedash(my_car):
                self.sequence = Sequence([Wavedash(self.index, takeoff=False)])
                return self.sequence.tick(packet)
            plan = "RECOVERY"
            controls = self.recovery_controller.recover(my_car, target)
        elif threat is not None:
            if threat.time < DEMO_JUMP_TIME:
                jump = ControllerState(jump=True, throttle=1.0)
                self.sequence = Sequence([ControlStep(0.2, jump)])
                return self.sequence.tick(packet)
            plan = "EVADE"
            target = threat.escape_target
            controls = self.ground_controller.drive(my_car, target)
        else:
            pad = None
            if (
                phase == MatchPhase.Active
                and wall is None
                and plan not in ("SAVE", "PINCH")
            ):
                pad = choose_boost_pad(
                    my_car,
                    self.boost_pad_tracker.boost_pads,
                    target,
                    Vec3(packet.balls[0].physics.location),
                    plan,
                )
            drive_target = target if pad is None else pad

            if pad is not None:
                plan = "BOOST"
                target = pad
                speed = MAX_SPEED

            self.sequence = self._choose_mechanic(
                packet, decision, drive_target, plan
            )

            if self.sequence is not None:
                return self.sequence.tick(packet)
            controls = self.ground_controller.drive(
                my_car,
                drive_target,
                speed,
            )

            if decision.name == "SAVE" and packet.balls:
                ball = Vec3(packet.balls[0].physics.location)

                distance = (
                    ball - Vec3(my_car.physics.location)
                ).flat().length()

                if ball.z <= 220 and distance < 1200:
                    controls.handbrake = False
                    controls.boost = False

        self._render(my_car, target, decision.intercept, plan)

        return controls

    def _kickoff(self, packet: GamePacket) -> ControllerState:
        car = packet.players[self.index]
        ball = Vec3(packet.balls[0].physics.location)

        if self.recovery_controller.needs_recovery(car):
            self._render(car, ball, ball, "KICKOFF RECOVERY")
            return self.recovery_controller.recover(car, ball)

        controls, self.sequence = self.kickoff.step(car, ball, self.ground_controller)
        self._render(car, ball, ball, f"KICKOFF {self.kickoff.lane}")

        if self.sequence is not None:
            return self.sequence.tick(packet)
        return controls

    def _choose_mechanic(
        self,
        packet: GamePacket,
        decision: Decision,
        target: Vec3,
        plan: str,
    ) -> Sequence | None:
        car = packet.players[self.index]

        if decision.name == "SAVE" and packet.balls:
            ball = Vec3(packet.balls[0].physics.location)

            distance = (
                ball - Vec3(car.physics.location)
            ).flat().length()

            if ball.z <= 220 and distance < 2200:
                return None

        if plan not in ("ATTACK", "SAVE"):
            return None

        if decision.name not in ("ATTACK", "SAVE"):
            return None

        saving = decision.name == "SAVE"

        aerial = find_aerial(
            packet, self.index, lambda: self.ball_prediction, saving
        )

        latest = (
            packet.match_info.seconds_elapsed
            + decision.ground_time
            + AERIAL_DELAY_ALLOWANCE
        )

        if aerial is not None and (saving or aerial.arrival <= latest):
            if aerial.setup and not saving and abs(aerial.ball.x) < SETUP_MIN_WIDTH:
                self._aim_at_goal(packet, aerial)

            self._render_aerial(car, aerial, saving)
            return Sequence([aerial])

        if is_on_wall(car):
            return None

        if saving:
            jump_save = find_jump_save(car, self.ball_prediction)

            if jump_save is not None:
                self._render(car, target, decision.intercept, "JUMP SAVE")
                return jump_save

            return None

        attack = 1.0 if car.team == 0 else -1.0
        flip = dodge_into_ball(car, self.ball_prediction, attack)

        if flip is not None:
            return flip

        if should_wavedash(car, target):
            return Sequence([Wavedash(self.index, takeoff=True)])

        return None

    def _aim_at_goal(self, packet: GamePacket, aerial: Aerial):
        goal = pick_goal_point(packet, self.index, aerial.ball)
        direction = (goal - aerial.ball).normalized()
        aerial.target = aerial.ball - direction * CONTACT_OFFSET
        aerial.setup = False

    def _render_aerial(self, car, aerial: Aerial, saving: bool):
        kind = "SAVE" if saving else "SHOT"
        launch = aerial.launch.upper()

        self._render(
            car,
            aerial.target,
            aerial.ball,
            f"{launch} AERIAL {kind}",
        )

    def _render(self, car, target: Vec3, intercept: Vec3, plan: str):
        speed = Vec3(car.physics.velocity).length()
        self.renderer.begin_rendering()
        self.renderer.draw_line_3d(target, intercept, self.renderer.cyan)
        self.renderer.draw_line_3d(
            CarAnchor(self.index), target, self.renderer.white
        )
        self.renderer.draw_string_3d(
            f"VORTEX | {plan} | Speed: {speed:.1f}",
            CarAnchor(self.index),
            1,
            self.renderer.white,
        )
        self.renderer.end_rendering()


if __name__ == "__main__":
    VortexBot("alexsfdev/vortex").run()
