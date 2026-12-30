from typing import override

from rlbot.flat import CarAnchor, ControllerState, GamePacket, MatchPhase
from rlbot.managers import Bot

from controllers.ground_controller import GroundController
from controllers.recovery_controller import RecoveryController
from intelligence.boost_manager import choose_boost_pad
from intelligence.defence import plan_defence
from intelligence.demo_avoidance import find_demo_threat
from intelligence.shot_selector import pick_goal_point
from intelligence.targeting import choose_target, find_intercept
from mechanics.aerial import Aerial, find_aerial
from mechanics.flip import angle_to, dodge, dodge_into_ball
from mechanics.wavedash import Wavedash, should_land_wavedash, should_wavedash
from util.boost_pad_tracker import BoostPadTracker
from util.sequence import ControlStep, Sequence
from util.vec import Vec3

KICKOFF_FLIP_DISTANCE = 550.0
DEMO_JUMP_TIME = 0.4


class VortexBot(Bot):
    boost_pad_tracker: BoostPadTracker
    ground_controller: GroundController
    recovery_controller: RecoveryController
    sequence: Sequence | None

    @override
    def initialize(self):
        self.boost_pad_tracker = BoostPadTracker()
        self.boost_pad_tracker.initialize_boosts(self.field_info)
        self.ground_controller = GroundController()
        self.recovery_controller = RecoveryController()
        self.sequence = None

    @override
    def get_output(self, packet: GamePacket) -> ControllerState:
        self.boost_pad_tracker.update_boost_status(packet)

        if not packet.balls or self.index >= len(packet.players):
            self.sequence = None
            return ControllerState()

        my_car = packet.players[self.index]
        phase = packet.match_info.match_phase

        if my_car.demolished_timeout > 0 or phase not in (
            MatchPhase.Active,
            MatchPhase.Kickoff,
        ):
            self.sequence = None

        if my_car.demolished_timeout > 0:
            return ControllerState()

        if self.sequence is not None and not self.sequence.done:
            return self.sequence.tick(packet)

        ball_location = Vec3(packet.balls[0].physics.location)
        intercept = find_intercept(
            my_car,
            self.ball_prediction,
            ball_location,
            packet.match_info.seconds_elapsed,
        )
        goal = pick_goal_point(packet, self.index, intercept)
        target_location, plan = choose_target(my_car, intercept, goal)
        desired_speed = 2300.0
        threat = None

        if phase == MatchPhase.Kickoff:
            plan = "KICKOFF"
            target_location = ball_location
        elif phase == MatchPhase.Active:
            defence = plan_defence(packet, self.index, self.ball_prediction)
            if defence is not None:
                plan = defence.name
                target_location = defence.target
                desired_speed = defence.speed
            if plan != "SAVE":
                threat = find_demo_threat(packet, self.index)

        if self.recovery_controller.needs_recovery(my_car):
            if should_land_wavedash(my_car):
                self.sequence = Sequence([Wavedash(self.index, takeoff=False)])
                return self.sequence.tick(packet)
            plan = "RECOVERY"
            controls = self.recovery_controller.recover(my_car, target_location)
        elif threat is not None:
            if threat.time < DEMO_JUMP_TIME:
                jump = ControllerState(jump=True, throttle=1.0)
                self.sequence = Sequence([ControlStep(0.2, jump)])
                return self.sequence.tick(packet)
            plan = "EVADE"
            target_location = threat.escape_target
            controls = self.ground_controller.drive(my_car, target_location)
        else:
            pad = None
            if phase == MatchPhase.Active and plan not in ("SAVE", "SHADOW"):
                pad = choose_boost_pad(
                    my_car,
                    self.boost_pad_tracker.boost_pads,
                    target_location,
                    ball_location,
                    plan,
                )
            drive_target = target_location if pad is None else pad
            self.sequence = self._choose_sequence(
                packet, ball_location, drive_target, plan
            )
            if self.sequence is not None:
                step = self.sequence.steps[0]
                if isinstance(step, Aerial):
                    label = "AERIAL SAVE" if plan == "SAVE" else "AERIAL SHOT"
                    self._render(
                        my_car.physics.velocity, step.target, step.ball, label
                    )
                return self.sequence.tick(packet)
            if pad is not None:
                plan = "BOOST"
                target_location = pad
            controls = self.ground_controller.drive(
                my_car, drive_target, desired_speed
            )

        self._render(my_car.physics.velocity, target_location, intercept, plan)

        return controls

    def _choose_sequence(
        self, packet: GamePacket, ball: Vec3, target: Vec3, plan: str
    ) -> Sequence | None:
        car = packet.players[self.index]
        if plan == "KICKOFF":
            distance = (ball - Vec3(car.physics.location)).flat().length()
            if distance < KICKOFF_FLIP_DISTANCE:
                return dodge(angle_to(car, ball), 0.08)
            return None
        if plan == "SHADOW":
            return None
        if plan in ("ATTACK", "SAVE"):
            aerial = find_aerial(
                packet, self.index, lambda: self.ball_prediction, plan == "SAVE"
            )
            if aerial is not None:
                return Sequence([aerial])
            attack = 1.0 if car.team == 0 else -1.0
            flip = dodge_into_ball(car, self.ball_prediction, attack)
            if flip is not None:
                return flip
        if should_wavedash(car, target):
            return Sequence([Wavedash(self.index, takeoff=True)])
        return None

    def _render(self, velocity, target_location: Vec3, intercept: Vec3, plan: str):
        speed = Vec3(velocity).length()
        self.renderer.begin_rendering()
        self.renderer.draw_line_3d(target_location, intercept, self.renderer.cyan)
        self.renderer.draw_line_3d(
            CarAnchor(self.index), target_location, self.renderer.white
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
