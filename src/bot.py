from typing import override

from rlbot.flat import CarAnchor, ControllerState, GamePacket
from rlbot.managers import Bot

from controllers.ground_controller import GroundController
from controllers.recovery_controller import RecoveryController
from intelligence.targeting import choose_target, find_intercept
from util.boost_pad_tracker import BoostPadTracker
from util.vec import Vec3


class VortexBot(Bot):
    boost_pad_tracker: BoostPadTracker
    ground_controller: GroundController
    recovery_controller: RecoveryController

    @override
    def initialize(self):
        self.boost_pad_tracker = BoostPadTracker()
        self.boost_pad_tracker.initialize_boosts(self.field_info)
        self.ground_controller = GroundController()
        self.recovery_controller = RecoveryController()

    @override
    def get_output(self, packet: GamePacket) -> ControllerState:
        self.boost_pad_tracker.update_boost_status(packet)

        if not packet.balls or self.index >= len(packet.players):
            return ControllerState()

        my_car = packet.players[self.index]

        if my_car.demolished_timeout > 0:
            return ControllerState()

        ball_location = Vec3(packet.balls[0].physics.location)
        intercept = find_intercept(
            my_car,
            self.ball_prediction,
            ball_location,
            packet.match_info.seconds_elapsed,
        )
        target_location, plan = choose_target(my_car, intercept)

        if self.recovery_controller.needs_recovery(my_car):
            plan = "RECOVERY"
            controls = self.recovery_controller.recover(my_car, target_location)
        else:
            controls = self.ground_controller.drive(my_car, target_location)

        self._render(my_car.physics.velocity, target_location, intercept, plan)

        return controls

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
