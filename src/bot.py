from typing import override

from rlbot.flat import BallAnchor, ControllerState, GamePacket
from rlbot.managers import Bot
from rlbot_flatbuffers import CarAnchor

from util.ball_prediction_analysis import find_slice_at_time
from util.boost_pad_tracker import BoostPadTracker
from util.drive import steer_toward_target
from util.vec import Vec3


class VortexBot(Bot):
    boost_pad_tracker: BoostPadTracker

    @override
    def initialize(self):
        self.boost_pad_tracker = BoostPadTracker()
        self.boost_pad_tracker.initialize_boosts(self.field_info)

    @override
    def get_output(self, packet: GamePacket) -> ControllerState:
        self.boost_pad_tracker.update_boost_status(packet)

        if not packet.balls:
            return ControllerState()

        my_car = packet.players[self.index]
        car_location = Vec3(my_car.physics.location)
        car_velocity = Vec3(my_car.physics.velocity)
        ball_location = Vec3(packet.balls[0].physics.location)

        target_location = ball_location

        self.renderer.begin_rendering()

        if car_location.dist(ball_location) > 1500:
            future_ball = find_slice_at_time(
                self.ball_prediction,
                packet.match_info.seconds_elapsed + 2
            )

            if future_ball is not None:
                target_location = Vec3(future_ball.physics.location)

                self.renderer.draw_line_3d(
                    BallAnchor(0),
                    target_location,
                    self.renderer.cyan
                )

        self.renderer.draw_line_3d(
            CarAnchor(self.index),
            target_location,
            self.renderer.white
        )

        self.renderer.draw_string_3d(
            f"VORTEX | Speed: {car_velocity.length():.1f}",
            CarAnchor(self.index),
            1,
            self.renderer.white
        )

        self.renderer.end_rendering()

        controls = ControllerState()
        controls.steer = steer_toward_target(my_car, target_location)
        controls.throttle = 1.0

        return controls


if __name__ == "__main__":
    VortexBot("alexsfdev/vortex").run()
