import math

from rlbot.flat import ControllerState, PlayerInfo

from util.drive import max_speed_for_curvature, steer_toward_target
from util.orientation import Orientation, relative_location
from util.vec import Vec3

MAX_CAR_SPEED = 2300.0
MAX_THROTTLE_SPEED = 1410.0
MIN_TURN_SPEED = 400.0
POWERSLIDE_ANGLE = 1.6
POWERSLIDE_MIN_SPEED = 300.0
BOOST_MAX_ANGLE = 0.3


class GroundController:
    def drive(
        self, car: PlayerInfo, target: Vec3, desired_speed: float = MAX_CAR_SPEED
    ) -> ControllerState:
        orientation = Orientation(car.physics.rotation)
        relative = relative_location(Vec3(car.physics.location), orientation, target)
        forward_speed = Vec3(car.physics.velocity).dot(orientation.forward)
        angle = math.atan2(relative.y, relative.x)

        controls = ControllerState()
        controls.steer = steer_toward_target(car, target)
        controls.handbrake = (
            abs(angle) > POWERSLIDE_ANGLE and forward_speed > POWERSLIDE_MIN_SPEED
        )

        if controls.handbrake:
            controls.throttle = 1.0
            return controls

        target_speed = min(desired_speed, self._turn_speed_limit(relative))
        error = target_speed - forward_speed

        if error > 0:
            controls.throttle = min(1.0, error / 200 + 0.02)
        elif error > -100:
            controls.throttle = 0.02
        elif error > -400:
            controls.throttle = 0.0
        else:
            controls.throttle = -1.0

        needs_boost = error > 300 or (target_speed > MAX_THROTTLE_SPEED and error > 50)
        controls.boost = (
            needs_boost
            and abs(angle) < BOOST_MAX_ANGLE
            and car.boost > 0
            and not car.is_supersonic
        )
        return controls

    def _turn_speed_limit(self, relative: Vec3) -> float:
        distance_squared = relative.x**2 + relative.y**2
        if distance_squared < 1.0 or abs(relative.y) < 1.0:
            return MAX_CAR_SPEED
        lateral = abs(relative.y) if relative.x > 0 else math.sqrt(distance_squared)
        curvature = 2 * lateral / distance_squared
        return max(MIN_TURN_SPEED, max_speed_for_curvature(curvature))
