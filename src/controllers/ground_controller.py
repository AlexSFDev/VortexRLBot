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
BOOST_SPEED_ERROR = 300.0
BRAKE_THRESHOLD = 400.0


class GroundController:
    def drive(
        self,
        car: PlayerInfo,
        target: Vec3,
        desired_speed: float = MAX_CAR_SPEED,
    ) -> ControllerState:
        orientation = Orientation(car.physics.rotation)

        relative = relative_location(
            Vec3(car.physics.location),
            orientation,
            target,
        )

        forward_speed = Vec3(car.physics.velocity).dot(
            orientation.forward
        )

        angle = math.atan2(relative.y, relative.x)
        distance = math.hypot(relative.x, relative.y)

        controls = ControllerState()
        controls.steer = steer_toward_target(car, target)

        if distance < 1:
            controls.throttle = 0.0 if abs(forward_speed) < 50 else -1.0
            return controls

        controls.handbrake = (
            abs(angle) > POWERSLIDE_ANGLE
            and forward_speed > POWERSLIDE_MIN_SPEED
        )

        if controls.handbrake:
            controls.throttle = 1.0
            return controls

        target_speed = max(
            0.0,
            min(
                desired_speed,
                MAX_CAR_SPEED,
                self._turn_speed_limit(relative),
            ),
        )

        error = target_speed - forward_speed

        if error > 0:
            controls.throttle = min(1.0, error / 200.0 + 0.02)
        elif error > -100.0:
            controls.throttle = 0.02
        elif error > -BRAKE_THRESHOLD:
            controls.throttle = 0.0
        else:
            controls.throttle = -1.0

        needs_boost = (
            error > BOOST_SPEED_ERROR
            or (
                target_speed > MAX_THROTTLE_SPEED
                and error > 50.0
            )
        )

        controls.boost = (
            needs_boost
            and target_speed > MAX_THROTTLE_SPEED
            and abs(angle) < BOOST_MAX_ANGLE
            and car.boost > 0
            and not car.is_supersonic
        )

        return controls

    def _turn_speed_limit(self, relative: Vec3) -> float:
        distance_squared = relative.x**2 + relative.y**2

        if distance_squared < 1.0:
            return MIN_TURN_SPEED

        if relative.x <= 0:
            return MIN_TURN_SPEED

        curvature = 2.0 * abs(relative.y) / distance_squared

        if curvature < 1e-6:
            return MAX_CAR_SPEED

        return max(
            MIN_TURN_SPEED,
            min(MAX_CAR_SPEED, max_speed_for_curvature(curvature)),
        )
