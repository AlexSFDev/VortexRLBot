import math

from rlbot.flat import AirState, ControllerState, PlayerInfo

from util.drive import limit_to_safe_range
from util.orientation import Orientation
from util.vec import Vec3

WORLD_UP = Vec3(0, 0, 1)
MIN_HEADING_SPEED = 200.0
SLIDE_LANDING_ANGLE = 0.25


class RecoveryController:
    def needs_recovery(self, car: PlayerInfo) -> bool:
        return car.air_state != AirState.OnGround

    def recover(self, car: PlayerInfo, fallback_target: Vec3) -> ControllerState:
        orientation = Orientation(car.physics.rotation)
        forward = orientation.forward
        right = orientation.right
        up = orientation.up
        heading = self._heading(car, fallback_target, forward)

        spin = Vec3(car.physics.angular_velocity)
        forward_change = spin.cross(forward)
        up_change = spin.cross(up)

        ahead = heading.dot(forward)
        sideways = heading.dot(right)
        yaw_error = math.atan2(sideways, ahead)
        pitch_error = math.atan2(heading.dot(up), math.hypot(ahead, sideways))
        roll_error = math.atan2(WORLD_UP.dot(right), WORLD_UP.dot(up))

        controls = ControllerState()
        controls.yaw = limit_to_safe_range(
            yaw_error * 3.0 - forward_change.dot(right) * 0.8
        )
        controls.pitch = limit_to_safe_range(
            pitch_error * 3.0 - forward_change.dot(up) * 0.8
        )
        controls.roll = limit_to_safe_range(
            roll_error * 3.0 - up_change.dot(right) * 0.5
        )
        controls.throttle = 1.0
        controls.handbrake = abs(yaw_error) > SLIDE_LANDING_ANGLE
        return controls

    def _heading(self, car: PlayerInfo, fallback_target: Vec3, forward: Vec3) -> Vec3:
        velocity = Vec3(car.physics.velocity).flat()
        if velocity.length() > MIN_HEADING_SPEED:
            return velocity.normalized()
        toward_target = (fallback_target - Vec3(car.physics.location)).flat()
        if toward_target.length() > 1.0:
            return toward_target.normalized()
        if forward.flat().length() > 0.01:
            return forward.flat().normalized()
        return Vec3(1, 0, 0)
