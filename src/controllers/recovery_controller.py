import math

from rlbot.flat import AirState, ControllerState, PlayerInfo

from controllers.aerial_controller import orient
from util.orientation import Orientation
from util.vec import Vec3

GRAVITY = -650.0
STEP = 0.05
STEPS = 60
FLOOR_HEIGHT = 20.0
CEILING_HEIGHT = 2020.0
SIDE_WALL_X = 4070.0
BACK_WALL_Y = 5100.0
GOAL_HALF_WIDTH = 890.0
GOAL_HEIGHT = 640.0
MIN_HEADING_SPEED = 200.0
SLIDE_LANDING_ANGLE = 0.25


class RecoveryController:
    def needs_recovery(self, car: PlayerInfo) -> bool:
        return car.air_state != AirState.OnGround

    def recover(self, car: PlayerInfo, fallback_target: Vec3) -> ControllerState:
        normal = self._landing_surface(car)
        heading = self._heading(car, fallback_target, normal)
        forward = Orientation(car.physics.rotation).forward

        controls = orient(car, heading, normal)
        controls.throttle = 1.0
        misalignment = math.acos(max(-1.0, min(1.0, heading.dot(forward))))
        controls.handbrake = normal.z > 0.9 and misalignment > SLIDE_LANDING_ANGLE
        return controls

    def _landing_surface(self, car: PlayerInfo) -> Vec3:
        position = Vec3(car.physics.location)
        velocity = Vec3(car.physics.velocity)

        for _ in range(STEPS):
            velocity = velocity + Vec3(0, 0, GRAVITY * STEP)
            position = position + velocity * STEP

            if position.z <= FLOOR_HEIGHT and velocity.z <= 0:
                break
            if position.z >= CEILING_HEIGHT and velocity.z > 0:
                return Vec3(0, 0, -1)
            if abs(position.x) >= SIDE_WALL_X and position.x * velocity.x > 0:
                return Vec3(-math.copysign(1, position.x), 0, 0)

            in_goal_mouth = (
                abs(position.x) < GOAL_HALF_WIDTH and position.z < GOAL_HEIGHT
            )
            if (
                abs(position.y) >= BACK_WALL_Y
                and position.y * velocity.y > 0
                and not in_goal_mouth
            ):
                return Vec3(0, -math.copysign(1, position.y), 0)

        return Vec3(0, 0, 1)

    def _heading(self, car: PlayerInfo, fallback_target: Vec3, normal: Vec3) -> Vec3:
        velocity = Vec3(car.physics.velocity)
        along = velocity - normal * velocity.dot(normal)
        if along.length() > MIN_HEADING_SPEED:
            return along.normalized()

        if abs(normal.z) < 0.5:
            return Vec3(0, 0, -1)

        toward_target = (fallback_target - Vec3(car.physics.location)).flat()
        if toward_target.length() > 1:
            return toward_target.normalized()
        return Vec3(1, 0, 0)
