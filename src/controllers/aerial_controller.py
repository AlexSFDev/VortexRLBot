import math

from rlbot.flat import ControllerState, PlayerInfo

from util.drive import limit_to_safe_range
from util.orientation import Orientation
from util.vec import Vec3

WORLD_UP = Vec3(0, 0, 1)


def orient(car: PlayerInfo, forward_goal: Vec3, up_goal: Vec3) -> ControllerState:
    orientation = Orientation(car.physics.rotation)
    forward = orientation.forward
    right = orientation.right
    up = orientation.up

    spin = Vec3(car.physics.angular_velocity)
    forward_change = spin.cross(forward)
    up_change = spin.cross(up)

    ahead = forward_goal.dot(forward)
    sideways = forward_goal.dot(right)
    yaw_error = math.atan2(sideways, ahead)
    pitch_error = math.atan2(forward_goal.dot(up), math.hypot(ahead, sideways))
    roll_error = math.atan2(up_goal.dot(right), up_goal.dot(up))

    controls = ControllerState()
    controls.yaw = limit_to_safe_range(
        yaw_error * 3.5 - forward_change.dot(right) * 0.9
    )
    controls.pitch = limit_to_safe_range(
        pitch_error * 3.5 - forward_change.dot(up) * 0.9
    )
    controls.roll = limit_to_safe_range(
        roll_error * 3.0 - up_change.dot(right) * 0.6
    )
    return controls


def point_nose(car: PlayerInfo, direction: Vec3) -> ControllerState:
    return orient(car, direction, WORLD_UP)
