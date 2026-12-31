import math

from rlbot.flat import ControllerState, PlayerInfo

from util.drive import limit_to_safe_range
from util.orientation import Orientation
from util.vec import Vec3

WORLD_UP = Vec3(0, 0, 1)

YAW_GAIN = 3.5
PITCH_GAIN = 3.5
ROLL_GAIN = 3.0

YAW_DAMPING = 0.9
PITCH_DAMPING = 0.9
ROLL_DAMPING = 0.6

MIN_DIRECTION_LENGTH = 1e-6
VERTICAL_ROLL_THRESHOLD = 0.25


def orient(
    car: PlayerInfo,
    forward_goal: Vec3,
    up_goal: Vec3,
) -> ControllerState:
    orientation = Orientation(car.physics.rotation)

    forward = orientation.forward
    right = orientation.right
    up = orientation.up

    spin = Vec3(car.physics.angular_velocity)
    forward_change = spin.cross(forward)
    up_change = spin.cross(up)

    controls = ControllerState()

    if forward_goal.length() < MIN_DIRECTION_LENGTH:
        return controls

    direction = forward_goal.normalized()

    ahead = direction.dot(forward)
    sideways = direction.dot(right)
    vertical = direction.dot(up)

    yaw_error = math.atan2(sideways, ahead)
    pitch_error = math.atan2(
        vertical,
        math.hypot(ahead, sideways),
    )

    controls.yaw = limit_to_safe_range(
        yaw_error * YAW_GAIN
        - forward_change.dot(right) * YAW_DAMPING
    )

    controls.pitch = limit_to_safe_range(
        -pitch_error * PITCH_GAIN
        + forward_change.dot(up) * PITCH_DAMPING
    )

    roll_reference = (
        up_goal - forward * up_goal.dot(forward)
    )

    reference_strength = roll_reference.length()

    if reference_strength > MIN_DIRECTION_LENGTH:
        roll_reference = roll_reference.normalized()

        roll_error = math.atan2(
            roll_reference.dot(right),
            roll_reference.dot(up),
        )

        roll_weight = min(
            1.0,
            reference_strength / VERTICAL_ROLL_THRESHOLD,
        )

        controls.roll = limit_to_safe_range(
            (
                roll_error * ROLL_GAIN
                - up_change.dot(right) * ROLL_DAMPING
            )
            * roll_weight
        )
    else:
        controls.roll = 0.0

    return controls


def point_nose(
    car: PlayerInfo,
    direction: Vec3,
) -> ControllerState:
    return orient(car, direction, WORLD_UP)
