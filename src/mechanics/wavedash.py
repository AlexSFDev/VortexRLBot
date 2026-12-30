import math

from rlbot.flat import AirState, ControllerState, GamePacket, PlayerInfo

from util.drive import limit_to_safe_range
from util.orientation import Orientation, relative_location
from util.sequence import Step, StepResult
from util.vec import Vec3

TAP_DURATION = 0.05
NOSE_UP_ANGLE = 0.3
DODGE_HEIGHT = 40.0
AIRBORNE_HEIGHT = 30.0
TIMEOUT = 1.2
DODGE_HOLD = 0.1


class Wavedash(Step):
    def __init__(self, index: int, takeoff: bool):
        self.index = index
        self.takeoff = takeoff
        self.start_time = None
        self.dodge_time = None
        self.was_airborne = not takeoff

    def tick(self, packet: GamePacket) -> StepResult:
        car = packet.players[self.index]
        now = packet.match_info.seconds_elapsed
        if self.start_time is None:
            self.start_time = now
        elapsed = now - self.start_time

        if self.dodge_time is not None:
            controls = ControllerState(jump=True, pitch=-1.0, throttle=1.0)
            return StepResult(controls, now - self.dodge_time > DODGE_HOLD)

        if self.takeoff and elapsed < TAP_DURATION:
            return StepResult(ControllerState(jump=True, throttle=1.0), False)

        height = car.physics.location.z
        airborne = car.air_state != AirState.OnGround
        self.was_airborne = self.was_airborne or (airborne and height > AIRBORNE_HEIGHT)

        if elapsed > TIMEOUT or (self.was_airborne and not airborne):
            return StepResult(ControllerState(throttle=1.0), True)

        if self.was_airborne and height < DODGE_HEIGHT and car.physics.velocity.z < 0:
            self.dodge_time = now
            controls = ControllerState(jump=True, pitch=-1.0, throttle=1.0)
            return StepResult(controls, False)

        orientation = Orientation(car.physics.rotation)
        spin = Vec3(car.physics.angular_velocity)
        pitch_rate = spin.cross(orientation.forward).dot(orientation.up)
        error = NOSE_UP_ANGLE - car.physics.rotation.pitch
        pitch = limit_to_safe_range(error * 3.0 - pitch_rate * 0.8)
        return StepResult(ControllerState(pitch=pitch, throttle=1.0), False)


def should_wavedash(car: PlayerInfo, target: Vec3) -> bool:
    location = Vec3(car.physics.location)
    orientation = Orientation(car.physics.rotation)
    relative = relative_location(location, orientation, target)
    speed = Vec3(car.physics.velocity).dot(orientation.forward)
    return (
        car.air_state == AirState.OnGround
        and location.z < 25
        and orientation.up.z > 0.95
        and car.boost < 20
        and 1000 < speed < 2000
        and abs(math.atan2(relative.y, relative.x)) < 0.1
        and relative.x > 2000
        and abs(car.physics.angular_velocity.z) < 0.5
        and abs(location.x) < 3500
        and abs(location.y) < 4500
    )


def should_land_wavedash(car: PlayerInfo) -> bool:
    velocity = Vec3(car.physics.velocity)
    orientation = Orientation(car.physics.rotation)
    flat_velocity = velocity.flat()
    speed = flat_velocity.length()
    return (
        car.air_state == AirState.InAir
        and not car.has_dodged
        and not car.has_double_jumped
        and 50 < car.physics.location.z < 150
        and velocity.z < -100
        and orientation.up.z > 0.8
        and 500 < speed < 2000
        and flat_velocity.dot(orientation.forward.flat()) > speed * 0.9
    )
