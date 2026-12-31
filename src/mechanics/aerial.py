import math
from typing import Callable

from rlbot.flat import AirState, BallPrediction, ControllerState, GamePacket, PlayerInfo

from controllers.aerial_controller import point_nose
from intelligence.shot_selector import pick_goal_point
from mechanics.flip import angle_to
from util.ball_prediction_analysis import find_slice_at_time, predict_future_goal
from util.orientation import Orientation
from util.sequence import Step, StepResult
from util.vec import Vec3

JUMP_SPEED = 291.667
JUMP_HOLD_ACCELERATION = 1458.333
JUMP_HOLD_TIME = 0.2
SECOND_JUMP_TIME = 0.25
SECOND_JUMP_END = 0.3
BOOST_ACCELERATION = 1058.0
BOOST_PER_SECOND = 33.3
BOOST_PULSE = 0.1
ABORT_ACCELERATION = 1600.0
MIN_HEIGHT = 250.0
MAX_HEIGHT = 1800.0
MIN_TIME = 0.8
MAX_TIME = 3.0
MAX_FLIP_ARRIVAL = 1.3
FLIP_TIME_LEFT = 0.12
FLIP_DISTANCE = 280.0
FLIP_HOLD = 0.2
CONTACT_OFFSET = 130.0
BALL_DRIFT_LIMIT = 150.0
CORNER_X = 3500.0
CORNER_DEPTH = 2000.0
GOAL_Y = 5120.0
SETUP_MIN_BOOST = 60
SETUP_MIN_HEIGHT = 500.0
SETUP_MIN_RANGE = 1500.0
SETUP_MAX_RANGE = 4500.0
SETUP_OPPONENT_GAP = 1500.0
SETUP_AIM_HEIGHT = 1300.0
SETUP_AIM_WIDTH = 600.0


def required_acceleration(
    car: PlayerInfo,
    target: Vec3,
    time_left: float,
    elapsed: float,
    gravity: float,
    double_jump: bool,
) -> Vec3:
    location = Vec3(car.physics.location)
    velocity = Vec3(car.physics.velocity)
    up = Orientation(car.physics.rotation).up
    final = location + velocity * time_left
    final = final + Vec3(0, 0, 0.5 * gravity * time_left**2)

    jump = 0.0
    if elapsed == 0:
        jump += JUMP_SPEED * time_left
    if elapsed < JUMP_HOLD_TIME:
        remaining = JUMP_HOLD_TIME - elapsed
        jump += JUMP_HOLD_ACCELERATION * remaining * (time_left - remaining / 2)
    if double_jump and elapsed < SECOND_JUMP_TIME:
        jump += JUMP_SPEED * (time_left - (SECOND_JUMP_TIME - elapsed))

    delta = target - (final + up * jump)
    return delta * (2 / time_left**2)


class Aerial(Step):
    def __init__(
        self,
        index: int,
        prediction: Callable[[], BallPrediction],
        target: Vec3,
        ball: Vec3,
        arrival: float,
        flip: bool,
        head_start: float = 0.0,
        setup: bool = False,
    ):
        self.index = index
        self.prediction = prediction
        self.target = target
        self.ball = ball
        self.arrival = arrival
        self.flip = flip
        self.head_start = head_start
        self.setup = setup
        self.start_time = None
        self.flip_time = None
        self.flip_controls = None
        self.last_time = None
        self.boost_credit = 0.0
        self.boost_until = 0.0

    def tick(self, packet: GamePacket) -> StepResult:
        car = packet.players[self.index]
        now = packet.match_info.seconds_elapsed
        if self.start_time is None:
            self.start_time = now
        elapsed = now - self.start_time + self.head_start
        time_left = self.arrival - now

        if self.flip_time is not None:
            return StepResult(self.flip_controls, now - self.flip_time > FLIP_HOLD)

        if time_left < -0.1 or (elapsed > 0.4 and car.air_state == AirState.OnGround):
            return StepResult(ControllerState(), True)

        if time_left > 0.1 and not self._track_ball():
            return StepResult(ControllerState(), True)

        if self._should_flip(car, time_left):
            self.flip_time = now
            self.flip_controls = self._dodge_controls(car)
            return StepResult(self.flip_controls, False)

        acceleration = required_acceleration(
            car,
            self.target,
            max(time_left, 0.1),
            elapsed,
            packet.match_info.world_gravity_z,
            not self.flip,
        )
        size = acceleration.length()

        if time_left > 0.4 and elapsed > SECOND_JUMP_END and size > ABORT_ACCELERATION:
            return StepResult(ControllerState(), True)

        if size > 100:
            direction = acceleration.normalized()
        else:
            direction = (self.ball - Vec3(car.physics.location)).normalized()

        controls = point_nose(car, direction)
        forward = Orientation(car.physics.rotation).forward
        ratio = 0.0
        if direction.dot(forward) > 0.9:
            ratio = max(0.0, min(1.0, acceleration.dot(forward) / BOOST_ACCELERATION))
        controls.boost = self._feather(now, ratio)
        controls.throttle = 1.0

        if elapsed < JUMP_HOLD_TIME:
            controls.jump = True
        elif not self.flip and SECOND_JUMP_TIME <= elapsed < SECOND_JUMP_END:
            controls.jump = True
            controls.pitch = 0.0
            controls.yaw = 0.0
            controls.roll = 0.0

        return StepResult(controls, False)

    def _feather(self, now: float, ratio: float) -> bool:
        step = 0.0 if self.last_time is None else now - self.last_time
        self.last_time = now
        self.boost_credit = min(BOOST_PULSE, self.boost_credit + ratio * step)

        if now >= self.boost_until and self.boost_credit >= BOOST_PULSE * 0.99:
            self.boost_until = now + BOOST_PULSE
            self.boost_credit = 0.0

        return now < self.boost_until

    def _should_flip(self, car: PlayerInfo, time_left: float) -> bool:
        return (
            self.flip
            and time_left <= FLIP_TIME_LEFT
            and not car.has_dodged
            and not car.has_double_jumped
            and Vec3(car.physics.location).dist(self.ball) < FLIP_DISTANCE
        )

    def _dodge_controls(self, car: PlayerInfo) -> ControllerState:
        offset = self.ball - Vec3(car.physics.location)
        yaw = car.physics.rotation.yaw
        ahead = offset.x * math.cos(yaw) + offset.y * math.sin(yaw)
        sideways = offset.y * math.cos(yaw) - offset.x * math.sin(yaw)
        angle = math.atan2(sideways, ahead)
        return ControllerState(
            jump=True,
            pitch=-math.cos(angle),
            yaw=math.sin(angle),
            throttle=1.0,
        )

    def _track_ball(self) -> bool:
        ball_slice = find_slice_at_time(self.prediction(), self.arrival)
        if ball_slice is None:
            return False
        ball = Vec3(ball_slice.physics.location)
        if ball.dist(self.ball) > BALL_DRIFT_LIMIT:
            return False
        self.target = self.target + (ball - self.ball)
        self.ball = ball
        return True


def can_set_up_double_tap(packet: GamePacket, index: int, ball: Vec3) -> bool:
    car = packet.players[index]
    attack = 1.0 if car.team == 0 else -1.0
    backboard_range = GOAL_Y - ball.y * attack

    return (
        car.boost >= SETUP_MIN_BOOST
        and ball.z > SETUP_MIN_HEIGHT
        and SETUP_MIN_RANGE < backboard_range < SETUP_MAX_RANGE
        and all(
            Vec3(other.physics.location).dist(ball) > SETUP_OPPONENT_GAP
            for other in packet.players
            if other.team != car.team and other.demolished_timeout <= 0
        )
    )


def find_aerial(
    packet: GamePacket,
    index: int,
    prediction: Callable[[], BallPrediction],
    saving: bool,
) -> Aerial | None:
    car = packet.players[index]
    location = Vec3(car.physics.location)
    up = Orientation(car.physics.rotation).up
    attack = 1.0 if car.team == 0 else -1.0
    now = packet.match_info.seconds_elapsed
    on_floor = up.z > 0.9 and location.z <= 25
    on_wall = up.z < 0.5 and location.z > 200

    if car.air_state != AirState.OnGround or not (on_floor or on_wall):
        return None

    max_angle = 1.2 if saving else 0.5
    max_acceleration = 900.0 if saving else 850.0
    max_depth = 5100.0 if saving else 5000.0
    deadline = now + MAX_TIME

    if saving:
        goal_slice = predict_future_goal(prediction())
        if goal_slice is not None:
            deadline = min(deadline, goal_slice.game_seconds)

    slices = prediction().slices

    for i in range(0, len(slices), 6):
        ball_slice = slices[i]
        if ball_slice.game_seconds > deadline:
            break

        time_left = ball_slice.game_seconds - now
        ball = Vec3(ball_slice.physics.location)
        if (
            time_left < MIN_TIME
            or not MIN_HEIGHT < ball.z < MAX_HEIGHT
            or abs(ball.y) > max_depth
            or (ball.y - location.y) * attack < 0
            or (on_floor and abs(angle_to(car, ball)) > max_angle)
        ):
            continue

        setup = not saving and can_set_up_double_tap(packet, index, ball)

        if saving:
            side = ball.x if abs(ball.x) > 200 else ball.x - location.x
            aim = Vec3(
                CORNER_X if side >= 0 else -CORNER_X,
                ball.y + attack * CORNER_DEPTH,
                ball.z + 200,
            )
        elif setup:
            aim = Vec3(
                max(-SETUP_AIM_WIDTH, min(SETUP_AIM_WIDTH, ball.x)),
                attack * GOAL_Y,
                SETUP_AIM_HEIGHT,
            )
        else:
            aim = pick_goal_point(packet, index, ball)

        target = ball - (aim - ball).normalized() * CONTACT_OFFSET
        can_flip = time_left <= MAX_FLIP_ARRIVAL and not setup
        options = (True, False) if can_flip else (False,)

        for flip in options:
            acceleration = required_acceleration(
                car, target, time_left, 0, packet.match_info.world_gravity_z, not flip
            ).length()
            boost_needed = (
                acceleration / BOOST_ACCELERATION * time_left * BOOST_PER_SECOND
            )
            if acceleration < max_acceleration and car.boost >= boost_needed:
                return Aerial(
                    index,
                    prediction,
                    target,
                    ball,
                    ball_slice.game_seconds,
                    flip,
                    setup=setup,
                )

    return None
