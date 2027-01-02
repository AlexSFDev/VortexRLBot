import math

from typing import Callable

from rlbot.flat import AirState, BallPrediction, ControllerState, GamePacket, PlayerInfo

from controllers.aerial_controller import point_nose
from intelligence.shot_selector import pick_goal_point
from util.ball_prediction_analysis import find_slice_at_time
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

MIN_HEIGHT = 250.0
MAX_HEIGHT = 1800.0
MIN_TIME = 0.8
MAX_TIME = 3.0

AIR_MIN_TIME = 0.25
WALL_MIN_TIME = 0.55

CONTACT_OFFSET = 130.0
BALL_DRIFT_LIMIT = 200.0

MAX_REQUIRED_ACCELERATION = 900.0
MIN_REMAINING_TIME = 0.1

SAMPLE_STEP = 6
BOOST_ALIGNMENT = 0.9

FLOOR_HEIGHT = 25.0
WALL_MIN_HEIGHT = 60.0
SIDE_WALL_X = 3900.0
BACK_WALL_Y = 4900.0

BOOST_RESERVE = 5.0
TURN_RATE_ESTIMATE = 5.0

MAX_FLIP_ARRIVAL = 1.3
FLIP_TIME_LEFT = 0.12
FLIP_DISTANCE = 280.0
FLIP_HOLD = 0.2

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
    launch_up: Vec3 | None = None,
    launch: str = "ground",
) -> Vec3:
    time_left = max(time_left, 0.05)

    location = Vec3(car.physics.location)
    velocity = Vec3(car.physics.velocity)

    if launch_up is None:
        launch_up = Orientation(car.physics.rotation).up

    ballistic = (
        location
        + velocity * time_left
        + Vec3(0, 0, 0.5 * gravity * time_left**2)
    )

    jump_displacement = 0.0

    if launch != "air":
        if elapsed <= 0:
            jump_displacement += JUMP_SPEED * time_left

        hold_duration = min(
            max(0.0, JUMP_HOLD_TIME - elapsed),
            time_left,
        )

        jump_displacement += (
            JUMP_HOLD_ACCELERATION
            * hold_duration
            * (time_left - hold_duration * 0.5)
        )

        if double_jump and elapsed < SECOND_JUMP_TIME:
            delay = SECOND_JUMP_TIME - elapsed

            if time_left > delay:
                jump_displacement += (
                    JUMP_SPEED * (time_left - delay)
                )

    delta = target - (
        ballistic + launch_up * jump_displacement
    )

    return delta * (2.0 / time_left**2)


def estimate_turn_time(
    car: PlayerInfo,
    direction: Vec3,
) -> float:
    if direction.length() < 1e-6:
        return 0.0

    forward = Orientation(car.physics.rotation).forward

    alignment = max(
        -1.0,
        min(1.0, forward.dot(direction.normalized())),
    )

    return math.acos(alignment) / TURN_RATE_ESTIMATE


def get_launch_mode(car: PlayerInfo) -> str:
    location = Vec3(car.physics.location)
    orientation = Orientation(car.physics.rotation)

    on_wall = (
        location.z >= WALL_MIN_HEIGHT
        and orientation.up.z < 0.7
        and (
            abs(location.x) >= SIDE_WALL_X
            or abs(location.y) >= BACK_WALL_Y
        )
    )

    if car.air_state == AirState.OnGround:
        if on_wall:
            return "wall"

        if location.z <= FLOOR_HEIGHT:
            return "ground"

    return "air"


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
        launch: str = "ground",
    ):
        self.index = index
        self.prediction = prediction
        self.target = target
        self.ball = ball
        self.arrival = arrival
        self.flip = flip
        self.head_start = head_start
        self.setup = setup
        self.launch = launch

        self.start_time = None
        self.launch_up = None
        self.last_time = None
        self.second_jump_sent = False
        self.launched = False
        self.flip_time = None
        self.flip_controls = None

    def tick(self, packet: GamePacket) -> StepResult:
        car = packet.players[self.index]
        now = packet.match_info.seconds_elapsed

        if self.start_time is None:
            self.start_time = now
            self.launch_up = Orientation(
                car.physics.rotation
            ).up

        elapsed = max(
            0.0,
            now - self.start_time + self.head_start,
        )

        time_left = self.arrival - now

        if self.flip_time is not None:
            return StepResult(
                self.flip_controls,
                now - self.flip_time > FLIP_HOLD,
            )

        if time_left < -0.08:
            return StepResult(ControllerState(), True)

        if (
            elapsed > 0.4
            and car.air_state == AirState.OnGround
        ):
            return StepResult(ControllerState(), True)

        if not self._track_ball():
            return StepResult(ControllerState(), True)

        if self._should_flip(car, time_left):
            self.flip_time = now
            self.flip_controls = self._dodge_controls(car)
            return StepResult(self.flip_controls, False)

        if time_left <= 0:
            return StepResult(ControllerState(), True)

        acceleration = required_acceleration(
            car,
            self.target,
            max(time_left, MIN_REMAINING_TIME),
            elapsed,
            packet.match_info.world_gravity_z,
            (
                self.launch != "air"
                and not self.flip
                and not self.second_jump_sent
            ),
            self.launch_up,
            self.launch,
        )

        magnitude = acceleration.length()

        if (
            elapsed > SECOND_JUMP_END
            and time_left > 0.4
            and magnitude > BOOST_ACCELERATION * 1.5
        ):
            return StepResult(ControllerState(), True)

        location = Vec3(car.physics.location)
        forward = Orientation(
            car.physics.rotation
        ).forward

        if magnitude > 30:
            direction = acceleration.normalized()
        else:
            direction = (
                self.target - location
            ).normalized()

        controls = point_nose(car, direction)

        alignment = direction.dot(forward)

        controls.boost = (
            car.boost > 0
            and alignment > BOOST_ALIGNMENT
            and magnitude > 100
        )

        controls.throttle = 1.0

        if self.launch != "air":
            if elapsed < JUMP_HOLD_TIME:
                controls.jump = True
                self.launched = True

            elif (
                not self.flip
                and self.launched
                and not self.second_jump_sent
                and SECOND_JUMP_TIME <= elapsed < SECOND_JUMP_END
            ):
                controls.jump = True
                controls.pitch = 0.0
                controls.yaw = 0.0
                controls.roll = 0.0
                self.second_jump_sent = True

        return StepResult(controls, False)

    def _should_flip(self, car: PlayerInfo, time_left: float) -> bool:
        return (
            self.flip
            and time_left <= FLIP_TIME_LEFT
            and not car.has_dodged
            and not car.has_double_jumped
            and (car.dodge_timeout > 0 or not car.has_jumped)
            and not car.last_input.jump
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
        ball_slice = find_slice_at_time(
            self.prediction(),
            self.arrival,
        )

        if ball_slice is None:
            return False

        ball = Vec3(ball_slice.physics.location)

        if ball.dist(self.ball) > BALL_DRIFT_LIMIT:
            return False

        self.target = self.target + (ball - self.ball)
        self.ball = ball

        return True


def can_set_up_double_tap(
    packet: GamePacket,
    index: int,
    ball: Vec3,
) -> bool:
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

    now = packet.match_info.seconds_elapsed
    gravity = packet.match_info.world_gravity_z
    attack = 1.0 if car.team == 0 else -1.0

    launch = get_launch_mode(car)

    if car.demolished_timeout > 0:
        return None

    if launch == "ground":
        min_time = MIN_TIME
    elif launch == "wall":
        min_time = WALL_MIN_TIME
    else:
        min_time = AIR_MIN_TIME

    slices = prediction().slices

    if not slices:
        return None

    orientation = Orientation(car.physics.rotation)
    launch_up = orientation.up

    best_candidate = None
    best_score = float("inf")

    for i in range(0, len(slices), SAMPLE_STEP):
        ball_slice = slices[i]
        time_left = ball_slice.game_seconds - now

        if time_left < min_time:
            continue

        if time_left > MAX_TIME:
            break

        ball = Vec3(ball_slice.physics.location)

        if not MIN_HEIGHT < ball.z < MAX_HEIGHT:
            continue

        if not saving:
            if (ball.y - location.y) * attack < -300:
                continue

        setup = (
            not saving
            and launch != "air"
            and can_set_up_double_tap(packet, index, ball)
        )

        if saving:
            side = 1.0 if ball.x >= 0 else -1.0

            aim = Vec3(
                side * 3500,
                max(
                    -5000,
                    min(5000, ball.y + attack * 2000),
                ),
                ball.z + 100,
            )
        elif setup:
            aim = Vec3(
                max(-SETUP_AIM_WIDTH, min(SETUP_AIM_WIDTH, ball.x)),
                attack * GOAL_Y,
                SETUP_AIM_HEIGHT,
            )
        else:
            aim = pick_goal_point(packet, index, ball)

        shot_direction = (
            aim - ball
        ).normalized()

        if shot_direction.length() < 1e-6:
            continue

        target = ball - shot_direction * CONTACT_OFFSET

        if launch == "air":
            jump_options = (False,)
            elapsed = 1.0
        else:
            if setup or time_left > MAX_FLIP_ARRIVAL:
                jump_options = (True,)
            else:
                jump_options = (True, False)

            elapsed = 0.0

        for double_jump in jump_options:
            acceleration = required_acceleration(
                car,
                target,
                time_left,
                elapsed,
                gravity,
                double_jump,
                launch_up,
                launch,
            )

            magnitude = acceleration.length()

            if magnitude > MAX_REQUIRED_ACCELERATION:
                continue

            turn_time = estimate_turn_time(
                car,
                acceleration,
            )

            if turn_time > time_left * 0.5:
                continue

            boost_needed = (
                magnitude
                / BOOST_ACCELERATION
                * time_left
                * BOOST_PER_SECOND
            )

            if car.boost < boost_needed + BOOST_RESERVE:
                continue

            score = (
                boost_needed
                + turn_time * 40.0
                + time_left * 5.0
            )

            if saving:
                score += time_left * 25.0

            if score < best_score:
                best_score = score

                best_candidate = (
                    target,
                    ball,
                    ball_slice.game_seconds,
                    double_jump,
                    setup,
                )

    if best_candidate is None:
        return None

    target, ball, arrival, double_jump, setup = best_candidate

    return Aerial(
        index,
        prediction,
        target,
        ball,
        arrival,
        not double_jump,
        setup=setup,
        launch=launch,
    )
