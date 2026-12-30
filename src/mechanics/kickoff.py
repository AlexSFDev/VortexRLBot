from rlbot.flat import ControllerState, PlayerInfo

from controllers.ground_controller import GroundController
from mechanics.flip import angle_to, dodge
from util.sequence import Sequence
from util.vec import Vec3

DIAGONAL_X = 1500.0
CENTRE_X = 100.0
CONTACT_FLIP_DISTANCE = 550.0
SPEED_FLIP_MIN_DISTANCE = 2200.0
SPEED_FLIP_MIN_SPEED = 1100.0
STRAIGHTEN_DISTANCE = 2600.0
STRAIGHTEN_DEPTH = 2200.0


class Kickoff:
    def __init__(self):
        self.lane = None
        self.flipped = False

    def reset(self):
        self.lane = None
        self.flipped = False

    def step(
        self, car: PlayerInfo, ball: Vec3, ground: GroundController
    ) -> tuple[ControllerState | None, Sequence | None]:
        location = Vec3(car.physics.location)
        attack = 1.0 if car.team == 0 else -1.0

        if self.lane is None:
            self.lane = self._lane(location.x)

        distance = (ball - location).flat().length()
        speed = Vec3(car.physics.velocity).flat().length()
        aim = ball

        if self.lane == "OFF CENTRE" and distance > STRAIGHTEN_DISTANCE:
            aim = Vec3(0, -attack * STRAIGHTEN_DEPTH, 0)

        angle = angle_to(car, aim)

        if distance < CONTACT_FLIP_DISTANCE:
            return None, dodge(angle_to(car, ball), 0.08)

        if (
            self.lane != "DIAGONAL"
            and not self.flipped
            and speed > SPEED_FLIP_MIN_SPEED
            and distance > SPEED_FLIP_MIN_DISTANCE
            and abs(angle) < 0.1
        ):
            self.flipped = True
            return None, dodge(angle, 0.08)

        controls = ground.drive(car, aim)
        controls.boost = car.boost > 0 and abs(angle) < 0.3 and not car.is_supersonic
        return controls, None

    def _lane(self, x: float) -> str:
        if abs(x) > DIAGONAL_X:
            return "DIAGONAL"
        if abs(x) > CENTRE_X:
            return "OFF CENTRE"
        return "CENTRE"
