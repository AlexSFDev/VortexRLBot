from rlbot.flat import PlayerInfo

from mechanics.flip import angle_to
from util.boost_pad_tracker import BoostPad
from util.vec import Vec3

LOW_BOOST = 30
ENOUGH_BOOST = 90
FAR_BALL_DISTANCE = 2500.0
CLOSE_BALL_DISTANCE = 1500.0
DEFENCE_LINE = 3000.0
MAX_FULL_DETOUR = 1500.0
MAX_FULL_ANGLE = 1.2
MAX_SMALL_ANGLE = 0.3
MAX_SMALL_OFFSET = 150.0
MIN_SMALL_DISTANCE = 150.0
MAX_SMALL_DISTANCE = 1500.0


def choose_boost_pad(
    car: PlayerInfo,
    pads: list[BoostPad],
    destination: Vec3,
    ball: Vec3,
    plan: str,
) -> Vec3 | None:
    attack = 1.0 if car.team == 0 else -1.0
    location = Vec3(car.physics.location).flat()
    destination = destination.flat()
    ball_distance = (ball - location).flat().length()

    if (
        car.boost >= ENOUGH_BOOST
        or ball.y * attack < -DEFENCE_LINE
        or ball_distance < CLOSE_BALL_DISTANCE
        or plan in ("SAVE", "PINCH", "SHADOW")
    ):
        return None

    route = destination - location
    route_length = route.length()

    if route_length < 1:
        return None

    if car.boost < LOW_BOOST and (
        plan == "ROTATE BACK" or ball_distance > FAR_BALL_DISTANCE
    ):
        best_pad = None
        best_detour = MAX_FULL_DETOUR

        for pad in pads:
            if not pad.is_full_boost or not pad.is_active:
                continue

            spot = pad.location.flat()
            detour = (
                location.dist(spot)
                + spot.dist(destination)
                - route_length
            )

            if (
                detour < best_detour
                and abs(angle_to(car, pad.location)) < MAX_FULL_ANGLE
            ):
                best_pad = pad.location
                best_detour = detour

        if best_pad is not None:
            return best_pad

    direction = route.normalized()
    nearest_pad = None
    nearest_distance = min(MAX_SMALL_DISTANCE, route_length)

    for pad in pads:
        if pad.is_full_boost or not pad.is_active:
            continue

        offset = pad.location.flat() - location
        along = offset.dot(direction)

        if (
            MIN_SMALL_DISTANCE < along < nearest_distance
            and (offset - direction * along).length() < MAX_SMALL_OFFSET
            and abs(angle_to(car, pad.location)) < MAX_SMALL_ANGLE
        ):
            nearest_pad = pad.location
            nearest_distance = along

    return nearest_pad
