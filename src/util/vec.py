import math

from rlbot.flat import Vector3


class Vec3(Vector3):
    def __new__(
        cls, x: "float | Vec3 | Vector3" = 0, y: float = 0, z: float = 0
    ) -> "Vec3":
        if isinstance(x, Vector3):
            return super().__new__(cls, x.x, x.y, x.z)

        return super().__new__(cls, x, y, z)

    def __init__(
        self, x: "float | Vec3 | Vector3" = 0, y: float = 0, z: float = 0
    ):
        ...

    def __getitem__(self, item: int):
        return (self.x, self.y, self.z)[item]

    def __add__(self, other: "Vec3") -> "Vec3":
        return Vec3(self.x + other.x, self.y + other.y, self.z + other.z)

    def __sub__(self, other: "Vec3") -> "Vec3":
        return Vec3(self.x - other.x, self.y - other.y, self.z - other.z)

    def __neg__(self) -> "Vec3":
        return Vec3(-self.x, -self.y, -self.z)

    def __mul__(self, scale: float) -> "Vec3":
        return Vec3(self.x * scale, self.y * scale, self.z * scale)

    def __rmul__(self, scale: float) -> "Vec3":
        return self * scale

    def __truediv__(self, scale: float) -> "Vec3":
        return self * (1.0 / scale)

    def __str__(self) -> str:
        return f"Vec3({self.x:.2f}, {self.y:.2f}, {self.z:.2f})"

    def __repr__(self) -> str:
        return f"Vec3({self.x}, {self.y}, {self.z})"

    def flat(self) -> "Vec3":
        return Vec3(self.x, self.y, 0)

    def length(self) -> float:
        return math.sqrt(self.x**2 + self.y**2 + self.z**2)

    def dist(self, other: "Vec3") -> float:
        return (self - other).length()

    def normalized(self) -> "Vec3":
        length = self.length()

        if length < 1e-8:
            return Vec3(0, 0, 0)

        return self / length

    def rescale(self, new_len: float) -> "Vec3":
        return self.normalized() * new_len

    def dot(self, other: "Vec3") -> float:
        return self.x * other.x + self.y * other.y + self.z * other.z

    def cross(self, other: "Vec3") -> "Vec3":
        return Vec3(
            self.y * other.z - self.z * other.y,
            self.z * other.x - self.x * other.z,
            self.x * other.y - self.y * other.x,
        )

    def ang_to(self, ideal: "Vec3") -> float:
        denominator = self.length() * ideal.length()

        if denominator < 1e-8:
            return 0.0

        cosine = self.dot(ideal) / denominator
        return math.acos(max(-1.0, min(1.0, cosine)))
