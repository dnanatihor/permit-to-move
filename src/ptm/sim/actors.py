"""People and animals. Paths are interpolated. They do not dodge unless reacts is set."""

from __future__ import annotations

from dataclasses import dataclass, field

from ptm.config import ActorSpec
from ptm.geometry import hypot

# Heights and speeds are the catalogue defaults. Radii are not specified.
ACTOR_PHYSICAL: dict[str, dict[str, float]] = {
    "adult": {"height_m": 1.7, "speed_mps": 1.2, "radius_m": 0.25},
    "child": {"height_m": 1.1, "speed_mps": 2.0, "radius_m": 0.20},
    "toddler": {"height_m": 0.35, "speed_mps": 0.3, "radius_m": 0.15},
    "lying_person": {"height_m": 0.2, "speed_mps": 0.0, "radius_m": 0.40},
    "pet": {"height_m": 0.3, "speed_mps": 4.0, "radius_m": 0.15},
}

FASTEST_ACTOR_MPS = max(item["speed_mps"] for item in ACTOR_PHYSICAL.values())


@dataclass
class Actor:
    spec: ActorSpec
    x: float = 0.0
    y: float = 0.0
    speed: float = 0.0
    _dodge: float = field(default=0.0, repr=False)

    def __post_init__(self) -> None:
        params = ACTOR_PHYSICAL[self.spec.kind]
        self.height = params["height_m"]
        self.radius = params["radius_m"]
        self.kind_speed = params["speed_mps"]
        self.place(0.0)

    @property
    def id(self) -> str:
        return self.spec.id

    @property
    def kind(self) -> str:
        return self.spec.kind

    def place(self, t: float, device_x: float | None = None, device_y: float | None = None) -> None:
        path = self.spec.path
        if t <= path[0].t:
            self.x, self.y = path[0].at
            self.speed = 0.0
        else:
            placed = False
            for start, end in zip(path, path[1:]):
                if start.t <= t <= end.t:
                    span = end.t - start.t
                    if span <= 1e-9:
                        self.x, self.y = end.at
                        self.speed = 0.0
                    else:
                        fraction = (t - start.t) / span
                        self.x = start.at[0] + fraction * (end.at[0] - start.at[0])
                        self.y = start.at[1] + fraction * (end.at[1] - start.at[1])
                        self.speed = hypot(end.at[0] - start.at[0], end.at[1] - start.at[1]) / span
                    placed = True
                    break
            if not placed:
                self.x, self.y = path[-1].at
                self.speed = 0.0
        if self.spec.reacts and device_x is not None and device_y is not None:
            dx = self.x - device_x
            dy = self.y - device_y
            distance = hypot(dx, dy)
            if 1e-6 < distance < 1.2:
                step = min(0.04, 1.2 - distance)
                self.x += step * dx / distance
                self.y += step * dy / distance


def build_actors(specs: list[ActorSpec]) -> list[Actor]:
    return [Actor(spec) for spec in specs]
