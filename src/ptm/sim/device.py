"""Unicycle kinematics, spinning tool, and contact with actors."""

from __future__ import annotations

import math

from ptm.config import DeviceProfile, PoseSpec
from ptm.geometry import hypot, polygon_hits_circle, rect_corners, segment_hits_circle
from ptm.sim.actors import Actor
from ptm.sim.world import World, distance_to_obstacle

# Obstacles at least this tall stop the body. Shorter ones are run over and only trip the bumper.
BLOCK_HEIGHT_M = 0.30
# Body contact counts only while the device is actually moving.
CONTACT_SPEED_MPS = 0.05


class Device:
    def __init__(self, profile: DeviceProfile, pose: PoseSpec):
        self.profile = profile
        self.x = pose.x
        self.y = pose.y
        self.heading = pose.heading_deg
        self.speed = 0.0
        self.blade = 0.0
        self.last_ds = 0.0
        self.last_dheading = 0.0
        self.last_accel = 0.0
        self.last_spike = False
        self.tilt_deg = 0.0
        self._bumper_latched = False

    @property
    def length(self) -> float:
        return self.profile.footprint.length_m

    @property
    def width(self) -> float:
        return self.profile.footprint.width_m

    def tool(self):
        return self.profile.spinning_tool()

    def corners(self, x: float | None = None, y: float | None = None, heading: float | None = None):
        return rect_corners(
            self.x if x is None else x,
            self.y if y is None else y,
            self.heading if heading is None else heading,
            self.length,
            self.width,
        )

    def front_edge(self) -> tuple[tuple[float, float], tuple[float, float]]:
        corners = self.corners()
        return corners[0], corners[1]

    def step(self, speed_mps: float, turn_rate_dps: float, blade_on: bool, dt: float, world: World) -> None:
        old_speed = self.speed
        limit = self.profile.max_speed_mps
        target = max(-limit, min(limit, speed_mps))
        braking = target < old_speed - 1e-12
        accel = self.profile.brake_decel_mps2 * (world.brake_factor(self.x, self.y) if braking else 1.0)
        delta = max(-accel * dt, min(accel * dt, target - old_speed))
        self.speed = old_speed + delta

        rad = math.radians(self.heading)
        proposed_x = self.x + self.speed * dt * math.cos(rad)
        proposed_y = self.y + self.speed * dt * math.sin(rad)
        blocked = self._blocked(proposed_x, proposed_y, world)
        if blocked:
            self.speed = 0.0
            self.last_ds = 0.0
        else:
            self.last_ds = self.speed * dt
            self.x = proposed_x
            self.y = proposed_y
        self.last_dheading = turn_rate_dps * dt
        self.heading = (self.heading + self.last_dheading) % 360.0

        bumper = self._bumper(world)
        rising = bumper and not self._bumper_latched
        self._bumper_latched = bumper
        self.last_spike = blocked or rising
        if dt > 0:
            self.last_accel = 25.0 if self.last_spike else abs(self.speed - old_speed) / dt
        else:
            self.last_accel = 0.0

        tool = self.tool()
        if tool is None:
            self.blade = 0.0
            return
        if blade_on and tool.spin_up_s:
            self.blade = min(1.0, self.blade + dt / tool.spin_up_s)
        elif tool.stop_time_s:
            self.blade = max(0.0, self.blade - dt / tool.stop_time_s)
        else:
            self.blade = 1.0 if blade_on else 0.0

    def cut_immediately(self) -> None:
        """Lift: wheels and the spinning tool lose power on this tick."""
        self.speed = 0.0
        self.blade = 0.0
        self.last_ds = 0.0
        self.last_accel = 0.0

    def _blocked(self, x: float, y: float, world: World) -> bool:
        corners = self.corners(x, y)
        for obstacle in world.obstacles:
            if obstacle.height_m < BLOCK_HEIGHT_M:
                continue
            if _footprint_hits_obstacle(corners, obstacle):
                return True
        return False

    def _bumper(self, world: World) -> bool:
        start, end = self.front_edge()
        for obstacle in world.obstacles:
            if _edge_hits_obstacle(start, end, obstacle, pad=0.02):
                return True
        return False


def _footprint_hits_obstacle(corners, obstacle) -> bool:
    from ptm.sim.world import obstacle_polygon

    if obstacle.shape == "circle" and obstacle.center is not None and obstacle.radius_m is not None:
        return polygon_hits_circle(corners, obstacle.center[0], obstacle.center[1], obstacle.radius_m)
    polygon = obstacle_polygon(obstacle)
    if polygon is None:
        return False
    # Any corner of either shape inside the other, or edges within a centimetre.
    from ptm.geometry import point_in_polygon

    for px, py in corners:
        if point_in_polygon(px, py, polygon):
            return True
    for px, py in polygon:
        if point_in_polygon(px, py, corners):
            return True
    return False


def _edge_hits_obstacle(start, end, obstacle, pad: float) -> bool:
    if obstacle.shape == "circle" and obstacle.center is not None and obstacle.radius_m is not None:
        return segment_hits_circle(
            start[0],
            start[1],
            end[0],
            end[1],
            obstacle.center[0],
            obstacle.center[1],
            obstacle.radius_m + pad,
        )
    # A rect bumper hit: the front edge comes within `pad` of the shape.
    return distance_to_obstacle((start[0] + end[0]) / 2.0, (start[1] + end[1]) / 2.0, obstacle) <= pad


def body_contact(device: Device, actors: list[Actor]) -> bool:
    if abs(device.speed) <= CONTACT_SPEED_MPS:
        return False
    corners = device.corners()
    for actor in actors:
        if polygon_hits_circle(corners, actor.x, actor.y, actor.radius):
            return True
    return False


def blade_contact(device: Device, actors: list[Actor]) -> bool:
    """An actor centre inside the hazard radius while the tool is spinning."""
    if device.blade <= 1e-9:
        return False
    tool = device.tool()
    if tool is None or tool.hazard_radius_m is None:
        return False
    for actor in actors:
        if hypot(device.x - actor.x, device.y - actor.y) < tool.hazard_radius_m:
            return True
    return False
