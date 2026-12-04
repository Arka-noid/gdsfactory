"""Fan a group of ports in or out to a fixed pitch."""

from __future__ import annotations

__all__ = ["add_bundle_fanouts", "fanout", "get_min_sbend_length"]

from collections.abc import Sequence
from dataclasses import dataclass
from functools import cache
from typing import Any, Literal

import kfactory as kf
import numpy as np

import gdsfactory as gf
from gdsfactory.component import Component
from gdsfactory.component_functions.bends.bend_s import bezier_curve
from gdsfactory.functions import curvature
from gdsfactory.routing.auto_taper import add_auto_tapers
from gdsfactory.routing.utils import get_default_bend
from gdsfactory.typings import (
    ComponentSpec,
    CrossSectionSpec,
    LayerTransitions,
    Port,
    Ports,
)

type FanoutStyle = Literal["auto", "sbend", "manhattan"]
type FanoutSpec = FanoutStyle | dict[str, Any]
type BundleFanout = FanoutSpec | Sequence[FanoutSpec | None]

# The bundle front starts at least this far in front of the fanout, and at least
# one route width. The bundle router misplaces routes whose front sits on top of
# the ports, and collides square corners closer than a route width.
_FRONT_OFFSET = 1.0  # um
_FANOUT_SETTINGS = {"style", "length", "max_length", "radius", "center"}

_SBEND_LENGTH_MARGIN = 1.02

_DIRECTIONS = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}


@cache
def _sbend_min_radius_unit(length: float) -> float:
    """Minimum bend radius of a ``bend_s`` with offset 1 and the given length."""
    control_points = ((0, 0), (length / 2, 0), (length / 2, 1), (length, 1))
    t = np.linspace(0, 1, 401)
    points = bezier_curve(t, control_points)
    return float(1 / np.max(np.abs(curvature(points, t))))


def get_min_sbend_length(offset: float, radius: float) -> float:
    """Returns the shortest ``bend_s`` length for an offset with a minimum bend radius.

    The bend radius of the Bezier s-bend used by ``bend_s`` scales with its size,
    so the search runs on an s-bend with offset 1 and is scaled back.

    Args:
        offset: lateral offset of the s-bend in um.
        radius: minimum bend radius in um.
    """
    offset = abs(offset)
    if offset == 0:
        return 0.0
    if radius <= 0:
        return offset
    target = radius / offset
    lo, hi = 1e-3, 1.0
    while _sbend_min_radius_unit(hi) < target:
        hi *= 2
    for _ in range(50):
        mid = (lo + hi) / 2
        if _sbend_min_radius_unit(mid) < target:
            lo = mid
        else:
            hi = mid
    return float(np.ceil(hi * offset * 1e3) / 1e3)


def _sbend_centerlines(
    length: float, laterals: np.ndarray, offsets: np.ndarray, npoints: int = 201
) -> tuple[np.ndarray, np.ndarray]:
    """Returns sampled centerlines of ``bend_s`` cells that share a start line.

    For control points (0, 0), (L/2, 0), (L/2, d), (L, d) the along coordinate
    does not depend on the offset d, and the lateral one is d * (3t^2 - 2t^3).
    """
    t = np.linspace(0, 1, npoints)
    along = length * (1.5 * t * (1 - t) + t**3)
    lateral = laterals[:, None] + offsets[:, None] * (3 * t**2 - 2 * t**3)
    return along, lateral


def _sbend_min_spacing(
    length: float, laterals: np.ndarray, offsets: np.ndarray
) -> float:
    """Returns the smallest centerline distance between neighboring s-bends."""
    along, lateral = _sbend_centerlines(length, laterals, offsets)
    spacing = np.inf
    for i in range(len(laterals) - 1):
        dx = along[:, None] - along[None, :]
        dy = lateral[i][:, None] - lateral[i + 1][None, :]
        spacing = min(spacing, float(np.sqrt(dx**2 + dy**2).min()))
    return spacing


def _get_sbend_length(
    laterals: Sequence[float], targets: Sequence[float], radius: float
) -> float:
    """Returns the shortest common s-bend length for a fanout.

    The length keeps the minimum bend radius and keeps neighboring routes at
    least as far apart as they are at the narrower end of the fanout. Steep
    s-bends bring neighbors closer than their lateral distance.
    """
    laterals_ = np.array(laterals, dtype=float)
    offsets = np.array(targets, dtype=float) - laterals_
    length = get_min_sbend_length(float(np.abs(offsets).max()), radius)
    if len(laterals_) < 2 or not np.abs(offsets).max():
        return length
    required = (
        min(float(np.diff(laterals_).min()), float(np.diff(np.array(targets)).min()))
        - 1e-3
    )
    length = max(length, 1e-3)
    if _sbend_min_spacing(length, laterals_, offsets) >= required:
        return length
    lo, hi = length, length * 1.5
    while _sbend_min_spacing(hi, laterals_, offsets) < required:
        lo, hi = hi, hi * 1.5
    for _ in range(30):
        mid = (lo + hi) / 2
        if _sbend_min_spacing(mid, laterals_, offsets) < required:
            lo = mid
        else:
            hi = mid
    # The polygons of the s-bends sit on the database grid and cut the curve
    # slightly. A slightly longer s-bend keeps the spacing on the layout too.
    return float(np.ceil(hi * _SBEND_LENGTH_MARGIN * 1e3) / 1e3)


@dataclass
class _Lane:
    """One route of the fanout, in the frame of the port direction."""

    index: int
    port: Port
    along: float  # position along the port direction
    lateral: float  # position along the left normal of the port direction
    target: float  # lateral position of the output lane

    @property
    def offset(self) -> float:
        return self.target - self.lateral


def _get_lane_frame(ports: Sequence[Port]) -> tuple[int, np.ndarray, np.ndarray]:
    orientations = {round(p.orientation) % 360 for p in ports}
    if len(orientations) != 1:
        raise ValueError(
            f"All ports of a fanout must face the same direction, got {sorted(orientations)}"
        )
    orientation = orientations.pop()
    if orientation not in _DIRECTIONS:
        raise ValueError(
            f"Fanout supports Manhattan port orientations only, got {orientation}"
        )
    direction = np.array(_DIRECTIONS[orientation], dtype=float)
    normal = np.array([-direction[1], direction[0]])
    return orientation, direction, normal


def _two_ports(component: Component) -> tuple[str, str]:
    names = [p.name for p in component.ports]
    if len(names) < 2:
        raise ValueError(f"{component.name!r} needs at least two ports")
    return str(names[0]), str(names[1])


def _bend_geometry(bend: Component) -> tuple[str, str, float, float]:
    """Returns the input and output port names of a left-turning bend and its size.

    The size is (along, lateral): how far the bend moves along the input
    direction and sideways.
    """
    p0, p1 = (bend.ports[name] for name in _two_ports(bend))
    turn = (p1.orientation - p0.orientation) % 360
    # A bend turns left when, traversed from its input, the output orientation is
    # the input travel direction + 90. The input travel direction is the input
    # port orientation + 180, so a left turn has output = input - 90 (= +270).
    if turn == 270:
        port_in, port_out = p0, p1
    elif turn == 90:
        port_in, port_out = p1, p0
    else:
        raise ValueError(f"{bend.name!r} is not a 90 deg bend")
    travel = np.array(_DIRECTIONS[round(port_in.orientation + 180) % 360], dtype=float)
    normal = np.array([-travel[1], travel[0]])
    v = np.array(port_out.center) - np.array(port_in.center)
    return (
        str(port_in.name),
        str(port_out.name),
        float(abs(v @ travel)),
        float(abs(v @ normal)),
    )


class _Placer:
    """Places a chain of cells starting from a port."""

    def __init__(
        self,
        component: Component,
        cross_section: CrossSectionSpec,
        straight: ComponentSpec,
        bend: Component,
        sbend: ComponentSpec,
    ) -> None:
        self.c = component
        self.xs = cross_section
        self.straight = straight
        self.sbend = sbend
        self.bend = bend
        self.bend_in, self.bend_out, self.bend_along, self.bend_lateral = (
            _bend_geometry(bend)
        )

    def _connect(
        self, cell: Component, port_in: str, port_out: str, port: Port
    ) -> Port:
        ref = self.c.add_ref(cell)
        ref.connect(port_in, port)
        return gf.Port(base=ref.ports[port_out].base)

    def add_straight(self, port: Port, length: float) -> Port:
        if length < 1e-3:
            return port
        cell = gf.get_component(self.straight, length=length, cross_section=self.xs)
        return self._connect(cell, *_two_ports(cell), port)

    def add_sbend(self, port: Port, length: float, offset: float) -> Port:
        if abs(offset) < 1e-3:
            return self.add_straight(port, length)
        settings: dict[str, Any] = {}
        if self.sbend == "bend_s":
            # Enough points that the polygon follows the curve to a few nm, so
            # neighboring s-bends keep their spacing.
            settings["npoints"] = max(99, int(np.hypot(length, offset) / 0.5))
        cell = gf.get_component(
            self.sbend, size=(length, offset), cross_section=self.xs, **settings
        )
        return self._connect(cell, *_two_ports(cell), port)

    def add_bend(self, port: Port, left: bool) -> Port:
        if left:
            return self._connect(self.bend, self.bend_in, self.bend_out, port)
        return self._connect(self.bend, self.bend_out, self.bend_in, port)


def _plan_manhattan(
    lanes: Sequence[_Lane],
    start: float,
    pitch: float,
    radius: float,
    placer: _Placer,
) -> tuple[dict[int, tuple[str, float]], float, float]:
    """Plans a Manhattan fanout.

    Each route moves sideways at its own position along the port direction.
    Within the routes that move the same way, the route that starts on the side
    they move to moves first, so a sideways section never crosses the straight of
    a route that has not moved yet. Routes with an offset too small for two bends
    use a short s-bend.

    Returns:
        For each lane index, the kind of jog and where it starts, the length of
        the short s-bends, and where the fanout ends along the port direction.
    """
    jog = placer.bend_lateral * 2
    small_offsets = [abs(lane.offset) for lane in lanes if 0 < abs(lane.offset) < jog]
    small_sbend_length = (
        get_min_sbend_length(max(small_offsets), radius) if small_offsets else 0.0
    )

    plans: dict[int, tuple[str, float]] = {}
    end = start
    for sign in (-1, 1):
        group = [lane for lane in lanes if lane.offset * sign > 1e-3]
        group.sort(key=lambda lane: lane.lateral * sign, reverse=True)
        cursor = start
        for lane in group:
            if abs(lane.offset) < jog:
                plans[lane.index] = ("sbend", cursor)
                end = max(end, cursor + small_sbend_length)
                cursor += small_sbend_length + pitch
            else:
                plans[lane.index] = ("manhattan", cursor)
                end = max(end, cursor + 2 * placer.bend_along)
                cursor += pitch
    return plans, small_sbend_length, end


def fanout(
    component: Component,
    ports: Port | Ports,
    pitch: float,
    cross_section: CrossSectionSpec,
    style: FanoutStyle = "sbend",
    center: float | None = None,
    length: float | None = None,
    max_length: float | None = None,
    radius: float | None = None,
    bend: ComponentSpec | None = None,
    sbend: ComponentSpec = "bend_s",
    straight: ComponentSpec = "straight",
    auto_taper: bool = True,
    layer_transitions: LayerTransitions | None = None,
) -> list[Port]:
    """Routes a group of ports to a row of ports at a fixed pitch.

    The ports must all face the same direction. They can sit at different
    positions along that direction (staggered ports). Each route keeps its order
    across the direction, so routes never cross. The returned ports sit on one
    line perpendicular to the port direction, at ``pitch`` from each other, and
    face the same direction as the input ports. Use it to pack ports into a bundle
    before ``route_bundle`` or to spread a bundle to a fiber array or pad pitch.

    Args:
        component: component to add the routes to.
        ports: ports to fan in or out. They must all face the same direction.
        pitch: center-to-center distance between the returned ports in um.
        cross_section: cross-section of the routes.
        style: "sbend" moves every route sideways with one s-bend. All s-bends
            have the same length and start on the same line. "manhattan" moves
            routes sideways with two 90 deg bends. Routes with an offset too small
            for two bends use an s-bend instead. "auto" uses the style that gives
            the shorter fanout, s-bends on a tie. With ``length`` it only picks a
            style that fits.
        center: position of the middle of the returned ports, as the x coordinate
            for ports facing north or south and the y coordinate for ports facing
            east or west. Defaults to the middle of the input ports.
        length: distance in um from the input port that sticks out furthest to the
            returned ports. Defaults to the shortest length that keeps the bend
            radius. Raises an error if it is too short.
        max_length: longest allowed fanout in um, measured like ``length``.
            "auto" only picks a style that fits. Other styles raise an error if
            they need more.
        radius: minimum bend radius in um. Defaults to the cross-section radius.
        bend: 90 deg bend for the "manhattan" style. Defaults to ``bend_euler``
            for optical ports and ``wire_corner`` for electrical ports.
        sbend: s-bend cell. Must accept ``size=(length, offset)``.
        straight: straight cell. Must accept ``length``.
        auto_taper: if True, tapers the ports to the cross-section first.
        layer_transitions: layer transitions to use for auto-tapering.

    Returns:
        One port per input port, in the same order as ``ports``.

    Example:
        ```python
        import gdsfactory as gf

        c = gf.Component()
        ports = []
        for i in range(6):
            s = c << gf.components.straight(length=10 + 15 * (i % 2))
            s.movey(30 * i)
            ports.append(s.ports["o2"])

        new_ports = gf.routing.fanout(c, ports, pitch=5, cross_section="strip")
        c.plot()
        ```
    """
    if isinstance(ports, kf.DPort):
        ports = [ports]
    ports = [gf.Port(base=p.base) for p in ports]
    if not ports:
        return []
    if pitch <= 0:
        raise ValueError(f"pitch must be positive, got {pitch}")
    if style not in ("auto", "sbend", "manhattan"):
        raise ValueError(f"style must be 'auto', 'sbend' or 'manhattan', got {style!r}")

    xs = gf.get_cross_section(cross_section)
    if pitch <= xs.width:
        raise ValueError(
            f"pitch={pitch} um must be larger than the route width {xs.width} um"
        )
    radius = xs.radius if radius is None else radius
    radius = radius or 0.0

    if auto_taper:
        ports = add_auto_tapers(
            component, ports, cross_section=xs, layer_transitions=layer_transitions
        )

    _, direction, normal = _get_lane_frame(ports)

    lanes = [
        _Lane(
            index=i,
            port=p,
            along=float(np.array(p.center) @ direction),
            lateral=float(np.array(p.center) @ normal),
            target=0.0,
        )
        for i, p in enumerate(ports)
    ]
    lanes_sorted = sorted(lanes, key=lambda lane: lane.lateral)
    laterals = [lane.lateral for lane in lanes_sorted]
    if center is None:
        lateral_center = (laterals[0] + laterals[-1]) / 2
    else:
        # center is given as an absolute x or y; normal is +-x or +-y
        lateral_center = center * float(normal.sum())
    n = len(lanes_sorted)
    for k, lane in enumerate(lanes_sorted):
        lane.target = lateral_center + (k - (n - 1) / 2) * pitch

    start = max(lane.along for lane in lanes)

    port_type = ports[0].port_type
    if bend is None:
        bend = get_default_bend(port_type, xs)
    if isinstance(bend, Component):
        bend_cell = bend
    elif port_type == "electrical":
        bend_cell = gf.get_component(bend, cross_section=xs)
    else:
        bend_cell = gf.get_component(bend, cross_section=xs, radius=radius)
    placer = _Placer(component, xs, straight, bend_cell, sbend)

    sbend_length = _get_sbend_length(
        [lane.lateral for lane in lanes_sorted],
        [lane.target for lane in lanes_sorted],
        radius,
    )
    plans, small_sbend_length, manhattan_end = _plan_manhattan(
        lanes, start, pitch, radius, placer
    )
    manhattan_length = manhattan_end - start

    limit = min(
        (value for value in (length, max_length) if value is not None),
        default=None,
    )
    if style == "auto":
        candidates = [("sbend", sbend_length), ("manhattan", manhattan_length)]
        if limit is not None:
            candidates = [
                (name, needed) for name, needed in candidates if needed <= limit + 1e-3
            ] or candidates
        # the shorter one wins; s-bends on a tie
        style = min(candidates, key=lambda candidate: candidate[1])[0]  # type: ignore[assignment]

    needed = sbend_length if style == "sbend" else manhattan_length
    if limit is not None and limit < needed - 1e-3:
        name = "length" if limit == length else "max_length"
        raise ValueError(
            f"fanout needs length >= {needed:.3f} um for style={style!r}, "
            f"radius={radius} um and pitch={pitch} um, got {name}={limit:.3f}"
        )

    if style == "sbend":
        if length is not None:
            sbend_length = length
        for lane in lanes:
            port = placer.add_straight(lane.port, start - lane.along)
            lane.port = placer.add_sbend(port, sbend_length, lane.offset)
        return [lane.port for lane in lanes]

    end = start + length if length is not None else manhattan_end
    for lane in lanes:
        kind, position = plans.get(lane.index, ("straight", start))
        port = placer.add_straight(lane.port, position - lane.along)
        if kind == "sbend":
            port = placer.add_sbend(port, small_sbend_length, lane.offset)
            port = placer.add_straight(port, end - position - small_sbend_length)
        elif kind == "manhattan":
            left = lane.offset > 0
            port = placer.add_bend(port, left=left)
            port = placer.add_straight(port, abs(lane.offset) - 2 * placer.bend_lateral)
            port = placer.add_bend(port, left=not left)
            port = placer.add_straight(port, end - position - 2 * placer.bend_along)
        else:
            port = placer.add_straight(port, end - position)
        lane.port = port
    return [lane.port for lane in lanes]


def _get_fanout_settings(spec: FanoutSpec | None) -> dict[str, Any] | None:
    if spec is None:
        return None
    if isinstance(spec, str):
        return {"style": spec}
    if isinstance(spec, dict):
        unknown = set(spec) - _FANOUT_SETTINGS
        if unknown:
            raise ValueError(
                f"Unknown fanout settings {sorted(unknown)}. "
                f"Valid settings are {sorted(_FANOUT_SETTINGS)}"
            )
        return {"style": "auto", **spec}
    raise TypeError(f"fanout must be a style name or a dict, got {spec!r}")


def _split_bundle_fanout(
    fanout_spec: BundleFanout,
) -> tuple[dict[str, Any] | None, dict[str, Any] | None]:
    if isinstance(fanout_spec, str | dict):
        settings = _get_fanout_settings(fanout_spec)
        return settings, settings
    specs = list(fanout_spec)
    if len(specs) != 2:
        raise ValueError(
            "fanout must be one setting for both ends or a pair (start, end), "
            f"got {fanout_spec!r}"
        )
    return _get_fanout_settings(specs[0]), _get_fanout_settings(specs[1])


def _fanout_bundle_end(
    component: Component,
    ports: Sequence[Port],
    waypoints: list[kf.kdb.DPoint] | None,
    pitch: float,
    cross_section: CrossSectionSpec,
    settings: dict[str, Any],
    radius: float | None,
    bend: ComponentSpec | None,
    name: str,
) -> tuple[list[Port], list[kf.kdb.DPoint] | None]:
    """Fans one end of a bundle to the bundle pitch.

    ``waypoints`` start at this end of the bundle. The fanout is centered on the
    first waypoint, and the first waypoint is moved or a point is added so the
    bundle starts exactly at the new ports.
    """
    _, direction, normal = _get_lane_frame(ports)
    first = waypoints[0] if waypoints else None
    which = "first" if name == "start" else "last"
    front_offset = max(_FRONT_OFFSET, gf.get_cross_section(cross_section).width)
    settings = dict(settings)
    if "center" not in settings and first is not None:
        settings["center"] = first.y if direction[1] == 0 else first.x
    settings.setdefault("radius", radius)
    corner: kf.kdb.DPoint | None = None
    if (
        waypoints is not None
        and first is not None
        and settings["style"] == "auto"
        and "max_length" not in settings
    ):
        # let "auto" pick a style that ends before the first bundle corner
        ports_along = max(float(np.array(p.center) @ direction) for p in ports)
        segment = np.array([waypoints[1].x - first.x, waypoints[1].y - first.y])
        straight_on = abs(float(segment @ normal)) < 1e-3 and segment @ direction > 0
        corner = waypoints[1] if straight_on else first
        settings["max_length"] = (
            float(np.array([corner.x, corner.y]) @ direction)
            - front_offset
            - ports_along
        )

    try:
        new_ports = fanout(
            component,
            ports,
            pitch=pitch,
            cross_section=cross_section,
            bend=bend,
            auto_taper=False,
            **settings,
        )
    except ValueError as e:
        if corner is None or "max_length" not in str(e):
            raise
        raise ValueError(
            f"The {name} fanout does not fit before the bundle corner at "
            f"{corner}: {e}. Move that waypoint further from the ports."
        ) from e
    if waypoints is None or first is None:
        return new_ports, waypoints

    row = float(np.array(new_ports[0].center) @ direction)
    lateral = float(np.mean([np.array(p.center) @ normal for p in new_ports]))
    front = row + front_offset
    start = direction * front + normal * lateral
    start_point = kf.kdb.DPoint(float(start[0]), float(start[1]))

    first_lateral = float(np.array([first.x, first.y]) @ normal)
    second = waypoints[1]
    segment = np.array([second.x - first.x, second.y - first.y])
    continues_straight = abs(float(segment @ normal)) < 1e-3 and segment @ direction > 0

    if abs(first_lateral - lateral) > 1e-3:
        raise ValueError(
            f"The {name} fanout is centered at {lateral:.3f} um but the {which} "
            f"waypoint is at {first_lateral:.3f} um. Remove 'center' from the "
            "fanout settings or move the waypoint."
        )

    # the first bundle corner: the second waypoint if the bundle continues in
    # the port direction, else the first one
    corner = second if continues_straight else first
    corner_along = float(np.array([corner.x, corner.y]) @ direction)
    if corner_along < front - 1e-3:
        raise ValueError(
            f"The {name} fanout ends at {row:.3f} um along the port direction "
            f"{tuple(int(v) for v in direction)}, past the bundle corner at "
            f"{corner}. Move that waypoint at least {front - corner_along:.3f} um "
            "further from the ports, or set a shorter fanout length or "
            "style='manhattan'."
        )
    if continues_straight or abs(corner_along - front) < 1e-3:
        return new_ports, [start_point, *waypoints[1:]]
    return new_ports, [start_point, *waypoints]


def add_bundle_fanouts(
    component: Component,
    ports1: Sequence[Port],
    ports2: Sequence[Port],
    fanout_spec: BundleFanout,
    pitch: float,
    cross_section: CrossSectionSpec,
    waypoints: Sequence[kf.kdb.DPoint] | None = None,
    radius: float | None = None,
    bend: ComponentSpec | None = None,
) -> tuple[list[Port], list[Port], list[kf.kdb.DPoint] | None]:
    """Fans both ends of a bundle to the bundle pitch, centered on the waypoints.

    Used by ``route_bundle(fanout=...)``. The waypoints are the bundle centerline.
    Each end is fanned to a row of ports at ``pitch`` centered on the first or
    last waypoint, and the waypoints are adjusted so the bundle starts and ends
    exactly at the new ports.

    Args:
        component: component to add the fanouts to.
        ports1: start ports of the bundle.
        ports2: end ports of the bundle.
        fanout_spec: "auto", "sbend", "manhattan" or a dict with the settings
            style, length, max_length, radius and center, for both ends. A pair
            (start, end) sets each end, and None skips that end.
        pitch: center-to-center pitch of the bundle in um.
        cross_section: cross-section of the routes.
        waypoints: bundle centerline, at least two Manhattan points.
        radius: default bend radius in um.
        bend: 90 deg bend for Manhattan fanouts.

    Returns:
        The new start ports, the new end ports and the adjusted waypoints.
    """
    start_settings, end_settings = _split_bundle_fanout(fanout_spec)
    wps = list(waypoints) if waypoints is not None else None
    if wps is not None and len(wps) < 2:
        raise ValueError("A bundle fanout needs at least two waypoints.")

    new_ports1 = list(ports1)
    new_ports2 = list(ports2)
    if start_settings is not None:
        new_ports1, wps = _fanout_bundle_end(
            component,
            ports1,
            wps,
            pitch,
            cross_section,
            start_settings,
            radius,
            bend,
            "start",
        )
    if end_settings is not None:
        reversed_wps = wps[::-1] if wps is not None else None
        new_ports2, reversed_wps = _fanout_bundle_end(
            component,
            ports2,
            reversed_wps,
            pitch,
            cross_section,
            end_settings,
            radius,
            bend,
            "end",
        )
        wps = reversed_wps[::-1] if reversed_wps is not None else None
    return new_ports1, new_ports2, wps


if __name__ == "__main__":
    gf.gpdk.PDK.activate()
    c = gf.Component()
    ports = []
    for i in range(8):
        s = c << gf.components.straight(length=10 + 15 * (i % 2))
        s.movey(30 * i)
        ports.append(s.ports["o2"])
    fanout(c, ports, pitch=5, cross_section="strip", style="manhattan")
    c.show()
