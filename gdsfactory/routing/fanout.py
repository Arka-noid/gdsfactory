"""Fan a group of ports in or out to a fixed pitch."""

from __future__ import annotations

__all__ = ["fanout", "get_min_sbend_length"]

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

FanoutStyle = Literal["sbend", "manhattan"]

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


def fanout(
    component: Component,
    ports: Port | Ports,
    pitch: float,
    cross_section: CrossSectionSpec,
    style: FanoutStyle = "sbend",
    center: float | None = None,
    length: float | None = None,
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
            for two bends use an s-bend instead.
        center: position of the middle of the returned ports, as the x coordinate
            for ports facing north or south and the y coordinate for ports facing
            east or west. Defaults to the middle of the input ports.
        length: distance in um from the input port that sticks out furthest to the
            returned ports. Defaults to the shortest length that keeps the bend
            radius. Raises an error if it is too short.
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
    if style not in ("sbend", "manhattan"):
        raise ValueError(f"style must be 'sbend' or 'manhattan', got {style!r}")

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

    if style == "sbend":
        sbend_length = _get_sbend_length(
            [lane.lateral for lane in lanes_sorted],
            [lane.target for lane in lanes_sorted],
            radius,
        )
        if length is not None:
            if length < sbend_length - 1e-3:
                raise ValueError(
                    f"fanout needs length >= {sbend_length:.3f} um for "
                    f"radius={radius} um and pitch={pitch} um, got length={length}"
                )
            sbend_length = length
        for lane in lanes:
            port = placer.add_straight(lane.port, start - lane.along)
            lane.port = placer.add_sbend(port, sbend_length, lane.offset)
        return [lane.port for lane in lanes]

    # Manhattan: each route moves sideways at its own position along the
    # direction. Within routes moving the same way, the route that starts on the
    # side the routes move to moves first, so a vertical section never crosses the
    # straight of a route that has not moved yet.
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

    if length is not None:
        if start + length < end - 1e-3:
            raise ValueError(
                f"fanout needs length >= {end - start:.3f} um for "
                f"pitch={pitch} um and radius={radius} um, got length={length}"
            )
        end = start + length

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
