from __future__ import annotations

import warnings
from itertools import pairwise
from typing import Any

import kfactory as kf
import pytest

import gdsfactory as gf


def _port(
    c: gf.Component, x: float, y: float, orientation: float, cross_section: str
) -> gf.Port:
    """Returns the free port of a short straight placed at (x, y)."""
    s = c.add_ref(gf.components.straight(length=5, cross_section=cross_section))
    s.rotate(orientation)
    s.move((x - s.ports[1].x, y - s.ports[1].y))
    return s.ports[1]


def _ports(
    c: gf.Component, n: int = 8, cross_section: str = "strip", pitch: float = 20
) -> tuple[list[gf.Port], list[gf.Port]]:
    """Start ports on x=0 facing west, end ports on x=-400 facing east."""
    ports1 = [_port(c, 0, -pitch * i, 180, cross_section) for i in range(n)][::-1]
    ports2 = [_port(c, -400, 200 + pitch * i, 0, cross_section) for i in range(n)]
    return ports1, ports2


def _check_routes(
    c: gf.Component, n: int, separation: float, layer: tuple[int, int] = (1, 0)
) -> None:
    """Each route is one polygon from start to end and routes keep the gap."""
    region = kf.kdb.Region(c.begin_shapes_rec(c.kcl.layer(*layer))).merged()
    assert region.count() == n
    # curved polygons sit on the 1 nm grid
    assert region.space_check(c.kcl.to_dbu(separation - 0.002)).is_empty()


def _route(
    c: gf.Component,
    ports1: list[gf.Port],
    ports2: list[gf.Port],
    cross_section: str = "strip",
    **kwargs: Any,
) -> list[Any]:
    return gf.routing.route_bundle(
        c,
        ports1,
        ports2,
        cross_section=cross_section,
        separation=5,
        radius=10,
        raise_on_error=True,
        **kwargs,
    )


def test_route_bundle_without_fanout_collides_inside_port_span() -> None:
    """The bundle router fails when the bundle starts between the ports."""
    c = gf.Component()
    ports1, ports2 = _ports(c)
    with pytest.raises(RuntimeError, match="collision"):
        _route(c, ports1, ports2, waypoints=[(-100, -70), (-200, -70), (-200, 100)])


@pytest.mark.parametrize("fanout", ["auto", "sbend", "manhattan"])
@pytest.mark.parametrize(
    "waypoints",
    [
        # bundle continues in the port direction, then turns
        [(-100, -70), (-200, -70), (-200, 270)],
        # bundle turns at the first waypoint
        [(-200, -70), (-200, 270)],
        # bundle outside the port span
        [(-100, -200), (-250, -200), (-250, 270)],
        # bundle above the start ports and below the end ports
        [(-100, 50), (-250, 50), (-250, 250)],
    ],
)
def test_route_bundle_fanout_waypoints(
    fanout: str, waypoints: list[tuple[float, float]]
) -> None:
    c = gf.Component()
    ports1, ports2 = _ports(c)
    routes = _route(c, ports1, ports2, waypoints=waypoints, fanout=fanout)
    assert len(routes) == len(ports1)
    _check_routes(c, len(ports1), separation=5)


def test_route_bundle_fanout_auto_fits_before_corner() -> None:
    """With little room before the first corner "auto" picks Manhattan bends."""
    waypoints = [(-100, 50), (-150, 50), (-150, 150)]
    c = gf.Component()
    ports1, ports2 = _ports(c)
    _route(c, ports1, ports2, waypoints=waypoints, fanout="auto")
    _check_routes(c, len(ports1), separation=5)

    c = gf.Component()
    ports1, ports2 = _ports(c)
    with pytest.raises(ValueError, match="past the bundle corner"):
        _route(c, ports1, ports2, waypoints=waypoints, fanout="sbend")


def test_route_bundle_fanout_bundle_on_waypoints() -> None:
    """The bundle is centered on the waypoints at a pitch of width + separation."""
    c = gf.Component()
    ports1, ports2 = _ports(c)
    routes = _route(
        c,
        ports1,
        ports2,
        waypoints=[(-100, -70), (-200, -70), (-200, 270)],
        fanout="sbend",
    )
    # x of the vertical bundle section of each route
    xs = sorted(
        {
            round(c.kcl.to_um(p.x), 3)
            for route in routes
            for p in route.backbone
            if abs(c.kcl.to_um(p.x) + 200) < 25
        }
    )
    assert len(xs) == len(ports1)
    assert sum(xs) / len(xs) == pytest.approx(-200, abs=1e-3)
    assert [b - a for a, b in pairwise(xs)] == pytest.approx(
        [5.5] * (len(xs) - 1), abs=1e-3
    )


def test_route_bundle_fanout_without_waypoints() -> None:
    c = gf.Component()
    ports1, ports2 = _ports(c)
    _route(c, ports1, ports2, fanout="sbend")
    _check_routes(c, len(ports1), separation=5)


@pytest.mark.parametrize(
    "fanout",
    [
        ("sbend", None),
        (None, "manhattan"),
        ["manhattan", {"style": "sbend", "length": 120}],
        {"style": "sbend", "radius": 20},
    ],
)
def test_route_bundle_fanout_settings(fanout: Any) -> None:
    c = gf.Component()
    ports1, ports2 = _ports(c)
    _route(
        c,
        ports1,
        ports2,
        waypoints=[(-100, -200), (-250, -200), (-250, 270)],
        fanout=fanout,
    )
    _check_routes(c, len(ports1), separation=5)


def test_route_bundle_fanout_length() -> None:
    c = gf.Component()
    ports1, ports2 = _ports(c)
    _route(
        c,
        ports1,
        ports2,
        waypoints=[(-200, -70), (-200, 270)],
        fanout=({"style": "sbend", "length": 120}, None),
    )
    _check_routes(c, len(ports1), separation=5)
    # the start ports are at x=0 and face west
    xs = [inst.dbbox().left for inst in c.insts if "bend_s" in inst.cell.name]
    assert min(xs) == pytest.approx(-120, abs=1e-3)


def test_route_bundle_fanout_electrical() -> None:
    c = gf.Component()
    ports1, ports2 = _ports(c, cross_section="metal_routing", pitch=40)
    gf.routing.route_bundle_electrical(
        c,
        ports1,
        ports2,
        cross_section="metal_routing",
        separation=5,
        waypoints=[(-100, -140), (-200, -140), (-200, 340)],
        fanout="manhattan",
        raise_on_error=True,
    )
    _check_routes(c, len(ports1), separation=5, layer=(49, 0))


def test_route_bundle_fanout_errors() -> None:
    c = gf.Component()
    ports1, ports2 = _ports(c)
    waypoints = [(-100, -70), (-200, -70), (-200, 270)]
    with pytest.raises(ValueError, match="past the bundle corner"):
        _route(c, ports1, ports2, waypoints=[(-20, -70), (-20, 270)], fanout="sbend")
    with pytest.raises(ValueError, match="centered at"):
        _route(
            c,
            ports1,
            ports2,
            waypoints=waypoints,
            fanout={"style": "sbend", "center": 0},
        )
    with pytest.raises(ValueError, match="Unknown fanout settings"):
        _route(c, ports1, ports2, waypoints=waypoints, fanout={"pitch": 3})
    with pytest.raises(ValueError, match="pair"):
        _route(c, ports1, ports2, waypoints=waypoints, fanout=["sbend"])


def test_route_bundle_fanout_none_is_unchanged() -> None:
    """fanout=None routes exactly as before."""
    routes = []
    for fanout in ([], [None]):
        c = gf.Component()
        ports1, ports2 = _ports(c)
        kwargs: dict[str, Any] = {"fanout": fanout[0]} if fanout else {}
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            r = _route(
                c,
                ports1,
                ports2,
                waypoints=[(-100, -200), (-250, -200), (-250, 270)],
                **kwargs,
            )
        routes.append([list(route.backbone) for route in r])
    assert routes[0] == routes[1]


YAML = """
instances:
  left:
    component: nxn
    settings: {west: 0, east: 4, north: 0, south: 0, ysize: 80}
  right:
    component: nxn
    settings: {west: 4, east: 0, north: 0, south: 0, ysize: 120}
placements:
  right:
    x: 400
    y: 300
routes:
  bus:
    routing_strategy: route_bundle
    settings:
      cross_section: strip
      separation: 3
      fanout: sbend
      waypoints: [[150, 40], [250, 40], [250, 360]]
    links:
      left,o1: right,o4
      left,o2: right,o3
      left,o3: right,o2
      left,o4: right,o1
"""


def test_route_bundle_fanout_yaml() -> None:
    c = gf.read.from_yaml(YAML)
    assert len(c.routes) == 4
