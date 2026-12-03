from __future__ import annotations

import kfactory as kf
import numpy as np
import pytest

import gdsfactory as gf
from gdsfactory.routing.fanout import fanout, get_min_sbend_length

DIRECTIONS = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}


def _ports(
    c: gf.Component,
    n: int = 8,
    port_pitch: float = 30,
    stagger: float = 15,
    orientation: int = 0,
    cross_section: str = "strip",
    width: float | None = None,
) -> list[gf.Port]:
    """Returns the free ports of n straights facing ``orientation``.

    Every other straight is ``stagger`` um longer, so the ports are not on one line.
    """
    ports = []
    for i in range(n):
        s = c << gf.components.straight(
            length=10 + stagger * (i % 2), cross_section=cross_section, width=width
        )
        s.movey(port_pitch * i)
        s.rotate(orientation, center=(0, 0))
        ports.append(s.ports[1])
    return ports


def _region(c: gf.Component, layer: tuple[int, int]) -> kf.kdb.Region:
    return kf.kdb.Region(c.begin_shapes_rec(c.kcl.layer(*layer))).merged()


def _check_fanout(
    c: gf.Component,
    ports: list[gf.Port],
    new_ports: list[gf.Port],
    pitch: float,
    width: float,
    layer: tuple[int, int] = (1, 0),
    center: float | None = None,
) -> None:
    orientation = round(ports[0].orientation) % 360
    direction = np.array(DIRECTIONS[orientation])
    normal = np.array([-direction[1], direction[0]])

    assert len(new_ports) == len(ports)
    for p in new_ports:
        assert round(p.orientation) % 360 == orientation
        assert p.width == pytest.approx(width)

    # one line perpendicular to the port direction, in front of every input port
    along = [np.array(p.center) @ direction for p in new_ports]
    assert max(along) - min(along) == pytest.approx(0, abs=1e-3)
    assert min(along) >= max(np.array(p.center) @ direction for p in ports) - 1e-3

    # same order as the input ports, at the pitch
    lateral_in = [np.array(p.center) @ normal for p in ports]
    lateral_out = [np.array(p.center) @ normal for p in new_ports]
    order = np.argsort(lateral_in)
    assert np.diff(np.array(lateral_out)[order]) == pytest.approx(
        [pitch] * (len(ports) - 1), abs=1e-3
    )
    if center is None:
        expected_center = (min(lateral_in) + max(lateral_in)) / 2
    else:
        expected_center = center * normal.sum()
    assert np.mean(lateral_out) == pytest.approx(expected_center, abs=1e-3)

    # every route is one polygon from its input straight to its output port, the
    # routes never touch, and neighbors keep the spacing of the fanout ends
    region = _region(c, layer)
    assert region.count() == len(ports)
    min_space = min(pitch, *np.diff(sorted(lateral_in))) - width
    # curved polygons sit on the 1 nm grid
    assert region.space_check(c.kcl.to_dbu(min_space - 0.002)).is_empty()


@pytest.mark.parametrize("style", ["sbend", "manhattan"])
@pytest.mark.parametrize("orientation", [0, 90, 180, 270])
@pytest.mark.parametrize("stagger", [0, 15])
def test_fanout_orientations(style: str, orientation: int, stagger: float) -> None:
    c = gf.Component()
    ports = _ports(c, orientation=orientation, stagger=stagger)
    new_ports = fanout(c, ports, pitch=5, cross_section="strip", style=style)  # type: ignore[arg-type]
    _check_fanout(c, ports, new_ports, pitch=5, width=0.5)


@pytest.mark.parametrize("style", ["sbend", "manhattan"])
@pytest.mark.parametrize("center", [-100, 0, 105, 300])
def test_fanout_center(style: str, center: float) -> None:
    """The bundle can sit inside, at the edge of, or outside the port span."""
    c = gf.Component()
    ports = _ports(c)
    new_ports = fanout(
        c,
        ports,
        pitch=5,
        cross_section="strip",
        style=style,  # type: ignore[arg-type]
        center=center,
    )
    _check_fanout(c, ports, new_ports, pitch=5, width=0.5, center=center)


@pytest.mark.parametrize("style", ["sbend", "manhattan"])
@pytest.mark.parametrize(
    ("pitch", "port_pitch", "n"),
    [(2, 10, 8), (1, 3, 16), (3, 50, 32), (0.8, 127, 4), (20, 5, 6)],
)
def test_fanout_pitches(style: str, pitch: float, port_pitch: float, n: int) -> None:
    """Fan in to a smaller pitch and fan out to a larger one."""
    c = gf.Component()
    ports = _ports(c, n=n, port_pitch=port_pitch)
    new_ports = fanout(c, ports, pitch=pitch, cross_section="strip", style=style)  # type: ignore[arg-type]
    _check_fanout(c, ports, new_ports, pitch=pitch, width=0.5)


def test_fanout_keeps_input_order() -> None:
    c = gf.Component()
    ports = _ports(c)[::-1]
    new_ports = fanout(c, ports, pitch=5, cross_section="strip")
    ys = [p.y for p in new_ports]
    assert ys == sorted(ys, reverse=True)


@pytest.mark.parametrize("style", ["sbend", "manhattan"])
def test_fanout_length(style: str) -> None:
    c = gf.Component()
    ports = _ports(c)
    new_ports = fanout(
        c,
        ports,
        pitch=5,
        cross_section="strip",
        style=style,  # type: ignore[arg-type]
        length=300,
    )
    _check_fanout(c, ports, new_ports, pitch=5, width=0.5)
    start = max(p.x for p in ports)
    assert new_ports[0].x == pytest.approx(start + 300, abs=1e-3)


@pytest.mark.parametrize("style", ["sbend", "manhattan"])
def test_fanout_length_too_short(style: str) -> None:
    c = gf.Component()
    ports = _ports(c)
    with pytest.raises(ValueError, match="fanout needs length"):
        fanout(
            c,
            ports,
            pitch=5,
            cross_section="strip",
            style=style,  # type: ignore[arg-type]
            length=5,
        )


def test_fanout_sbend_keeps_radius() -> None:
    c = gf.Component()
    ports = _ports(c, stagger=0)
    fanout(c, ports, pitch=5, cross_section="strip", radius=10)
    for inst in c.insts:
        if "min_bend_radius" in inst.cell.info:
            assert inst.cell.info["min_bend_radius"] >= 10 - 1e-3


@pytest.mark.parametrize("style", ["sbend", "manhattan"])
def test_fanout_metal(style: str) -> None:
    c = gf.Component()
    ports = _ports(c, cross_section="metal_routing")
    new_ports = fanout(
        c,
        ports,
        pitch=15,
        cross_section="metal_routing",
        style=style,  # type: ignore[arg-type]
    )
    _check_fanout(c, ports, new_ports, pitch=15, width=10, layer=(49, 0))
    assert all(p.port_type == "electrical" for p in new_ports)


def test_fanout_auto_taper() -> None:
    c = gf.Component()
    ports = _ports(c, width=1.0)
    new_ports = fanout(c, ports, pitch=5, cross_section="strip")
    assert all(p.width == pytest.approx(0.5) for p in new_ports)


def test_fanout_aligned_ports_are_straight() -> None:
    c = gf.Component()
    ports = _ports(c, port_pitch=5, stagger=0)
    new_ports = fanout(c, ports, pitch=5, cross_section="strip")
    assert [p.center for p in new_ports] == [p.center for p in ports]
    assert len(c.insts) == len(ports)


def test_fanout_single_port() -> None:
    c = gf.Component()
    ports = _ports(c, n=1)
    new_ports = fanout(c, ports[0], pitch=5, cross_section="strip", center=40)
    assert new_ports[0].y == pytest.approx(40)


def test_fanout_errors() -> None:
    c = gf.Component()
    ports = _ports(c, n=2)
    s = c << gf.components.straight()
    s.rotate(90)
    with pytest.raises(ValueError, match="same direction"):
        fanout(c, [*ports, s.ports["o2"]], pitch=5, cross_section="strip")
    with pytest.raises(ValueError, match="larger than the route width"):
        fanout(c, ports, pitch=0.5, cross_section="strip")
    with pytest.raises(ValueError, match="style"):
        fanout(c, ports, pitch=5, cross_section="strip", style="spline")  # type: ignore[arg-type]


@pytest.mark.parametrize("offset", [1, 10, 100])
def test_get_min_sbend_length(offset: float) -> None:
    length = get_min_sbend_length(offset, radius=10)
    bend = gf.components.bend_s(size=(length, offset), cross_section="strip")
    assert bend.info["min_bend_radius"] >= 10 - 1e-3
    shorter = gf.components.bend_s(
        size=(length * 0.95, offset),
        cross_section="strip",
        allow_min_radius_violation=True,
    )
    assert shorter.info["min_bend_radius"] < 10
