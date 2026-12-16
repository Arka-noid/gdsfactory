"""A logical route must also meet at each physical port."""

import gdsfactory as gf
import pytest


@pytest.mark.parametrize("bundle", [False, True])
@pytest.mark.parametrize("dy", [-80, 80])
@pytest.mark.parametrize("radius", [None, 0.0, 17.0])
def test_wire_joints(bundle: bool, dy: int, radius: float | None) -> None:
    c = gf.Component()
    wire = gf.c.straight(length=8, cross_section="metal_routing")
    left, right = c << wire, c << wire
    right.move((160, dy))
    a, b = left.ports[1], right.ports[0]
    if bundle:
        (route,) = gf.routing.route_bundle(
            c, [a], [b], cross_section="metal_routing", radius=radius
        )
    else:
        route = gf.routing.route_single(
            c, a, b, cross_section="metal_routing", radius=radius
        )

    assert route.instances
    last = a
    for inst in route.instances:
        entry, exit_port = inst.ports
        assert last.center == entry.center
        assert (last.angle - entry.angle) % 360 == 180
        last = exit_port
    assert last.center == b.center
    assert (last.angle - b.angle) % 360 == 180


@gf.cell
def oversized_turn(radius: float = 10) -> gf.Component:
    """A fixed corner whose ports are its own tangent, not the radius it is given."""
    return gf.c.bend_circular(radius=radius + 1).copy()


def test_route_plans_with_the_bend_ports_not_the_radius() -> None:
    """A bend is placed by its own port distance; `radius` only picks it.

    A fixed bend cell carries its own geometry and need not agree with the radius
    its profile declares (an imported library cell is not built to a radius). The
    route must plan each corner with the tangent it measures on the bend it
    places, so this routes rather than refusing the mismatch.
    """
    c = gf.Component()
    source = c << gf.c.straight(cross_section="strip")
    target = c << gf.c.straight(cross_section="strip")
    target.move((180, 90))
    route = gf.routing.route_single(
        c,
        source.ports[1],
        target.ports[0],
        bend=oversized_turn,
        cross_section="strip",
        radius=10,
    )

    instances = list(route.instances)
    assert instances
    for previous, following in zip(instances, instances[1:]):
        assert previous.ports[1].center == following.ports[0].center
    assert instances[0].ports[0].center == source.ports[1].center
    assert instances[-1].ports[1].center == target.ports[0].center
    # The router planned each corner with the ports of the bend it built at the
    # requested radius; it does not rebuild the bend at the planned distance.
    bends = [inst for inst in instances if "oversized" in inst.cell.name]
    assert bends
    for bend in bends:
        assert bend.cell.settings["radius"] == 10
        (x0, y0), (x1, y1) = bend.ports[0].center, bend.ports[1].center
        assert (round(abs(x1 - x0)), round(abs(y1 - y0))) == (11, 11)


def test_last_leg_too_short_leaves_no_route_instances() -> None:
    c = gf.Component()
    wire = gf.c.straight(length=8, cross_section="metal_routing")
    left, right = c << wire, c << wire
    right.move((102, 70))
    with pytest.raises(ValueError, match="does not fit"):
        gf.routing.route_single(
            c,
            left.ports[1],
            right.ports[0],
            cross_section="metal_routing",
            waypoints=[(8, 0), (100, 0), (100, 70), (102, 70)],
        )
    assert len(list(c.insts)) == 2
