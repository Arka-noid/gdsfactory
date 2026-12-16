"""A polygon's holes, kept as holes through a boolean.

Generic shapes only: a plate with a hole in the middle of it, and a plate with a
hole that opens onto its boundary.
"""

from __future__ import annotations

import gdsfactory as gf

layer = (1, 0)


def plate_with_holes() -> gf.Component:
    c = gf.Component()
    c.add_polygon([(0, 0), (20, 0), (20, 20), (0, 20)], layer=layer)
    return c


def holes(*boxes: tuple[float, float, float, float]) -> gf.Component:
    c = gf.Component()
    for x0, y0, x1, y1 in boxes:
        c.add_polygon([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], layer=layer)
    return c


def area(points: list[tuple[float, float]]) -> float:
    twice = 0.0
    for (x0, y0), (x1, y1) in zip(points, points[1:] + points[:1]):
        twice += x0 * y1 - x1 * y0
    return abs(twice) / 2


def test_a_boolean_keeps_a_hole_a_hole() -> None:
    """`boolean_region` reads the result as a region, not as bridged rings."""
    region = gf.boolean_region(
        plate_with_holes(), holes((5, 5, 15, 15)), operation="not", layer=layer
    )
    assert len(region) == 1
    result_layer, outline, ring_holes = region[0]
    assert result_layer == layer
    assert area(outline) == 400, "the plate's own boundary"
    assert len(ring_holes) == 1
    assert area(ring_holes[0]) == 100, "the hole is a ring, not a slit in the outline"


def test_a_hole_open_to_the_boundary_is_a_notch() -> None:
    """A hole the plate's boundary reaches is part of the outline, not a hole."""
    region = gf.boolean_region(
        plate_with_holes(), holes((0, 5, 10, 15)), operation="not", layer=layer
    )
    _, outline, ring_holes = region[0]
    assert ring_holes == []
    assert area(outline) == 400 - 100


def test_the_drawn_result_is_simple_rings() -> None:
    """`gf.boolean` draws: its polygons are simple rings."""
    c = gf.boolean(
        plate_with_holes(), holes((5, 5, 15, 15)), operation="not", layer=layer
    )
    polygons = c.polygons(layer)
    assert len(polygons) == 1
    assert len(polygons[0]) > 4, "the hole is bridged into the exterior with a slit"


def test_a_region_reads_a_drawn_boundary_back_as_a_hole() -> None:
    """`Component.region` recovers the hole a drawn boundary bridges away."""
    c = gf.boolean(
        plate_with_holes(), holes((5, 5, 15, 15)), operation="not", layer=layer
    )
    region = c.region(layer)
    assert len(region) == 1
    outline, ring_holes = region[0]
    assert area(outline) == 400
    assert len(ring_holes) == 1
    assert area(ring_holes[0]) == 100


def test_the_region_of_a_layer_keeps_every_hole() -> None:
    c = gf.Component()
    for box in [(2, 2, 4, 4), (6, 6, 8, 8), (12, 12, 18, 18)]:
        c.add_polygon(
            [(box[0], box[1]), (box[2], box[1]), (box[2], box[3]), (box[0], box[3])],
            layer=layer,
        )
    plate = gf.boolean(plate_with_holes(), c, operation="not", layer=layer)
    region = plate.region(layer)
    assert len(region) == 1
    assert len(region[0][1]) == 3
    assert plate.area(layer) == 400 - 4 - 4 - 36


def test_a_region_is_reported_per_layer() -> None:
    """Without a result layer, a region is reported on each operand's layer."""
    other_layer = (2, 0)
    a = plate_with_holes()
    b = gf.Component()
    b.add_polygon([(5, 5), (15, 5), (15, 15), (5, 15)], layer=other_layer)
    region = gf.boolean_region(a, b, operation="not")
    assert [entry[0] for entry in region] == [layer]

    region = gf.boolean_region(a, b, operation="or")
    assert sorted(entry[0] for entry in region) == [layer, other_layer]
