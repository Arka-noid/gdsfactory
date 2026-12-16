"""The space and notch check.

Generic shapes only: a plate with a slanted end, a triangle running parallel to
that slant, two arms diverging at five degrees.
"""

from __future__ import annotations

import gdsfactory as gf

layer = (1, 0)


def component(shapes: list[list[tuple[float, float]]]) -> gf.Component:
    c = gf.Component()
    for points in shapes:
        c.add_polygon(points, layer=layer)
    return c


def test_a_clean_layer_reports_nothing() -> None:
    """A single polygon has no space violation: its corners are not gaps."""
    c = component([[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]])
    assert c.space_check(layer, min_space=1.0) == []


def test_two_boxes_closer_than_the_space_are_reported() -> None:
    """Two boxes 0.6 um apart are one violation, and it spans the whole face."""
    c = component(
        [
            [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)],
            [(10.6, 0.0), (20.6, 0.0), (20.6, 10.0), (10.6, 10.0)],
        ]
    )
    assert c.space_check(layer, min_space=0.5) == []

    violations = c.space_check(layer, min_space=1.0)
    assert len(violations) == 1
    violation = violations[0]
    assert round(violation.distance, 6) == 0.6
    assert violation.first == [(10.0, 0.0), (10.0, 10.0)]
    assert violation.second == [(10.6, 10.0), (10.6, 0.0)]


def test_a_notch_inside_one_polygon_is_reported() -> None:
    """A slot cut into a plate is a gap between two edges of the same outline."""
    c = component(
        [
            [
                (0.0, 0.0),
                (10.0, 0.0),
                (10.0, 10.0),
                (5.3, 10.0),
                (5.3, 0.6),
                (4.7, 0.6),
                (4.7, 10.0),
                (0.0, 10.0),
            ]
        ]
    )
    violations = c.space_check(layer, min_space=1.0)
    assert len(violations) == 1
    assert round(violations[0].distance, 6) == 0.6
    assert violations[0].first[0][0] == 5.3, "the gap is inside the slot"


def test_shapes_that_touch_are_not_a_gap() -> None:
    """Abutting shapes are one region, so there is no space between them.

    gdsfactory9's check merges its region first for the same reason: two
    rectangles sharing a wall are one rectangle, and a corner that touches
    another corner encloses nothing.
    """
    abutting = component(
        [
            [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)],
            [(10.0, 0.0), (20.0, 0.0), (20.0, 10.0), (10.0, 10.0)],
        ]
    )
    assert abutting.space_check(layer, min_space=1.0) == []

    corner = component(
        [
            [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)],
            [(10.0, 10.0), (20.0, 10.0), (20.0, 20.0), (10.0, 20.0)],
        ]
    )
    assert corner.space_check(layer, min_space=1.0) == []


def test_a_wide_corner_between_two_shapes_is_not_a_gap() -> None:
    """A gap that opens faster than 80 degrees at its corner is a corner.

    This is the rule gdsfactory9's check applies, and the reason a square
    polygon reports nothing: the empty angle at each of its corners is 270
    degrees.
    """
    fan = component(
        [
            [(0.0, -2.0), (20.0, -2.0), (20.0, 0.0), (0.0, 0.0)],
            [(0.0, 0.6), (1.7, 0.75), (1.7, 2.75), (0.0, 2.6)],
        ]
    )
    assert fan.space_check(layer, min_space=1.0) != [], "a narrow wedge is a gap"

    wide = component(
        [
            [(0.0, -2.0), (20.0, -2.0), (20.0, 0.0), (0.0, 0.0)],
            [(0.0, 0.6), (0.26, 3.6), (0.26, 5.6), (0.0, 2.6)],
        ]
    )
    assert wide.space_check(layer, min_space=1.0) == [], "an 85 degree corner is not"


def test_the_check_reads_a_hole_as_a_hole() -> None:
    """A hole's own walls take part: the gap inside the hole is reported.

    The hole is a rectangle with a peninsula of material reaching into it, so
    the empty space between the peninsula's tip and the far wall is 0.6 um wide.
    A check that bridged the hole into the exterior would see a slit instead.
    """
    outer = [(0.0, 0.0), (40.0, 0.0), (40.0, 40.0), (0.0, 40.0)]
    hole = [
        (10.0, 10.0),
        (15.0, 10.0),
        (15.0, 29.4),
        (16.0, 29.4),
        (16.0, 10.0),
        (28.0, 10.0),
        (28.0, 30.0),
        (10.0, 30.0),
    ]
    plate = component([outer])
    cut = component([hole])
    plated_with_hole = gf.boolean(plate, cut, operation="not", layer=layer)

    violations = plated_with_hole.space_check(layer, min_space=1.0)
    assert violations, "the 0.6 um pinch inside the hole is a gap"
    assert all(10.0 <= violation.first[0][0] <= 28.0 for violation in violations)
