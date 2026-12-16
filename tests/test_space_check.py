"""The space and notch check, and the repair it drives.

Generic shapes only: a plate with a slanted end, a triangle running parallel to
that slant, two arms diverging at five degrees.
"""

from __future__ import annotations

import math

import gdsfactory as gf

layer = (1, 0)


def plate_and_triangle() -> list[list[tuple[float, float]]]:
    """A plate whose right end is a slant, and a triangle 0.6 um outside it.

    The triangle's hypotenuse runs parallel to the slant and its two sharp
    corners point at the plate's two corners across the gap.
    """
    plate = [(0.0, 0.0), (4.0, 0.0), (10.0, 12.0), (0.0, 12.0)]
    dx, dy = 6.0, 12.0
    norm = math.hypot(dx, dy)
    normal = (dy / norm, -dx / norm)
    gap = 0.6
    a = (4.0 + normal[0] * gap, 0.0 + normal[1] * gap)
    b = (10.0 + normal[0] * gap, 12.0 + normal[1] * gap)
    tip = ((a[0] + b[0]) / 2.0 + 8.0, (a[1] + b[1]) / 2.0)
    return [plate, [a, b, tip]]


def diverging_arms() -> list[list[tuple[float, float]]]:
    """Two arms leaving a shared origin five degrees apart, 0.6 um at the root."""
    length = 30.0
    angle = math.radians(5.0)

    def rotate(point: tuple[float, float]) -> tuple[float, float]:
        return (
            point[0] * math.cos(angle) - point[1] * math.sin(angle),
            point[0] * math.sin(angle) + point[1] * math.cos(angle),
        )

    arm1 = [(0.0, -2.0), (length, -2.0), (length, 0.0), (0.0, 0.0)]
    arm2 = [
        rotate(point)
        for point in [(0.0, 0.6), (length, 0.6), (length, 2.6), (0.0, 2.6)]
    ]
    return [arm1, arm2]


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


def test_fix_spacing_closes_a_triangle_beside_a_slant() -> None:
    """A plate with a slanted end and a triangle beside it, 0.6 um away.

    gdsfactory9 closes every gap here. A grow-and-shrink closing does not: eroding
    by the half space reopens the corner it grew over, so the gap between the
    slant and the triangle stays.
    """
    c = component(plate_and_triangle())
    assert c.space_check(layer, min_space=1.0), "the input has gaps"

    fixed = c.copy()
    fixed.fix_spacing(layer=layer, min_space=1.0)
    assert fixed.space_check(layer, min_space=1.0) == []
    assert fixed.area(layer) > c.area(layer)


def test_fix_spacing_closes_a_five_degree_wedge() -> None:
    """Two arms diverging at five degrees: the wedge is closed, not widened.

    The gap widens with the arms, so a global grow-and-shrink welds the root and
    then reopens it; filling the reported gap closes the whole wedge.
    """
    c = component(diverging_arms())
    assert c.space_check(layer, min_space=1.0), "the input has gaps"

    fixed = c.copy()
    fixed.fix_spacing(layer=layer, min_space=1.0)
    assert fixed.space_check(layer, min_space=1.0) == []
    assert fixed.area(layer) > c.area(layer)


def test_fix_spacing_keeps_a_hole() -> None:
    """The repair fills gaps, not holes: a hole far from any gap survives."""
    outer = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 20.0)]
    hole = [(6.0, 6.0), (14.0, 6.0), (14.0, 14.0), (6.0, 14.0)]
    c = gf.boolean(component([outer]), component([hole]), operation="not", layer=layer)
    area = c.area(layer)

    fixed = c.copy()
    fixed.fix_spacing(layer=layer, min_space=1.0)
    assert round(fixed.area(layer), 6) == round(area, 6), "the hole is untouched"


def test_fix_spacing_takes_gdsfactory9s_arguments() -> None:
    """The signature is gdsfactory9's: `size_bias` and `smooth_factor` apply."""
    c = component(plate_and_triangle())
    biased = c.copy()
    biased.fix_spacing(layer=layer, min_space=1.0, size_bias=0.1, smooth_factor=0.0)
    plain = c.copy()
    plain.fix_spacing(layer=layer, min_space=1.0, smooth_factor=0.0)
    assert biased.space_check(layer, min_space=1.0) == []
    assert plain.space_check(layer, min_space=1.0) == []
    assert biased.area(layer) > plain.area(layer), "the bias grows the repaired region"
