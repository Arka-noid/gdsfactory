"""Sizing a layer: the corner each corner is met with, and two distances.

Generic shapes only: a square, a plate with a hole, and a sharp wedge.
"""

from __future__ import annotations

import warnings

import gdsfactory as gf
import numpy as np
import pytest

layer = (1, 0)


def square(size: float = 10.0) -> gf.Component:
    c = gf.Component()
    c.add_polygon([(0, 0), (size, 0), (size, size), (0, size)], layer=layer)
    return c


def test_the_corner_treatment_changes_the_area() -> None:
    """A miter bulges past the corner, an arc less, and a flat cut is the chord."""
    areas = {}
    for corner in ("miter", "round", "bevel"):
        c = square()
        c.offset(layer=layer, distance=1.0, corner=corner)
        areas[corner] = c.area(layer)

    assert areas["miter"] == pytest.approx(144.0), "a square stays a square"
    assert areas["bevel"] == pytest.approx(144.0 - 4 * 1.0 * 1.0 / 2.0)
    assert areas["miter"] > areas["round"] > areas["bevel"]


def test_the_two_distances_size_each_axis_its_own() -> None:
    c = square()
    c.offset(layer=layer, distance=1.0, distance_y=2.0)
    assert c.bbox == ((-1.0, -2.0), (11.0, 12.0))
    assert c.area(layer) == pytest.approx(12.0 * 14.0)

    shrunk = square()
    shrunk.offset(layer=layer, distance=-1.0, distance_y=-2.0)
    assert shrunk.bbox == ((1.0, 2.0), (9.0, 8.0))


def test_a_size_needs_both_axes_in_the_same_direction() -> None:
    with pytest.raises(ValueError, match="same sign"):
        square().offset(layer=layer, distance=1.0, distance_y=-1.0)
    with pytest.raises(ValueError, match="same sign"):
        square().offset(layer=layer, distance=1.0, distance_y=0.0)
    with pytest.raises(ValueError, match="not one of"):
        square().offset(layer=layer, distance=1.0, corner="diamond")


def test_a_size_keeps_a_hole_a_hole() -> None:
    """Growing the plate shrinks the hole, and it stays a hole."""
    hole = gf.Component()
    hole.add_polygon([(5, 5), (15, 5), (15, 15), (5, 15)], layer=layer)
    c = gf.boolean(square(20.0), hole, operation="not", layer=layer)
    c.offset(layer=layer, distance=1.0)
    region = c.region(layer)
    assert len(region) == 1
    assert len(region[0][1]) == 1, "the hole survives the size"
    assert c.area(layer) == pytest.approx(22.0 * 22.0 - 8.0 * 8.0)


def test_the_miter_limit_cuts_a_sharp_corner_and_no_limit_does_not() -> None:
    """A 10 degree tip is sharper than the 60 degree limit: it is cut flat."""
    wedge = gf.Component()
    wedge.add_polygon([(0, 0), (100, 8.7), (100, -8.7)], layer=layer)
    limited = wedge.copy()
    limited.offset(layer=layer, distance=2.0)
    unlimited = wedge.copy()
    unlimited.offset(layer=layer, distance=2.0, corner_mode=4)
    assert unlimited.area(layer) > limited.area(layer), (
        "no_limit extends the tip past the flat cut the limit makes"
    )


def test_corner_mode_is_still_read() -> None:
    """gdsfactory9's argument: 2 and 4 are miters, a chamfer mode warns."""
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        for mode in (2, 4):
            c = square()
            c.offset(layer=layer, distance=1.0, corner_mode=mode)

    with pytest.warns(UserWarning, match="corner_mode=0"):
        c = square()
        c.offset(layer=layer, distance=1.0, corner_mode=0)


def test_over_under_takes_the_corner_too() -> None:
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        c = square()
        c.over_under(layer=layer, distance=0.4, corner_mode=4)


def test_the_closing_still_closes() -> None:
    """`over_under` welds a gap narrower than its distance and keeps the area."""
    c = gf.Component()
    c.add_polygon([(0, 0), (10, 0), (10, 10), (0, 10)], layer=layer)
    c.add_polygon([(10.6, 0), (20, 0), (20, 10), (10.6, 10)], layer=layer)
    c.over_under(layer=layer, distance=0.4)
    assert len(c.polygons(layer)) == 1, "the two plates weld into one"
    assert np.isclose(c.area(layer), 200), "a closing welds, it does not fill"
