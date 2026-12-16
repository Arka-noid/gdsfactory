"""Selecting shapes by how they relate to another layer.

Generic shapes only: squares a known distance apart, a bar overlapping a plate,
one square inside another, and a shape held by two abutting shapes together.
"""

from __future__ import annotations

import gdsfactory as gf
import pytest

layer = (1, 0)
keepout = (2, 0)


def component(
    shapes: list[list[tuple[float, float]]], on: tuple[int, int] = layer
) -> gf.Component:
    c = gf.Component()
    for points in shapes:
        c.add_polygon(points, layer=on)
    return c


def square(x0: float, y0: float, x1: float, y1: float) -> list[tuple[float, float]]:
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def two_shapes(
    shapes: list[list[tuple[float, float]]],
    other: list[list[tuple[float, float]]],
) -> gf.Component:
    c = component(shapes)
    for points in other:
        c.add_polygon(points, layer=keepout)
    return c


def selected(c: gf.Component, relation: str) -> gf.Component:
    return c.select_shapes(layer, keepout, relation=relation)


def test_a_shape_a_unit_clear_does_not_interact() -> None:
    c = two_shapes([square(0, 0, 10, 10)], [square(10.001, 0, 20, 10)])
    assert selected(c, "interacting").area(layer) == 0


def test_shapes_that_only_touch_are_touching_not_overlapping() -> None:
    """A contact encloses no area, so an overlap test does not report it."""
    c = two_shapes([square(0, 0, 10, 10)], [square(10, 0, 20, 10)])
    assert selected(c, "overlapping").area(layer) == 0
    assert selected(c, "touching").area(layer) == 100
    assert selected(c, "interacting").area(layer) == 100


def test_shapes_that_share_area_overlap() -> None:
    c = two_shapes([square(0, 0, 10, 10)], [square(5, 5, 15, 15)])
    assert selected(c, "overlapping").area(layer) == 100
    assert selected(c, "touching").area(layer) == 0
    assert selected(c, "inside").area(layer) == 0


def test_the_relations_differ_over_one_plate() -> None:
    """Four shapes against one plate: in, straddling, touching, one unit clear."""
    c = two_shapes(
        [
            square(2, 2, 8, 8),
            square(18, 18, 25, 25),
            square(20, 0, 30, 10),
            square(20.001, 26, 30, 32),
        ],
        [square(0, 0, 20, 20)],
    )
    assert selected(c, "inside").area(layer) == 36, "the inner square, alone"
    assert selected(c, "overlapping").area(layer) == 36 + 49
    assert selected(c, "touching").area(layer) == 100, "the abutting single one"
    assert selected(c, "interacting").area(layer) == 36 + 49 + 100


@pytest.mark.filterwarnings("ignore::gdsfactory.GdsfDivergenceWarning")
def test_a_shape_inside_a_hole_is_outside_the_region() -> None:
    plate = gf.boolean(
        component([square(0, 0, 20, 20)]),
        component([square(5, 5, 15, 15)]),
        operation="not",
        layer=keepout,
    )
    c = component([square(8, 8, 12, 12), square(1, 1, 4, 4)])
    c.add_ref(plate)
    inside = c.select_shapes(layer, keepout, relation="inside", recursive=True)
    assert inside.area(layer) == 9, "the square in the hole is not in the material"


def test_a_shape_held_by_two_abutting_shapes_is_inside() -> None:
    """`inside` reads the other layer as one region, not one shape at a time."""
    across = square(4, 2, 16, 8)
    halves = [square(0, 0, 10, 10), square(10, 0, 20, 10)]
    assert selected(two_shapes([across], [halves[0]]), "inside").area(layer) == 0
    assert selected(two_shapes([across], halves), "inside").area(layer) == 72


def test_an_unknown_relation_is_an_error() -> None:
    c = two_shapes([square(0, 0, 10, 10)], [square(5, 5, 15, 15)])
    try:
        c.select_shapes(layer, keepout, relation="near")
    except ValueError as error:
        assert "near" in str(error)
    else:  # pragma: no cover - the call must raise
        raise AssertionError("an unknown relation must raise")


@pytest.mark.filterwarnings("ignore::gdsfactory.GdsfDivergenceWarning")
def test_selection_reads_the_placed_children() -> None:
    """`recursive=True` reads a placed child's geometry through a flatten."""
    c = component([square(0, 0, 10, 10)])
    c.add_ref(component([square(11, 0, 15, 15)]))
    c.add_polygon(square(4, 4, 20, 20), layer=keepout)
    assert c.select_shapes(layer, keepout, recursive=True).area(layer) == 100 + 60
    assert c.select_shapes(layer, keepout).area(layer) == 100
