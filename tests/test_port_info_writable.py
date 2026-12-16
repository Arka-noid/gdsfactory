"""A port's `info` is writable on a component's own port.

gdsfactory9's `Port.info` is the port's own dict, so PDK code writes to it and
the value stays: a render width a schematic draws a port at, a foundry pin name,
a polarization. gdsfactory10's `Port` is a read-only value, so the write has to
reach the component, and a port with no component behind it has to refuse the
write rather than lose it.
"""

from __future__ import annotations

from pathlib import Path

import gdsfactory as gf
import pytest


def a_straight() -> gf.Component:
    c = gf.Component()
    c.add_polygon([(0, -0.25), (10, -0.25), (10, 0.25), (0, 0.25)], layer=(1, 0))
    c.add_port("o1", center=(0, 0), width=0.5, orientation=180, layer=(1, 0))
    return c


def test_a_write_to_port_info_sticks() -> None:
    c = a_straight()
    c.ports["o1"].info["polarization"] = "te"
    assert c.ports["o1"].info["polarization"] == "te"


def test_port_info_deletes_and_reads_like_a_mapping() -> None:
    c = a_straight()
    c.ports["o1"].info["pin"] = "P1"
    assert dict(c.ports["o1"].info)["pin"] == "P1"
    assert c.ports["o1"].info.get("nope", "dflt") == "dflt"
    assert "pin" in c.ports["o1"].info
    c.ports["o1"].info.update({"drawn_width": 0.45})
    assert c.ports["o1"].info["drawn_width"] == 0.45
    del c.ports["o1"].info["pin"]
    assert "pin" not in c.ports["o1"].info


def test_the_annotation_travels_with_the_gds(tmp_path: Path) -> None:
    c = a_straight()
    c.ports["o1"].info["polarization"] = "te"
    read = gf.import_gds(c.write_gds(tmp_path / "annotated.gds"))
    assert dict(read.ports["o1"].info)["polarization"] == "te"


def test_a_places_references_port_refuses_the_write() -> None:
    child = a_straight()
    top = gf.Component()
    reference = top << child
    with pytest.raises(TypeError, match="set_port_info"):
        reference.ports["o1"].info["polarization"] = "te"


def test_a_detached_port_refuses_the_write() -> None:
    port = gf.Port("o1", center=(0, 0), width=0.5, orientation=180, layer=(1, 0))
    with pytest.raises(TypeError, match="add_port"):
        port.info["polarization"] = "te"
