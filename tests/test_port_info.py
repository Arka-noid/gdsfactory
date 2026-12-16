"""A port's `info` is the port's own metadata, and it travels with a GDS file.

PDKs attach data to ports — a polarization, a foundry pin name, a drawn width —
and read it back downstream (models, netlist export, documentation).
gdsfactory9's `Port.info` is the port's own dict: a write to it stays, and the
data goes into the file. gdsfactory10's `Port` is a read-only value, so the
write has to reach the component, and a port that has no component behind it
has to refuse the write rather than lose it.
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


def test_a_write_to_port_info_stays() -> None:
    """`c.ports["o1"].info[...] = ...` reaches the component, as on gdsfactory9."""
    c = a_straight()
    c.ports["o1"].info["polarization"] = "te"
    assert c.ports["o1"].info["polarization"] == "te"


def test_port_info_reads_like_a_mapping() -> None:
    c = a_straight()
    c.ports["o1"].info["polarization"] = "te"
    info = c.ports["o1"].info
    assert dict(info)["polarization"] == "te"
    assert info.get("pin", "none") == "none"
    assert "polarization" in info
    assert "polarization" in list(info.keys())


def test_port_info_travels_through_a_gds_file(tmp_path: Path) -> None:
    c = a_straight()
    c.add_port(
        "o2",
        center=(10, 0),
        width=0.5,
        orientation=0,
        layer=(1, 0),
        info={"polarization": "te", "pin": "P1", "drawn_width": 0.45},
    )
    gdspath = c.write_gds(tmp_path / "with_info.gds")
    read = gf.import_gds(gdspath)
    info = dict(read.ports["o2"].info)
    assert info["polarization"] == "te"
    assert info["pin"] == "P1"
    assert info["drawn_width"] == 0.45
    assert read.ports["o2"].width == 0.5


def test_a_placed_references_port_refuses_the_write() -> None:
    """A reference's port is a snapshot: refuse, and name what does work."""
    child = a_straight()
    top = gf.Component()
    reference = top << child
    with pytest.raises(TypeError, match="set_port_info"):
        reference.ports["o1"].info["polarization"] = "te"


def test_a_detached_port_refuses_the_write() -> None:
    port = gf.Port("o1", center=(0, 0), width=0.5, orientation=180, layer=(1, 0))
    with pytest.raises(TypeError, match="add_port"):
        port.info["polarization"] = "te"
