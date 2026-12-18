# Bends with an offset core

*Generated from [`notebooks/offset-bends.ipynb`](https://github.com/gdsfactory/gdsfactory/blob/main/notebooks/offset-bends.ipynb) by `just docs-gen` — every code cell runs live in your browser via WebAssembly.*

A cross-section's `offset` moves every band sideways. On a straight that is a
lateral shift of the waveguide; on a bend it is **radial**, so the drawn core
leaves the centreline of the turn while the ports stay where they were.

That is the whole idea, and it is what makes an offset bend useful: the geometry
that light meets at a junction can move without moving the route that carries it.
This page builds such a bend, places it on a route, and then asks a mode solver
what the shift is actually worth.

## Setup

The store (`.gdsf/`) is the project's derived cache; open it **before** importing
the project library.

```gdsf
import tempfile
from pathlib import Path

import gdsfactory as gf

root = next(
    (p for p in (Path.cwd(), *Path.cwd().parents) if (p / "pyproject.toml").exists()),
    None,
)
store = (
    (root / ".gdsf")
    if root is not None
    else (Path(tempfile.mkdtemp(prefix="gdsf-")) / ".gdsf")
)
gf.open_store(str(store))
```

## A profile with an offset core

`offset` is a profile parameter: it shifts every band of the cross-section by
that many microns, positive or negative, and nothing else about the profile
changes. A bend built from an offset profile keeps its width, its layer and its
radius, and moves only where its bands sit about the path.

```gdsf
core = (1, 0)
plain = gf.cross_section.cross_section(width=0.5, layer=core, domain="optical")
outward = gf.cross_section.cross_section(
    width=0.5, layer=core, offset=0.1, domain="optical"
)
inward = gf.cross_section.cross_section(
    width=0.5, layer=core, offset=-0.1, domain="optical"
)

bend_plain = gf.components.bend_circular(radius=10, cross_section=plain)
bend_outward = gf.components.bend_circular(radius=10, cross_section=outward)
bend_inward = gf.components.bend_circular(radius=10, cross_section=inward)

for name, profile, bend in (
    ("plain", plain, bend_plain),
    ("+0.1", outward, bend_outward),
    ("-0.1", inward, bend_inward),
):
    ports = [bend.ports[n].center for n in ("o1", "o2")]
    ports = [tuple(round(float(v), 3) for v in center) for center in ports]
    print(f"{name:6s} bands {profile.bands()} ports {ports}")
```

The ports are `(0, 0)` and `(10, 10)` in all three cases, the same two the plain
bend has. A port belongs to the **path**, not to the polygon drawn along it, so
moving the polygon leaves the port where it was.

The band numbers are about the path, in a frame that reads with the opposite
sign from these global coordinates: `offset=+0.1` is the band `[-0.15, 0.35]`,
and the core it draws sits at `y` between `-0.35` and `0.15`. The bounding box
holds the global reading, and it grows by exactly `offset`, on the two sides of
the turn the shift moves toward.

```gdsf
for name, bend in (
    ("plain", bend_plain),
    ("+0.1", bend_outward),
    ("-0.1", bend_inward),
):
    corners = [[round(float(v), 3) for v in corner] for corner in bend.bbox_np()]
    print(f"{name:6s} bbox {corners}")
```

```gdsf
pair = gf.Component("bends")
pair << bend_outward
inward_ref = pair << bend_inward
inward_ref.move((14, 0))

gf.plot(pair, width=640, height=320)
```

Which of the two is outward? The entry port `o1` faces 180°, so light enters it
travelling `+x`, and the centre of curvature of this 90° turn — `(0, 0)` to
`(10, 10)` — is at `(0, 10)`, on the `+y` side.

A positive `offset` moves the strips to the **right of the direction of travel**,
which here is `-y`: away from the centre of curvature, outward. The bounding
boxes above agree, `+0.1` growing the box at `-y` and at `+x`, both away from
`(0, 10)`.

On a left-hand bend a positive offset is outward, on a right-hand bend inward,
and mirroring the cell flips it. The direction that compensates a junction —
toward the centre of curvature — is the negative one here.

`gf.path.offset()` is the other reading of the same choice: it moves the path
itself, so the ports travel with the drawn waveguide. An offset profile moves the
geometry and leaves the path alone.

## Placing it on a route

The router plans a corner from the bend's two ports and never from its polygons,
so the profile does not enter the plan. An offset bend routes exactly like a
plain one; only the drawn waveguide differs, and the core steps sideways at each
junction.

```gdsf
c = gf.Component("offset_route")
a = c << gf.components.straight(length=40)
b = c << gf.components.straight(length=40)
b.move((120, 80))

route = gf.routing.route_single(
    c, a.ports["o2"], b.ports["o1"], bend=bend_inward, cross_section="strip"
)
print("backbone (um):", [[round(float(v), 3) for v in point] for point in route.points])
print("elements placed:", len(route.instances))

c.plot()
```

The backbone is the plain one — each corner 10 µm in from the start port,
whatever the profile says — and what moves is the core, by one `offset` at each
junction.

A straight meeting a curved section is an abrupt change of curvature, which costs
some power, and if the shift is in the right direction it pays part of that back.
How much it pays, and which distance to use, is the measurement below.

The geometry bounds the offset from above: drawn cores have to meet at the
junction, so past one core width the step is a break in the waveguide rather than
a compensated bend. `0.1` on a `0.5` wide core is a fifth of the width — visible,
and still one continuous strip.

The other intent is a route that rides off its port axis everywhere: pass the
offset profile to the router and it sweeps the straights from it too. The core is
then continuous through every junction and the whole route is shifted instead,
and the sign only decides which side it rides on.

```gdsf
c = gf.Component("offset_track")
a = c << gf.components.straight(length=40, cross_section=inward)
b = c << gf.components.straight(length=40, cross_section=inward)
b.move((120, 80))

route = gf.routing.route_single(c, a.ports["o2"], b.ports["o1"], cross_section=inward)
print("backbone (um):", [[round(float(v), 3) for v in point] for point in route.points])

c.plot()
```

## What the mode solver says

The step at a junction is a claim about two mode fields, so it is worth measuring
instead of assuming. Here is one measurement: a 500 nm × 220 nm silicon core in
oxide, TE-like, at 1550 nm (`n` = 3.4757 and 1.4440).

Two different numbers are easy to confuse. The **lean** is how far the bend's own
mode sits off its core — the intensity centroid, measured on the solver's field.
The **compensating offset** is the drawn-core shift that maximises the overlap
with a straight mode at the junction. Both are small, and they are not the same
number.

Run the two solves on one mesh — the straight mode, then the same guide with
`radius=` set:

```python
import numpy as np
import shapely
from femwell.maxwell.waveguide import compute_modes
from femwell.mesh import mesh_from_OrderedDict
from skfem import Basis, ElementTriP0
from skfem.io import from_meshio

N_SI, N_SIO2, WL = 3.4757, 1.4440, 1.55

shapes = {
    "core": shapely.box(-0.25, -0.11, 0.25, 0.11),
    "clad": shapely.box(-1.5, -1.2, 1.5, 1.2),
}
resolutions = {
    "core": {"resolution": 0.01, "distance": 2},
    "clad": {"resolution": 0.12, "distance": 2},
}
mesh = from_meshio(
    mesh_from_OrderedDict(shapes, resolutions, default_resolution_max=1.2)
)

eps = np.full(mesh.t.shape[1], N_SIO2**2, dtype=complex)
mid = mesh.p[:, mesh.t].mean(axis=1).T
in_core = (np.abs(mid[:, 0]) < 0.25) & (np.abs(mid[:, 1]) < 0.11)
eps[in_core] = N_SI**2

basis0 = Basis(mesh, ElementTriP0(), intorder=4)
straight = compute_modes(basis0, eps, wavelength=WL, num_modes=1, order=2)[0]
bent = compute_modes(basis0, eps, wavelength=WL, num_modes=1, order=2, radius=10.0)[0]
print(f"{np.real(straight.n_eff):.5f} {np.real(bent.n_eff):.5f}")
```

It prints `2.44507 2.44638`. `radius=` is the solver's own bend support: it
replaces the curved guide by a straight one whose permittivity is scaled by
`(1 + x / R) ** 2`, with the centre of curvature at `x = -R`.

The table adds one step: overlap the two transverse fields on their shared basis
as a normalised `∫ E1 · E2*`, then repeat with the straight shifted. Shifting the
straight by `s` is the same as drawing the bend's core by `-s`.

femwell 0.1.12, order 2, 10 nm in the core, window 3 × 2.4 µm, one mesh per
radius:

| R (µm) | n_eff straight | n_eff bend | lean (nm) | loss at 0 offset (dB) | best offset (nm) | gain there (dB) |
| --- | --- | --- | --- | --- | --- | --- |
| 20 | 2.44507 | 2.44540 | +4.2 | 0.00096 | −0.4 | 0.00009 |
| 10 | 2.44507 | 2.44638 | +8.5 | 0.00385 | −0.8 | 0.00035 |
| 5 | 2.44507 | 2.45031 | +17.0 | 0.01540 | −1.7 | 0.00140 |
| 3 | 2.44507 | 2.45960 | +28.3 | 0.04270 | −2.7 | 0.00384 |

The lean is positive **outward**, the drawn offsets are negative — toward the
centre of curvature, which is the direction the rule says to compensate in. It is
the right direction and the wrong distance.

The lean follows `85 / R` nm closely, and the optimal offset follows `8 / R` nm:
the compensation is about a tenth of the visible displacement, not the
displacement itself. Overlap is not a translation of the field. For a well-guided
mode the core barely moves and the outer tail does most of the leaning, so the
number you can see on a plot is not the number the junction wants.

Sweeping the other way is how that shows up. Re-mesh the case at `R = 3` µm with
the core actually drawn at the offset, and move it by hand:

| drawn offset (nm) | junction loss (dB) |
| --- | --- |
| +8, outward | 0.0969 |
| 0 | 0.0427 |
| −4, inward | 0.0417 |
| −8 | 0.0526 |
| −16 | 0.0898 |

The lean at this radius is 28 nm outward, so the rule says −28: past the bottom
of that table, where the loss is already twice the centred case. The best row is
−4 nm, and between it and 0 the two sweeps disagree in the third decimal — the
field shift puts the optimum at −2.7 nm and gains 0.0038 dB, the re-mesh gains
0.0010 dB. A thousandth of a dB, measured to within a factor of a few.

So for this stack, at any radius worth routing, compensation is not worth
designing: the junction itself costs thousandths of a dB and the optimum buys a
fraction of that. The technique belongs to weakly confined bends, whose mode is
wide and whose displacement is a large fraction of its width.

That regime is also outside this model. The equivalent straight guide is exact
only while the sampling window is small against the radius: the same run at
`R = 1.5` µm returns `n_eff` 2.648 against the straight 2.445 and 164 dB of loss,
which is the model failing, not a bend. A weakly confined bend needs a solver
that keeps the curvature — tidy3d's bend mode spec with a radial PML is one, and
its local subpixel solver is licence-gated, so it is a tool to install rather
than a block to run here.

None of this is a design rule: it is one stack, one wavelength, TE-like. What
generalises is the method — solve the straight mode and the bent mode, overlap
them, sweep the offset — and the warning that the visible lean is not the
compensating distance.

The block above is not a `gdsf` cell because it cannot run in your browser: the
page's runtime carries NumPy and Matplotlib, and a finite-element solve needs a
mesher, a sparse eigensolver and a mesh. The numbers in the table are a native
run of exactly that script, so treat the block as a listing you can copy out and
the table as its output.

## Wrapping up

- `offset` is a profile parameter, and on a bend the shift it applies is radial:
  the drawn core leaves the centreline while the ports stay on the path.
- Positive `offset` is the right of the direction of travel, so it is outward on
  a left-hand bend and inward on a right-hand one; the compensating direction is
  the one toward the centre of curvature.
- A route plans from the bend's ports and never from its polygons, so an offset
  bend routes like a plain one and the core steps at each junction — or, with the
  profile on the straights too, the whole route rides off its port axis.
- The distance to offset by is a property of the stack, it is much smaller than
  the mode's visible lean, and for a well-guided silicon bend it is small enough
  that the compensation is not worth doing at all.
