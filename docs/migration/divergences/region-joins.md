# Region arithmetic sizes with a chosen corner, not KLayout's five modes

!!! abstract "In one line"
    `offset`/`over_under` take a `corner` — miter, round or a flat cut — and two
    distances; gdsfactory9's `corner_mode` maps onto the miters and warns for the
    chamfers gdsfactory10 does not draw.

## gdsfactory9

`Component.offset`/`over_under`/`fix_width` are KLayout `Region.size` with a
`corner_mode`: its five values are `diamond_limit` (0), `octagon_limit` (1),
`square_limit` (2, the default), `acute_limit` (3) and `no_limit` (4). A size
takes one distance in both axes, or `Region.size(dx, dy)` for two.

## gdsfactory10

The ops are built on `geo`'s buffer and take a `corner`:

- `"miter"` (the default) extends the two edges until they meet, so a square
  grown by `d` stays a square, and cuts flat any corner sharper than 60°. This
  is `square_limit`, and orthogonal geometry is identical to gdsfactory9's.
- `"round"` draws an arc across the corner.
- `"bevel"` cuts the corner flat.

`offset` also takes `distance_y`, so the two axes can be sized differently; both
distances must be non-zero and of one sign.

`corner_mode` is still read when `corner` is absent, so gdsfactory9 code runs:
`2` and `4` are miters (the second without the 60° limit) and are silent; `0`,
`1` and `3` **warn**, because a diamond or octagon corner is a chamfer
gdsfactory10 does not draw, and an acute limit is a miter by another name.

## Why

gdsfactory10 has no KLayout. The miter join is the closest `geo` offers to
gdsfactory9's default, so it is the default; a round corner and a flat cut are
the two treatments `geo` does draw, and they are named as corners rather than as
joins because that is what a caller chooses.

## Porting impact

A cell whose slab is a region **offset** of an arbitrary shape (a crossing grown
by the offset and clipped to its bbox) may still differ at an acute corner; the
difference is named and measured (an acute triangle offsets to a ≈0.95 µm² XOR).
A cell whose slab is a **drawn** outline that is only unioned and clipped (an
MMI, a taper) is exact, because no offset of an arbitrary region is involved. A
port that passes `corner_mode` 0, 1 or 3 gets a warning and the miter; one that
wants the round corner gdsfactory9 never offered asks for `corner="round"`.
