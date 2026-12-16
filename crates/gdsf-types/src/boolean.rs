//! Polygon booleans over the `geo` crate.
//!
//! The **ring core**: pure geometry over [`Boundary`] / [`Element`] — `Layer`,
//! `Ring`, `Op`, `combine`, `union_rings`, `buffer` and `merge_elements` — with
//! no `Component`. A polygon with a hole is **bridged** (a zero-width slit from
//! the exterior to the hole, as gdstk's `link_holes`) so one
//! polygon is one simple ring; a hole no bridge reaches falls back to a
//! triangulation (`earcutr`).
//!
//! The component-level API (`difference`, `union`, `clip`, ...) lives in
//! `gdsf-sdk::boolean`, which re-exports this module.
//!

use std::collections::{BTreeMap, BTreeSet};

use crate::{Boundary, Element};
use geo::algorithm::bool_ops::FillRule;
use geo::algorithm::buffer::{Buffer, BufferStyle, LineJoin};
use geo::{BooleanOps, Coord, LineString, MultiPolygon, Polygon};

/// A `(layer, datatype)` pair.
pub type Layer = (i16, i16);

/// A ring: its points in database units.
pub type Ring = Vec<[i32; 2]>;

/// A boolean operation over two polygon sets.
///
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    /// Intersection.
    And,
    /// Union.
    Or,
    /// Symmetric difference.
    Xor,
    /// `a` minus `b`.
    Not,
}

/// Applies `op` to two polygon sets, as simple rings (holes triangulated away).
///
/// Each operand is a **region**: a multi-boundary operand is normalized to its
/// non-zero filled region before the overlay, so overlapping boundaries in one
/// input count as their union, as KLayout's regions do.
///
/// The general algebra behind a layer stack's `DerivedLayer`; every result
/// ring is simple, so it survives another operation and extrudes as a prism.
#[must_use]
pub fn combine(a: &[Ring], b: &[Ring], op: Op) -> Vec<Ring> {
    // `geo`'s `and`/`xor`/`not` default to the even-odd rule, under which two
    // overlapping boundaries in one operand cancel each other; KLayout treats a
    // layer as the union of its boundaries. The union path already folded under
    // the non-zero rule, which is why only it agreed.
    let a = as_region(a);
    let b = as_region(b);
    let result = match op {
        Op::And => a.intersection(&b),
        // A union over many polygons must not be one overlay over the whole
        // `MultiPolygon`: a layer of many self-intersecting foundry boundaries
        // (GDS does not require simple rings) makes that blow up in memory.
        // A balanced pairwise fold keeps every overlay small.
        Op::Or => {
            let mut polygons = a.0;
            polygons.extend(b.0);
            union_all(&polygons)
        }
        Op::Xor => a.xor(&b),
        Op::Not => a.difference(&b),
    };
    from_multi(result)
}

/// The union of `rings`, as simple rings (holes triangulated away).
#[must_use]
pub fn union_rings(rings: &[Ring]) -> Vec<Ring> {
    merge(rings)
}

/// gdsfactory's default sizing corner is a **miter** (KLayout's `corner_mode=2`,
/// which it passes to `Region.size`), not `geo`'s round default: a rectangle
/// offset by `d` stays a rectangle. `Miter(π/3)` is a miter limit of 2, so a
/// corner sharper than 60° is cut.
const SIZE_JOIN: LineJoin<f64> = LineJoin::Miter(std::f64::consts::FRAC_PI_3);

/// The miter limit gdsfactory9's default corner mode applies, in radians: the
/// sharpest interior angle kept sharp, so a corner sharper than 60° is cut flat.
pub const MITER_LIMIT: f64 = std::f64::consts::FRAC_PI_3;

/// An all-but-unlimited miter: `geo` clamps a miter limit to 1% of a half turn,
/// which is the sharpest corner it will extend, so this is `no_limit`.
pub const MITER_UNLIMITED: f64 = 0.01 * std::f64::consts::PI;

/// How a size meets a corner of the original shape.
///
/// The three treatments are the ones `geo`'s buffer draws, named rather than
/// spelled as a join: what a caller chooses is the **corner**, and which edges
/// meet there is the buffer's business.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Corner {
    /// Extend the two edges until they meet, so a square grown by `d` stays a
    /// square. The parameter is the sharpest interior angle kept sharp; a
    /// sharper corner is cut flat.
    Miter(f64),
    /// Cut the corner flat, one straight edge across it.
    Bevel,
    /// An arc across the corner.
    Round,
}

impl Corner {
    /// The `geo` join this corner is drawn with, or `None` for `geo`'s own round
    /// join, which is the rounding the buffer's default uses.
    fn join(self) -> Option<LineJoin<f64>> {
        match self {
            Corner::Miter(limit) => Some(LineJoin::Miter(limit)),
            Corner::Bevel => Some(LineJoin::Bevel),
            Corner::Round => None,
        }
    }
}

/// `multi` buffered by `distance`, meeting each corner with `corner`.
fn buffered(multi: &MultiPolygon<f64>, distance: f64, corner: Corner) -> MultiPolygon<f64> {
    let style = match corner.join() {
        Some(join) => BufferStyle::new(distance).line_join(join),
        None => BufferStyle::new(distance),
    };
    multi.buffer_with_style(style)
}

/// Sizes `shapes` by `distances` database units — grow when they are positive,
/// shrink when negative — meeting each corner with `corner`, holes kept.
///
/// A single distance sizes both axes and is one `geo` buffer. Two different
/// ones are an **anisotropic** size, drawn as an isotropic one in a stretched
/// space: scaling by the two magnitudes turns the unit circle into the ellipse
/// the distances ask for, and a corner is met in the stretched space the same
/// way, so the treatment stays the caller's choice. The distances must be
/// non-zero and have the same sign — growing one axis while shrinking the other
/// is not a size of the region, and the x distance decides a mixed pair.
///
#[must_use]
pub fn size_shapes(shapes: &[Shape], distances: [f64; 2], corner: Corner) -> Vec<Shape> {
    let [dx, dy] = distances;
    if shapes.is_empty() || (dx == 0.0 && dy == 0.0) {
        return shapes.to_vec();
    }
    debug_assert!(
        dx.signum() == dy.signum(),
        "an anisotropic size needs both distances non-zero and the same sign"
    );
    if dx.signum() != dy.signum() || dx == 0.0 || dy == 0.0 {
        return size_shapes(shapes, [dx, dx], corner);
    }
    let multi = shapes_to_multi(shapes);
    if dx == dy {
        return shapes_of_multi(buffered(&multi, dx, corner));
    }
    let scale = [dx.abs(), dy.abs()];
    let to_stretched = |polygon: &Polygon<f64>| scaled(polygon, 1.0 / scale[0], 1.0 / scale[1]);
    let to_real = |polygon: &Polygon<f64>| scaled(polygon, scale[0], scale[1]);
    let stretched = MultiPolygon::new(multi.iter().map(to_stretched).collect());
    let sized = buffered(&stretched, dx.signum(), corner);
    shapes_of_multi(MultiPolygon::new(sized.iter().map(to_real).collect()))
}

/// `polygon` with each coordinate scaled, holes and all.
fn scaled(polygon: &Polygon<f64>, fx: f64, fy: f64) -> Polygon<f64> {
    let ring = |ring: &LineString<f64>| {
        LineString::new(
            ring.0
                .iter()
                .map(|point| Coord {
                    x: point.x * fx,
                    y: point.y * fy,
                })
                .collect(),
        )
    };
    Polygon::new(
        ring(polygon.exterior()),
        polygon.interiors().iter().map(ring).collect(),
    )
}

/// Expands (`distance` > 0) or shrinks (`distance` < 0) every ring by
/// `distance` database units, as simple rings.
///
/// `geo`'s buffer with a miter join, matching KLayout's `Region.sized`.
#[must_use]
pub fn buffer(rings: &[Ring], distance: f64) -> Vec<Ring> {
    // Recover real exteriors and holes before offsetting: a serialization
    // bridge has zero width and must not become an eroded slit.
    let region =
        to_multi(rings).union_with_fill_rule(&MultiPolygon::new(Vec::new()), FillRule::NonZero);
    from_multi(region.buffer_with_style(BufferStyle::new(distance).line_join(SIZE_JOIN)))
}

/// Unions the `Boundary` elements of `elements` per layer, in place. Only a layer with two or more boundaries is touched, and its merged
/// boundaries take the first boundary's place, so a lone boundary — and every
/// other element — keeps its exact bytes and position. A merged boundary's own
/// properties are dropped.
///
pub fn merge_elements(elements: &mut Vec<Element>, layer: Option<Layer>) {
    let mut by_layer: BTreeMap<Layer, Vec<usize>> = BTreeMap::new();
    for (index, element) in elements.iter().enumerate() {
        if let Element::Boundary(boundary) = element {
            let key = (boundary.layer, boundary.datatype);
            if layer.is_some_and(|only| only != key) {
                continue;
            }
            by_layer.entry(key).or_default().push(index);
        }
    }
    let mut replacements: BTreeMap<usize, Vec<Boundary>> = BTreeMap::new();
    let mut removed: BTreeSet<usize> = BTreeSet::new();
    for (key, indices) in &by_layer {
        if indices.len() < 2 {
            continue;
        }
        let polygons: Vec<Ring> = indices
            .iter()
            .map(|&index| match &elements[index] {
                Element::Boundary(boundary) => boundary_ring(boundary),
                _ => unreachable!("the index is a boundary"),
            })
            .collect();
        replacements.insert(
            indices[0],
            merge(&polygons)
                .iter()
                .map(|ring| boundary_of(*key, ring))
                .collect(),
        );
        removed.extend(&indices[1..]);
    }
    if replacements.is_empty() {
        return;
    }
    let mut result: Vec<Element> = Vec::with_capacity(elements.len());
    for (index, element) in std::mem::take(elements).into_iter().enumerate() {
        if removed.contains(&index) {
            continue;
        }
        match replacements.remove(&index) {
            Some(boundaries) => result.extend(boundaries.into_iter().map(Element::Boundary)),
            None => result.push(element),
        }
    }
    *elements = result;
}

/// Unions the `Boundary` elements of `elements` per layer, in place, preserving
/// exact `f64` points on any layer that carries them.
///
/// Layers whose boundaries are all on grid follow [`merge_elements`]. Layers
/// where any boundary carries valid `exact_points()` are unioned directly in
/// `f64` space so fractional vertices are not rounded before a subsequent
/// off-grid placement transforms them. Only layers with two or more boundaries
/// are touched; lone boundaries and non-boundary elements are left intact.
pub fn merge_elements_exact(elements: &mut Vec<Element>, layer: Option<Layer>) {
    let mut by_layer: BTreeMap<Layer, Vec<usize>> = BTreeMap::new();
    for (index, element) in elements.iter().enumerate() {
        if let Element::Boundary(boundary) = element {
            let key = (boundary.layer, boundary.datatype);
            if layer.is_some_and(|only| only != key) {
                continue;
            }
            by_layer.entry(key).or_default().push(index);
        }
    }
    let mut replacements: BTreeMap<usize, Vec<Boundary>> = BTreeMap::new();
    let mut removed: BTreeSet<usize> = BTreeSet::new();
    for (key, indices) in &by_layer {
        if indices.len() < 2 {
            continue;
        }
        let has_exact = indices.iter().any(|&index| match &elements[index] {
            Element::Boundary(boundary) => boundary.exact_points().is_some(),
            _ => false,
        });
        if !has_exact {
            let polygons: Vec<Ring> = indices
                .iter()
                .map(|&index| match &elements[index] {
                    Element::Boundary(boundary) => boundary_ring(boundary),
                    _ => unreachable!("the index is a boundary"),
                })
                .collect();
            replacements.insert(
                indices[0],
                merge(&polygons)
                    .iter()
                    .map(|ring| boundary_of(*key, ring))
                    .collect(),
            );
        } else {
            let polygons: Vec<Vec<[f64; 2]>> = indices
                .iter()
                .map(|&index| match &elements[index] {
                    Element::Boundary(boundary) => boundary_ring_exact(boundary),
                    _ => unreachable!("the index is a boundary"),
                })
                .collect();
            replacements.insert(
                indices[0],
                merge_exact(&polygons)
                    .iter()
                    .map(|ring| boundary_of_exact(*key, ring))
                    .collect(),
            );
        }
        removed.extend(&indices[1..]);
    }
    if replacements.is_empty() {
        return;
    }
    let mut result: Vec<Element> = Vec::with_capacity(elements.len());
    for (index, element) in std::mem::take(elements).into_iter().enumerate() {
        if removed.contains(&index) {
            continue;
        }
        match replacements.remove(&index) {
            Some(boundaries) => result.extend(boundaries.into_iter().map(Element::Boundary)),
            None => result.push(element),
        }
    }
    *elements = result;
}

/// `rings` as a non-zero region: a **multi-boundary** operand is unioned, so
/// its overlapping boundaries count as their union, as KLayout's regions do. A single ring is already a region, and is left exactly as
/// `to_multi` built it so a bridged hole keeps its winding.
fn as_region(rings: &[Ring]) -> MultiPolygon<f64> {
    let multi = to_multi(rings);
    if multi.0.len() > 1 {
        union_all(&multi.0)
    } else {
        multi
    }
}

/// The union of `rings`, as simple rings (holes bridged away).
///
/// `geo`'s default fill rule is *even-odd*, under which overlapping polygons
/// would cancel; a geometric union is the *non-zero* filled region, so overlap
/// counts as inside.
///
fn merge(rings: &[Ring]) -> Vec<Ring> {
    from_multi(union_all(&to_multi(rings).0))
}

/// Unions `polygons` as a balanced pairwise fold, all under the non-zero fill
/// rule (so overlaps count as inside).
///
/// One overlay over the whole set — a `MultiPolygon` union or geo's
/// `unary_union` — is quadratic-to-explosive on a layer of many overlapping,
/// self-intersecting boundaries, which a foundry GDS may hold (GDS does not
/// require simple rings). Pairing them splits the problem into many small
/// overlays, each of which normalizes its inputs, so the intermediate results
/// are simple and the whole fold stays in bounded memory. A lone polygon is
/// still run through an overlay, to drop its self-intersections.
fn union_all(polygons: &[Polygon<f64>]) -> MultiPolygon<f64> {
    match polygons {
        [] => MultiPolygon::new(Vec::new()),
        [only] => only.union_with_fill_rule(&MultiPolygon::new(Vec::new()), FillRule::NonZero),
        _ => union_fold(polygons),
    }
}

fn union_fold(polygons: &[Polygon<f64>]) -> MultiPolygon<f64> {
    match polygons {
        [] => MultiPolygon::new(Vec::new()),
        [only] => MultiPolygon::new(vec![only.clone()]),
        [a, b] => a.union_with_fill_rule(b, FillRule::NonZero),
        _ => {
            let (left, right) = polygons.split_at(polygons.len() / 2);
            union_fold(left).union_with_fill_rule(&union_fold(right), FillRule::NonZero)
        }
    }
}

/// One polygon of a region: its exterior ring and the rings of its holes.
///
/// A hole is kept apart from the exterior rather than bridged into it, so a
/// geometric question about a region — is this corner a notch? did this
/// boolean keep the hole? — can see the hole as the loop it is. The exterior is
/// wound counter-clockwise and each hole clockwise, so the material lies on the
/// left of every directed edge; [`to_rings`] bridges the holes for a consumer
/// that needs simple rings (a `Boundary`, an extrusion).
///
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct Shape {
    /// The outer ring, counter-clockwise.
    pub outline: Ring,
    /// Each interior ring, clockwise.
    pub holes: Vec<Ring>,
}

impl Shape {
    /// A shape from its exterior ring, with no holes.
    #[must_use]
    pub fn new(outline: Ring) -> Shape {
        Shape {
            outline: positive(&outline),
            holes: Vec::new(),
        }
    }

    /// Every ring, the exterior first.
    pub fn rings(&self) -> impl Iterator<Item = &Ring> {
        std::iter::once(&self.outline).chain(self.holes.iter())
    }

    /// The shape as simple rings, holes bridged into their exterior.
    #[must_use]
    pub fn to_rings(&self) -> Vec<Ring> {
        from_multi(MultiPolygon::new(vec![polygon_of(self)]))
    }

    /// Whether `point` lies in the shape's material.
    ///
    /// The rings are counted with the even-odd rule, which is how the outline
    /// and its holes compose: a point inside a hole crosses two rings, so it is
    /// outside the material. A point **on** a ring is not answered — a caller
    /// that cares asks [`on_boundary`](crate::select) first.
    ///
    #[must_use]
    pub fn contains(&self, point: [i32; 2]) -> bool {
        let mut inside = false;
        for ring in self.rings() {
            let count = ring.len();
            if count < 3 {
                continue;
            }
            let mut previous = count - 1;
            for index in 0..count {
                let [xi, yi] = ring[index];
                let [xj, yj] = ring[previous];
                if (yi > point[1]) != (yj > point[1]) {
                    let crossing = f64::from(xi)
                        + f64::from(point[1] - yi) * f64::from(xj - xi) / f64::from(yj - yi);
                    if f64::from(point[0]) < crossing {
                        inside = !inside;
                    }
                }
                previous = index;
            }
        }
        inside
    }
}

/// The signed twice-area of a ring, positive when it is wound
/// counter-clockwise.
#[must_use]
pub fn twice_area(ring: &Ring) -> i64 {
    let mut twice = 0i64;
    for index in 0..ring.len() {
        let next = (index + 1) % ring.len();
        twice += i64::from(ring[index][0]) * i64::from(ring[next][1])
            - i64::from(ring[next][0]) * i64::from(ring[index][1]);
    }
    twice
}

fn polygon_of(shape: &Shape) -> Polygon<f64> {
    let ring = |points: &Ring| {
        LineString::new(
            points
                .iter()
                .map(|point| Coord {
                    x: f64::from(point[0]),
                    y: f64::from(point[1]),
                })
                .collect(),
        )
    };
    Polygon::new(
        ring(&open_ring(&positive(&shape.outline))),
        shape
            .holes
            .iter()
            .map(|hole| ring(&open_ring(&negative(hole))))
            .collect(),
    )
}

/// `shapes` as a multi-polygon, each shape one polygon with its holes.
fn shapes_to_multi(shapes: &[Shape]) -> MultiPolygon<f64> {
    MultiPolygon::new(shapes.iter().map(polygon_of).collect())
}

/// Applies `op` to two regions, keeping each result polygon's holes apart.
///
/// [`combine`] is the same arithmetic for simple rings; this one keeps a hole a
/// hole instead of bridging it into its exterior, so a caller can ask a polygon
/// what its holes are and a second operation does not have to read a zero-width
/// slit back as geometry. Each operand is a **region**: both fill under the
/// non-zero rule, so overlapping polygons in one operand count as their union,
/// as KLayout's regions do.
///
#[must_use]
pub fn combine_shapes(a: &[Shape], b: &[Shape], op: Op) -> Vec<Shape> {
    let left = shapes_to_multi(a);
    let right = shapes_to_multi(b);
    let result = match op {
        Op::And => left.intersection_with_fill_rule(&right, FillRule::NonZero),
        // A union over many polygons must not be one overlay over the whole
        // set: see [`union_all`].
        Op::Or => {
            let mut polygons = left.0;
            polygons.extend(right.0);
            union_all(&polygons)
        }
        Op::Xor => left.xor_with_fill_rule(&right, FillRule::NonZero),
        Op::Not => left.difference_with_fill_rule(&right, FillRule::NonZero),
    };
    shapes_of_multi(result)
}

/// Every element's region on `layer` — boundaries and stroked paths — as shapes
/// with their holes kept, unioned into one non-zero region.
///
#[must_use]
pub fn shapes_on(rings: &[Ring]) -> Vec<Shape> {
    shapes_of_multi(union_all(&to_multi(rings).0))
}

/// `shapes` unioned with the `extra` rings, as shapes with holes kept.
///
/// The union a repair needs: adding a filler polygon to a region and getting the
/// region back, holes and all, without a `Component` in between.
///
#[must_use]
pub fn merge_shapes(shapes: &[Shape], extra: &[Ring]) -> Vec<Shape> {
    let mut polygons: Vec<Polygon<f64>> = shapes.iter().map(polygon_of).collect();
    polygons.extend(to_multi(extra).0);
    shapes_of_multi(union_all(&polygons))
}

/// `shapes` as simple rings, holes bridged into their exteriors.
///
#[must_use]
pub fn rings_of(shapes: &[Shape]) -> Vec<Ring> {
    let mut rings = Vec::new();
    for shape in shapes {
        rings.extend(shape.to_rings());
    }
    rings
}

/// `multi` as shapes, each exterior ring kept apart from its holes.
fn shapes_of_multi(multi: MultiPolygon<f64>) -> Vec<Shape> {
    let mut shapes = Vec::new();
    for polygon in multi {
        let outline = ring_of(&without_closing_point(polygon.exterior().0.clone()));
        if outline.len() < 3 {
            continue;
        }
        let holes: Vec<Ring> = polygon
            .interiors()
            .iter()
            .map(|interior| negative(&ring_of(&without_closing_point(interior.0.clone()))))
            .filter(|hole| hole.len() >= 3)
            .collect();
        shapes.push(Shape {
            outline: positive(&outline),
            holes,
        });
    }
    shapes
}

pub fn boundary_ring(boundary: &Boundary) -> Ring {
    boundary
        .xy
        .as_chunks::<2>()
        .0
        .iter()
        .map(|pair| [pair[0], pair[1]])
        .collect()
}

/// A ring without its closing point, for a ring that may carry one (an
/// imported boundary does), so `add_polygon` closes it exactly once.
pub fn open_ring(ring: &Ring) -> Ring {
    if ring.len() > 1 && ring.first() == ring.last() {
        ring[..ring.len() - 1].to_vec()
    } else {
        ring.clone()
    }
}

fn boundary_of((layer, datatype): Layer, ring: &Ring) -> Boundary {
    let mut xy: Vec<i32> = ring.iter().flatten().copied().collect();
    if ring.len() >= 3 {
        xy.extend_from_slice(&ring[0]);
    }
    Boundary {
        exact: None,
        elflags: None,
        plex: None,
        layer,
        datatype,
        xy,
        props: Vec::new(),
    }
}

/// `ring` wound counter-clockwise (positive area), so the `NonZero` fill rule
/// adds every polygon instead of cancelling an opposite winding.
fn positive(ring: &Ring) -> Ring {
    // An imported boundary may carry its closing point; drop it so the polygon
    // is one simple ring and geo does not see a degenerate sliver.
    let ring = open_ring(ring);
    let mut twice: i64 = 0;
    for index in 0..ring.len() {
        let next = (index + 1) % ring.len();
        twice += i64::from(ring[index][0]) * i64::from(ring[next][1])
            - i64::from(ring[next][0]) * i64::from(ring[index][1]);
    }
    if twice < 0 {
        ring.iter().rev().copied().collect()
    } else {
        ring
    }
}

fn to_multi(rings: &[Ring]) -> MultiPolygon<f64> {
    let polygons = rings
        .iter()
        .filter(|ring| ring.len() >= 3)
        .map(|ring| {
            let coords: Vec<Coord<f64>> = positive(ring)
                .iter()
                .map(|point| Coord {
                    x: f64::from(point[0]),
                    y: f64::from(point[1]),
                })
                .collect();
            Polygon::new(LineString::new(coords), Vec::new())
        })
        .collect();
    MultiPolygon::new(polygons)
}

/// Every polygon as one or more simple rings: a polygon without holes is its
/// exterior ring; a polygon with holes is triangulated, so the pieces have no
/// holes and survive another difference. KLayout merges either back to the
/// same region.
fn from_multi(multi: MultiPolygon<f64>) -> Vec<Ring> {
    // A polygon without a hole is its exterior ring; one with holes is the
    // exterior with each hole bridged in, or its
    // triangulation when no bridge is found.
    let mut rings = Vec::new();
    for polygon in multi {
        let exterior = ring_of(&without_closing_point(polygon.exterior().0.clone()));
        if polygon.interiors().is_empty() {
            rings.push(exterior);
            continue;
        }
        let holes: Vec<Ring> = polygon
            .interiors()
            .iter()
            .map(|interior| ring_of(&without_closing_point(interior.0.clone())))
            .filter(|hole| hole.len() >= 3)
            .collect();
        match link_holes(&exterior, &holes) {
            Some(linked) => rings.push(linked),
            // No valid bridge (a degenerate hole): fall back to a
            // triangulation, which always succeeds.
            None => triangulate(&exterior, &holes, &mut rings),
        }
    }
    rings
}

/// Bridges every hole into its exterior with a zero-width slit, as gdstk's
/// `link_holes`: one simple ring per polygon instead of a
/// triangle per three vertices. `None` when no bridge is found, so the caller
/// triangulates.
fn link_holes(exterior: &Ring, holes: &[Ring]) -> Option<Ring> {
    let mut contour = positive(exterior);
    if contour.len() < 3 {
        return None;
    }
    let mut holes: Vec<Ring> = holes.iter().map(negative).collect();
    // gdstk links holes from their minimum point, first to last.
    holes.sort_by_key(|hole| hole.iter().min().copied());

    for hole in holes {
        let (min_index, hole_min) = hole.iter().enumerate().min_by_key(|&(_, point)| *point)?;
        let hole_min = *hole_min;
        // The bridge leaves the contour on the edge just left of the hole's
        // minimum point, at the closest x on that edge.
        let n = contour.len();
        let mut closest: Option<usize> = None;
        let mut xnew = 0i32;
        for index in 0..n {
            let prev = contour[(index + n - 1) % n];
            let next = contour[index];
            let (py, ny) = (prev[1], next[1]);
            let hy = hole_min[1];
            if (ny <= hy && hy < py) || (py < hy && hy <= ny) {
                let temp = f64::from(prev[0] - next[0]) * f64::from(hy - ny) / f64::from(py - ny);
                let x = next[0] + temp.round() as i32;
                if (x > xnew || closest.is_none()) && x <= hole_min[0] {
                    xnew = x;
                    closest = Some(index);
                }
            } else if py == hy
                && ny == hy
                && ((next[0] <= hole_min[0] && hole_min[0] <= prev[0])
                    || (prev[0] <= hole_min[0] && hole_min[0] <= next[0]))
            {
                // A horizontal edge at the hole's height spans it.
                xnew = hole_min[0];
                closest = Some(index);
                break;
            }
        }
        let index = closest?;
        let p_closest = contour[(index + n - 1) % n];
        let p_new = [xnew, hole_min[1]];
        let rotated: Vec<[i32; 2]> = hole[min_index..]
            .iter()
            .chain(hole[..min_index].iter())
            .copied()
            .collect();
        let mut insert: Vec<[i32; 2]> = Vec::with_capacity(rotated.len() + 3);
        if p_new != p_closest {
            insert.push(p_new);
        }
        insert.extend_from_slice(&rotated);
        insert.push(hole_min);
        insert.push(p_new);
        contour.splice(index..index, insert);
    }
    Some(contour)
}

/// A polygon with holes as triangles, one per three vertices: the fallback when
/// [`link_holes`] finds no bridge.
fn triangulate(exterior: &Ring, holes: &[Ring], rings: &mut Vec<Ring>) {
    let mut vertices: Vec<f64> = Vec::new();
    for point in exterior {
        vertices.push(f64::from(point[0]));
        vertices.push(f64::from(point[1]));
    }
    let mut starts = Vec::new();
    for hole in holes {
        starts.push(vertices.len() / 2);
        for point in hole {
            vertices.push(f64::from(point[0]));
            vertices.push(f64::from(point[1]));
        }
    }
    match earcutr::earcut(&vertices, &starts, 2) {
        Ok(indices) => {
            for triangle in indices.as_chunks::<3>().0 {
                rings.push(
                    triangle
                        .iter()
                        .map(|&index| [vertices[2 * index] as i32, vertices[2 * index + 1] as i32])
                        .collect(),
                );
            }
        }
        Err(_) => rings.push(exterior.clone()),
    }
}

/// `ring` wound clockwise (negative area): a hole, for the bridge traversal.
fn negative(ring: &Ring) -> Ring {
    let mut reversed = positive(ring);
    reversed.reverse();
    reversed
}

fn ring_of(points: &[Coord<f64>]) -> Ring {
    points
        .iter()
        .map(|point| [round(point.x), round(point.y)])
        .collect()
}

fn without_closing_point(mut ring: Vec<Coord<f64>>) -> Vec<Coord<f64>> {
    if ring.len() > 1 && ring.first() == ring.last() {
        ring.pop();
    }
    ring
}

fn round(value: f64) -> i32 {
    value.round() as i32
}

fn boundary_ring_exact(boundary: &Boundary) -> Vec<[f64; 2]> {
    match boundary.exact_points() {
        Some(points) => points.to_vec(),
        None => boundary
            .xy
            .as_chunks::<2>()
            .0
            .iter()
            .map(|pair| [f64::from(pair[0]), f64::from(pair[1])])
            .collect(),
    }
}

fn open_ring_exact(ring: &[[f64; 2]]) -> Vec<[f64; 2]> {
    if ring.len() > 1 && ring.first() == ring.last() {
        ring[..ring.len() - 1].to_vec()
    } else {
        ring.to_vec()
    }
}

fn positive_exact(ring: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let ring = open_ring_exact(ring);
    let mut twice = 0.0f64;
    for index in 0..ring.len() {
        let next = (index + 1) % ring.len();
        twice += ring[index][0] * ring[next][1] - ring[next][0] * ring[index][1];
    }
    if twice < 0.0 {
        ring.into_iter().rev().collect()
    } else {
        ring
    }
}

fn negative_exact(ring: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut reversed = positive_exact(ring);
    reversed.reverse();
    reversed
}

fn merge_exact(rings: &[Vec<[f64; 2]>]) -> Vec<Vec<[f64; 2]>> {
    let polygons: Vec<Polygon<f64>> = rings
        .iter()
        .filter(|ring| ring.len() >= 3)
        .map(|ring| {
            let coords: Vec<Coord<f64>> = positive_exact(ring)
                .into_iter()
                .map(|point| Coord {
                    x: point[0],
                    y: point[1],
                })
                .collect();
            Polygon::new(LineString::new(coords), Vec::new())
        })
        .collect();
    from_multi_exact(union_all(&polygons))
}

fn from_multi_exact(multi: MultiPolygon<f64>) -> Vec<Vec<[f64; 2]>> {
    let mut rings = Vec::new();
    for polygon in multi {
        let exterior: Vec<[f64; 2]> = without_closing_point(polygon.exterior().0.clone())
            .into_iter()
            .map(|point| [point.x, point.y])
            .collect();
        if polygon.interiors().is_empty() {
            rings.push(exterior);
            continue;
        }
        let holes: Vec<Vec<[f64; 2]>> = polygon
            .interiors()
            .iter()
            .map(|interior| {
                without_closing_point(interior.0.clone())
                    .into_iter()
                    .map(|point| [point.x, point.y])
                    .collect::<Vec<_>>()
            })
            .filter(|hole| hole.len() >= 3)
            .collect();
        match link_holes_exact(&exterior, &holes) {
            Some(linked) => rings.push(linked),
            None => triangulate_exact(&exterior, &holes, &mut rings),
        }
    }
    rings
}

fn link_holes_exact(exterior: &[[f64; 2]], holes: &[Vec<[f64; 2]>]) -> Option<Vec<[f64; 2]>> {
    let mut contour = positive_exact(exterior);
    if contour.len() < 3 {
        return None;
    }
    let cmp_pt = |a: &[f64; 2], b: &[f64; 2]| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1]));
    let mut holes: Vec<Vec<[f64; 2]>> = holes.iter().map(|h| negative_exact(h)).collect();
    holes.sort_by(|a, b| {
        let ma = a.iter().min_by(|x, y| cmp_pt(x, y));
        let mb = b.iter().min_by(|x, y| cmp_pt(x, y));
        match (ma, mb) {
            (Some(pa), Some(pb)) => cmp_pt(pa, pb),
            _ => std::cmp::Ordering::Equal,
        }
    });

    for hole in holes {
        let (min_index, &hole_min) = hole
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| cmp_pt(a, b))?;
        let n = contour.len();
        let mut closest: Option<usize> = None;
        let mut xnew = 0.0f64;
        for index in 0..n {
            let prev = contour[(index + n - 1) % n];
            let next = contour[index];
            let (py, ny) = (prev[1], next[1]);
            let hy = hole_min[1];
            if (ny <= hy && hy < py) || (py < hy && hy <= ny) {
                let x = next[0] + (prev[0] - next[0]) * (hy - ny) / (py - ny);
                if (closest.is_none() || x > xnew) && x <= hole_min[0] {
                    xnew = x;
                    closest = Some(index);
                }
            } else if py == hy
                && ny == hy
                && ((next[0] <= hole_min[0] && hole_min[0] <= prev[0])
                    || (prev[0] <= hole_min[0] && hole_min[0] <= next[0]))
            {
                xnew = hole_min[0];
                closest = Some(index);
                break;
            }
        }
        let index = closest?;
        let p_closest = contour[(index + n - 1) % n];
        let p_new = [xnew, hole_min[1]];
        let rotated: Vec<[f64; 2]> = hole[min_index..]
            .iter()
            .chain(hole[..min_index].iter())
            .copied()
            .collect();
        let mut insert: Vec<[f64; 2]> = Vec::with_capacity(rotated.len() + 3);
        if p_new != p_closest {
            insert.push(p_new);
        }
        insert.extend_from_slice(&rotated);
        insert.push(hole_min);
        insert.push(p_new);
        contour.splice(index..index, insert);
    }
    Some(contour)
}

fn triangulate_exact(
    exterior: &[[f64; 2]],
    holes: &[Vec<[f64; 2]>],
    rings: &mut Vec<Vec<[f64; 2]>>,
) {
    let mut vertices: Vec<f64> = Vec::new();
    for point in exterior {
        vertices.push(point[0]);
        vertices.push(point[1]);
    }
    let mut starts = Vec::new();
    for hole in holes {
        starts.push(vertices.len() / 2);
        for point in hole {
            vertices.push(point[0]);
            vertices.push(point[1]);
        }
    }
    match earcutr::earcut(&vertices, &starts, 2) {
        Ok(indices) => {
            for triangle in indices.as_chunks::<3>().0 {
                rings.push(
                    triangle
                        .iter()
                        .map(|&index| [vertices[2 * index], vertices[2 * index + 1]])
                        .collect(),
                );
            }
        }
        Err(_) => rings.push(exterior.to_vec()),
    }
}

fn boundary_of_exact((layer, datatype): Layer, ring: &[[f64; 2]]) -> Boundary {
    let mut closed = ring.to_vec();
    if closed.len() >= 3 {
        closed.push(closed[0]);
    }
    let xy: Vec<i32> = closed
        .iter()
        .flat_map(|[x, y]| [round(*x), round(*y)])
        .collect();
    let off_grid = !closed
        .iter()
        .flatten()
        .all(|&value| (value - value.round()).abs() < 1e-6);
    Boundary {
        exact: off_grid.then_some(closed),
        elflags: None,
        plex: None,
        layer,
        datatype,
        xy,
        props: Vec::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The signed area of a set of simple rings (a ring per triangle sums to
    /// the region's area).
    fn rings_area(rings: &[Ring]) -> i64 {
        rings
            .iter()
            .map(|ring| {
                let mut sum = 0i64;
                for index in 0..ring.len() {
                    let [x1, y1] = ring[index];
                    let [x2, y2] = ring[(index + 1) % ring.len()];
                    sum += i64::from(x1) * i64::from(y2) - i64::from(x2) * i64::from(y1);
                }
                sum.abs() / 2
            })
            .sum()
    }

    /// A point-sampled circle, for a rounded annulus.
    fn circle(radius: f64, points: usize) -> Vec<[i32; 2]> {
        (0..points)
            .map(|index| {
                let angle = std::f64::consts::TAU * index as f64 / points as f64;
                [
                    (radius * angle.cos()).round() as i32,
                    (radius * angle.sin()).round() as i32,
                ]
            })
            .collect()
    }

    #[test]
    fn combine_produces_every_operation() {
        let a = vec![vec![[0, 0], [1000, 0], [1000, 1000], [0, 1000]]];
        let b = vec![vec![[500, 500], [1500, 500], [1500, 1500], [500, 1500]]];
        assert_eq!(rings_area(&combine(&a, &b, Op::And)), 250_000);
        assert_eq!(rings_area(&combine(&a, &b, Op::Or)), 1_750_000);
        assert_eq!(rings_area(&combine(&a, &b, Op::Xor)), 1_500_000);
        assert_eq!(rings_area(&combine(&a, &b, Op::Not)), 750_000);
    }

    #[test]
    fn size_shapes_grows_and_shrinks() {
        let shapes = shapes_on(&[vec![[0, 0], [1000, 0], [1000, 1000], [0, 1000]]]);
        let grown = size_shapes(&shapes, [100.0, 100.0], Corner::Miter(MITER_LIMIT));
        assert_eq!(rings_area(&rings_of(&grown)), 1200 * 1200);
        let shrunk = size_shapes(&shapes, [-100.0, -100.0], Corner::Miter(MITER_LIMIT));
        assert_eq!(rings_area(&rings_of(&shrunk)), 800 * 800);
    }

    #[test]
    fn size_shapes_takes_each_axis_its_own_distance() {
        let shapes = shapes_on(&[vec![[0, 0], [1000, 0], [1000, 1000], [0, 1000]]]);
        let sized = size_shapes(&shapes, [100.0, 200.0], Corner::Miter(MITER_LIMIT));
        assert_eq!(rings_area(&rings_of(&sized)), 1200 * 1400);

        let shrunk = size_shapes(&shapes, [-100.0, -50.0], Corner::Miter(MITER_LIMIT));
        assert_eq!(rings_area(&rings_of(&shrunk)), 800 * 900);
    }

    #[test]
    fn size_shapes_meets_a_corner_with_the_treatment_asked_for() {
        let triangle = shapes_on(&[vec![[0, 0], [10_000, 0], [0, 10_000]]]);
        let area =
            |corner: Corner| rings_area(&rings_of(&size_shapes(&triangle, [500.0; 2], corner)));
        let miter = area(Corner::Miter(MITER_LIMIT));
        let bevel = area(Corner::Bevel);
        let round = area(Corner::Round);
        // A miter bulges past the corner, an arc less than that, and a flat cut
        // is the chord between them: the triangle grows by the same distance
        // three times and the three areas are ordered.
        assert!(
            miter > round,
            "a miter holds more than an arc: {miter} vs {round}"
        );
        assert!(
            round > bevel,
            "an arc holds more than a flat cut: {round} vs {bevel}"
        );
        assert!(bevel > 50_000_000, "the triangle grows, it does not vanish");
    }

    #[test]
    fn size_shapes_keeps_a_hole_a_hole() {
        let plate = shapes_on(&[vec![[0, 0], [10_000, 0], [10_000, 10_000], [0, 10_000]]]);
        let hole = vec![[4000, 4000], [6000, 4000], [6000, 6000], [4000, 6000]];
        let holed = combine_shapes(&plate, &shapes_on(std::slice::from_ref(&hole)), Op::Not);
        assert_eq!(
            holed[0].holes.len(),
            1,
            "the plate has a hole to begin with"
        );
        let shrunk = size_shapes(&holed, [-1000.0, -1000.0], Corner::Miter(MITER_LIMIT));
        assert_eq!(shrunk.len(), 1);
        assert_eq!(shrunk[0].holes.len(), 1, "the hole grows with the shrink");
        assert_eq!(rings_area(&rings_of(&shrunk)), 8000 * 8000 - 4000 * 4000);
    }

    #[test]
    fn combine_normalizes_overlapping_operands() {
        // Two overlapping boundaries in one operand are its **union**, not an
        // even-odd cancellation: `and`/`xor`/`not` must agree with the merged
        // region.
        let a = vec![
            vec![[0, 0], [1000, 0], [1000, 1000], [0, 1000]],
            vec![[500, 500], [1500, 500], [1500, 1500], [500, 1500]],
        ];
        let union = vec![vec![
            [0, 0],
            [1000, 0],
            [1000, 500],
            [1500, 500],
            [1500, 1500],
            [500, 1500],
            [500, 1000],
            [0, 1000],
        ]];
        assert_eq!(rings_area(&combine(&a, &union, Op::And)), 1_750_000);
        assert_eq!(rings_area(&combine(&a, &union, Op::Xor)), 0);
        assert_eq!(rings_area(&combine(&a, &union, Op::Not)), 0);
        assert_eq!(rings_area(&combine(&union, &a, Op::Not)), 0);
        assert_eq!(rings_area(&combine(&a, &union, Op::Or)), 1_750_000);
    }

    #[test]
    fn combine_reduces_a_hole_to_simple_rings() {
        let outer = vec![vec![[0, 0], [1000, 0], [1000, 1000], [0, 1000]]];
        let inner = vec![vec![[250, 250], [750, 250], [750, 750], [250, 750]]];
        let rings = combine(&outer, &inner, Op::Not);
        assert_eq!(rings_area(&rings), 1_000_000 - 250_000);
        assert_eq!(rings.len(), 1, "the hole is bridged, not triangulated");
        assert!(rings.iter().all(|ring| ring.len() >= 3));
    }

    #[test]
    fn bridge_links_a_round_annulus() {
        // Like `ring_single_heater`'s waveguide: one bridged ring, not a fan of
        // triangles.
        let rings = combine(&[circle(5000.0, 128)], &[circle(3000.0, 128)], Op::Not);
        assert_eq!(rings.len(), 1, "one bridged ring, not 126 triangles");
        let expected = std::f64::consts::PI * (5000.0f64.powi(2) - 3000.0f64.powi(2));
        let area = rings_area(&rings) as f64;
        assert!(
            (area - expected).abs() / expected < 0.01,
            "the annulus area, within the 128-gon's rounding: {area} against {expected}"
        );
    }

    #[test]
    fn buffering_a_bridged_hole_does_not_open_a_slit() {
        let outer = vec![[0, 0], [1000, 0], [1000, 1000], [0, 1000]];
        let inner = vec![[250, 250], [750, 250], [750, 750], [250, 750]];
        let bridged = combine(
            std::slice::from_ref(&outer),
            std::slice::from_ref(&inner),
            Op::Not,
        );
        let polygon = Polygon::new(
            LineString::from(
                outer
                    .iter()
                    .map(|p| (f64::from(p[0]), f64::from(p[1])))
                    .collect::<Vec<_>>(),
            ),
            vec![LineString::from(
                inner
                    .iter()
                    .map(|p| (f64::from(p[0]), f64::from(p[1])))
                    .collect::<Vec<_>>(),
            )],
        );
        for distance in [-100.0, 100.0] {
            let expected = from_multi(
                polygon.buffer_with_style(BufferStyle::new(distance).line_join(SIZE_JOIN)),
            );
            let actual = buffer(&bridged, distance);
            assert_eq!(
                rings_area(&actual),
                rings_area(&expected),
                "a zero-width hole bridge is not a physical edge at buffer {distance}"
            );
        }
    }

    #[test]
    fn buffer_expands_and_shrinks() {
        let a = vec![vec![[0, 0], [1000, 0], [1000, 1000], [0, 1000]]];
        assert!(rings_area(&buffer(&a, 100.0)) > 1_000_000);
        assert!(rings_area(&buffer(&a, -100.0)) < 1_000_000);
    }

    #[test]
    fn a_closed_ring_is_merged_open() {
        // An imported boundary carries its closing point; `union_rings` must
        // drop it rather than see a degenerate sliver.
        let square = |n: i32| vec![[0, 0], [n, 0], [n, n], [0, n], [0, 0]];
        assert_eq!(rings_area(&union_rings(&[square(1000)])), 1_000_000);
        assert_eq!(
            rings_area(&union_rings(&[square(1000), square(1000)])),
            1_000_000,
            "a coincident duplicate counts once"
        );
    }

    #[test]
    fn merge_elements_exact_welds_on_grid_t_junction() {
        let mut elements = vec![
            Element::Boundary(boundary_of(
                (1, 0),
                &vec![[0, -1250], [5500, -1250], [5500, 1250], [0, 1250]],
            )),
            Element::Boundary(boundary_of(
                (1, 0),
                &vec![[-10000, -500], [0, -500], [0, 500], [-10000, 500]],
            )),
        ];
        merge_elements_exact(&mut elements, None);
        assert_eq!(elements.len(), 1);
        let Element::Boundary(merged) = &elements[0] else {
            panic!("expected boundary");
        };
        assert_eq!(merged.exact, None);
        assert_eq!(
            rings_area(&[open_ring(&boundary_ring(merged))]),
            5500 * 2500 + 10000 * 1000
        );
    }

    #[test]
    fn merge_elements_exact_preserves_fractional_points() {
        let a = boundary_of_exact(
            (1, 0),
            &[[0.0, 0.0], [1000.4, 0.0], [1000.4, 500.0], [0.0, 500.0]],
        );
        let b = boundary_of_exact(
            (1, 0),
            &[
                [1000.4, 0.0],
                [2000.4, 0.0],
                [2000.4, 500.0],
                [1000.4, 500.0],
            ],
        );
        let mut elements = vec![Element::Boundary(a), Element::Boundary(b)];
        merge_elements_exact(&mut elements, None);
        assert_eq!(elements.len(), 1);
        let Element::Boundary(merged) = &elements[0] else {
            panic!("expected boundary");
        };
        let exact = merged
            .exact_points()
            .expect("fractional exact points kept after merge");
        let max_x = exact
            .iter()
            .map(|point| point[0])
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((max_x - 2000.4).abs() < 1e-6, "max_x={max_x}");
    }
}
