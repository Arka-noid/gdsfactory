//! Selecting shapes by how they relate to another region: interacting,
//! overlapping, touching and inside.
//!
//! A layout question is often "which of these shapes meet that layer" — the pads
//! over a keepout, the metal inside a ring, the polygons a via lands on. Asked one
//! shape at a time, as a boolean of that shape against the whole other layer, the
//! cost is one overlay per shape. Asked as a region it is one pass over both
//! regions' bounding boxes to propose the pairs that can meet, a segment or point
//! test on each of those pairs, and — for the one relation that is about a whole
//! region rather than a pair, [`Relation::Inside`] — a single overlay of the two
//! regions.
//!
//! The four relations are the selectors KLayout's `Region` offers, which is what
//! a port calls:
//!
//! - [`Relation::Interacting`]: the bounding boxes meet. A shape that comes close
//!   without meeting is not reported, and neither is a shape whose box is the only
//!   thing that meets.
//! - [`Relation::Overlapping`]: the shapes share **area**. Two rings that only
//!   touch enclose no area, so they are not overlapping — [`Relation::Touching`]
//!   is the selector for them.
//! - [`Relation::Touching`]: the shapes meet and share no area.
//! - [`Relation::Inside`]: every part of the shape lies within the other region,
//!   which two shapes of the other region abutting can satisfy together.
//!
//! Area and contact are decided by segment and point predicates on the integer
//! grid rather than by an overlay, so a pair costs its boundary's crossings and
//! not an intersection; only [`Relation::Inside`] needs an overlay, because
//! "inside the region" is not a property of one pair.
//!
//! Distances and coordinates are in database units; the caller converts.
//!

use std::collections::HashMap;

use crate::boolean::{self, Ring, Shape};

/// How a shape relates to another region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Relation {
    /// The bounding boxes meet.
    Interacting,
    /// The shapes share area.
    Overlapping,
    /// The shapes meet and share no area.
    Touching,
    /// Every part of the shape lies within the other region.
    Inside,
}

impl Relation {
    /// The relation `name` denotes, or `None` when it names none of them.
    #[must_use]
    pub fn parse(name: &str) -> Option<Relation> {
        match name {
            "interacting" => Some(Relation::Interacting),
            "overlapping" => Some(Relation::Overlapping),
            "touching" => Some(Relation::Touching),
            "inside" => Some(Relation::Inside),
            _ => None,
        }
    }
}

/// A box: its lower-left and upper-right corners.
type Box2 = ([i32; 2], [i32; 2]);

/// The box of one ring, or `None` for a ring too short to have one.
fn ring_box(ring: &Ring) -> Option<Box2> {
    let first = *ring.first()?;
    let mut low = first;
    let mut high = first;
    for point in ring {
        low[0] = low[0].min(point[0]);
        low[1] = low[1].min(point[1]);
        high[0] = high[0].max(point[0]);
        high[1] = high[1].max(point[1]);
    }
    Some((low, high))
}

/// The box of a shape: its outline's, which holds every hole.
fn shape_box(shape: &Shape) -> Option<Box2> {
    ring_box(&shape.outline)
}

fn boxes_meet(a: Box2, b: Box2) -> bool {
    a.0[0] <= b.1[0] && b.0[0] <= a.1[0] && a.0[1] <= b.1[1] && b.0[1] <= a.1[1]
}

/// How many cells a shape may cover before it is indexed against every query
/// instead: a shape spanning the whole layer would otherwise be written into
/// every bucket of it.
const MAX_CELLS_PER_SHAPE: i64 = 256;

/// Shapes indexed by the cells their bounding boxes cover.
///
/// The cell is the mean shape's extent, so a bucket holds a handful of shapes:
/// finer and every shape covers many cells, coarser and a query meets them all.
///
struct Index {
    cell: f64,
    buckets: HashMap<(i64, i64), Vec<usize>>,
    /// The shapes too large to bucket.
    spanning: Vec<usize>,
    boxes: Vec<Option<Box2>>,
}

impl Index {
    fn new(shapes: &[Shape]) -> Index {
        let boxes: Vec<Option<Box2>> = shapes.iter().map(shape_box).collect();
        let cell = cell_size(&boxes);
        let mut buckets: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        let mut spanning = Vec::new();
        for (index, box_) in boxes.iter().enumerate() {
            let Some(box_) = box_ else { continue };
            let range = cell_range(*box_, cell);
            if (range.2 - range.0 + 1) * (range.3 - range.1 + 1) > MAX_CELLS_PER_SHAPE {
                spanning.push(index);
                continue;
            }
            for x in range.0..=range.2 {
                for y in range.1..=range.3 {
                    buckets.entry((x, y)).or_default().push(index);
                }
            }
        }
        Index {
            cell,
            buckets,
            spanning,
            boxes,
        }
    }

    /// The shapes whose box meets `box_`, each once.
    fn near(&self, box_: Box2) -> Vec<usize> {
        let range = cell_range(box_, self.cell);
        let mut found = self.spanning.clone();
        for x in range.0..=range.2 {
            for y in range.1..=range.3 {
                if let Some(bucket) = self.buckets.get(&(x, y)) {
                    found.extend(bucket);
                }
            }
        }
        found.sort_unstable();
        found.dedup();
        found.retain(|&index| self.boxes[index].is_some_and(|other| boxes_meet(other, box_)));
        found
    }
}

fn cell_size(boxes: &[Option<Box2>]) -> f64 {
    let mut total = 0.0;
    let mut count = 0usize;
    for box_ in boxes.iter().flatten() {
        let width = f64::from(box_.1[0] - box_.0[0]).max(1.0);
        let height = f64::from(box_.1[1] - box_.0[1]).max(1.0);
        total += width * height;
        count += 1;
    }
    if count == 0 {
        1.0
    } else {
        (total / count as f64).sqrt().max(1.0)
    }
}

fn cell_range(box_: Box2, cell: f64) -> (i64, i64, i64, i64) {
    (
        (f64::from(box_.0[0]) / cell).floor() as i64,
        (f64::from(box_.0[1]) / cell).floor() as i64,
        (f64::from(box_.1[0]) / cell).floor() as i64,
        (f64::from(box_.1[1]) / cell).floor() as i64,
    )
}

/// The shapes of `shapes` that relate to `other` by `relation`.
///
/// `other` is one region, read as a whole: a shape is `inside` when the region
/// as a whole holds it, even where that takes two of the region's shapes
/// together.
///
#[must_use]
pub fn select(shapes: &[Shape], other: &[Shape], relation: Relation) -> Vec<Shape> {
    if shapes.is_empty() || other.is_empty() {
        return Vec::new();
    }
    match relation {
        Relation::Interacting => {
            let index = Index::new(other);
            shapes
                .iter()
                .filter(|shape| shape_box(shape).is_some_and(|box_| !index.near(box_).is_empty()))
                .cloned()
                .collect()
        }
        Relation::Overlapping => {
            let index = Index::new(other);
            shapes
                .iter()
                .filter(|shape| {
                    shape_box(shape).is_some_and(|box_| {
                        let near = nearby(other, &index, box_);
                        interior_meets(shape, &near)
                    })
                })
                .cloned()
                .collect()
        }
        Relation::Touching => {
            let index = Index::new(other);
            shapes
                .iter()
                .filter(|shape| touches(shape, other, &index))
                .cloned()
                .collect()
        }
        Relation::Inside => {
            // "Inside the region" is not a pair property: a shape can be held by
            // two of the region's shapes that abut, and each of them alone can
            // miss it. One overlay of the region minus the other gives the part
            // of the region that is not inside, and a shape inside shares no
            // area with that.
            let outside = boolean::combine_shapes(shapes, other, boolean::Op::Not);
            if outside.is_empty() {
                return shapes.to_vec();
            }
            let index = Index::new(&outside);
            shapes
                .iter()
                .filter(|shape| {
                    shape_box(shape).is_some_and(|box_| {
                        let near = nearby(&outside, &index, box_);
                        !interior_meets(shape, &near)
                    })
                })
                .cloned()
                .collect()
        }
    }
}

/// The shapes of `region` near `box_`, as references.
fn nearby<'a>(region: &'a [Shape], index: &Index, box_: Box2) -> Vec<&'a Shape> {
    index.near(box_).into_iter().map(|i| &region[i]).collect()
}

/// A shape that meets the other region, and shares no area with any of it.
fn touches(shape: &Shape, other: &[Shape], index: &Index) -> bool {
    let Some(box_) = shape_box(shape) else {
        return false;
    };
    let mut meets = false;
    for candidate in nearby(other, index, box_) {
        if interior_meets(shape, &[candidate]) {
            return false;
        }
        if closures_meet(shape, candidate) {
            meets = true;
        }
    }
    meets
}

/// Whether any part of `shape`'s interior lies in the interior of `region` —
/// whether the two share area.
///
/// The interior of a polygon lies in the interior of another when a vertex of
/// either is inside the other, or when their boundaries cross: with no crossing
/// each boundary stays wholly inside or wholly outside the other, so a shared
/// area puts one polygon's vertices inside the other. That is what makes the
/// test a handful of predicates instead of an overlay.
///
fn interior_meets(shape: &Shape, region: &[&Shape]) -> bool {
    if region.is_empty() {
        return false;
    }
    for ring in shape.rings() {
        for point in ring {
            if region.iter().any(|other| strictly_inside(other, *point)) {
                return true;
            }
        }
        for (start, end) in ring_edges(ring) {
            for other in region {
                for other_ring in other.rings() {
                    for (other_start, other_end) in ring_edges(other_ring) {
                        if segments_cross((start, end), (other_start, other_end)) {
                            return true;
                        }
                    }
                }
            }
        }
    }
    region.iter().any(|other| {
        other
            .rings()
            .any(|ring| ring.iter().any(|point| strictly_inside(shape, *point)))
    }) || coincides(shape, region)
        || region.iter().any(|other| coincides(other, &[shape]))
}

/// Whether every ring of `shape` lies on `region`'s boundary.
///
/// Two regions whose boundaries are the same have the same material, and every
/// vertex of either is a contact rather than an interior point, so the vertex
/// test above cannot see them. A region whose boundary coincides with the
/// shape's and crosses it nowhere is that shape's material.
///
fn coincides(shape: &Shape, region: &[&Shape]) -> bool {
    shape.rings().all(|ring| {
        ring.len() >= 3
            && ring
                .iter()
                .all(|point| region.iter().any(|other| on_boundary(other, *point)))
    })
}

/// Whether the two shapes' closures meet anywhere: they cross, they touch, or
/// one holds the other.
fn closures_meet(a: &Shape, b: &Shape) -> bool {
    for ring in a.rings() {
        for (start, end) in ring_edges(ring) {
            for other_ring in b.rings() {
                for (other_start, other_end) in ring_edges(other_ring) {
                    if segments_meet((start, end), (other_start, other_end)) {
                        return true;
                    }
                }
            }
        }
    }
    a.rings()
        .any(|ring| ring.iter().any(|point| covers(b, *point)))
        || b.rings()
            .any(|ring| ring.iter().any(|point| covers(a, *point)))
}

/// Whether `point` is in `shape`'s material or on one of its rings.
fn covers(shape: &Shape, point: [i32; 2]) -> bool {
    shape.contains(point) || on_boundary(shape, point)
}

/// Whether `point` is in `shape`'s material, and not on its boundary: a point on
/// the boundary is a contact, which is not a shared area.
fn strictly_inside(shape: &Shape, point: [i32; 2]) -> bool {
    shape.contains(point) && !on_boundary(shape, point)
}

/// Whether `point` lies on one of `shape`'s rings.
#[must_use]
pub fn on_boundary(shape: &Shape, point: [i32; 2]) -> bool {
    shape
        .rings()
        .any(|ring| ring_edges(ring).any(|(start, end)| on_segment(start, end, point)))
}

/// The edges of a ring, each an ordered pair of endpoints.
fn ring_edges(ring: &Ring) -> impl Iterator<Item = ([i32; 2], [i32; 2])> + '_ {
    let count = ring.len();
    (0..count).map(move |index| (ring[index], ring[(index + 1) % count]))
}

/// The sign of the turn at `c` walking `a` → `b` → `c`, in exact arithmetic:
/// positive to the left, negative to the right, zero on the line.
fn orient(a: [i32; 2], b: [i32; 2], c: [i32; 2]) -> i128 {
    let abx = i128::from(b[0]) - i128::from(a[0]);
    let aby = i128::from(b[1]) - i128::from(a[1]);
    let acx = i128::from(c[0]) - i128::from(a[0]);
    let acy = i128::from(c[1]) - i128::from(a[1]);
    abx * acy - aby * acx
}

/// Whether `point` lies on the segment `a`–`b`.
fn on_segment(a: [i32; 2], b: [i32; 2], point: [i32; 2]) -> bool {
    orient(a, b, point) == 0
        && point[0] >= a[0].min(b[0])
        && point[0] <= a[0].max(b[0])
        && point[1] >= a[1].min(b[1])
        && point[1] <= a[1].max(b[1])
}

/// Whether the two segments cross through each other, each one's endpoints
/// strictly on opposite sides of the other.
fn segments_cross(a: ([i32; 2], [i32; 2]), b: ([i32; 2], [i32; 2])) -> bool {
    let (a0, a1) = a;
    let (b0, b1) = b;
    let d1 = orient(b0, b1, a0);
    let d2 = orient(b0, b1, a1);
    let d3 = orient(a0, a1, b0);
    let d4 = orient(a0, a1, b1);
    (d1 > 0) != (d2 > 0) && d1 != 0 && d2 != 0 && (d3 > 0) != (d4 > 0) && d3 != 0 && d4 != 0
}

/// Whether the two segments meet anywhere, an endpoint on the other or a
/// collinear overlap included.
fn segments_meet(a: ([i32; 2], [i32; 2]), b: ([i32; 2], [i32; 2])) -> bool {
    if segments_cross(a, b) {
        return true;
    }
    on_segment(b.0, b.1, a.0)
        || on_segment(b.0, b.1, a.1)
        || on_segment(a.0, a.1, b.0)
        || on_segment(a.0, a.1, b.1)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(x0: i32, y0: i32, x1: i32, y1: i32) -> Ring {
        vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
    }

    fn shapes(rings: &[Ring]) -> Vec<Shape> {
        boolean::shapes_on(rings)
    }

    fn count(rings: &[Ring], other: &[Ring], relation: Relation) -> usize {
        select(&shapes(rings), &shapes(other), relation).len()
    }

    #[test]
    fn a_shape_that_shares_area_overlaps() {
        let rings = [square(0, 0, 10_000, 10_000)];
        let other = [square(5_000, 5_000, 15_000, 15_000)];
        assert_eq!(count(&rings, &other, Relation::Overlapping), 1);
        assert_eq!(count(&rings, &other, Relation::Touching), 0);
        assert_eq!(count(&rings, &other, Relation::Inside), 0);
    }

    #[test]
    fn shapes_that_only_touch_are_touching_not_overlapping() {
        let rings = [square(0, 0, 10_000, 10_000)];
        let other = [square(10_000, 0, 20_000, 10_000)];
        assert_eq!(count(&rings, &other, Relation::Overlapping), 0);
        assert_eq!(count(&rings, &other, Relation::Interacting), 1);
        assert_eq!(count(&rings, &other, Relation::Touching), 1);
    }

    #[test]
    fn shapes_that_touch_at_a_corner_are_touching() {
        let rings = [square(0, 0, 10_000, 10_000)];
        let other = [square(10_000, 10_000, 20_000, 20_000)];
        assert_eq!(count(&rings, &other, Relation::Touching), 1);
        assert_eq!(count(&rings, &other, Relation::Overlapping), 0);
    }

    #[test]
    fn a_gap_of_one_unit_is_neither_touching_nor_interacting() {
        let rings = [square(0, 0, 10_000, 10_000)];
        let other = [square(10_001, 0, 20_000, 10_000)];
        for relation in [Relation::Interacting, Relation::Touching] {
            assert_eq!(count(&rings, &other, relation), 0, "{relation:?}");
        }
    }

    #[test]
    fn a_shape_whose_box_meets_but_whose_material_does_not_interacts_only() {
        // An L: its box reaches into the corner its material leaves empty, so a
        // box test is not a contact test, and the report says which is which.
        let ell = vec![
            [0, 0],
            [20_000, 0],
            [20_000, 5_000],
            [5_000, 5_000],
            [5_000, 20_000],
            [0, 20_000],
        ];
        let in_the_gap = [square(10_000, 10_000, 12_000, 12_000)];
        assert_eq!(count(&in_the_gap, &[ell.clone()], Relation::Interacting), 1);
        assert_eq!(count(&in_the_gap, &[ell.clone()], Relation::Touching), 0);
        assert_eq!(count(&in_the_gap, &[ell], Relation::Overlapping), 0);
    }

    #[test]
    fn a_hole_is_not_inside_the_region() {
        let outer = square(0, 0, 20_000, 20_000);
        let hole = square(5_000, 5_000, 15_000, 15_000);
        let region = boolean::combine(
            std::slice::from_ref(&outer),
            std::slice::from_ref(&hole),
            boolean::Op::Not,
        );
        let in_hole = [square(8_000, 8_000, 12_000, 12_000)];
        let in_material = [square(1_000, 1_000, 4_000, 4_000)];
        assert_eq!(count(&in_hole, &region, Relation::Inside), 0);
        assert_eq!(count(&in_material, &region, Relation::Inside), 1);
        // The shape inside the hole is inside the *plate*, which was removed.
        assert_eq!(count(&in_hole, &[outer], Relation::Inside), 1);
    }

    #[test]
    fn two_shapes_of_the_other_region_hold_one_shape_together() {
        // Neither half holds the shape alone: `inside` is a property of the
        // region, not of a pair.
        let halves = [
            square(0, 0, 10_000, 10_000),
            square(10_000, 0, 20_000, 10_000),
        ];
        let across = [square(4_000, 2_000, 16_000, 8_000)];
        assert_eq!(count(&across, &halves, Relation::Inside), 1);
        assert_eq!(
            count(&across, std::slice::from_ref(&halves[0]), Relation::Inside),
            0
        );
    }

    #[test]
    fn a_shape_that_leaves_the_region_is_not_inside() {
        let rings = [square(0, 0, 10_000, 10_000)];
        let other = [square(2_000, 2_000, 8_000, 8_000)];
        assert_eq!(count(&rings, &other, Relation::Inside), 0);
        assert_eq!(count(&other, &rings, Relation::Inside), 1);
    }

    #[test]
    fn a_shape_sharing_the_boundary_is_inside() {
        let rings = [square(0, 0, 10_000, 10_000)];
        let other = [square(0, 0, 10_000, 10_000)];
        assert_eq!(count(&rings, &other, Relation::Inside), 1);
        assert_eq!(count(&rings, &other, Relation::Overlapping), 1);
        assert_eq!(count(&rings, &other, Relation::Touching), 0);
    }

    #[test]
    fn two_shapes_overlapping_in_a_plus_share_area() {
        // Neither rectangle holds a vertex of the other, and their boundaries
        // cross: the overlap is real all the same.
        let horizontal = [square(0, 2_000, 6_000, 4_000)];
        let vertical = [square(2_000, 0, 4_000, 6_000)];
        assert_eq!(count(&horizontal, &vertical, Relation::Overlapping), 1);
        assert_eq!(count(&horizontal, &vertical, Relation::Touching), 0);
        assert_eq!(count(&horizontal, &vertical, Relation::Inside), 0);
    }

    #[test]
    fn many_shapes_are_selected_by_the_grid() {
        // Two rows of small squares, one row a unit clear of the other layer.
        let pitch = 4_000;
        let mut rings = Vec::new();
        let mut other = Vec::new();
        for index in 0..64 {
            let x = index * pitch;
            rings.push(square(x, 0, x + 1_000, 1_000));
            other.push(square(x, 1_001, x + 1_000, 2_001));
        }
        let selected = select(&shapes(&rings), &shapes(&other), Relation::Touching);
        assert!(selected.is_empty(), "a one-unit gap is not a contact");
        for index in 0..64 {
            let x = index * pitch;
            other.push(square(x + 1_000, 0, x + 2_000, 1_000));
        }
        let selected = select(&shapes(&rings), &shapes(&other), Relation::Touching);
        assert_eq!(selected.len(), 64);
    }
}
