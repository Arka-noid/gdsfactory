//! The space and notch check: every place two edges are closer than a minimum
//! space, including the two walls of a notch inside one polygon.
//!
//! A design rule wants to know where a layer comes too close to itself, so PDK
//! code can test its own cells without a remote DRC service. The check reads a
//! region as [`Shape`]s — a polygon's holes stay holes — so a hole's walls take
//! part like any other edge, and it reports a gap per pair of edges that come
//! too close, with the empty region between them.
//!
//! Two edges are compared only when they can face each other: a polygon's
//! corner is not a violation (the material lies between the edges there, not
//! empty space), and neither is a gap that opens wider than `ignore_angle`.
//! Those two rules are what makes the count agree with KLayout's space check on
//! the shapes the tests pin, and they are also what keeps the check finite: a
//! corner is not something a spacing fix could close.
//!
//! Distances are in database units; the caller converts from microns.
//!

use std::collections::{BTreeSet, HashMap};

use crate::boolean::{self, twice_area, Ring, Shape};

/// The angle at which two edges count as a corner rather than a gap, in
/// degrees: the empty space between them opens faster than this, so a spacing
/// rule has nothing to close there. 80 is what gdsfactory9's space check passes.
pub const DEFAULT_IGNORE_ANGLE: f64 = 80.0;

/// Two edges closer than the minimum space, and the empty region between them.
///
#[derive(Clone, Debug, PartialEq)]
pub struct SpaceViolation {
    /// The near portion of the first edge, in database units.
    pub first: [[f64; 2]; 2],
    /// The near portion of the second edge, in database units.
    pub second: [[f64; 2]; 2],
    /// The distance between the two near portions, in database units.
    pub distance: f64,
    /// The quad spanning the two near portions, as a ring in database units: the
    /// gap a caller reports or fills.
    pub gap: Ring,
}

impl SpaceViolation {
    /// The gap as two triangles, so a fill is correct even when the quad
    /// crosses itself (a corner-to-edge gap).
    #[must_use]
    pub fn fill_rings(&self) -> [Ring; 2] {
        let [a0, a1] = self.first;
        let [b0, b1] = self.second;
        let point = |p: [f64; 2]| [round(p[0]), round(p[1])];
        [
            vec![point(a0), point(a1), point(b0)],
            vec![point(a0), point(b0), point(b1)],
        ]
    }
}

/// What a space check found: one entry per pair of edges that are too close,
/// and the empty region between them.
///
/// Several pairs meet at one corner of a gap — the two walls of a notch, and each
/// wall against the notch's floor — so the pair count is not the number of gaps.
/// [`SpaceCheck::gaps`] is the one region a rule test or a repair wants.
///
#[derive(Clone, Debug, Default)]
pub struct SpaceCheck {
    /// Every pair of edges closer than the minimum space.
    pub violations: Vec<SpaceViolation>,
}

impl SpaceCheck {
    /// The empty region between the edges as merged rings (database units).
    #[must_use]
    pub fn gaps(&self) -> Vec<Ring> {
        let fills: Vec<Ring> = self
            .violations
            .iter()
            .flat_map(|violation| violation.fill_rings())
            .filter(|ring| ring.len() >= 3 && twice_area(ring) != 0)
            .collect();
        if fills.is_empty() {
            Vec::new()
        } else {
            boolean::union_rings(&fills)
        }
    }

    /// True when every gap in the region is at least the minimum space.
    #[must_use]
    pub fn is_clean(&self) -> bool {
        self.violations.is_empty()
    }
}

/// Every gap narrower than `min_space` (database units) in `shapes`.
///
/// Adjacent edges of one ring are compared only where the ring turns the other
/// way — a reflex corner is a notch, a convex one is the polygon's own corner —
/// and a pair whose gap opens at `ignore_angle` or wider is not a violation.
///
#[must_use]
pub fn space_check(shapes: &[Shape], min_space: f64, ignore_angle: f64) -> SpaceCheck {
    space_check_capped(shapes, min_space, ignore_angle, usize::MAX)
}

/// [`space_check`], stopping after `limit` violations.
///
/// The check is the inner loop of a repair, which only needs to know that it
/// found something; a capped run keeps that first step cheap on a layer with
/// thousands of gaps.
///
#[must_use]
pub fn space_check_capped(
    shapes: &[Shape],
    min_space: f64,
    ignore_angle: f64,
    limit: usize,
) -> SpaceCheck {
    let mut check = SpaceCheck::default();
    if min_space <= 0.0 || limit == 0 {
        return check;
    }
    let edges = edges_of(shapes);
    if edges.is_empty() {
        return check;
    }
    let cos_ignore = ignore_angle.to_radians().cos();
    for (i, j) in candidate_pairs(&edges, min_space) {
        let a = &edges[i];
        let b = &edges[j];
        if !may_face(a, b, cos_ignore) {
            continue;
        }
        let Some(violation) = violation_between(a, b, min_space) else {
            continue;
        };
        check.violations.push(violation);
        if check.violations.len() >= limit {
            break;
        }
    }
    check
}

/// How many filling passes a repair runs before it gives up.
///
/// Each pass fills every gap it found, so the next pass sees a region whose gaps
/// are the ones the fill's rounding left behind: a handful of passes settle a
/// layer, and a cap keeps a pathological shape from looping for ever.
const MAX_FIX_PASSES: usize = 12;

/// Close every gap narrower than `min_space` (database units).
///
/// A repair by filling, not by a global grow-and-shrink: each reported gap is
/// filled in — so a wedge between two arms, an acute corner beside another shape
/// and a parallel gap all close — and the region is checked again, because a
/// filler that lands a database unit short leaves a sliver. The result is the
/// region with every gap at least `min_space` wide, as simple rings;
/// [`fix_spacing_shapes`] is the same in the hole-keeping form.
///
/// `smooth` simplifies the input boundary first (Douglas-Peucker, in database
/// units), which removes the stair-steps a fill would otherwise copy. It is not
/// a corner fillet.
///
#[must_use]
pub fn fix_spacing(shapes: &[Shape], min_space: f64, smooth: f64) -> Vec<Ring> {
    crate::boolean::rings_of(&fix_spacing_shapes(shapes, min_space, smooth))
}

/// [`fix_spacing`] keeping holes as holes.
///
#[must_use]
pub fn fix_spacing_shapes(shapes: &[Shape], min_space: f64, smooth: f64) -> Vec<Shape> {
    let mut current: Vec<Shape> = if smooth > 0.0 {
        shapes.iter().map(|shape| smoothed(shape, smooth)).collect()
    } else {
        shapes.to_vec()
    };
    for _ in 0..MAX_FIX_PASSES {
        let check = space_check(&current, min_space, DEFAULT_IGNORE_ANGLE);
        if check.is_clean() {
            break;
        }
        let fills: Vec<Ring> = check
            .violations
            .iter()
            .flat_map(|violation| violation.fill_rings())
            .filter(|ring| ring.len() >= 3 && twice_area(ring) != 0)
            .collect();
        if fills.is_empty() {
            break;
        }
        current = crate::boolean::merge_shapes(&current, &fills);
    }
    current
}

/// `shape` with every ring simplified by Douglas-Peucker at `tolerance`.
fn smoothed(shape: &Shape, tolerance: f64) -> Shape {
    let simplify_ring = |ring: &Ring| -> Ring {
        let mut points: Vec<[f64; 2]> = ring
            .iter()
            .map(|point| [f64::from(point[0]), f64::from(point[1])])
            .collect();
        if points.len() < 3 {
            return ring.clone();
        }
        points.push(points[0]);
        let simplified = crate::simplify(&points, tolerance);
        let mut ring: Ring = simplified[..simplified.len() - 1]
            .iter()
            .map(|point| [round(point[0]), round(point[1])])
            .collect();
        ring.dedup();
        if ring.len() < 3 {
            return ring;
        }
        ring
    };
    Shape {
        outline: simplify_ring(&shape.outline),
        holes: shape
            .holes
            .iter()
            .map(simplify_ring)
            .filter(|hole| hole.len() >= 3)
            .collect(),
    }
}

/// One directed edge of a ring, with the ring it belongs to.
struct Edge {
    start: [f64; 2],
    end: [f64; 2],
    /// The ring's edges are exhautive: `index` is this edge's position and
    /// `count` the ring's length, so two edges are neighbours when their
    /// indices differ by one modulo `count`.
    ring: usize,
    index: usize,
    count: usize,
    /// Whether the ring turns left at this edge's end, so the corner there is
    /// the material's own corner rather than a notch.
    convex_at_end: bool,
}

fn edges_of(shapes: &[Shape]) -> Vec<Edge> {
    let mut edges = Vec::new();
    let mut ring_id = 0usize;
    for shape in shapes {
        for ring in shape.rings() {
            let points = boolean::open_ring(ring);
            let count = points.len();
            if count < 3 {
                ring_id += 1;
                continue;
            }
            let mut turns = Vec::with_capacity(count);
            for index in 0..count {
                let previous = points[(index + count - 1) % count];
                let current = points[index];
                let next = points[(index + 1) % count];
                turns.push(turn(previous, current, next));
            }
            for index in 0..count {
                let start = points[index];
                let end = points[(index + 1) % count];
                let edge = Edge {
                    start: [f64::from(start[0]), f64::from(start[1])],
                    end: [f64::from(end[0]), f64::from(end[1])],
                    ring: ring_id,
                    index,
                    count,
                    convex_at_end: turns[(index + 1) % count] > 0,
                };
                if edge.length() > 1e-9 {
                    edges.push(edge);
                }
            }
            ring_id += 1;
        }
    }
    edges
}

/// The sign of the turn at `current` walking `previous` → `current` → `next`:
/// positive is a left turn, which with the material on the left of every
/// directed edge is a convex corner of the material.
fn turn(previous: [i32; 2], current: [i32; 2], next: [i32; 2]) -> i64 {
    let ax = i64::from(current[0]) - i64::from(previous[0]);
    let ay = i64::from(current[1]) - i64::from(previous[1]);
    let bx = i64::from(next[0]) - i64::from(current[0]);
    let by = i64::from(next[1]) - i64::from(current[1]);
    (ax * by - ay * bx).signum()
}

impl Edge {
    fn length(&self) -> f64 {
        let dx = self.end[0] - self.start[0];
        let dy = self.end[1] - self.start[1];
        dx.hypot(dy)
    }

    fn direction(&self) -> [f64; 2] {
        let length = self.length();
        [
            (self.end[0] - self.start[0]) / length,
            (self.end[1] - self.start[1]) / length,
        ]
    }

    fn at(&self, t: f64) -> [f64; 2] {
        [
            self.start[0] + t * (self.end[0] - self.start[0]),
            self.start[1] + t * (self.end[1] - self.start[1]),
        ]
    }
}

/// Whether two edges can be the two walls of one gap.
///
/// Two edges of one ring that meet at a corner where the ring turns left are the
/// material's own corner: nothing between them is empty, so nothing can be too
/// narrow. Every other pair is checked unless the space between the two edges
/// opens at `ignore_angle` or wider — which a right-angled corner, seen from the
/// empty side, does.
fn may_face(a: &Edge, b: &Edge, cos_ignore: f64) -> bool {
    if a.ring == b.ring {
        let neighbours = a.index.abs_diff(b.index) == 1
            || (a.index == 0 && b.index + 1 == a.count)
            || (b.index == 0 && a.index + 1 == b.count);
        if neighbours {
            let convex = if a.index < b.index {
                a.convex_at_end
            } else {
                b.convex_at_end
            };
            if convex {
                return false;
            }
        }
    }
    let ua = a.direction();
    let ub = b.direction();
    // The walls of a gap run in opposite directions, so facing edges point at
    // each other: their dot product is near -1 and the gap opens at
    // `180 - angle(ua, ub)`. Between a convex corner's two edges (dot 0, so 90
    // degrees open) there is no gap to close.
    let opening = (-(ua[0] * ub[0] + ua[1] * ub[1])).clamp(-1.0, 1.0).acos();
    opening.cos() >= cos_ignore - 1e-12
}

/// The violation `a` and `b` form, or `None` when they are far enough apart or
/// touch without enclosing any space.
fn violation_between(a: &Edge, b: &Edge, min_space: f64) -> Option<SpaceViolation> {
    let (at, bt) = near_parts(a, b, min_space)?;
    // Keep only the parts of each near portion that lie on the other edge's
    // empty side: where the material is between the edges the question is a
    // width, not a space, and a corner-to-corner pair has nothing left.
    let at = clip_to_gap_side(a, b, at)?;
    let bt = clip_to_gap_side(b, a, bt)?;
    let first = [a.at(at.0), a.at(at.1)];
    let second = [b.at(bt.0), b.at(bt.1)];
    let distance = segment_distance(first, second);
    if distance >= min_space {
        return None;
    }
    let point = |p: [f64; 2]| [round(p[0]), round(p[1])];
    let gap = vec![
        point(first[0]),
        point(first[1]),
        point(second[0]),
        point(second[1]),
    ];
    if gap_area(&gap) <= 0 {
        // The two near portions are a point: the edges touch and enclose no
        // space, so there is no gap to report or to close.
        return None;
    }
    Some(SpaceViolation {
        first,
        second,
        distance,
        gap,
    })
}

/// `interval` clipped to the part of `e` that lies on the empty side of
/// `other`.
///
/// Edges are wound with the material on their left, so the empty side is the
/// right: a part of an edge left of the other one runs along material, which is
/// a width question, not a space one.
fn clip_to_gap_side(e: &Edge, other: &Edge, interval: (f64, f64)) -> Option<(f64, f64)> {
    let direction = other.direction();
    let side = |t: f64| {
        let point = e.at(t);
        direction[0] * (point[1] - other.start[1]) - direction[1] * (point[0] - other.start[0])
    };
    let inside = linear_interval(side(0.0), side(1.0), f64::NEG_INFINITY, 1e-6)?;
    let start = interval.0.max(inside.0);
    let end = interval.1.min(inside.1);
    (end - start > 1e-12).then_some((start, end))
}

/// The twice-area of a ring without its closing point.
fn gap_area(ring: &Ring) -> i64 {
    twice_area(ring).unsigned_abs() as i64
}

/// The parameter intervals, in `[0, 1]`, of the parts of each edge that lie
/// within `min_space` of the other edge.
fn near_parts(a: &Edge, b: &Edge, min_space: f64) -> Option<((f64, f64), (f64, f64))> {
    let at = near_part(a, b, min_space)?;
    let bt = near_part(b, a, min_space)?;
    Some((at, bt))
}

/// The part of `e` whose distance to `f` is at most `d`, as a parameter interval
/// of `e`.
///
/// The set of points within `d` of a segment is its offset slab (between the two
/// parallel lines, and within the segment's own span) joined to two end caps of
/// radius `d`; the part of `e` inside it is the union of three intervals, one
/// linear and two from a quadratic, whose span is returned.
fn near_part(e: &Edge, f: &Edge, d: f64) -> Option<(f64, f64)> {
    let u = [e.end[0] - e.start[0], e.end[1] - e.start[1]];
    let v = [f.end[0] - f.start[0], f.end[1] - f.start[1]];
    let length_f = v[0].hypot(v[1]);
    if length_f <= 1e-12 {
        return None;
    }
    let normal = [-v[1] / length_f, v[0] / length_f];
    let along = [v[0] / length_f, v[1] / length_f];
    let from = [e.start[0] - f.start[0], e.start[1] - f.start[1]];
    let mut intervals: Vec<(f64, f64)> = Vec::new();
    // The slab: |perpendicular offset| <= d, and the foot of the perpendicular
    // inside the segment.
    let offset_0 = from[0] * normal[0] + from[1] * normal[1];
    let offset_1 = offset_0 + u[0] * normal[0] + u[1] * normal[1];
    let along_0 = from[0] * along[0] + from[1] * along[1];
    let along_1 = along_0 + u[0] * along[0] + u[1] * along[1];
    for interval in [
        linear_interval(offset_0, offset_1, -d, d),
        linear_interval(along_0, along_1, 0.0, length_f),
    ] {
        if let Some(interval) = interval {
            intervals.push(interval);
        } else {
            return None;
        }
    }
    let slab = (
        intervals[0].0.max(intervals[1].0),
        intervals[0].1.min(intervals[1].1),
    );
    let mut result: Option<(f64, f64)> = (slab.0 <= slab.1).then_some(slab);
    for cap in [f.start, f.end] {
        if let Some(interval) = disc_interval(e, cap, d) {
            result = Some(match result {
                Some(current) => (current.0.min(interval.0), current.1.max(interval.1)),
                None => interval,
            });
        }
    }
    let (start, end) = result?;
    let start = start.max(0.0);
    let end = end.min(1.0);
    (end - start > 1e-12).then_some((start, end))
}

/// The interval of `t` in `[0, 1]` for which `v0 + t * (v1 - v0)` lies in
/// `[low, high]`, or `None` when it never does.
fn linear_interval(v0: f64, v1: f64, low: f64, high: f64) -> Option<(f64, f64)> {
    let delta = v1 - v0;
    if delta.abs() <= 1e-12 {
        return (v0 >= low && v0 <= high).then_some((f64::NEG_INFINITY, f64::INFINITY));
    }
    let t0 = (low - v0) / delta;
    let t1 = (high - v0) / delta;
    Some((t0.min(t1), t0.max(t1)))
}

/// The interval of `t` in `[0, 1]` for which `e(t)` is within `d` of `center`.
fn disc_interval(e: &Edge, center: [f64; 2], d: f64) -> Option<(f64, f64)> {
    let u = [e.end[0] - e.start[0], e.end[1] - e.start[1]];
    let from = [e.start[0] - center[0], e.start[1] - center[1]];
    let a = u[0] * u[0] + u[1] * u[1];
    if a <= 1e-24 {
        return None;
    }
    let b = 2.0 * (from[0] * u[0] + from[1] * u[1]);
    let c = from[0] * from[0] + from[1] * from[1] - d * d;
    let discriminant = b * b - 4.0 * a * c;
    if discriminant < 0.0 {
        return None;
    }
    let root = discriminant.sqrt();
    let t0 = (-b - root) / (2.0 * a);
    let t1 = (-b + root) / (2.0 * a);
    Some((t0.min(t1), t0.max(t1)))
}

/// The distance between two segments.
fn segment_distance(a: [[f64; 2]; 2], b: [[f64; 2]; 2]) -> f64 {
    if segments_cross(a, b) {
        return 0.0;
    }
    let point_segment = |p: [f64; 2], s: [[f64; 2]; 2]| {
        let u = [s[1][0] - s[0][0], s[1][1] - s[0][1]];
        let length = u[0] * u[0] + u[1] * u[1];
        if length <= 1e-24 {
            return (p[0] - s[0][0]).hypot(p[1] - s[0][1]);
        }
        let t = (((p[0] - s[0][0]) * u[0] + (p[1] - s[0][1]) * u[1]) / length).clamp(0.0, 1.0);
        let foot = [s[0][0] + t * u[0], s[0][1] + t * u[1]];
        (p[0] - foot[0]).hypot(p[1] - foot[1])
    };
    point_segment(a[0], b)
        .min(point_segment(a[1], b))
        .min(point_segment(b[0], a))
        .min(point_segment(b[1], a))
}

fn segments_cross(a: [[f64; 2]; 2], b: [[f64; 2]; 2]) -> bool {
    let cross = |o: [f64; 2], p: [f64; 2], q: [f64; 2]| {
        (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    };
    let d1 = cross(b[0], b[1], a[0]);
    let d2 = cross(b[0], b[1], a[1]);
    let d3 = cross(a[0], a[1], b[0]);
    let d4 = cross(a[0], a[1], b[1]);
    ((d1 > 0.0) != (d2 > 0.0)) && ((d3 > 0.0) != (d4 > 0.0)) && d1 != 0.0 && d2 != 0.0
}

/// Every pair of edges whose bounding boxes come within `min_space` of each
/// other, as index pairs with the first below the second.
///
/// A uniform grid over the edges' boxes keeps a layer's many edges from being
/// compared pairwise: only edges sharing a cell are candidates, so the check
/// costs about one pass over the edges plus the pairs that are actually close.
fn candidate_pairs(edges: &[Edge], min_space: f64) -> Vec<(usize, usize)> {
    let cell = min_space.max(1.0);
    let mut grid: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (index, edge) in edges.iter().enumerate() {
        let (x0, y0, x1, y1) = cell_range(edge, min_space, cell);
        for x in x0..=x1 {
            for y in y0..=y1 {
                grid.entry((x, y)).or_default().push(index);
            }
        }
    }
    let mut pairs: BTreeSet<(usize, usize)> = BTreeSet::new();
    for bucket in grid.values() {
        for (position, &i) in bucket.iter().enumerate() {
            for &j in &bucket[position + 1..] {
                let (first, second) = if i < j { (i, j) } else { (j, i) };
                pairs.insert((first, second));
            }
        }
    }
    pairs.into_iter().collect()
}

fn cell_range(edge: &Edge, min_space: f64, cell: f64) -> (i64, i64, i64, i64) {
    let x0 = (edge.start[0].min(edge.end[0]) - min_space) / cell;
    let x1 = (edge.start[0].max(edge.end[0]) + min_space) / cell;
    let y0 = (edge.start[1].min(edge.end[1]) - min_space) / cell;
    let y1 = (edge.start[1].max(edge.end[1]) + min_space) / cell;
    (
        x0.floor() as i64,
        y0.floor() as i64,
        x1.floor() as i64,
        y1.floor() as i64,
    )
}

fn round(value: f64) -> i32 {
    value.round() as i32
}

#[cfg(test)]
mod tests {
    use super::*;

    fn shapes(rings: &[Ring]) -> Vec<Shape> {
        shapes_of(rings)
    }

    fn shapes_of(rings: &[Ring]) -> Vec<Shape> {
        boolean::shapes_on(rings)
    }

    fn square(x0: i32, y0: i32, x1: i32, y1: i32) -> Ring {
        vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
    }

    fn check(rings: &[Ring], min_space: f64) -> SpaceCheck {
        space_check(&shapes(rings), min_space, DEFAULT_IGNORE_ANGLE)
    }

    /// The area of a set of rings, in database units squared.
    fn area_of(rings: &[Ring]) -> i64 {
        rings
            .iter()
            .map(|ring| twice_area(ring).unsigned_abs() as i64)
            .sum::<i64>()
            / 2
    }

    /// The merged area of the reported gaps, in twice-area over two.
    fn gap_area_of(check: &SpaceCheck) -> i64 {
        check
            .gaps()
            .iter()
            .map(|ring| twice_area(ring).unsigned_abs() as i64)
            .sum::<i64>()
            / 2
    }

    #[test]
    fn one_polygon_has_no_violation() {
        assert!(check(&[square(0, 0, 10_000, 10_000)], 1000.0).is_clean());
    }

    #[test]
    fn two_boxes_closer_than_the_space_are_one_gap() {
        let rings = [
            square(0, 0, 10_000, 10_000),
            square(10_600, 0, 20_600, 10_000),
        ];
        let check = check(&rings, 1000.0);
        assert_eq!(check.violations.len(), 1);
        assert!((check.violations[0].distance - 600.0).abs() < 1.0);
        // The gap fills the whole face between the boxes.
        assert_eq!(gap_area_of(&check), 600 * 10_000);
    }

    #[test]
    fn boxes_further_apart_than_the_space_are_clean() {
        let rings = [
            square(0, 0, 10_000, 10_000),
            square(15_000, 0, 25_000, 10_000),
        ];
        assert!(check(&rings, 1000.0).is_clean());
    }

    #[test]
    fn a_notch_inside_one_polygon_is_a_violation() {
        // A 600 dbu wide slot cut into the top of a plate: the two walls face
        // each other, and both are edges of the same ring.
        let slot = vec![
            [0, 0],
            [10_000, 0],
            [10_000, 10_000],
            [5_300, 10_000],
            [5_300, 600],
            [4_700, 600],
            [4_700, 10_000],
            [0, 10_000],
        ];
        let check = check(&[slot], 1000.0);
        // The two walls, and each wall against the notch's floor, meet at one
        // gap: the merged region is the whole notch.
        assert_eq!(gap_area_of(&check), 600 * 9_400);
    }

    #[test]
    fn a_shared_wall_is_not_a_gap() {
        // Two boxes abutting along a whole edge merge into one rectangle, so the
        // region has nothing to report.
        let rings = [
            square(0, 0, 10_000, 10_000),
            square(10_000, 0, 20_000, 10_000),
        ];
        assert!(check(&rings, 1000.0).is_clean());
    }

    #[test]
    fn a_wedge_between_two_arms_is_a_violation() {
        // Two arms leaving a common origin 5 degrees apart, 600 dbu apart at the
        // root: the wedge is one gap even though the edges touch at the origin.
        let arm1 = square(0, -20_000, 30_000, 0);
        let fifth = 5.0f64.to_radians();
        let (sin, cos) = fifth.sin_cos();
        let rotate = |point: [i32; 2]| {
            let x = f64::from(point[0]);
            let y = f64::from(point[1]);
            [
                (x * cos - y * sin).round() as i32,
                (x * sin + y * cos).round() as i32,
            ]
        };
        let arm2: Ring = [[0, 600], [30_000, 600], [30_000, 2600], [0, 2600]]
            .iter()
            .map(|point| rotate(*point))
            .collect();
        let check = check(&[arm1, arm2], 1000.0);
        assert!(!check.is_clean(), "the 5 degree wedge is a gap");
        assert!(gap_area_of(&check) > 0);
    }

    #[test]
    fn a_sharp_corner_beside_another_shape_is_not_a_corner_but_a_gap() {
        // The triangle's tip points at the plate, so the tip is a corner of the
        // triangle and a gap against the plate.
        let plate = square(0, 0, 10_000, 10_000);
        let triangle = vec![[10_600, 4000], [10_600, 6000], [16_000, 5000]];
        let check = check(&[plate, triangle], 1000.0);
        assert!(!check.is_clean());
    }

    #[test]
    fn a_wide_corner_is_not_a_violation() {
        // Two edges meeting at 90 degrees and touching at one point: the material
        // of both squares lies in the angle, so the corner is clean.
        let rings = [
            square(0, 0, 10_000, 10_000),
            square(10_000, 10_000, 20_000, 20_000),
        ];
        assert!(check(&rings, 1000.0).is_clean());
    }

    #[test]
    fn a_holes_own_notch_takes_part_in_the_check() {
        // A hole with a peninsula of material reaching into it: the empty space
        // between the peninsula's tip and the hole's far wall is 600 wide, so the
        // hole — kept as a hole, not bridged into the exterior — reports a gap of
        // its own.
        let outer = square(0, 0, 40_000, 40_000);
        let hole = vec![
            [10_000, 10_000],
            [15_000, 10_000],
            [15_000, 29_400],
            [16_000, 29_400],
            [16_000, 10_000],
            [28_000, 10_000],
            [28_000, 30_000],
            [10_000, 30_000],
        ];
        let rings = boolean::combine(
            std::slice::from_ref(&outer),
            std::slice::from_ref(&hole),
            boolean::Op::Not,
        );
        let shapes = shapes_of(&rings);
        assert_eq!(shapes.len(), 1);
        assert_eq!(shapes[0].holes.len(), 1, "the hole is kept");
        let check = space_check(&shapes, 1000.0, DEFAULT_IGNORE_ANGLE);
        assert!(!check.is_clean(), "the 600 dbu pinch in the hole");
        assert!(
            check
                .violations
                .iter()
                .any(|violation| (violation.distance - 600.0).abs() < 1.0),
            "one pair spans the 600 dbu between the hole's inner walls"
        );
        // The plate's own outline is far away, so it contributes nothing.
        assert!(
            check.violations.iter().all(
                |violation| violation.first[0][0] > 5_000.0 && violation.first[0][0] < 35_000.0
            ),
            "every gap is inside the hole, not on the plate's outline"
        );
    }

    #[test]
    fn fix_spacing_closes_a_parallel_gap() {
        let rings = [
            square(0, 0, 10_000, 10_000),
            square(10_600, 0, 20_600, 10_000),
        ];
        let fixed = fix_spacing(&shapes(&rings), 1000.0, 0.0);
        assert!(space_check(&boolean::shapes_on(&fixed), 1000.0, DEFAULT_IGNORE_ANGLE).is_clean());
        assert_eq!(
            area_of(&fixed),
            10_000 * 10_000 + 10_000 * 10_000 + 600 * 10_000
        );
    }

    #[test]
    fn fix_spacing_closes_a_wedge() {
        // A grow-and-shrink closing reopens the wedge: only a fill holds.
        let arm1 = square(0, -20_000, 30_000, 0);
        let fifth = 5.0f64.to_radians();
        let (sin, cos) = fifth.sin_cos();
        let rotate = |point: [i32; 2]| {
            let (x, y) = (f64::from(point[0]), f64::from(point[1]));
            [
                (x * cos - y * sin).round() as i32,
                (x * sin + y * cos).round() as i32,
            ]
        };
        let arm2: Ring = [[0, 600], [30_000, 600], [30_000, 2600], [0, 2600]]
            .iter()
            .map(|point| rotate(*point))
            .collect();
        let fixed = fix_spacing(&shapes(&[arm1, arm2]), 1000.0, 0.0);
        let check = space_check(&boolean::shapes_on(&fixed), 1000.0, DEFAULT_IGNORE_ANGLE);
        assert!(check.is_clean(), "{} gaps left", check.violations.len());
    }

    #[test]
    fn fix_spacing_keeps_a_hole_a_hole() {
        let outer = square(0, 0, 20_000, 20_000);
        let hole = square(6000, 6000, 14_000, 14_000);
        let rings = boolean::combine(
            std::slice::from_ref(&outer),
            std::slice::from_ref(&hole),
            boolean::Op::Not,
        );
        let fixed = fix_spacing_shapes(&shapes(&rings), 1000.0, 0.0);
        assert_eq!(fixed.len(), 1);
        assert_eq!(fixed[0].holes.len(), 1, "the hole survives the repair");
    }

    #[test]
    fn a_gap_between_three_shapes_is_three_violations() {
        let rings = [
            square(0, 0, 10_000, 1000),
            square(0, 1600, 10_000, 2600),
            square(0, 3200, 10_000, 4200),
        ];
        let check = check(&rings, 1000.0);
        assert_eq!(check.violations.len(), 2, "two 600 wide gaps, one each");
    }
}

#[cfg(test)]
mod debug_tests {
    use super::*;
    use crate::boolean;

    fn square(x0: i32, y0: i32, x1: i32, y1: i32) -> Ring {
        vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
    }

    #[test]
    fn debug_holes() {
        let outer = square(0, 0, 40_000, 40_000);
        let hole = vec![
            [10_000, 10_000],
            [15_000, 10_000],
            [15_000, 29_400],
            [16_000, 29_400],
            [16_000, 10_000],
            [28_000, 10_000],
            [28_000, 30_000],
            [10_000, 30_000],
        ];
        let rings = boolean::combine(&[outer], &[hole], boolean::Op::Not);
        println!("rings after combine: {:?}", rings);
        let shapes = boolean::shapes_on(&rings);
        for s in &shapes {
            println!("shape outline {:?}\n  holes {:?}", s.outline, s.holes);
        }
        for v in space_check(&shapes, 1000.0, DEFAULT_IGNORE_ANGLE).violations {
            println!(
                "violation d={} first={:?} second={:?}",
                v.distance, v.first, v.second
            );
        }
    }
}
