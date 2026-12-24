//! Too tight stretches of a letter's cubics cut to sharp corners, within a proved distance of the
//! curve: main's `cad_geom::profile::cubic_cleanup_corners`, which scx has nothing for yet (its
//! `scx_profile::cubic_cleanup_chord` answers the hook case only).

use solidcraft_values::{Seg2, Vec2};

// A pair of outward-rounded coordinates. Every subdivision below encloses the
// exact restriction of the input cubic, including de Casteljau rounding.
#[derive(Clone, Copy)]
struct TextHullPoint(crate::interval::Interval, crate::interval::Interval);

impl TextHullPoint {
    fn point(p: Vec2) -> Self {
        Self(crate::interval::Interval::point(p.x), crate::interval::Interval::point(p.y))
    }
    fn add(self, b: Self) -> Self {
        Self(self.0.add(b.0), self.1.add(b.1))
    }
    fn sub(self, b: Self) -> Self {
        Self(self.0.sub(b.0), self.1.sub(b.1))
    }
    fn scale(self, s: crate::interval::Interval) -> Self {
        Self(self.0.mul(s), self.1.mul(s))
    }
    fn cross(self, b: Self) -> crate::interval::Interval {
        self.0.mul(b.1).sub(self.1.mul(b.0))
    }
    fn norm2(self) -> crate::interval::Interval {
        self.0.square().add(self.1.square())
    }
    fn mid(self) -> Vec2 {
        Vec2::new(self.0.lo * 0.5 + self.0.hi * 0.5, self.1.lo * 0.5 + self.1.hi * 0.5)
    }
}

fn text_hull_split(p: [TextHullPoint; 4], t: crate::interval::Interval) -> ([TextHullPoint; 4], [TextHullPoint; 4]) {
    let [a, b, c, d] = p;
    let mix = |a: TextHullPoint, b: TextHullPoint| a.scale(crate::interval::Interval::point(1.0).sub(t)).add(b.scale(t));
    let (ab, bc, cd) = (mix(a, b), mix(b, c), mix(c, d));
    let (abc, bcd) = (mix(ab, bc), mix(bc, cd));
    let m = mix(abc, bcd);
    ([a, ab, abc, m], [m, bcd, cd, d])
}

fn text_hull_box(p: [TextHullPoint; 4]) -> TextHullPoint {
    let [a, b, c, d] = p;
    TextHullPoint(a.0.hull(b.0).hull(c.0).hull(d.0), a.1.hull(b.1).hull(c.1).hull(d.1))
}

// Enclose the true bounding-box diagonal, rather than sizing the radius by text
// height or by a display polyline. Endpoints bound the box from inside; control
// hulls bound it from outside. Eight dyadic subdivisions tighten both bounds.
fn text_radius_threshold(p: [TextHullPoint; 4]) -> crate::interval::Interval {
    use crate::interval::Interval as I;
    let mut stack = vec![(p, 0_u8)];
    let mut outer = text_hull_box(p);
    let mut inner = text_hull_box(p);
    let mut first = true;
    while let Some((q, depth)) = stack.pop() {
        if depth < 8 {
            let (l, r) = text_hull_split(q, I::point(0.5));
            stack.push((r, depth + 1));
            stack.push((l, depth + 1));
        } else {
            let [a, _, _, b] = q;
            let h = text_hull_box(q);
            // Store minima of upper endpoint bounds and maxima of lower bounds
            // in an ordinary interval-shaped pair (it need not itself be ordered).
            let ends = TextHullPoint(I { lo: a.0.hi.min(b.0.hi), hi: a.0.lo.max(b.0.lo) }, I { lo: a.1.hi.min(b.1.hi), hi: a.1.lo.max(b.1.lo) });
            if first {
                outer = h;
                inner = ends;
                first = false;
            } else {
                outer = TextHullPoint(outer.0.hull(h.0), outer.1.hull(h.1));
                inner = TextHullPoint(
                    I { lo: inner.0.lo.min(ends.0.lo), hi: inner.0.hi.max(ends.0.hi) },
                    I { lo: inner.1.lo.min(ends.1.lo), hi: inner.1.hi.max(ends.1.hi) },
                );
            }
        }
    }
    let width = |o: I, i: I| I { lo: I::point(i.hi).sub(I::point(i.lo)).lo.max(0.0), hi: I::point(o.hi).sub(I::point(o.lo)).hi };
    let x = width(outer.0, inner.0);
    let y = width(outer.1, inner.1);
    x.square().add(y.square()).sqrt().div(I::point(10_000.0))
}

fn text_radius_terms(p: [TextHullPoint; 4], t: crate::interval::Interval) -> (crate::interval::Interval, crate::interval::Interval) {
    use crate::interval::Interval as I;
    let [a, b, c, d] = p;
    let (v0, v1, v2) = (b.sub(a).scale(I::point(3.0)), c.sub(b).scale(I::point(3.0)), d.sub(c).scale(I::point(3.0)));
    let u = I::point(1.0).sub(t);
    let v = v0.scale(u.square()).add(v1.scale(u.mul(t).scale(2.0))).add(v2.scale(t.square()));
    let (w0, w1) = (v1.sub(v0).scale(I::point(2.0)), v2.sub(v1).scale(I::point(2.0)));
    let w = w0.scale(u).add(w1.scale(t));
    let n = v.norm2();
    (n.mul(n).mul(n), v.cross(w).square())
}

fn text_hull_restrict(p: [TextHullPoint; 4], lo: f64, hi: f64) -> [TextHullPoint; 4] {
    use crate::interval::Interval as I;
    let (left, _) = text_hull_split(p, I::point(hi));
    if lo == 0.0 { left } else { text_hull_split(left, I::point(lo).div(I::point(hi))).1 }
}

fn text_retained_cubic(p: [TextHullPoint; 4], start: Vec2, end: Vec2, tolerance: f64) -> Option<Seg2> {
    use crate::interval::Interval as I;
    let [a, b, c, d] = p;
    let (p1, p2) = (b.mid(), c.mid());
    // Matching Bernstein coefficients bound the pointwise rounding error of
    // the retained restriction by the largest control-point error.
    let limit = I::point(tolerance).square();
    if [(a, start), (b, p1), (c, p2), (d, end)].into_iter().any(|(exact, rounded)| {
        let error = exact.sub(TextHullPoint::point(rounded)).norm2();
        !error.is_finite() || error.hi > limit.lo
    }) {
        return None;
    }
    Some(Seg2::Cubic { p0: start, p1, p2, p3: end })
}

/// How [`cubic_cleanup_corners`] replaces a stretch that is too tight.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TextCorner {
    /// The two tangents at its ends carried on to where they meet.
    Pointed,
    /// Its chord. A curve that hooks back at its end can pass the segment after it, and tangents
    /// carried on pass it too; the chord stays on the near side.
    Flat,
}

/// Replace certified enclosures of sub-minimum-radius portions of a text cubic
/// by sharp corners. `tolerance` is the caller's text height / 500, in model units.
/// Points within `join` of each other are one point to the caller: every piece made here has its
/// ends farther apart than that, a stretch being widened until it has, or the cubic is kept.
/// The radius minimum remains the kernel's true box diagonal / 10000 (unit span).
/// The segments in `others` (other contours, and the rest of this one that does not meet the
/// cubic) must have disjoint control boxes at every changed stretch.
/// No change, including subdivision, is returned without a proved bad interval.
/// Unresolved arithmetic, exhausted subdivision or an unproved deviation retains
/// the original cubic. Work is bounded by 8192 nodes, depth 24 and 256 expansion steps per range.
pub fn cubic_cleanup_corners(points: [Vec2; 4], tolerance: f64, join: f64, others: &[Vec<Seg2>], corner: TextCorner) -> Option<Vec<Seg2>> {
    use crate::interval::Interval as I;
    if !tolerance.is_finite() || tolerance <= 0.0 || !join.is_finite() || join < 0.0 || !points.iter().all(|p| p.x.is_finite() && p.y.is_finite()) {
        return None;
    }
    let [first_point, _, _, last_point] = points;
    let original = points.map(TextHullPoint::point);
    let threshold = text_radius_threshold(original).square();
    if !threshold.is_finite() || threshold.lo <= 0.0 {
        return None;
    }
    let mut stack = vec![(0.0, 1.0, 0_u8)];
    let mut ranges: Vec<(f64, f64, bool)> = Vec::new();
    let mut visits = 0;
    while let Some((lo, hi, depth)) = stack.pop() {
        visits += 1;
        if visits > 8192 {
            return None;
        }
        let (speed6, cross2) = text_radius_terms(original, I { lo, hi });
        let limit = threshold.mul(cross2);
        // Compare R² without division: zero curvature has infinite radius,
        // whereas a stationary point remains unresolved and is subdivided.
        if speed6.is_finite() && limit.is_finite() && speed6.lo > limit.hi {
            continue;
        }
        let bad = speed6.is_finite() && limit.is_finite() && speed6.hi < limit.lo;
        if bad || depth == 24 {
            if let Some(last) = ranges.last_mut()
                && last.1 == lo
            {
                last.1 = hi;
                last.2 |= bad;
            } else {
                ranges.push((lo, hi, bad));
            }
        } else {
            let mid = lo * 0.5 + hi * 0.5;
            stack.push((mid, hi, depth + 1));
            stack.push((lo, mid, depth + 1));
        }
    }
    if ranges.is_empty() || ranges.iter().any(|r| !r.2) {
        return None;
    }
    let join2 = I::point(join).square().hi;
    let apart = |a: TextHullPoint, b: TextHullPoint| a.sub(b).norm2().lo > join2;
    // A certified bad interval can be much narrower than the modelling scale:
    // its two shoulders would then collapse into one profile vertex. Enclose
    // it in a stretch whose endpoint separation is at least the radius minimum
    // and more than the joining distance.
    // The deviation and contour-clearance certificates below still apply to
    // the entire expanded stretch, not just to its bad-radius subset.
    let mut expanded: Vec<(f64, f64)> = Vec::new();
    for (mut lo, mut hi, _) in ranges {
        let mut separated = false;
        for _ in 0..256 {
            let [a, _, _, d] = text_hull_restrict(original, lo, hi);
            if d.sub(a).norm2().lo >= threshold.hi && apart(a, d) {
                separated = true;
                break;
            }
            let padding = (hi - lo) / 16.0;
            lo = (lo - padding).max(0.0);
            hi = (hi + padding).min(1.0);
        }
        if !separated {
            return None;
        }
        // What would be left of the cubic beside the stretch goes with it when its own ends
        // would join.
        let [a, _, _, d] = text_hull_restrict(original, lo, hi);
        if !apart(TextHullPoint::point(first_point), a) {
            lo = 0.0;
        }
        if !apart(d, TextHullPoint::point(last_point)) {
            hi = 1.0;
        }
        if let Some(last) = expanded.last_mut()
            && (lo <= last.1 || {
                let [_, _, _, before] = text_hull_restrict(original, last.0, last.1);
                !apart(before, a)
            })
        {
            last.1 = last.1.max(hi);
        } else {
            expanded.push((lo, hi));
        }
    }
    let mut out = Vec::new();
    let mut cursor = 0.0;
    let mut end = points.into_iter().next()?;
    for (lo, hi) in expanded {
        let [a, b, c, d] = text_hull_restrict(original, lo, hi);
        let (v, w) = (b.sub(a), d.sub(c));
        let determinant = v.cross(w);
        let start = if lo == cursor { end } else { a.mid() };
        // The cubic's own end stays exactly where it is: the midpoint of its enclosure can be
        // the next double, and the next segment starts at the original.
        let finish = if hi >= 1.0 { last_point } else { d.mid() };
        // Widened stretches that ran into each other can come round to where they began.
        let from = TextHullPoint::point(start);
        let to = TextHullPoint::point(finish);
        if !apart(from, to) {
            return None;
        }
        // Parallel tangents never meet, and a corner that would join one of its shoulders is
        // none: both leave the chord.
        let pointed = (corner == TextCorner::Pointed && !determinant.contains_zero())
            .then(|| a.add(v.scale(d.sub(a).cross(w).div(determinant))).mid())
            .filter(|c| {
                let c = TextHullPoint::point(*c);
                apart(from, c) && apart(c, to)
            });
        let corner_point = pointed.unwrap_or(finish);
        if ![start, corner_point, finish].iter().all(|p| p.x.is_finite() && p.y.is_finite()) {
            return None;
        }
        // All points of the original stretch lie in its Bezier control box.
        // Both replacement segments lie in the convex hull of their three
        // vertices. If the union box's diagonal <= tolerance, any point of
        // either set is within tolerance of every point of the other set.
        // This proves the Hausdorff bound in BOTH directions, and includes
        // interval subdivision error and rounding of the emitted vertices.
        let hull = text_hull_box([a, b, c, d]);
        let vertices = text_hull_box([
            TextHullPoint::point(start),
            TextHullPoint::point(corner_point),
            TextHullPoint::point(finish),
            TextHullPoint::point(finish),
        ]);
        let x = hull.0.hull(vertices.0);
        let y = hull.1.hull(vertices.1);
        let diagonal2 = I::point(x.hi).sub(I::point(x.lo)).square().add(I::point(y.hi).sub(I::point(y.lo)).square());
        if !diagonal2.is_finite() || diagonal2.hi > I::point(tolerance).square().lo {
            return None;
        }
        // Match hook cleanup's contour-clearance rule: no other contour's
        // control hull may meet the box enclosing the old and new stretch.
        for segment in others.iter().flatten() {
            let controls = match segment {
                Seg2::Line { a, b } => vec![*a, *b],
                Seg2::Cubic { p0, p1, p2, p3 } => vec![*p0, *p1, *p2, *p3],
                Seg2::Conic { a, apex, b, w } if *w > 0.0 => vec![*a, *apex, *b],
                _ => return None,
            };
            if !controls.iter().all(|p| p.x.is_finite() && p.y.is_finite()) {
                return None;
            }
            let min_x = controls.iter().fold(f64::INFINITY, |v, p| v.min(p.x));
            let max_x = controls.iter().fold(f64::NEG_INFINITY, |v, p| v.max(p.x));
            let min_y = controls.iter().fold(f64::INFINITY, |v, p| v.min(p.y));
            let max_y = controls.iter().fold(f64::NEG_INFINITY, |v, p| v.max(p.y));
            if !(max_x < x.lo || min_x > x.hi || max_y < y.lo || min_y > y.hi) {
                return None;
            }
        }
        if lo > cursor {
            out.push(text_retained_cubic(text_hull_restrict(original, cursor, lo), end, start, tolerance)?);
        }
        out.push(Seg2::Line { a: start, b: corner_point });
        if pointed.is_some() {
            out.push(Seg2::Line { a: corner_point, b: finish });
        }
        cursor = hi;
        end = finish;
    }
    if cursor < 1.0 {
        let [_, _, _, p3] = points;
        out.push(text_retained_cubic(text_hull_restrict(original, cursor, 1.0), end, p3, tolerance)?);
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Seg2Geom as _;
    use crate::vec_geom::Vec2Geom as _;

    #[test]
    fn text_curvature_corners_have_a_certified_height_bound() {
        // Our own narrow arch, monotone in x: at t=1/2, v=(0.015,0)
        // and a=(-0.06,-72), so R=0.015²/72=0.000003125.
        // Its box diagonal is >=12, hence the kernel minimum is >=0.0012.
        let points = [Vec2::ZERO, Vec2::new(12.0, 12.0), Vec2::new(0.02, 12.0), Vec2::new(12.0, 0.0)];
        for scale in [1.0, 4.0, 16.0] {
            let p = points.map(|p| p * scale);
            let tolerance = 12.0 * scale / 500.0;
            let result = cubic_cleanup_corners(p, tolerance, 1e-4, &[], TextCorner::Pointed).expect("certified corner");
            assert_eq!(result.first().unwrap().start(), p[0]);
            assert_eq!(result.last().unwrap().end(), p[3]);
            for (a, b) in result.iter().zip(result.iter().skip(1)) {
                assert_eq!(a.end(), b.start());
            }
            let lines: Vec<_> = result.iter().filter(|s| matches!(s, Seg2::Line { .. })).collect();
            assert_eq!(lines.len(), 2);
            // The two replacement segments fit in one box of diameter <=h/500.
            let a = lines[0].start();
            let corner = lines[0].end();
            let b = lines[1].end();
            assert_eq!(corner, lines[1].start());
            // The arch has exact box [0,12] x [0,9], diagonal 15.
            // Distinct shoulders must survive profile endpoint joining; the
            // radius minimum (15/10000) exceeds its 0.0001 mm join tolerance
            // at every scale in this fixture.
            assert!(a.dist(b) >= 0.0015 * scale);
            assert!(a.dist(b) <= tolerance && a.dist(corner) <= tolerance && b.dist(corner) <= tolerance);
            let original = Seg2::Cubic { p0: p[0], p1: p[1], p2: p[2], p3: p[3] };
            // Measured checks supplement the analytic, outward-rounded hull
            // certificate in the implementation; they do not make decisions.
            for i in 0..=200 {
                let q = original.point_at(f64::from(i) / 200.0);
                let distance = result.iter().map(|s| q.dist(s.point_at(s.closest_param(q)))).fold(f64::INFINITY, f64::min);
                assert!(distance <= tolerance);
            }
            for line in lines {
                for i in 0..=100 {
                    let q = line.point_at(f64::from(i) / 100.0);
                    assert!(q.dist(original.point_at(original.closest_param(q))) <= tolerance);
                }
            }
        }
    }

    #[test]
    fn text_curvature_cleanup_covers_both_ends_and_respects_other_contours() {
        let points = [Vec2::ZERO, Vec2::new(0.0001, 0.0), Vec2::new(12.0, 12.0), Vec2::new(12.0, 12.0001)];
        let cleaned = cubic_cleanup_corners(points, 0.06, 0.0, &[], TextCorner::Pointed).expect("both tight ends");
        assert_eq!(cleaned.iter().filter(|s| matches!(s, Seg2::Line { .. })).count(), 4);
        let arch = [Vec2::ZERO, Vec2::new(12.0, 12.0), Vec2::new(0.02, 12.0), Vec2::new(12.0, 0.0)];
        let nearby = vec![Seg2::Line { a: Vec2::new(5.9, 9.0), b: Vec2::new(6.1, 9.0) }];
        assert!(cubic_cleanup_corners(arch, 0.024, 1e-4, &[nearby], TextCorner::Pointed).is_none());
    }

    /// No piece is shorter than the distance the caller joins points at, in either form: the
    /// tight ends of the first curve lie within 1e-7 of its own ends, so its corners become
    /// chords, and the second is like a letter's top at the default 5 mm.
    #[test]
    fn text_curvature_corners_leave_no_piece_the_caller_would_join() {
        let curves = [
            [Vec2::ZERO, Vec2::new(0.0001, 0.0), Vec2::new(12.0, 12.0), Vec2::new(12.0, 12.0001)],
            [Vec2::new(2.5, 5.1), Vec2::new(2.525, 5.113), Vec2::new(1.6, 4.78), Vec2::new(1.605, 4.757)],
        ];
        let mut cut = 0;
        for points in curves {
            for scale in [0.5, 1.0, 2.0, 4.0] {
                for corner in [TextCorner::Pointed, TextCorner::Flat] {
                    let p = points.map(|p| p * scale);
                    let Some(pieces) = cubic_cleanup_corners(p, 0.02 * scale, 2e-4, &[], corner) else {
                        continue;
                    };
                    cut += 1;
                    assert_eq!(pieces.first().map(Seg2::start), Some(p[0]));
                    assert_eq!(pieces.last().map(Seg2::end), Some(p[3]));
                    for (a, b) in pieces.iter().zip(pieces.iter().skip(1)) {
                        assert_eq!(a.end(), b.start());
                    }
                    for s in &pieces {
                        assert!(s.start().dist(s.end()) > 2e-4, "{scale} {corner:?}: {s:?}");
                    }
                }
            }
        }
        assert!(cut >= 8, "{cut}");
    }

    /// Whatever is replaced, the pieces start and end at the cubic's own ends to the last bit, so
    /// they still meet the segments beside it.
    #[test]
    fn text_curvature_cleanup_keeps_the_cubics_own_ends() {
        let mut replaced = 0;
        let mut d = 16.0_f64;
        for _ in 0..64 {
            let points = [Vec2::new(24.0, 32.0), Vec2::new(24.0, 28.0), Vec2::new(12.0001, d), Vec2::new(12.0, d)];
            if let Some(pieces) = cubic_cleanup_corners(points, 0.024, 1e-4, &[], TextCorner::Pointed) {
                replaced += 1;
                assert_eq!(pieces.first().map(Seg2::start), Some(points[0]));
                assert_eq!(pieces.last().map(Seg2::end), Some(points[3]));
            }
            // The next double below.
            d = f64::from_bits(d.to_bits() - 1);
        }
        assert!(replaced > 0, "some end is tight enough to replace");
    }

    #[test]
    fn text_curvature_cleanup_keeps_ordinary_and_uncertified_cubics() {
        let arch = [Vec2::ZERO, Vec2::new(0.0, 12.0), Vec2::new(12.0, 12.0), Vec2::new(12.0, 0.0)];
        assert!(cubic_cleanup_corners(arch, 12.0 / 500.0, 1e-4, &[], TextCorner::Pointed).is_none());
        let tight = [Vec2::ZERO, Vec2::new(12.0, 12.0), Vec2::new(0.02, 12.0), Vec2::new(12.0, 0.0)];
        assert!(cubic_cleanup_corners(tight, 1e-12, 1e-4, &[], TextCorner::Pointed).is_none());
        assert!(cubic_cleanup_corners(tight, f64::NAN, 1e-4, &[], TextCorner::Pointed).is_none());
        let mut invalid = tight;
        invalid[1].x = f64::INFINITY;
        assert!(cubic_cleanup_corners(invalid, 0.024, 1e-4, &[], TextCorner::Pointed).is_none());
    }
}
