//! The kernel's derivative-aware numbers and their record-vector conversion.

pub use solidcraft_kernel::services::constraint::{Dual, Num, V};

#[cfg(test)]
pub use solidcraft_kernel::services::constraint::N;

/// A constant solver vector from a point or direction.
pub fn of<T: Num>(p: solidcraft_values::Vec3) -> V<T> {
    V::of([p.x, p.y, p.z])
}

/// The side a line-to-plane dimension drives, allowing 1e-9 mm of rounding.
pub fn plane_reversed(start: V<f64>, end: V<f64>, normal: V<f64>) -> bool {
    let run = end - start;
    run.dot(normal) < -1e-9 * run.len().max(1.0)
}

// Main's 3D sketch residuals (`cad_geom::constraint`, #32195 and the 3D sketch fillet) that the
// kernel's dual numbers (scx's `wire::num`) do not have yet, on the same numbers, operation for
// operation. Candidates for scx_sketch::wire::num.
use solidcraft_kernel::services::constraint::{circumcenter, plane_distance, point_on_circle, point_on_line, unit, weight};

/// Signed distance of `m` from the perpendicular bisector plane of `s` and `e`:
/// `(m - (s + e) / 2) · unit(e - s)`. Zero holds a 3-point arc's through-point centered
/// between its ends, removing its slide along the circle without changing the circle.
pub fn arc_midpoint<T: Num>(s: V<T>, m: V<T>, e: V<T>) -> T {
    let chord = e - s;
    let mid = (s + e).scale(T::num(0.5));
    (m - mid).dot(unit(chord))
}

/// Residuals for a line from `start` to `end` perpendicular to a plane with unit `normal`:
/// `unit(end - start) x normal`, weighed by line length.
pub fn perpendicular_to_plane<T: Num>(start: V<T>, end: V<T>, normal: V<T>) -> [T; 3] {
    let u = end - start;
    unit(u).cross(normal).scale(weight(u.len())).xyz()
}

/// Residuals for an infinite line `(a, b)` coplanar with and tangent to the circle through
/// `(c0, c1, c2)`.
pub fn line_tangent_to_circle<T: Num>(a: V<T>, b: V<T>, c0: V<T>, c1: V<T>, c2: V<T>) -> [T; 3] {
    let center = circumcenter(c0, c1, c2);
    let n = unit((c1 - c0).cross(c2 - c0));
    let r = (c0 - center).len();
    let u = unit(b - a);
    [
        (a - center).dot(n),
        (b - center).dot(n),
        (center - a).cross(u).len() - r,
    ]
}

/// Residuals for a line end `near` lying on the circle through `(c0, c1, c2)` with the line
/// `near -> far` tangent to that circle at `near`.
pub fn line_end_tangent_to_circle<T: Num>(
    near: V<T>,
    far: V<T>,
    c0: V<T>,
    c1: V<T>,
    c2: V<T>,
) -> [T; 4] {
    let center = circumcenter(c0, c1, c2);
    let n = unit((c1 - c0).cross(c2 - c0));
    let [h, radial] = point_on_circle(near, c0, c1, c2);
    let dir = far - near;
    let (u, w) = (unit(dir), weight(dir.len()));
    [h, radial, u.dot(n) * w, u.dot(unit(near - center)) * w]
}

/// Residuals for an end `near` (with adjacent point `far`) lying on the infinite line
/// `(la, lb)` and leaving along it.
pub fn direction_tangent_to_line<T: Num>(near: V<T>, far: V<T>, la: V<T>, lb: V<T>) -> [T; 6] {
    let on_line = point_on_line(near, la, lb);
    let dir = far - near;
    let align = unit(dir)
        .cross(unit(lb - la))
        .scale(weight(dir.len()))
        .xyz();
    [
        on_line[0], on_line[1], on_line[2], align[0], align[1], align[2],
    ]
}

/// Unit tangent direction of the circular arc `(s, m, e)` at its start (`arc_end == 0`) or end.
fn arc_end_tangent<T: Num>(s: V<T>, m: V<T>, e: V<T>, arc_end: usize) -> V<T> {
    let at = if arc_end == 0 { s } else { e };
    let n = (m - s).cross(e - s);
    let center = circumcenter(s, m, e);
    unit(n.cross(at - center))
}

/// Residuals for a 3-point arc `(s, m, e)` whose end `arc_end` (`0` for start, else end) lies
/// on the infinite line `(la, lb)` and is tangent to it there.
pub fn arc_end_tangent_to_line<T: Num>(
    s: V<T>,
    m: V<T>,
    e: V<T>,
    arc_end: usize,
    la: V<T>,
    lb: V<T>,
) -> [T; 6] {
    let at = if arc_end == 0 { s } else { e };
    let on_line = point_on_line(at, la, lb);
    let ta = arc_end_tangent(s, m, e, arc_end);
    let align = ta.cross(unit(lb - la)).scale(weight((e - s).len())).xyz();
    [
        on_line[0], on_line[1], on_line[2], align[0], align[1], align[2],
    ]
}

/// Residuals for a 3-point arc `(s, m, e)` whose end `arc_end` lies on the circle
/// `(c0, c1, c2)` and shares a tangent line with it there.
pub fn arc_end_tangent_to_circle<T: Num>(
    s: V<T>,
    m: V<T>,
    e: V<T>,
    arc_end: usize,
    c0: V<T>,
    c1: V<T>,
    c2: V<T>,
) -> [T; 5] {
    let at = if arc_end == 0 { s } else { e };
    let [h, radial] = point_on_circle(at, c0, c1, c2);
    let ta = arc_end_tangent(s, m, e, arc_end);
    let nb = (c1 - c0).cross(c2 - c0);
    let cb = circumcenter(c0, c1, c2);
    let tb = unit(nb.cross(at - cb));
    let align = ta.cross(tb).scale(weight((e - s).len())).xyz();
    [h, radial, align[0], align[1], align[2]]
}

/// Residuals for a line `(a, b)` lying on the plane `(origin, normal)`.
pub fn line_tangent_to_plane<T: Num>(a: V<T>, b: V<T>, origin: V<T>, normal: V<T>) -> [T; 2] {
    [
        plane_distance(a, origin, normal),
        plane_distance(b, origin, normal),
    ]
}

/// Residuals for an end `near` (with adjacent point `far`) lying on the plane
/// `(origin, normal)` with the direction `far - near` parallel to the plane.
pub fn direction_tangent_to_plane<T: Num>(
    near: V<T>,
    far: V<T>,
    origin: V<T>,
    normal: V<T>,
) -> [T; 2] {
    let dir = far - near;
    [
        plane_distance(near, origin, normal),
        unit(dir).dot(normal) * weight(dir.len()),
    ]
}

/// Residuals for a 3-point arc `(s, m, e)` whose end `arc_end` lies on the plane
/// `(origin, normal)` with its tangent there parallel to the plane.
pub fn arc_end_tangent_to_plane<T: Num>(
    s: V<T>,
    m: V<T>,
    e: V<T>,
    arc_end: usize,
    origin: V<T>,
    normal: V<T>,
) -> [T; 2] {
    let at = if arc_end == 0 { s } else { e };
    let ta = arc_end_tangent(s, m, e, arc_end);
    [
        plane_distance(at, origin, normal),
        ta.dot(normal) * weight((e - s).len()),
    ]
}

/// Why two segments that share an end have no corner an arc can round.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoCorner {
    /// One of the segments has no length.
    NoLength,
    /// The segments continue each other in one straight line.
    Straight,
    /// The segments lie on each other.
    Overlapping,
    /// The radius is not positive, or gives no finite arc.
    OutOfRange,
}

/// Two directions closer than this to one line, in radians, make no corner. Over a millimetre
/// of segment such a turn moves a point 1e-6 mm, the distance the 3D sketch takes for none (as
/// the kernel's `same_plane` does for height). The arc's formulas stay finite below it: the value only
/// says where a slight turn is reported as one straight line.
const NO_CORNER: f64 = 1e-6;

struct CornerRound {
    arc: [[f64; 3]; 3],
    setback: f64,
    leg_a: f64,
    leg_b: f64,
}

fn corner_round_with_legs(
    corner: V<f64>,
    far_a: V<f64>,
    far_b: V<f64>,
    radius: f64,
) -> Result<CornerRound, NoCorner> {
    let (a, b) = (far_a - corner, far_b - corner);
    let (la, lb) = (a.len(), b.len());
    // A segment shorter than 1e-12 has no direction, the floor `unit` divides by.
    if !(la > 1e-12 && lb > 1e-12 && la.is_finite() && lb.is_finite()) {
        return Err(NoCorner::NoLength);
    }
    let (u, v) = (a.scale(1.0 / la), b.scale(1.0 / lb));
    let angle = solidcraft_math::det::atan2(u.cross(v).len(), u.dot(v));
    if angle > std::f64::consts::PI - NO_CORNER {
        return Err(NoCorner::Straight);
    }
    if angle < NO_CORNER {
        return Err(NoCorner::Overlapping);
    }
    if !(radius > 0.0 && radius.is_finite()) {
        return Err(NoCorner::OutOfRange);
    }
    let half = 0.5 * angle;
    // The sum is 2 cos(θ/2) long: at least 1e-6 after the checks above, so it has a direction.
    let sum = u + v;
    let bisector = sum.scale(1.0 / sum.len());
    let setback = radius / solidcraft_math::det::tan(half);
    let centre = corner + bisector.scale(radius / solidcraft_math::det::sin(half));
    let arc = [
        (corner + u.scale(setback)).xyz(),
        (centre - bisector.scale(radius)).xyz(),
        (corner + v.scale(setback)).xyz(),
    ];
    if setback.is_finite() && arc.iter().flatten().all(|x| x.is_finite()) {
        Ok(CornerRound {
            arc,
            setback,
            leg_a: la,
            leg_b: lb,
        })
    } else {
        Err(NoCorner::OutOfRange)
    }
}

/// The arc of radius `radius` that rounds the corner at `corner` between the segments running to
/// `far_a` and `far_b`, tangent to both: its end on the first segment, its middle point and its
/// end on the second, and the length each segment loses. With θ the angle between the segments
/// at the corner, each loses `radius` / tan(θ/2), and the centre is `radius` / sin(θ/2) from the
/// corner along the bisector. The arc lies in the plane of the two segments.
/// [`NoCorner::OutOfRange`] when either leg `[corner, far_a]` or `[corner, far_b]` is too short to
/// trim back by the fillet's setback.
pub fn corner_round_fit(
    corner: V<f64>,
    far_a: V<f64>,
    far_b: V<f64>,
    radius: f64,
) -> Result<([[f64; 3]; 3], f64), NoCorner> {
    let CornerRound {
        arc,
        setback,
        leg_a,
        leg_b,
    } = corner_round_with_legs(corner, far_a, far_b, radius)?;
    if setback >= leg_a || setback >= leg_b {
        return Err(NoCorner::OutOfRange);
    }
    Ok((arc, setback))
}

/// Whether two 3D points lie strictly farther apart than `min_dist`, and finite.
pub fn distinct_points(a: V<f64>, b: V<f64>, min_dist: f64) -> bool {
    let d = (a - b).len();
    d.is_finite() && d > min_dist
}

/// [`values`]: the residuals above on plain points.
pub mod values {
    use super::{Num, V, corner_round_fit as fit, distinct_points as distinct, of, plane_distance, point_on_circle, point_on_line};
    use solidcraft_values::Vec3;

    pub use super::NoCorner;

    /// Point-on-curve residuals: two operands define a line, three a circle.
    /// Malformed operand lists return a nonfinite residual for the solver to reject.
    pub fn point_on_curve<T: Num>(p: V<T>, curve: &[V<T>]) -> Vec<T> {
        match curve {
            [a, b] => point_on_line(p, *a, *b).to_vec(),
            [a, b, c] => point_on_circle(p, *a, *b, *c).to_vec(),
            _ => vec![T::num(f64::NAN)],
        }
    }

    /// The arc of radius `radius` that rounds the corner at `corner` between the segments running
    /// to `far_a` and `far_b`, tangent to both (its end on the first segment, its middle point and
    /// its end on the second) and the length each segment loses; [`NoCorner::OutOfRange`] when
    /// either leg is no longer than that setback.
    pub fn corner_round_fit(
        corner: Vec3,
        far_a: Vec3,
        far_b: Vec3,
        radius: f64,
    ) -> Result<([Vec3; 3], f64), NoCorner> {
        let (arc, setback) = fit(of(corner), of(far_a), of(far_b), radius)?;
        Ok((arc.map(|[x, y, z]| Vec3::new(x, y, z)), setback))
    }

    /// Whether `a` and `b` are finite and strictly farther apart than `min_dist`.
    pub fn distinct_points(a: Vec3, b: Vec3, min_dist: f64) -> bool {
        distinct(of(a), of(b), min_dist)
    }

    /// Squared distance from `p` to an infinite line (2 operands) or circle (3 operands).
    /// Returns `f64::INFINITY` for malformed operand lists or non-finite values.
    pub fn point_to_curve_distance_sq(p: Vec3, curve: &[Vec3]) -> f64 {
        let curve_v: Vec<V<f64>> = curve.iter().copied().map(of).collect();
        let res = point_on_curve(of(p), &curve_v);
        if res.iter().any(|v| !v.is_finite()) {
            return f64::INFINITY;
        }
        res.into_iter().map(|v| v * v).sum()
    }

    /// Absolute signed distance from `p` to the plane `(origin, normal)`.
    pub fn plane_abs_distance(p: Vec3, origin: Vec3, normal: Vec3) -> f64 {
        plane_distance(of::<f64>(p), of(origin), of(normal)).abs()
    }
}

// Main's tests of the 3D sketch residuals above (cad_geom::constraint).
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arc_midpoint_vanishes_on_chord_bisector_and_gives_signed_offset() {
        let s = V::<f64>::of([0.0, 0.0, 0.0]);
        let e = V::<f64>::of([6.0, 8.0, 0.0]);
        let m_mid = V::<f64>::of([3.0 - 4.0, 4.0 + 3.0, 2.5]);
        assert!(arc_midpoint(s, m_mid, e).abs() < 1e-12);

        let dir = unit(e - s);
        let m_plus = m_mid + dir.scale(1.75);
        assert!((arc_midpoint(s, m_plus, e) - 1.75).abs() < 1e-12);
        let m_minus = m_mid - dir.scale(2.25);
        assert!((arc_midpoint(s, m_minus, e) + 2.25).abs() < 1e-12);
    }

    #[test]
    fn arc_midpoint_dual_derivatives_match_central_differences() {
        let pts = [[1.2, -0.7, 3.4], [2.8, 1.9, -0.5], [5.1, 2.3, 4.6]];
        let v_dual = |k: usize| {
            let p = pts[k];
            V {
                x: Dual::var(p[0], 3 * k),
                y: Dual::var(p[1], 3 * k + 1),
                z: Dual::var(p[2], 3 * k + 2),
            }
        };
        let dual = arc_midpoint(v_dual(0), v_dual(1), v_dual(2));
        let plain = arc_midpoint(
            V::<f64>::of(pts[0]),
            V::<f64>::of(pts[1]),
            V::<f64>::of(pts[2]),
        );
        assert!((dual.v - plain).abs() < 1e-12);

        let h = 1e-7;
        for k in 0..3 {
            for axis in 0..3 {
                let mut plus = pts;
                let mut minus = pts;
                plus[k][axis] += h;
                minus[k][axis] -= h;
                let fd = (arc_midpoint(
                    V::<f64>::of(plus[0]),
                    V::<f64>::of(plus[1]),
                    V::<f64>::of(plus[2]),
                ) - arc_midpoint(
                    V::<f64>::of(minus[0]),
                    V::<f64>::of(minus[1]),
                    V::<f64>::of(minus[2]),
                )) / (2.0 * h);
                assert!(
                    (dual.d[3 * k + axis] - fd).abs() < 1e-8,
                    "k={k} axis={axis}: {} vs {fd}",
                    dual.d[3 * k + axis]
                );
            }
        }
    }

    #[test]
    fn corner_round_fit_and_distinct_points_enforce_leg_and_distance_bounds() {
        let corner = V::<f64>::of([0.0, 0.0, 0.0]);
        let far_a = V::<f64>::of([10.0, 0.0, 0.0]);
        let far_b = V::<f64>::of([0.0, 10.0, 0.0]);
        let (arc, setback) = corner_round_fit(corner, far_a, far_b, 3.0).expect("fits");
        assert!((setback - 3.0).abs() < 1e-12);
        assert!((arc[0][0] - 3.0).abs() < 1e-12 && (arc[2][1] - 3.0).abs() < 1e-12);

        // Setback equal to or larger than a leg is rejected as OutOfRange.
        assert_eq!(
            corner_round_fit(corner, far_a, far_b, 10.0),
            Err(NoCorner::OutOfRange)
        );
        assert_eq!(
            corner_round_fit(corner, far_a, far_b, 12.0),
            Err(NoCorner::OutOfRange)
        );

        assert!(distinct_points(corner, V::of([0.0, 0.0, 1e-5]), 1e-6));
        assert!(!distinct_points(corner, V::of([0.0, 0.0, 1e-7]), 1e-6));
        assert!(!distinct_points(corner, V::of([f64::NAN, 0.0, 0.0]), 1e-6));
    }

    fn check_jacobian_with_scales<const M: usize, const P: usize>(
        pts: [[f64; 3]; P],
        scale: impl Fn(&[V<f64>]) -> [f64; M],
        f_plain: impl Fn(&[V<f64>]) -> [f64; M],
        f_dual: impl Fn(&[V<Dual>]) -> [Dual; M],
    ) {
        let v_dual: Vec<V<Dual>> = (0..P)
            .map(|k| V {
                x: Dual::var(pts[k][0], 3 * k),
                y: Dual::var(pts[k][1], 3 * k + 1),
                z: Dual::var(pts[k][2], 3 * k + 2),
            })
            .collect();
        let v_plain: Vec<V<f64>> = pts.iter().copied().map(V::of).collect();
        let base_scale = scale(&v_plain);
        let duals = f_dual(&v_dual);
        let plains = f_plain(&v_plain);
        for (d, p) in duals.iter().zip(plains.iter()) {
            assert!((d.v - p).abs() < 1e-12, "value mismatch: {} vs {p}", d.v);
        }
        let h = 1e-7;
        for k in 0..P {
            for axis in 0..3 {
                let mut plus = pts;
                let mut minus = pts;
                plus[k][axis] += h;
                minus[k][axis] -= h;
                let vp: Vec<V<f64>> = plus.iter().copied().map(V::of).collect();
                let vm: Vec<V<f64>> = minus.iter().copied().map(V::of).collect();
                let sp = scale(&vp);
                let sm = scale(&vm);
                let rp = f_plain(&vp);
                let rm = f_plain(&vm);
                for i in 0..M {
                    let vp_frozen = rp[i] * (base_scale[i] / sp[i]);
                    let vm_frozen = rm[i] * (base_scale[i] / sm[i]);
                    let fd = (vp_frozen - vm_frozen) / (2.0 * h);
                    assert!(
                        (duals[i].d[3 * k + axis] - fd).abs() < 1e-6,
                        "row={i} k={k} axis={axis}: {} vs {fd}",
                        duals[i].d[3 * k + axis]
                    );
                }
            }
        }
    }

    #[test]
    fn perpendicular_to_plane_and_tangent_residuals_and_jacobians() {
        // 1. perpendicular_to_plane: vanishes along normal, matches FD off it.
        let n = V::<f64>::of([0.0, 0.0, 1.0]);
        let r = perpendicular_to_plane(V::of([1.0, 2.0, 0.0]), V::of([1.0, 2.0, 7.0]), n);
        assert!(r.iter().all(|v| v.abs() < 1e-12));
        check_jacobian_with_scales(
            [[1.0, -2.0, 0.5], [2.5, 1.3, 4.2]],
            |p| [(p[1] - p[0]).len(); 3],
            |p| perpendicular_to_plane(p[0], p[1], V::of([0.0, 0.0, 1.0])),
            |p| perpendicular_to_plane(p[0], p[1], V::of([0.0, 0.0, 1.0])),
        );

        // 2. line_tangent_to_circle: line y = 5 tangent to circle radius 5 at origin in XY.
        let r = line_tangent_to_circle(
            V::<f64>::of([-4.0, 5.0, 0.0]),
            V::of([8.0, 5.0, 0.0]),
            V::of([5.0, 0.0, 0.0]),
            V::of([0.0, 5.0, 0.0]),
            V::of([-5.0, 0.0, 0.0]),
        );
        assert!(r.iter().all(|v| v.abs() < 1e-12));
        check_jacobian_with_scales(
            [
                [-3.0, 6.2, 0.4],
                [7.1, 4.8, -0.3],
                [5.1, 0.2, 0.1],
                [-0.2, 4.9, -0.2],
                [-5.0, -0.1, 0.3],
            ],
            |_| [1.0; 3],
            |p| line_tangent_to_circle(p[0], p[1], p[2], p[3], p[4]),
            |p| line_tangent_to_circle(p[0], p[1], p[2], p[3], p[4]),
        );

        // 3. line_end_tangent_to_circle: end at (0, 5, 0), line along +X.
        let r = line_end_tangent_to_circle(
            V::<f64>::of([0.0, 5.0, 0.0]),
            V::of([6.0, 5.0, 0.0]),
            V::of([5.0, 0.0, 0.0]),
            V::of([0.0, 5.0, 0.0]),
            V::of([-5.0, 0.0, 0.0]),
        );
        assert!(r.iter().all(|v| v.abs() < 1e-12));
        check_jacobian_with_scales(
            [
                [0.4, 5.2, 0.3],
                [6.1, 4.7, -0.5],
                [5.0, 0.1, -0.1],
                [-0.1, 5.0, 0.2],
                [-5.1, 0.0, 0.1],
            ],
            |p| {
                let w = (p[1] - p[0]).len();
                [1.0, 1.0, w, w]
            },
            |p| line_end_tangent_to_circle(p[0], p[1], p[2], p[3], p[4]),
            |p| line_end_tangent_to_circle(p[0], p[1], p[2], p[3], p[4]),
        );

        // 4. direction_tangent_to_line
        let r = direction_tangent_to_line(
            V::<f64>::of([4.0, 0.0, 0.0]),
            V::of([8.0, 0.0, 0.0]),
            V::of([0.0, 0.0, 0.0]),
            V::of([10.0, 0.0, 0.0]),
        );
        assert!(r.iter().all(|v| v.abs() < 1e-12));
        check_jacobian_with_scales(
            [
                [4.1, 0.3, -0.2],
                [7.8, 0.9, 0.5],
                [0.1, -0.2, 0.1],
                [10.2, 0.4, -0.3],
            ],
            |p| {
                let w = (p[1] - p[0]).len();
                [1.0, 1.0, 1.0, w, w, w]
            },
            |p| direction_tangent_to_line(p[0], p[1], p[2], p[3]),
            |p| direction_tangent_to_line(p[0], p[1], p[2], p[3]),
        );

        // 5. arc_end_tangent_to_line: semicircle from (0,0,0) through (5,5,0) to (10,0,0)
        //    tangent to line along Y at start (0,0,0).
        let r = arc_end_tangent_to_line(
            V::<f64>::of([0.0, 0.0, 0.0]),
            V::of([5.0, 5.0, 0.0]),
            V::of([10.0, 0.0, 0.0]),
            0,
            V::of([0.0, -5.0, 0.0]),
            V::of([0.0, 5.0, 0.0]),
        );
        assert!(r.iter().all(|v| v.abs() < 1e-12));
        check_jacobian_with_scales(
            [
                [0.2, 0.1, 0.3],
                [5.1, 4.9, -0.2],
                [9.8, 0.3, 0.4],
                [0.1, -4.8, -0.1],
                [-0.2, 5.2, 0.2],
            ],
            |p| {
                let w = (p[2] - p[0]).len();
                [1.0, 1.0, 1.0, w, w, w]
            },
            |p| arc_end_tangent_to_line(p[0], p[1], p[2], 0, p[3], p[4]),
            |p| arc_end_tangent_to_line(p[0], p[1], p[2], 0, p[3], p[4]),
        );

        // 6. arc_end_tangent_to_circle: arc ending at (5, 0, 0) vertical in XZ, tangent to
        //    horizontal circle in XY through (5,0,0), (0,5,0), (-5,0,0).
        let r = arc_end_tangent_to_circle(
            V::<f64>::of([5.0, 0.0, 0.0]),
            V::of([10.0, 5.0, 0.0]),
            V::of([15.0, 0.0, 0.0]),
            0,
            V::of([5.0, 0.0, 0.0]),
            V::of([0.0, 5.0, 0.0]),
            V::of([-5.0, 0.0, 0.0]),
        );
        assert!(r.iter().all(|v| v.abs() < 1e-12));
        check_jacobian_with_scales(
            [
                [5.2, 0.1, 0.3],
                [10.1, 4.8, -0.4],
                [14.9, -0.2, 0.2],
                [5.1, -0.2, 0.1],
                [0.2, 5.1, -0.2],
                [-4.9, 0.3, 0.1],
            ],
            |p| {
                let w = (p[2] - p[0]).len();
                [1.0, 1.0, w, w, w]
            },
            |p| arc_end_tangent_to_circle(p[0], p[1], p[2], 0, p[3], p[4], p[5]),
            |p| arc_end_tangent_to_circle(p[0], p[1], p[2], 0, p[3], p[4], p[5]),
        );

        // 7. tangent_to_plane variants
        let o = V::of([0.0, 0.0, 3.0]);
        let r = line_tangent_to_plane(V::of([1.0, 2.0, 3.0]), V::of([4.0, 5.0, 3.0]), o, n);
        assert!(r.iter().all(|v| v.abs() < 1e-12));
        let r = direction_tangent_to_plane(V::of([1.0, 2.0, 3.0]), V::of([4.0, 5.0, 3.0]), o, n);
        assert!(r.iter().all(|v| v.abs() < 1e-12));
        let r = arc_end_tangent_to_plane(
            V::of([0.0, 0.0, 3.0]),
            V::of([5.0, 0.0, 8.0]),
            V::of([10.0, 0.0, 3.0]),
            0,
            o,
            V::of([1.0, 0.0, 0.0]),
        );
        assert!(r.iter().all(|v| v.abs() < 1e-12));
        check_jacobian_with_scales(
            [[0.1, 0.2, 3.3], [5.2, -0.1, 7.8], [10.1, 0.3, 3.1]],
            |p| [1.0, (p[2] - p[0]).len()],
            |p| {
                arc_end_tangent_to_plane(
                    p[0],
                    p[1],
                    p[2],
                    0,
                    V::of([0.0, 0.0, 3.0]),
                    V::of([1.0, 0.0, 0.0]),
                )
            },
            |p| {
                arc_end_tangent_to_plane(
                    p[0],
                    p[1],
                    p[2],
                    0,
                    V::of([0.0, 0.0, 3.0]),
                    V::of([1.0, 0.0, 0.0]),
                )
            },
        );
    }
}
