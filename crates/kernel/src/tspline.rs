//! T-spline sheets: a T-spline surface (`solidcraft_geom::tspline`) as a surface body of NURBS
//! faces. A T-mesh without T-junctions becomes one clamped tensor face
//! (`scx_make::nurbs_sheet`); otherwise each Bézier element is a face, and the faces share their
//! edges and vertices, a side that meets two neighbours split at the T-point between them, so the
//! sheet is one sewn open shell (`scx_surfacing::patches::patch_sheet`).

use scx_num::vector2d::Point2;
use solidcraft_geom::bspline::{HPoint, NurbsSurface, SplineError};
use solidcraft_geom::tspline::TSpline;

use crate::body::Body;
use crate::scx::ScxBody;
use crate::{KernelError, Result};

/// A T-spline as a surface body (an open shell of NURBS faces whose normals follow
/// `∂S/∂s × ∂S/∂t`).
pub fn tspline_sheet(ts: &TSpline) -> Result<Body> {
    if ts.mesh().is_regular() {
        let n = ts.to_nurbs().and_then(|n| n.clamped()).map_err(spline_err)?;
        return nurbs_sheet(&n);
    }
    let patches = ts.bezier_elements().map_err(spline_err)?;
    let mut surfaces = Vec::with_capacity(patches.len());
    for p in &patches {
        let [ps, pt] = p.degree;
        let knots = |d: usize, [a, b]: [f64; 2]| std::iter::repeat_n(a, d + 1).chain(std::iter::repeat_n(b, d + 1)).collect::<Vec<_>>();
        let ctrl: Vec<HPoint> = (0..=pt).flat_map(|j| (0..=ps).map(move |i| (i, j))).map(|(i, j)| p.point(i, j)).collect();
        if collapsed(&ctrl) {
            return Err(KernelError::Invalid(
                "a T-spline element whose control points all lie within 1e-5 mm of one point (or are not finite) has no surface".into(),
            ));
        }
        let surface = NurbsSurface::from_homogeneous([ps, pt], [knots(ps, p.s), knots(pt, p.t)], ctrl).map_err(spline_err)?;
        surfaces.push(scx_surface(&surface)?);
    }
    let stitched = crate::scx::with_cx(|cx| scx_surfacing::patches::patch_sheet(&surfaces, cx))
        .map_err(|e| KernelError::Failed(format!("t-spline sheet: {e}")))?;
    crate::scx::warned::say_all("form", None, &stitched.done.report.warnings);
    Ok(Body::of_scx(ScxBody::hold(stitched.done.body)))
}

/// Whether a Bézier element's control points span no more than scx's resolution (1e-5 mm), or
/// one is not a finite point: the element is a point, not a surface.
fn collapsed(ctrl: &[HPoint]) -> bool {
    let mut points = Vec::with_capacity(ctrl.len());
    for c in ctrl {
        match c.project() {
            Some(q) if q.is_finite() => points.push(q),
            _ => return true,
        }
    }
    let Some(first) = points.first().copied() else { return true };
    points.iter().all(|q| {
        let d = *q - first;
        (d.x * d.x + d.y * d.y + d.z * d.z).sqrt() <= 1e-5
    })
}

/// `surface` as scx's.
fn scx_surface(surface: &NurbsSurface) -> Result<scx_nurbs_surface::NurbsSurface<3>> {
    surface.to_scx().ok_or_else(|| fail("scx does not take the surface's net"))
}

/// A tensor NURBS surface as an open sheet, retaining its exact rational boundaries
/// and original surface parameterization. Chart regularization is opt-in through
/// [`fitted_nurbs_sheet`].
pub fn nurbs_sheet(surface: &NurbsSurface) -> Result<Body> {
    let surface = scx_surface(&surface.clamped().map_err(spline_err)?)?;
    let made = crate::scx::with_cx(|cx| scx_make::nurbs_sheet(surface, None, cx)).map_err(fail)?;
    Ok(Body::of_scx(ScxBody::hold(made.body)))
}

/// A subdivision tensor sheet, retaining its exact rim but using a different
/// fitted chart where a smooth rim corner makes the original chart singular
/// (`scx_make::nurbs_sheet_recharted`: exact pole charts of a whole patch, a planar net on its
/// plane). The returned distance is sampled in both directions, not a certified bound.
pub fn fitted_nurbs_sheet(surface: &NurbsSurface, tolerance: f64) -> Result<(Body, f64)> {
    recharted(&surface.clamped().map_err(spline_err)?, None, tolerance)
}

/// [`fitted_nurbs_sheet`] for a trimmed region of the source tensor patch.
pub fn fitted_nurbs_region_sheet(surface: &NurbsSurface, boundaries: &[Vec<[f64; 2]>], tolerance: f64) -> Result<(Body, f64)> {
    recharted(surface, Some(boundaries), tolerance)
}

fn recharted(surface: &NurbsSurface, boundaries: Option<&[Vec<[f64; 2]>]>, tolerance: f64) -> Result<(Body, f64)> {
    if !tolerance.is_finite() || !(0.0..=1.0).contains(&tolerance) {
        return Err(KernelError::Invalid("the subdivision chart error budget must be finite and 0..1 mm".into()));
    }
    let surface = scx_surface(surface)?;
    let made = crate::scx::with_cx(|cx| {
        let trim = boundaries.map(|wires| trim_region(wires, cx.doc.resolution())).transpose()?.map(scx_make::Bound::Region);
        scx_make::nurbs_sheet_recharted(surface, trim.as_ref(), tolerance, cx)
            .map_err(|e| KernelError::Invalid(format!("cannot rechart the subdivision surface: {e}")))
    })?;
    Ok((Body::of_scx(ScxBody::hold(made.body)), made.faces.distance()))
}

/// One exact trimmed face, using an analytic support only when its complete
/// positive-weight control hull certifies a plane. Nonplanar charts and their
/// UV map are unchanged: this never fits, composes a pole chart or adds faces.
pub fn nurbs_region_sheet_with_planar_support(surface: &NurbsSurface, boundaries: &[Vec<[f64; 2]>]) -> Result<Body> {
    let body = nurbs_region_sheet(surface, boundaries)?;
    on_plane(body, surface)
}

/// `body` (a sheet cut from `surface`) with each NURBS face moved onto the plane of
/// `surface`'s net, its edges kept and its pcurves written again exactly; `body` as it is
/// when the net is not planar.
fn on_plane(body: Body, surface: &NurbsSurface) -> Result<Body> {
    use scx_nurbs_surface::planar_chart::PlanarTensor;
    let Some(chart) = PlanarTensor::of(&scx_surface(surface)?, surface.domain()) else { return Ok(body) };
    let (u, v) = (chart.u.as_vec(), chart.v.as_vec());
    // z = u x v is the net's own normal (v = n x u), so the face keeps its sides.
    let frame = scx_num::frame::Frame::from_axes(chart.origin, u, u.cross(v)).map_err(|e| fail(format!("planar tensor frame: {e:?}")))?;
    let plane = scx_surface::Surface::Plane(scx_surface::Plane::new(frame));
    let brep = body.scx()?;
    let faces: Vec<_> = brep.faces().filter(|f| matches!(f.surface(), scx_surface::Surface::Nurbs(_))).map(|f| f.id()).collect();
    let mut draft = brep.edit();
    let out = crate::scx::with_cx(|cx| -> Result<scx_brep::Brep> {
        for f in faces {
            let face = draft.face_mut(f).ok_or_else(|| fail("planar tensor face missing"))?;
            face.surface = plane.clone();
            draft.write_pcurves(f, cx.doc).map_err(|e| fail(format!("planar tensor face on its plane: {e:?}")))?;
        }
        draft.finish(cx.doc).map(|(b, _)| b).map_err(|e| fail(format!("planar tensor face on its plane: {e:?}")))
    })?;
    Ok(Body::of_scx(ScxBody::hold(out)))
}

/// Trim one tensor surface by closed straight wires in its parameter plane: the first wire the
/// outer loop, the rest holes.
pub fn nurbs_region_sheet(surface: &NurbsSurface, boundaries: &[Vec<[f64; 2]>]) -> Result<Body> {
    let surface = scx_surface(surface)?;
    let made = crate::scx::with_cx(|cx| {
        let region = trim_region(boundaries, cx.doc.resolution())?;
        scx_make::nurbs_sheet(surface, Some(&scx_make::Bound::Region(region)), cx).map_err(fail)
    })?;
    Ok(Body::of_scx(ScxBody::hold(made.body)))
}

/// Closed straight wires in a parameter plane as a region: the first the outer loop, the rest holes.
fn trim_region(boundaries: &[Vec<[f64; 2]>], resolution: scx_num::units::Resolution) -> Result<scx_planar::Region> {
    if boundaries.is_empty()
        || boundaries.len() > 128
        || boundaries.iter().any(|w| !(3..=1024).contains(&w.len()))
        || boundaries.iter().map(Vec::len).sum::<usize>() > 100_000
    {
        return Err(fail("a trimmed region requires bounded closed wires"));
    }
    let wire = |w: &Vec<[f64; 2]>| -> Result<Vec<scx_planar::Segment>> {
        w.iter()
            .zip(w.iter().cycle().skip(1))
            .take(w.len())
            .map(|(&a, &z)| {
                if a.iter().chain(&z).any(|v| !v.is_finite()) || a == z {
                    return Err(fail("trim edges need finite distinct parameter points"));
                }
                Ok(scx_planar::Segment::Line { start: Point2::new(a[0], a[1]), end: Point2::new(z[0], z[1]) })
            })
            .collect()
    };
    let (first, rest) = boundaries.split_first().ok_or_else(|| fail("no trim"))?;
    let holes = rest.iter().map(wire).collect::<Result<Vec<_>>>()?;
    scx_planar::Region::new(wire(first)?, holes, resolution).map_err(fail)
}

fn spline_err(e: SplineError) -> KernelError {
    KernelError::Invalid(format!("t-spline: {e}"))
}

fn fail(m: impl std::fmt::Display) -> KernelError {
    KernelError::Failed(format!("t-spline sheet: {m}"))
}

// ---- The T-spline Surface feature's calls (main #32745) ----
//
// Main routes these through kernel-api's `TSplines` trait to solidcore-nurbs' T-spline; the port
// answers them on its copy of that maths (`solidcraft_geom::tspline`, with main's cage carried)
// and builds the sheet by [`tspline_sheet`] on scx. Errors keep the maths' words.

use solidcraft_geom::tspline::{Segment, TMesh};
pub use solidcraft_kernel_api::tspline::{CageSquare, TChart, TJoin, TRun, TSide, TSplineDef, TSplineError};

/// Several charts, star points, weights, attached sides, fills and replacements: main's calls,
/// refused by name until scx has them.
mod sheets;
pub use sheets::*;

fn invalid_def(e: SplineError) -> TSplineError {
    TSplineError::Invalid(e.to_string().into())
}

/// The T-spline `ts` describes, checked.
fn spline(ts: &TSplineDef) -> std::result::Result<TSpline, TSplineError> {
    sheets::one_chart(ts)?;
    let segments: Vec<Segment> = ts
        .runs
        .iter()
        .map(|r| match *r {
            TRun::Column { i, j0, j1 } => Segment::Column { i, j0, j1 },
            TRun::Row { j, i0, i1 } => Segment::Row { j, i0, i1 },
        })
        .collect();
    let mesh = TMesh::from_segments(ts.s.clone(), ts.t.clone(), &segments).map_err(invalid_def)?;
    TSpline::new(mesh, ts.degree, &ts.points, &ts.weights).map_err(invalid_def)
}

/// `ts` in plain values: its grid lines, the maximal runs of present edges along each column and
/// then each row, and its points and weights.
fn plain(ts: &TSpline) -> TSplineDef {
    let mesh = ts.mesh();
    let (ns, nt) = (mesh.s_knots().len(), mesh.t_knots().len());
    let mut runs = Vec::new();
    for i in 0..ns {
        let mut from = None;
        for j in 0..nt {
            let here = j + 1 < nt && mesh.column_edge(i, j);
            match (here, from) {
                (true, None) => from = Some(j),
                (false, Some(f)) => {
                    runs.push(TRun::Column { i, j0: f, j1: j });
                    from = None;
                }
                _ => {}
            }
        }
    }
    for j in 0..nt {
        let mut from = None;
        for i in 0..ns {
            let here = i + 1 < ns && mesh.row_edge(i, j);
            match (here, from) {
                (true, None) => from = Some(i),
                (false, Some(f)) => {
                    runs.push(TRun::Row { j, i0: f, i1: i });
                    from = None;
                }
                _ => {}
            }
        }
    }
    TSplineDef {
        degree: ts.degree(),
        s: mesh.s_knots().to_vec(),
        t: mesh.t_knots().to_vec(),
        runs,
        points: ts.points(),
        weights: ts.weights(),
        charts: Vec::new(),
        joins: Vec::new(),
    }
}

/// A flat cage over `size` (along x and y, its corner at the origin): `spans` squares each way,
/// degree `degree` both ways.
///
/// # Errors
/// [`TSplineError`]: a size, span count or degree the maths refuses.
pub fn flat_cage(size: [f64; 2], spans: [usize; 2], degree: usize) -> std::result::Result<TSplineDef, TSplineError> {
    TSpline::flat_cage(size, spans, degree).map(|ts| plain(&ts)).map_err(invalid_def)
}

/// `ts` checked, as it is held: its points and weights as they are read back, its runs the
/// maximal ones.
///
/// # Errors
/// [`TSplineError::Invalid`]: a malformed mesh, or points or weights that do not match it.
pub fn check(ts: &TSplineDef) -> std::result::Result<TSplineDef, TSplineError> {
    spline(ts).map(|t| plain(&t))
}

/// Whether each control point of `ts` is a frame point: hidden, it follows the cage's edge.
///
/// # Errors
/// As [`check`].
pub fn frame_vertices(ts: &TSplineDef) -> std::result::Result<Vec<bool>, TSplineError> {
    Ok(spline(ts)?.frame_vertices())
}

/// The cage's lines, as pairs of control point indices.
///
/// # Errors
/// As [`check`].
pub fn cage_lines(ts: &TSplineDef) -> std::result::Result<Vec<[usize; 2]>, TSplineError> {
    Ok(spline(ts)?.cage_lines())
}

/// The cage's squares, with the surface's point at each one's middle.
///
/// # Errors
/// As [`check`].
pub fn cage_squares(ts: &TSplineDef) -> std::result::Result<Vec<CageSquare>, TSplineError> {
    let squares = spline(ts)?.cage_squares().map_err(invalid_def)?;
    Ok(squares.into_iter().map(|q| CageSquare { at: q.at, point: q.point, outline: q.outline, chart: 0, star: None }).collect())
}

/// `delta`, one move per control point, with the frame points' moves set so the edge follows the
/// cage's edge points.
///
/// # Errors
/// As [`check`]; [`NOT_BUILT`] for a cage whose points have different weights.
pub fn edge_shares(ts: &TSplineDef, delta: &mut [solidcraft_values::Vec3]) -> std::result::Result<(), TSplineError> {
    let spline = spline(ts)?;
    sheets::equal_weights(ts)?;
    spline.edge_shares(delta);
    Ok(())
}

/// `ts` with the squares that hold the parameter points `squares`, each `(chart, [s, t])`, split in
/// four.
///
/// # Errors
/// As [`check`]; a point in no square, a chart the cage does not have.
pub fn split(ts: &TSplineDef, squares: &[(usize, [f64; 2])]) -> std::result::Result<TSplit, TSplineError> {
    let made = spline(ts)?.split_squares(&sheets::plain_squares(squares)?).map_err(invalid_def)?;
    Ok(TSplit { cage: plain(&made), round_star: Vec::new(), closed: Vec::new() })
}

/// `ts` with the squares that hold the parameter points `squares`, each `(chart, [s, t])`, made one.
///
/// # Errors
/// As [`check`]; squares that do not make a rectangle, a chart the cage does not have.
pub fn merge(ts: &TSplineDef, squares: &[(usize, [f64; 2])]) -> std::result::Result<TSplineDef, TSplineError> {
    spline(ts)?.merge_squares(&sheets::plain_squares(squares)?).map(|t| plain(&t)).map_err(invalid_def)
}

/// `ts` as a surface body ([`tspline_sheet`] on scx); with `one_face`, its grid lines carried
/// across first so the sheet is one tensor face.
///
/// # Errors
/// [`KernelError::Invalid`] for a T-spline the maths refuses, [`KernelError::Unsupported`] for one
/// that waits for scx ([`NOT_BUILT`]); scx's refusal of the sheet.
pub fn sheet(ts: &TSplineDef, one_face: bool) -> Result<Body> {
    let spline = spline(ts).map_err(|e| match e {
        TSplineError::Unsupported(why) => KernelError::Unsupported(why.into()),
        TSplineError::Invalid(why) => KernelError::Invalid(format!("T-spline: {why}")),
    })?;
    if one_face { tspline_sheet(&spline.as_one_tensor()) } else { tspline_sheet(&spline) }
}

#[cfg(test)]
mod api_tests {
    use super::*;

    /// The plain form round-trips: a T-spline written out and read back is the same T-spline, so
    /// every call sees what the maths' own calls see (main's test of its solidcore backend).
    #[test]
    fn a_tspline_round_trips_through_its_plain_form() {
        let flat = TSpline::flat_cage([100.0, 60.0], [4, 4], 3).unwrap();
        let split_once = flat.split_squares(&[[1.5, 1.5]]).unwrap();
        for ts in [&flat, &split_once] {
            let def = plain(ts);
            let back = spline(&def).unwrap();
            assert_eq!(plain(&back), def);
            assert_eq!(back.cage_lines(), ts.cage_lines());
            assert_eq!(back.frame_vertices(), ts.frame_vertices());
        }
        assert_eq!(split(&plain(&flat), &[(0, [1.5, 1.5])]).unwrap().cage, plain(&split_once));
        let merged = merge(&plain(&split_once), &[(0, [1.25, 1.25]), (0, [1.75, 1.25]), (0, [1.25, 1.75]), (0, [1.75, 1.75])]).unwrap();
        assert_eq!(merged, plain(&flat));
    }

    /// The sheet through the feature's call is the sheet [`tspline_sheet`] makes of the same
    /// T-spline (main's test compared solidcore's records; here the counts, the area and the
    /// flat cage's 100 × 60 box), and a negative weight is refused as invalid.
    #[test]
    fn the_sheet_is_the_tspline_sheet_of_the_same_tspline() {
        let flat = TSpline::flat_cage([100.0, 60.0], [4, 4], 3).unwrap();
        let split_once = flat.split_squares(&[[1.5, 1.5]]).unwrap();
        let def = plain(&split_once);
        for (one_face, direct) in [(true, tspline_sheet(&split_once.as_one_tensor()).unwrap()), (false, tspline_sheet(&split_once).unwrap())] {
            let via = sheet(&def, one_face).unwrap();
            assert_eq!([via.face_count(), via.edge_count(), via.vertex_count()], [direct.face_count(), direct.edge_count(), direct.vertex_count()]);
            let (m, d) = (crate::measure(&via).unwrap(), crate::measure(&direct).unwrap());
            assert!((m.area - d.area).abs() <= 1e-9 * d.area, "{} {}", m.area, d.area);
            // the flat cage's sheet is its 100 x 60 rectangle
            let (lo, hi) = (m.bbox.min, m.bbox.max);
            let near = |p: solidcraft_values::Vec3, q: [f64; 3]| (p.x - q[0]).abs() < 1e-6 && (p.y - q[1]).abs() < 1e-6 && (p.z - q[2]).abs() < 1e-6;
            assert!(near(lo, [0.0; 3]) && near(hi, [100.0, 60.0, 0.0]), "{lo:?} {hi:?}");
        }
        let mut bad = def;
        bad.weights[0] = -1.0;
        assert!(matches!(check(&bad), Err(TSplineError::Invalid(_))));
    }
}

#[cfg(test)]
mod tests {
    use solidcraft_geom::bspline::NurbsSurface;
    use solidcraft_geom::prelude::*;
    use solidcraft_geom::tspline::{Cut, TSpline};
    use solidcraft_values::Vec3;

    use super::tspline_sheet;
    use crate::fuzz::Rng;

    /// A rational bicubic with uneven knots over a 10 × 8 mm area, bulging up to ~3 mm.
    fn surface(seed: u64) -> TSpline {
        let mut rng = Rng::new(seed);
        let ku = vec![0.0, 0.0, 0.0, 0.0, 0.2, 0.45, 0.5, 0.8, 1.0, 1.0, 1.0, 1.0];
        let kv = vec![0.0, 0.0, 0.0, 0.0, 0.3, 0.6, 1.0, 1.0, 1.0, 1.0];
        let (nu, nv) = (ku.len() - 4, kv.len() - 4);
        let mut pts = Vec::new();
        for j in 0..nv {
            for i in 0..nu {
                pts.push(Vec3::new(10.0 * i as f64 / (nu - 1) as f64, 8.0 * j as f64 / (nv - 1) as f64, 3.0 * rng.unit()));
            }
        }
        let w: Vec<f64> = (0..pts.len()).map(|_| 0.7 + 0.6 * rng.unit()).collect();
        TSpline::from_nurbs(&NurbsSurface::new([3, 3], [ku, kv], &pts, &w).unwrap()).unwrap()
    }

    /// Distance from `p` to the T-spline: nearest of a sample grid, then Gauss–Newton.
    fn distance(ts: &TSpline, p: Vec3) -> f64 {
        let [ds, dt] = ts.domain();
        let n = 24;
        let mut best = (f64::MAX, 0.0, 0.0);
        for i in 0..=n {
            for j in 0..=n {
                let (s, t) = (ds[0] + (ds[1] - ds[0]) * i as f64 / n as f64, dt[0] + (dt[1] - dt[0]) * j as f64 / n as f64);
                let d = ts.eval(s, t).unwrap().dist(p);
                if d < best.0 {
                    best = (d, s, t);
                }
            }
        }
        let (_, mut s, mut t) = best;
        for _ in 0..60 {
            let [q, a, b] = ts.derivs(s, t).unwrap();
            let r = q - p;
            let (aa, ab, bb) = (a.dot(a), a.dot(b), b.dot(b));
            let det = aa * bb - ab * ab;
            if det.abs() < 1e-30 {
                break;
            }
            let (ga, gb) = (a.dot(r), b.dot(r));
            s = (s - (bb * ga - ab * gb) / det).clamp(ds[0], ds[1]);
            t = (t - (aa * gb - ab * ga) / det).clamp(dt[0], dt[1]);
        }
        ts.eval(s, t).unwrap().dist(p)
    }

    fn check_sheet(ts: &TSpline, faces: usize) {
        let body = tspline_sheet(ts).unwrap();
        assert!(body.is_surface());
        assert_eq!(body.shell_count(), 1);
        assert_eq!(body.face_count(), faces);
        let euler = body.vertex_count() as i64 - body.edge_count() as i64 + body.face_count() as i64;
        assert_eq!(euler, 1, "one sewn sheet (a disc)");
        let mesh = body.mesh(&crate::MeshTolerance::chord(0.01)).unwrap();
        assert!(!mesh.triangles.is_empty());
        // Mesh points lie on the surface (not merely within the tessellation tolerance).
        let step = (mesh.positions.len() / 300).max(1);
        let worst = mesh.positions.iter().step_by(step).map(|p| distance(ts, *p)).fold(0.0, f64::max);
        eprintln!("t-spline sheet: {faces} faces, {} mesh points, farthest checked {worst:e} mm from the surface", mesh.positions.len());
        assert!(worst < 1e-6, "a mesh point is {worst} mm off the T-spline");
    }

    #[test]
    fn regular_tspline_becomes_one_nurbs_face() {
        check_sheet(&surface(1), 1);
    }

    #[test]
    fn generic_planar_tensor_and_trimmed_sheets_keep_their_original_uv_map() {
        let knots = [vec![2.0, 2.0, 2.0, 5.0, 5.0, 5.0], vec![-3.0, -3.0, -3.0, 7.0, 7.0, 7.0]];
        let mut points = Vec::new();
        let mut weights = Vec::new();
        for j in 0..3 {
            for i in 0..3 {
                let (x, y) = ([0.0, 0.1, 1.0][i], [0.0, 0.7, 1.0][j]);
                points.push(Vec3::new(10.0 * x, 4.0 * y, 5.0 + 2.0 * x + 3.0 * y));
                weights.push(1.0 + 0.15 * (i + j) as f64);
            }
        }
        let surface = NurbsSurface::new([2, 2], knots, &points, &weights).unwrap();
        let wire = vec![[2.5, -1.0], [4.5, -1.0], [4.5, 6.0], [2.5, 6.0]];
        for (body, domain) in [
            (super::nurbs_sheet(&surface).unwrap(), surface.domain()),
            (super::nurbs_region_sheet(&surface, &[wire]).unwrap(), [[2.5, 4.5], [-1.0, 6.0]]),
        ] {
            let _ = domain;
            let brep = body.scx().unwrap();
            let face = brep.faces().next().unwrap();
            for uv in [[2.6, -0.7], [3.1, 2.4], [4.3, 5.8]] {
                let p = face.surface().point(scx_num::vector2d::Point2::new(uv[0], uv[1]));
                let q = surface.eval(uv[0], uv[1]).unwrap();
                assert!(Vec3::new(p.x, p.y, p.z).dist(q) < 1e-11, "original UV map at{uv:?}");
            }
        }
    }
    #[test]
    fn sharp_thickened_subdivision_sheet_sews_without_singular_planar_supports() {
        use solidcraft_feature_forms::primitives::Parameters;
        let cage = Parameters { kind: "face".into(), dimensions: [10.0; 3], segments: [2; 3], ..Default::default() }
            .build()
            .unwrap()
            .thicken(2.0, true)
            .unwrap();
        let patches = cage.fit_patches(0.02).unwrap();
        let sheets: Vec<_> = patches.patches.iter().map(|surface| super::fitted_nurbs_sheet(surface, 0.0).unwrap().0).collect();
        let case = "perf_stitch_thickened_subdivision";
        let labels: Vec<String> = (0..sheets.len()).map(|i| format!("sheet_{i:02}")).collect();
        crate::test_repro::dump(case, &labels.iter().map(String::as_str).zip(sheets.iter()).collect::<Vec<_>>());
        let solid = crate::test_repro::timed(case, "stitch", || crate::stitch(&sheets.iter().collect::<Vec<_>>(), 1e-7).unwrap());
        crate::test_repro::time_queries(case, "stitched", &solid);
        assert!(!solid.is_surface());
        assert!(solid.validity().is_empty());
        let bbox = crate::measure(&solid).unwrap().bbox;
        // scx's sewn vertices sit within its resolution: the box is off by about 1e-8.
        assert!(bbox.min.z.abs() < 1e-6 && (bbox.max.z - 2.0).abs() < 1e-6, "{bbox:?}");
    }

    /// The point of face 0 of `body` at `uv`, on its own surface.
    fn face_point(body: &crate::Body, uv: [f64; 2]) -> Vec3 {
        let brep = body.scx().unwrap();
        let p = brep.face(body.face_id(0).unwrap()).unwrap().surface().point(scx_num::vector2d::Point2::new(uv[0], uv[1]));
        Vec3::new(p.x, p.y, p.z)
    }

    /// A bicubic on the unit square, flat but for its four middle control points raised `bump`,
    /// shifted `x0` along x.
    fn bumped(bump: f64, x0: f64) -> NurbsSurface {
        let points: Vec<_> = (0..4)
            .flat_map(|j| {
                (0..4).map(move |i| Vec3::new(x0 + i as f64, j as f64, if (1..3).contains(&i) && (1..3).contains(&j) { bump } else { 0.0 }))
            })
            .collect();
        NurbsSurface::new([3, 3], std::array::from_fn(|_| vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]), &points, &[1.0; 16]).unwrap()
    }

    #[test]
    fn planar_only_regions_preserve_one_face_and_a_nonplanar_singular_chart() {
        let mut points = Vec::new();
        for j in 0..4 {
            for i in 0..4 {
                points.push(Vec3::new(i as f64, j as f64, if (1..3).contains(&i) && (1..3).contains(&j) { 1.0 } else { 0.0 }));
            }
        }
        points[4] = points[1]; // Parallel corner tangents, but a nonplanar interior.
        let surface = NurbsSurface::new([3, 3], std::array::from_fn(|_| vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]), &points, &[1.0; 16]).unwrap();
        let wire = vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        let exact = super::nurbs_region_sheet(&surface, std::slice::from_ref(&wire)).unwrap();
        let supported = super::nurbs_region_sheet_with_planar_support(&surface, &[wire]).unwrap();
        assert_eq!(supported.face_count(), 1);
        assert_eq!(supported.edge_count(), exact.edge_count());
        for uv in [[0.1, 0.2], [0.5, 0.5], [0.8, 0.7]] {
            assert!(face_point(&supported, uv).dist(surface.eval(uv[0], uv[1]).unwrap()) < 1e-12);
        }
    }

    /// A planar fitted tensor (a subdivision plane's patch, sheared and tilted, with rational
    /// weights): its sheets are one plane face lying on the plane.
    #[test]
    fn fitted_planar_tensor_sheets_lie_on_their_plane() {
        use solidcraft_feature_forms::primitives::Parameters;
        use solidcraft_geom::bspline::HPoint;
        let cage = Parameters { kind: "plane".into(), dimensions: [10.0; 3], segments: [1; 3], ..Default::default() }.build().unwrap();
        let fitted = cage.fit_patches(0.05).unwrap().patches.remove(0);
        let controls = fitted
            .homogeneous()
            .iter()
            .enumerate()
            .map(|(i, h)| {
                let p = h.project().unwrap();
                HPoint::weighted(Vec3::new(p.x + 0.3 * p.y, 0.7 * p.y, 5.0 + 0.5 * p.x + 0.25 * p.y), [0.8, 1.0, 1.2][i % 3])
            })
            .collect();
        let surface = NurbsSurface::from_homogeneous(fitted.degree(), fitted.knots().clone(), controls).unwrap();
        // The plane x' = x + 0.3 y, y' = 0.7 y, z = 5 + 0.5 x + 0.25 y, in x', y'.
        let on_plane = |q: Vec3| {
            let y = q.y / 0.7;
            let x = q.x - 0.3 * y;
            (q.z - (5.0 + 0.5 * x + 0.25 * y)).abs()
        };
        let diamond = vec![[0.5, 0.0], [1.0, 0.5], [0.5, 1.0], [0.0, 0.5]];
        for (name, body) in [
            ("whole", super::fitted_nurbs_sheet(&surface, 0.0).unwrap().0),
            ("diamond", super::fitted_nurbs_region_sheet(&surface, std::slice::from_ref(&diamond), 0.0).unwrap().0),
            ("supported", super::nurbs_region_sheet_with_planar_support(&surface, std::slice::from_ref(&diamond)).unwrap()),
        ] {
            assert!(body.is_surface() && body.face_count() == 1, "{name}");
            assert!(body.scx().unwrap().faces().all(|f| matches!(f.surface(), scx_surface::Surface::Plane(_))), "{name}: not a plane face");
            let mesh = body.mesh(&crate::MeshTolerance::chord(0.01)).unwrap();
            let off = mesh.positions.iter().map(|p| on_plane(*p)).fold(0.0, f64::max);
            assert!(off < 1e-9, "{name}: a point {off} off the plane");
        }
    }

    #[test]
    fn planar_support_never_flattens_a_nonplanar_tensor_interior() {
        let (body, deviation) = super::fitted_nurbs_sheet(&bumped(1e-8, 0.0), 0.0).unwrap();
        assert_eq!(deviation, 0.0);
        assert_eq!(crate::face_label(&body, 0), crate::FaceLabel::Spline);
        assert!((face_point(&body, [0.5, 0.5]).z - 5.625e-9).abs() < 1e-20);
    }

    #[test]
    fn planar_support_keeps_curvature_when_translated_far_along_the_plane() {
        let wire = vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        let body = super::nurbs_region_sheet_with_planar_support(&bumped(1e-8, 1e9), &[wire]).unwrap();
        assert_eq!(crate::face_label(&body, 0), crate::FaceLabel::Spline);
        assert!((face_point(&body, [0.5, 0.5]).z - 5.625e-9).abs() < 1e-20);
    }

    /// An open subdivision face with a corner raised: each patch is sheeted exactly (no added
    /// error), and the sheets sew into one open sheet of 20 faces and 44 edges.
    #[test]
    fn sculpted_open_subdivision_charts_sew_into_one_sheet() {
        use solidcraft_feature_forms::primitives::Parameters;
        for picked in [2, 4] {
            let mut cage = Parameters { kind: "face".into(), dimensions: [10.0; 3], segments: [2; 3], ..Default::default() }.build().unwrap();
            cage.points[picked].z = 2.0;
            let fit = cage.fit_patches(0.05).unwrap();
            let mut sheets = Vec::new();
            for patch in &fit.patches {
                let (sheet, deviation) = super::fitted_nurbs_sheet(patch, 0.05 - fit.sampled_deviation).unwrap();
                assert!(fit.sampled_deviation + deviation <= 0.05);
                assert_eq!(deviation, 0.0, "exact pole charts must retain the original fitting error");
                sheets.push(sheet);
            }
            let case = format!("stitch_sculpted_subdivision_{picked}");
            let labels: Vec<String> = (0..sheets.len()).map(|i| format!("sheet_{i:02}")).collect();
            crate::test_repro::dump(&case, &labels.iter().map(String::as_str).zip(sheets.iter()).collect::<Vec<_>>());
            let sewn = crate::test_repro::timed(&case, "stitch", || crate::stitch(&sheets.iter().collect::<Vec<_>>(), 1e-7).unwrap());
            crate::test_repro::note(&case, &format!("sewn: faces {} edges {}", sewn.face_count(), sewn.edge_count()));
            assert!(sewn.is_surface());
            assert_eq!(sewn.face_count(), 20);
            // Test change (scx PF5388, decision 57): this counted the eight poles, one for each
            // three-sided chart, among the edges. A pole is not an edge: every edge has a curve,
            // and the body still holds the poles apart from them.
            assert_eq!([sewn.edge_count(), sewn.poles().len()], [44, 8]);
            assert!((0..sewn.edge_count()).all(|e| sewn.edge_exact(e).is_some()));
            // A face's boundary is its curves: three round a chart with a pole, four round any other.
            let mut sides: Vec<_> = (0..20).map(|f| crate::face_boundaries(&sewn, f).unwrap().iter().map(Vec::len).collect::<Vec<_>>()).collect();
            sides.sort();
            assert_eq!(sides, [vec![vec![3]; 8], vec![vec![4]; 12]].concat());
            assert!((0..20).all(|f| crate::face_geometry(&sewn, f).is_ok()));
        }
    }

    /// A cube with an edge dissolved (a face of more than four sides): the patches, sheeted with
    /// no added error, close into a valid solid of 38 faces.
    #[test]
    fn dissolved_subdivision_cusps_close_as_cad() {
        use solidcraft_feature_forms::primitives::Parameters;
        let cube = Parameters { segments: [1; 3], dimensions: [10.0; 3], ..Default::default() }.build().unwrap();
        let cage = cube.dissolve_edge([cube.faces[0][0], cube.faces[0][1]]).unwrap();
        assert!(cage.faces.iter().any(|face| face.len() > 4));
        let fit = cage.fit_patches(0.05).unwrap();
        let mut sheets = Vec::new();
        for patch in &fit.patches {
            let (sheet, additional_error) = super::fitted_nurbs_sheet(patch, 0.05 - fit.sampled_deviation).unwrap();
            assert_eq!(additional_error, 0.0, "pole composition must preserve the source exactly");
            sheets.push(sheet);
        }
        let sewn = crate::stitch(&sheets.iter().collect::<Vec<_>>(), 1e-7).unwrap();
        assert!(!sewn.is_surface());
        assert!(sewn.validity().is_empty());
        assert_eq!(sewn.face_count(), 38);
    }

    /// Trimmed leaves of a sculpted patch, recharted within 0.04 mm: each a sheet within its
    /// error budget.
    #[test]
    fn recharted_leaf_trims_stay_within_their_budget() {
        use solidcraft_feature_forms::primitives::Parameters;
        let mut cage = Parameters { kind: "face".into(), dimensions: [10.0; 3], segments: [2; 3], ..Default::default() }.build().unwrap();
        cage.points[2].z = 2.0;
        let source = cage.fit_patches(0.05).unwrap().patches.remove(0);
        for wire in [
            vec![[0.0, 0.0], [0.5, 0.0], [0.5, 1.0], [0.0, 1.0]],
            vec![[0.5, 0.0], [1.0, 0.0], [1.0, 1.0], [0.5, 1.0]],
            vec![[0.5, 0.0], [1.0, 0.5], [0.5, 1.0], [0.0, 0.5]],
        ] {
            let (fitted, deviation) = super::fitted_nurbs_region_sheet(&source, &[wire], 0.04).unwrap();
            assert!(deviation <= 0.04);
            assert!(fitted.is_surface() && fitted.face_count() >= 1);
        }
    }

    #[test]
    fn tspline_with_t_junctions_becomes_sewn_bezier_faces() {
        let ts = surface(2).refine(&[Cut::S { s: 0.33, t0: 0.3, t1: 0.6 }, Cut::T { t: 0.45, s0: 0.2, s1: 0.45 }]).unwrap();
        assert!(!ts.mesh().is_regular());
        let n = ts.bezier_elements().unwrap().len();
        check_sheet(&ts, n);
    }

    #[test]
    fn hostile_tsplines_never_panic() {
        let base = surface(3);
        let n = base.mesh().vertices().len();
        let mesh = base.mesh().clone();
        // Every control point at one place, enormous coordinates, a needle-thin patch.
        let cases: Vec<Vec<Vec3>> = vec![
            vec![Vec3::new(1.0, 2.0, 3.0); n],
            (0..n).map(|k| Vec3::new(1e300, -1e300, k as f64 * 1e299)).collect(),
            (0..n).map(|k| Vec3::new(k as f64 * 1e-12, 0.0, 0.0)).collect(),
        ];
        for pts in cases {
            let Ok(ts) = TSpline::new(mesh.clone(), [3, 3], &pts, &vec![1.0; n]) else { continue };
            if let Ok(body) = tspline_sheet(&ts) {
                let _ = body.mesh(&crate::MeshTolerance::chord(0.01));
            }
            if let Ok(r) = ts.refine(&[Cut::S { s: 0.33, t0: 0.3, t1: 0.6 }])
                && let Ok(body) = tspline_sheet(&r)
            {
                let _ = body.mesh(&crate::MeshTolerance::chord(0.01));
            }
        }
    }
}
