//! The Forms fits that hold boundary tangents: the cubic tensor fit with prescribed end tangents
//! at chosen corners, a boundary's start tangent and the shared tangents at a smooth star point
//! (main's `StarFit::SharedTangentPlane`, 4aed16bf82). scx-forms' `fit_cubic_tensor` takes no
//! tangents, so they are built here on scx-nurbs' interpolation with end conditions.

use scx_forms::cage::fit_cubic_tensor;
use scx_num::vector3d::Point3;
use scx_nurbs::fit::{End, averaging, interpolate_on};
use scx_nurbs::{Approach, KnotVector};
use scx_nurbs_surface::{Net, NurbsSurface, ParamAxis};

/// Why a tangent-holding fit was refused, in words.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FitRefused(pub String);

impl core::fmt::Display for FitRefused {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for FitRefused {}

fn refused(e: impl core::fmt::Display) -> FitRefused {
    FitRefused(e.to_string())
}

/// Where each axis gains a knot inside its first and last span, as a fraction of the span from
/// the end: near it, a tangent bends only its corner.
const END_TANGENT_KNOT: f64 = 0.1;

/// Prescribed end tangents of a patch's boundary curves at its corners `(u, v)` = (0, 0),
/// (1, 0), (1, 1), (0, 1) in that order: `[c][0]` towards the next corner, `[c][1]` towards the
/// previous one, each for a parameter that grows away from corner `c`.
pub type CornerTangents = [[Option<[f64; 3]>; 2]; 4];

/// The cubic surface through a complete square grid of samples (row `i` the `u` index, the same
/// `parameters` on both axes), with the boundary curves' end tangents prescribed at chosen
/// corners.
///
/// Every sample is still interpolated. Each axis gains two knots near its ends, and the two
/// controls it gains take the end slopes: the prescribed ones, and the plain interpolant's where
/// none is (the cross slopes at a corner are always the plain interpolant's). So a boundary curve
/// depends only on the samples and tangents along it, and grids that share those share the
/// curve. With no tangent prescribed this is scx-forms' plain `fit_cubic_tensor`.
///
/// # Errors
///
/// The plain fit's refusals, and a solve the knots and parameters do not allow.
pub fn fit_cubic_tensor_with_end_tangents(samples: &[Point3], parameters: &[f64], tangents: &CornerTangents) -> Result<NurbsSurface<3>, FitRefused> {
    let plain = fit_cubic_tensor(samples, parameters).map_err(refused)?;
    if tangents.iter().flatten().all(Option::is_none) {
        return Ok(plain);
    }
    let n = parameters.len();
    let knots = plain.knots(ParamAxis::U).to_vec();
    let at = |i: usize| knots.get(i).copied().ok_or_else(|| FitRefused("a cubic tensor fit has too few knots".into()));
    let (a, b) = (at(0)?, at(knots.len().saturating_sub(1))?);
    let first = a + END_TANGENT_KNOT * (at(4)? - a);
    let last = b + END_TANGENT_KNOT * (at(n - 1)? - b);
    let refined = KnotVector::new(3, knots.clone()).and_then(|k| k.inserted(first, 1)).and_then(|k| k.inserted(last, 1)).map_err(refused)?;

    // The conditions of an axis: the stations, then the slopes at its start and end.
    let (stations, start, end) = (n, n, n + 1);
    let condition = |k: usize| -> (f64, usize, Approach) {
        match k {
            k if k < stations => {
                let t = parameters.get(k).copied().unwrap_or(a);
                (t, 0, if k + 1 == stations { Approach::Below } else { Approach::Above })
            }
            k if k == start => (a, 1, Approach::Above),
            _ => (b, 1, Approach::Below),
        }
    };
    let last_station = n - 1;
    // `(u condition, v condition, sign)` of each prescribed tangent, in `tangents`' order.
    let slopes = [
        (start, 0, 1.0),
        (0, start, 1.0),
        (last_station, start, 1.0),
        (end, 0, -1.0),
        (end, last_station, -1.0),
        (last_station, end, -1.0),
        (0, end, -1.0),
        (start, last_station, 1.0),
    ];
    let datum = |u: usize, v: usize| -> Result<[f64; 3], FitRefused> {
        if u < stations && v < stations {
            return samples.get(u * n + v).map(|p| p.to_array()).ok_or_else(|| FitRefused("an incomplete sample grid".into()));
        }
        let prescribed = slopes
            .iter()
            .zip(tangents.iter().flatten())
            .find_map(|(&(su, sv, sign), t)| t.filter(|_| (su, sv) == (u, v)).map(|t| t.map(|x| x * sign)));
        if let Some(t) = prescribed {
            return Ok(t);
        }
        let (tu, du, side_u) = condition(u);
        let (tv, dv, side_v) = condition(v);
        let jet = plain.jet::<2>([tu, tv], [side_u, side_v]).map_err(refused)?;
        jet.get(du, dv).ok_or_else(|| FitRefused("a cubic tensor fit has no such partial".into()))
    };
    let along = |row: &[[f64; 3]]| -> Result<Vec<[f64; 3]>, FitRefused> {
        let (Some(&s), Some(&e)) = (row.get(start), row.get(end)) else {
            return Err(FitRefused("an incomplete condition row".into()));
        };
        let values = row.get(..stations).unwrap_or_default();
        interpolate_on(&refined, values, parameters, &End::Tangent { d1: s }, &End::Tangent { d1: e }).map(|s| s.points().to_vec()).map_err(refused)
    };
    // Fit along u for each v condition, then along v for each control the u fits gave.
    let mut by_v = Vec::with_capacity(n + 2);
    for v in 0..n + 2 {
        let row = (0..n + 2).map(|u| datum(u, v)).collect::<Result<Vec<_>, _>>()?;
        by_v.push(along(&row)?);
    }
    let mut controls = Vec::with_capacity((n + 2) * (n + 2));
    for i in 0..n + 2 {
        let column = by_v.iter().map(|c| c.get(i).copied().ok_or_else(|| FitRefused("a short fit".into()))).collect::<Result<Vec<_>, _>>()?;
        controls.extend(along(&column)?);
    }
    let net = Net::new(n + 2, n + 2, controls).map_err(refused)?;
    NurbsSurface::new(refined.clone(), refined, net, None).map_err(refused)
}

/// The end tangent, at the first of `parameters`, of the cubic interpolant of `points` (on
/// averaged knots, as the plain tensor fit's boundary curves).
///
/// # Errors
///
/// The interpolation's refusals.
pub fn cubic_start_tangent(parameters: &[f64], points: &[[f64; 3]]) -> Result<[f64; 3], FitRefused> {
    let knots = averaging(parameters, 3, 0, 0).map_err(refused)?;
    let fit = interpolate_on(&knots, points, parameters, &End::Point, &End::Point).map_err(refused)?;
    let curve = fit.into_curve().map_err(refused)?;
    let start = parameters.first().copied().ok_or_else(|| FitRefused("no parameters".into()))?;
    let [_, d1] = curve.derivs::<2>(start, Approach::Above).map_err(refused)?;
    Ok(d1)
}

/// The tangents of the curves along the edges of a smooth extraordinary vertex, brought into one
/// plane: the first angular harmonic `t_j = (2/n) Σ_i cos(2π(i - j)/n) d_i` of their end
/// derivatives `d_i` as fitted one by one, in cyclic order. A Catmull-Clark surface's limit
/// tangents there are such a harmonic (the subdominant eigenvectors of the vertex's subdivision
/// matrix). A common tilt of all `d_i`, the zeroth harmonic, and the higher ones are fit errors.
#[must_use]
pub fn star_tangents(derivatives: &[[f64; 3]]) -> Vec<[f64; 3]> {
    let n = derivatives.len();
    let weight = |k: usize| scx_num::fmath::cos(std::f64::consts::TAU * k as f64 / n as f64) * 2.0 / n as f64;
    let tangent = |j: usize| {
        derivatives.iter().enumerate().fold([0.0; 3], |sum, (i, d)| {
            let w = weight(i.abs_diff(j));
            [sum[0] + d[0] * w, sum[1] + d[1] * w, sum[2] + d[2] * w]
        })
    };
    (0..n).map(tangent).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid(f: impl Fn(f64, f64) -> [f64; 3], parameters: &[f64]) -> Vec<Point3> {
        parameters
            .iter()
            .flat_map(|&u| parameters.iter().map(move |&v| (u, v)))
            .map(|(u, v)| {
                let [x, y, z] = f(u, v);
                Point3::new(x, y, z)
            })
            .collect()
    }

    /// An affine patch has the same end tangents as the ones prescribed when they are its own
    /// (`(1, 0, 3)` along u, `(0, 2, -1)` along v): the fit reproduces it everywhere, and every
    /// sample is interpolated. A prescribed tangent that differs is taken at its corner.
    #[test]
    fn prescribed_end_tangents_hold_at_their_corner_and_every_sample_is_kept() {
        let parameters = [0.0, 0.2, 0.5, 0.8, 1.0];
        let at = |u: f64, v: f64| [u, 2.0 * v, 3.0 * u - v];
        let samples = grid(at, &parameters);
        let du = [1.0, 0.0, 3.0];
        let dv = [0.0, 2.0, -1.0];
        let own: CornerTangents = [[Some(du), Some(dv)], [None; 2], [None; 2], [None; 2]];
        let fit = fit_cubic_tensor_with_end_tangents(&samples, &parameters, &own).unwrap();
        for k in 0..=20 {
            for l in 0..=20 {
                let (u, v) = (f64::from(k) / 20.0, f64::from(l) / 20.0);
                let p = fit.point([u, v], [Approach::Above; 2]).unwrap();
                let q = at(u, v);
                assert!((0..3).all(|i| (p[i] - q[i]).abs() < 1e-12), "{u} {v}");
            }
        }
        let bent = [0.5, 1.0, 2.0];
        let tangents: CornerTangents = [[Some(bent), None], [None; 2], [None; 2], [None; 2]];
        let fit = fit_cubic_tensor_with_end_tangents(&samples, &parameters, &tangents).unwrap();
        let jet = fit.jet::<1>([0.0, 0.0], [Approach::Above; 2]).unwrap();
        let d = jet.get(1, 0).unwrap();
        assert!((0..3).all(|i| (d[i] - bent[i]).abs() < 1e-9), "{d:?}");
        for (s, (u, v)) in samples.iter().zip(parameters.iter().flat_map(|&u| parameters.iter().map(move |&v| (u, v)))) {
            let p = fit.point([u, v], [Approach::Above; 2]).unwrap();
            assert!((0..3).all(|i| (p[i] - s.to_array()[i]).abs() < 1e-9), "{u} {v}");
        }
    }

    /// A cubic's samples give back its own start derivative: x = t³ - t on 0..1 starts at slope
    /// (-1, 2) for y = 2t.
    #[test]
    fn a_cubic_start_tangent_is_the_curves_own() {
        let parameters = [0.0, 0.25, 0.5, 0.75, 1.0];
        let points: Vec<[f64; 3]> = parameters.iter().map(|&t| [t * t * t - t, 2.0 * t, 0.0]).collect();
        let d = cubic_start_tangent(&parameters, &points).unwrap();
        assert!((d[0] + 1.0).abs() < 1e-9 && (d[1] - 2.0).abs() < 1e-9 && d[2].abs() < 1e-12, "{d:?}");
    }

    /// Derivatives already in one plane and evenly turned keep their first harmonic; a common
    /// tilt (the zeroth harmonic) is removed.
    #[test]
    fn star_tangents_keep_the_first_harmonic_of_the_fitted_ones() {
        let n = 5;
        let ring: Vec<[f64; 3]> = (0..n)
            .map(|i| {
                let a = std::f64::consts::TAU * i as f64 / n as f64;
                [scx_num::fmath::cos(a), scx_num::fmath::sin(a), 0.3]
            })
            .collect();
        for (t, d) in star_tangents(&ring).iter().zip(&ring) {
            assert!((t[0] - d[0]).abs() < 1e-12 && (t[1] - d[1]).abs() < 1e-12 && t[2].abs() < 1e-12, "{t:?}");
        }
    }
}
