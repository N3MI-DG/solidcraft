//! Spline function spaces and the linear operators surface construction is built from: a clamped
//! B-spline space ([`Space`]), interpolation in it with derivative (Hermite) conditions
//! ([`Interpolant`]), carrying a spline into a larger space that contains it ([`embed`]: Bézier
//! degree elevation and Boehm knot insertion, exact).
//!
//! These are the pieces that make several splines *compatible* (one degree, one knot vector) so
//! that their control points can be combined linearly: lofting, Coons and Gordon surfaces, and
//! cross-boundary derivative conditions all reduce to them.
//!
//! References: Piegl & Tiller, *The NURBS Book* (2nd ed.) — §2.2–2.3 (basis functions and
//! their derivatives), §5.2 (knot insertion), §5.5 (degree elevation; the Bézier case), §9.2.1
//! (global interpolation, knots by averaging the parameters) and §9.2.2 (interpolation with
//! end derivatives).
//!
//! Input is hostile: constructors check sizes and finiteness and return [`SplineError`]; no
//! function here panics.

use crate::bspline::{HPoint, SplineError, SplineResult};
use solidcraft_values::Vec3;

/// Most basis functions a space used for interpolation may have (its systems are solved densely).
pub const MAX_SPACE_DIMENSION: usize = 2048;

/// Values a spline can carry: numbers and points (vectors).
pub trait Linear: Copy {
    fn zero() -> Self;
    fn plus(self, o: Self) -> Self;
    fn times(self, s: f64) -> Self;
    /// The value as a homogeneous point of weight one (knot insertion works on those).
    fn to_h(self) -> HPoint;
    fn from_h(h: HPoint) -> Self;
    /// Raw linear components for scx; unused scalar/vector slots are zero.
    fn raw_components(self) -> [f64; 4] {
        let h = self.to_h();
        [h.x, h.y, h.z, h.w]
    }
    fn is_finite(self) -> bool;
}

impl Linear for f64 {
    fn raw_components(self) -> [f64; 4] {
        [self, 0.0, 0.0, 0.0]
    }
    fn zero() -> Self {
        0.0
    }
    fn plus(self, o: Self) -> Self {
        self + o
    }
    fn times(self, s: f64) -> Self {
        self * s
    }
    fn to_h(self) -> HPoint {
        HPoint { x: self, y: 0.0, z: 0.0, w: 1.0 }
    }
    fn from_h(h: HPoint) -> Self {
        h.x
    }
    fn is_finite(self) -> bool {
        f64::is_finite(self)
    }
}

impl Linear for Vec3 {
    fn raw_components(self) -> [f64; 4] {
        [self.x, self.y, self.z, 0.0]
    }
    fn zero() -> Self {
        Vec3::ZERO
    }
    fn plus(self, o: Self) -> Self {
        self + o
    }
    fn times(self, s: f64) -> Self {
        self * s
    }
    fn to_h(self) -> HPoint {
        HPoint::weighted(self, 1.0)
    }
    fn from_h(h: HPoint) -> Self {
        h.xyz()
    }
    fn is_finite(self) -> bool {
        Vec3::is_finite(self)
    }
}

/// Homogeneous points as they are: a rational spline's control values `(x·w, y·w, z·w, w)`
/// combine linearly, so carrying one into a larger space (degree elevation, knot insertion) is
/// exact on them.
impl Linear for HPoint {
    fn zero() -> Self {
        HPoint::ZERO
    }
    fn plus(self, o: Self) -> Self {
        self + o
    }
    fn times(self, s: f64) -> Self {
        self * s
    }
    fn to_h(self) -> HPoint {
        self
    }
    fn from_h(h: HPoint) -> Self {
        h
    }
    fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite() && self.w.is_finite()
    }
}

/// A refusal of scx's, as a spline error.
fn refused(error: impl std::fmt::Display) -> SplineError {
    SplineError::Invalid(format!("spline space: {error}"))
}

fn raw<T: Linear>(values: &[T]) -> Vec<[f64; 4]> {
    values.iter().map(|v| v.raw_components()).collect()
}
fn value<T: Linear>([x, y, z, w]: [f64; 4]) -> T {
    T::from_h(HPoint { x, y, z, w })
}

/// The highest derivative order a basis row is read to.
const ORDERS: usize = crate::bspline::MAX_SPLINE_DEGREE;

/// A clamped B-spline space: scx's knot vector (`scx_nurbs::KnotVector`), its bases scx's.
#[derive(Clone, Debug, PartialEq)]
pub struct Space(scx_nurbs::KnotVector);
impl Space {
    /// A clamped space of `degree` on `knots`, at most [`MAX_SPACE_DIMENSION`] functions.
    pub fn new(degree: usize, knots: Vec<f64>) -> SplineResult<Self> {
        if !(1..=crate::bspline::MAX_SPLINE_DEGREE).contains(&degree) {
            return Err(SplineError::Unsupported("degree is unsupported for the requested spline-space operation".into()));
        }
        if knots.len().saturating_sub(degree + 1) > MAX_SPACE_DIMENSION {
            return Err(SplineError::TooLarge("spline-space operation exceeds its dimension bound".into()));
        }
        let space =
            scx_nurbs::KnotVector::new(degree, knots).map_err(|_| SplineError::Invalid("the knot spaces are invalid or incompatible".into()))?;
        // The splines of the space are continuous: no interior knot more than `degree` times.
        if !space.is_clamped() || space.check_continuous().is_err() {
            return Err(SplineError::Invalid("the knot spaces are invalid or incompatible".into()));
        }
        Ok(Self(space))
    }
    /// One polynomial piece of `degree` on `[a, b]`.
    pub fn polynomial(degree: usize, a: f64, b: f64) -> SplineResult<Self> {
        if !(1..=crate::bspline::MAX_SPLINE_DEGREE).contains(&degree) {
            return Err(SplineError::Unsupported("degree is unsupported for the requested spline-space operation".into()));
        }
        let mut knots = vec![a; degree + 1];
        knots.extend(std::iter::repeat_n(b, degree + 1));
        Self::new(degree, knots)
    }
    /// Splines of `degree` with a simple knot at every interior break: `breaks` increase
    /// strictly, the first and last are the domain's ends.
    pub fn with_breaks(degree: usize, breaks: &[f64]) -> SplineResult<Self> {
        let (Some(&a), Some(&b)) = (breaks.first(), breaks.last()) else {
            return Err(SplineError::Invalid("spline-space arguments are invalid".into()));
        };
        if breaks.len() > MAX_SPACE_DIMENSION {
            return Err(SplineError::TooLarge("spline-space operation exceeds its dimension bound".into()));
        }
        if breaks.windows(2).any(|w| !matches!(w, [a, b] if a < b)) {
            return Err(SplineError::Invalid("spline-space arguments are invalid".into()));
        }
        if !(1..=crate::bspline::MAX_SPLINE_DEGREE).contains(&degree) {
            return Err(SplineError::Unsupported("degree is unsupported for the requested spline-space operation".into()));
        }
        let mut knots = vec![a; degree + 1];
        knots.extend(breaks.iter().skip(1).take(breaks.len().saturating_sub(2)));
        knots.extend(std::iter::repeat_n(b, degree + 1));
        Self::new(degree, knots)
    }
    pub fn degree(&self) -> usize {
        self.0.degree()
    }
    /// The space as scx's knot vector.
    pub fn knot_vector(&self) -> &scx_nurbs::KnotVector {
        &self.0
    }
    pub fn knots(&self) -> &[f64] {
        self.0.knots()
    }
    pub fn count(&self) -> usize {
        self.0.point_count()
    }
    pub fn domain(&self) -> [f64; 2] {
        let d = self.0.domain();
        [d.min(), d.max()]
    }
    /// The `der`-th derivatives at `t` (clamped to the domain) of the basis functions that do
    /// not vanish there, from the span starting at `t` (the last at the domain's end): the index
    /// of the first one and their values.
    pub fn basis(&self, t: f64, der: usize) -> SplineResult<(usize, Vec<f64>)> {
        self.row(t, der, scx_nurbs::Approach::Above)
    }
    /// [`Space::basis`] from the span ending at `t` (the first at the domain's start).
    pub fn basis_left(&self, t: f64, der: usize) -> SplineResult<(usize, Vec<f64>)> {
        self.row(t, der, scx_nurbs::Approach::Below)
    }
    fn row(&self, t: f64, der: usize, side: scx_nurbs::Approach) -> SplineResult<(usize, Vec<f64>)> {
        if !t.is_finite() {
            return Err(SplineError::Invalid("an interpolation parameter is invalid".into()));
        }
        let [a, b] = self.domain();
        let t = t.max(a).min(b);
        let jet = self.0.basis_jet::<ORDERS>(t, side).map_err(refused)?;
        let p = self.degree();
        let values = if der > p.min(ORDERS) { vec![0.0; p + 1] } else { jet.row(der).map(<[f64]>::to_vec).ok_or_else(|| refused("no basis row"))? };
        Ok((jet.first(), values))
    }
    pub fn eval<T: Linear>(&self, ctrl: &[T], t: f64, der: usize) -> SplineResult<T> {
        if ctrl.len() != self.count() {
            return Err(SplineError::Invalid("control, condition, or matrix dimensions do not match".into()));
        }
        let (first, values) = self.basis(t, der)?;
        let out = values.iter().zip(ctrl.iter().skip(first)).fold(T::zero(), |sum, (n, c)| sum.plus(c.times(*n)));
        if out.is_finite() { Ok(out) } else { Err(SplineError::Invalid("spline-space calculation did not give finite values".into())) }
    }
    /// The space with a simple knot added at each break strictly inside the domain that is not a
    /// knot already.
    pub fn refined(&self, breaks: &[f64]) -> SplineResult<Self> {
        let [a, b] = self.domain();
        if breaks.len() > MAX_SPACE_DIMENSION {
            return Err(SplineError::TooLarge("spline-space operation exceeds its dimension bound".into()));
        }
        let mut knots = self.knots().to_vec();
        for &x in breaks {
            if x > a && x < b && !knots.contains(&x) {
                knots.push(x);
            }
        }
        knots.sort_by(f64::total_cmp);
        Self::new(self.degree(), knots)
    }
}

/// An interpolation condition: the `der`-th derivative at `t`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cond {
    /// Condition parameter.
    pub t: f64,
    /// Derivative order.
    pub der: usize,
}

/// Interpolation in a space: the spline whose values and derivatives at the conditions are given
/// (as many conditions as the space has basis functions). The collocation matrix is the space's
/// basis rows (scx's) and is factored once by scx (`scx_num::matrix::Matrix::lu_decompose`);
/// each [`Interpolant::fit`] solves it for new data.
#[derive(Clone, Debug)]
pub struct Interpolant {
    space: Space,
    conds: Vec<Cond>,
    lu: scx_num::matrix::Matrix,
    index: Vec<usize>,
}
impl Interpolant {
    pub fn new(space: Space, conds: Vec<Cond>) -> SplineResult<Self> {
        let n = space.count();
        if conds.len() != n {
            return Err(SplineError::Invalid("control, condition, or matrix dimensions do not match".into()));
        }
        let mut a =
            scx_num::matrix::Matrix::try_new(n, n).map_err(|_| SplineError::TooLarge("spline-space storage could not be allocated".into()))?;
        for (r, c) in conds.iter().enumerate() {
            let (first, values) = space.basis(c.t, c.der)?;
            for (k, v) in values.iter().enumerate() {
                a.set_at(r, first + k, *v).map_err(refused)?;
            }
        }
        let lu = a.lu_decompose().map_err(|_| SplineError::Invalid("the interpolation conditions do not determine a spline".into()))?;
        if lu.near_singular {
            return Err(SplineError::Invalid("the interpolation conditions do not determine a spline".into()));
        }
        Ok(Self { space, conds, lu: a, index: lu.index })
    }
    /// Interpolation by the lowest polynomial or averaged-knot cubic space that meets `conds`
    /// (scx `scx_nurbs::fit::Confluent::lowest`, which chooses the space; a lone value gets a
    /// zero-slope condition after it).
    pub fn lowest(conds: Vec<Cond>, a: f64, b: f64) -> SplineResult<Self> {
        if conds.len() > MAX_SPACE_DIMENSION {
            return Err(SplineError::TooLarge("spline-space operation exceeds its dimension bound".into()));
        }
        let scx: Vec<scx_nurbs::fit::Cond> = conds.iter().map(|c| scx_nurbs::fit::Cond { t: c.t, der: c.der }).collect();
        let chosen = scx_nurbs::fit::Confluent::lowest(&scx, a, b).map_err(|error| match error {
            scx_nurbs::fit::FitError::Condition { .. } => SplineError::Invalid("an interpolation parameter is invalid".into()),
            scx_nurbs::fit::FitError::Singular { .. } => SplineError::Invalid("the interpolation conditions do not determine a spline".into()),
            other => refused(other),
        })?;
        let space = Space::new(chosen.knot_vector().degree(), chosen.knot_vector().knots().to_vec())?;
        let conds = chosen.conds().iter().map(|c| Cond { t: c.t, der: c.der }).collect();
        Self::new(space, conds)
    }
    pub fn space(&self) -> &Space {
        &self.space
    }
    pub fn conds(&self) -> &[Cond] {
        &self.conds
    }
    pub fn fit<T: Linear>(&self, data: &[T]) -> SplineResult<Vec<T>> {
        if data.len() != self.conds.len() {
            return Err(SplineError::Invalid("control, condition, or matrix dimensions do not match".into()));
        }
        let raw = raw(data);
        let mut out = vec![[0.0; 4]; raw.len()];
        for k in 0..4 {
            let rhs: Vec<f64> = raw.iter().map(|v| v[k]).collect();
            let x = self.lu.solve_with_lu(&self.index, &rhs).map_err(refused)?;
            for (o, x) in out.iter_mut().zip(x) {
                o[k] = x;
            }
        }
        let out: Vec<T> = out.into_iter().map(value).collect();
        if out.iter().all(|v| v.is_finite()) {
            Ok(out)
        } else {
            Err(SplineError::Invalid("spline-space calculation did not give finite values".into()))
        }
    }
}

/// Carry values into an exactly containing spline space (scx `NurbsCurve::embed`: degree
/// elevation and knot insertion).
pub fn embed<T: Linear>(from: &Space, ctrl: &[T], to: &Space) -> SplineResult<Vec<T>> {
    if ctrl.len() != from.count() {
        return Err(SplineError::Invalid("control, condition, or matrix dimensions do not match".into()));
    }
    let curve = scx_nurbs::NurbsCurve::<4>::new(from.0.clone(), raw(ctrl), None).map_err(refused)?;
    let carried = curve.embed(&to.0).map_err(refused)?;
    if carried.knots() != to.knots() {
        return Err(SplineError::Invalid("the knot spaces are invalid or incompatible".into()));
    }
    Ok(carried.points().iter().copied().map(value).collect())
}

/// The matrix of [`embed`] from `from` to `to`: for each control value in `to`, the control
/// values of `from` it combines and their coefficients, zeros left out. Column `j` is [`embed`]
/// of the `j`-th unit vector, so the matrix carries any spline of `from` into `to` as it does.
pub fn embedding(from: &Space, to: &Space) -> SplineResult<Vec<Vec<(usize, f64)>>> {
    let n = from.count();
    let mut rows: Vec<Vec<(usize, f64)>> = vec![Vec::new(); to.count()];
    for j in 0..n {
        let unit: Vec<f64> = (0..n).map(|i| if i == j { 1.0 } else { 0.0 }).collect();
        for (row, c) in rows.iter_mut().zip(embed(from, &unit, to)?) {
            if c != 0.0 {
                row.push((j, c));
            }
        }
    }
    Ok(rows)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::prelude::*;
    use solidcraft_math::det::DetMath;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-10
    }

    /// Hermite interpolation reproduces a cubic from its values and end derivatives, and the
    /// lowest-degree interpolant through two values is the straight line.
    #[test]
    fn interpolation_meets_values_and_derivatives() {
        let f = |t: f64| 1.0 + 2.0 * t - 3.0 * t * t + 0.5 * t * t * t;
        let df = |t: f64| 2.0 - 6.0 * t + 1.5 * t * t;
        let d2f = |t: f64| -6.0 + 3.0 * t;
        let conds = vec![Cond { t: 0.0, der: 0 }, Cond { t: 0.0, der: 1 }, Cond { t: 0.0, der: 2 }, Cond { t: 2.0, der: 0 }];
        let it = Interpolant::lowest(conds, 0.0, 2.0).unwrap();
        let c = it.fit(&[f(0.0), df(0.0), d2f(0.0), f(2.0)]).unwrap();
        for k in 0..=10 {
            let t = k as f64 * 0.2;
            assert!(close(it.space().eval(&c, t, 0).unwrap(), f(t)), "{t}");
        }
        let line = Interpolant::lowest(vec![Cond { t: 0.0, der: 0 }, Cond { t: 1.0, der: 0 }], 0.0, 1.0).unwrap();
        let c = line.fit(&[2.0, 5.0]).unwrap();
        assert!(close(line.space().eval(&c, 0.25, 0).unwrap(), 2.75));
        let constant = Interpolant::lowest(vec![Cond { t: 0.3, der: 0 }], 0.0, 1.0).unwrap();
        let c = constant.fit(&[4.0, 0.0]).unwrap();
        assert!(close(constant.space().eval(&c, 0.9, 0).unwrap(), 4.0));
    }

    /// Many conditions: a cubic spline with averaged knots through samples of a smooth function
    /// with derivative conditions at both ends (values exact at the samples).
    #[test]
    fn spline_interpolation_with_end_derivatives() {
        let f = |t: f64| (2.0 * t).det_sin();
        let df = |t: f64| 2.0 * (2.0 * t).det_cos();
        let ts: Vec<f64> = (0..=8).map(|k| k as f64 / 8.0).collect();
        let mut conds: Vec<Cond> = ts.iter().map(|&t| Cond { t, der: 0 }).collect();
        conds.push(Cond { t: 0.0, der: 1 });
        conds.push(Cond { t: 1.0, der: 1 });
        let it = Interpolant::lowest(conds, 0.0, 1.0).unwrap();
        let mut data: Vec<f64> = ts.iter().map(|&t| f(t)).collect();
        data.push(df(0.0));
        data.push(df(1.0));
        let c = it.fit(&data).unwrap();
        for &t in &ts {
            assert!(close(it.space().eval(&c, t, 0).unwrap(), f(t)));
        }
        assert!(close(it.space().eval(&c, 0.0, 1).unwrap(), df(0.0)));
        assert!(close(it.space().eval(&c, 1.0, 1).unwrap(), df(1.0)));
        assert!((it.space().eval(&c, 0.53, 0).unwrap() - f(0.53)).abs() < 1e-4);
    }

    /// Embedding is exact: a quadratic polynomial raised to a cubic with knots inserted, and a
    /// cubic spline refined, evaluate the same everywhere; a space that does not contain the
    /// spline is refused.
    #[test]
    fn embedding_keeps_the_spline() {
        let from = Space::polynomial(2, 0.0, 1.0).unwrap();
        let ctrl = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 2.0, 0.0), Vec3::new(3.0, -1.0, 1.0)];
        let to = Space::with_breaks(3, &[0.0, 0.2, 0.5, 0.7, 1.0]).unwrap();
        let out = embed(&from, &ctrl, &to).unwrap();
        let spline = Space::with_breaks(3, &[0.0, 0.5, 1.0]).unwrap();
        let sctrl: Vec<f64> = (0..spline.count()).map(|i| (i as f64 * 1.7).det_sin()).collect();
        let finer = spline.refined(&[0.25, 0.5, 0.8]).unwrap();
        let sout = embed(&spline, &sctrl, &finer).unwrap();
        for k in 0..=20 {
            let t = k as f64 / 20.0;
            assert!(from.eval(&ctrl, t, 0).unwrap().dist(to.eval(&out, t, 0).unwrap()) < 1e-12);
            assert!(close(spline.eval(&sctrl, t, 0).unwrap(), finer.eval(&sout, t, 0).unwrap()));
        }
        assert!(embed(&finer, &sout, &spline).is_err(), "a coarser space");
        assert!(embed(&spline, &sctrl, &Space::with_breaks(3, &[0.0, 0.4, 1.0]).unwrap()).is_err(), "a knot missing");
        assert!(embed(&spline, &sctrl, &Space::with_breaks(3, &[0.0, 0.5, 2.0]).unwrap()).is_err(), "another domain");
    }

    #[test]
    fn hostile_spaces_are_refused() {
        assert!(Space::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]).is_ok());
        assert!(Space::new(3, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]).is_err(), "too few knots");
        assert!(Space::new(3, vec![0.0, 0.0, 0.0, 0.1, 1.0, 1.0, 1.0, 1.0]).is_err(), "not clamped");
        assert!(Space::new(1, vec![0.0, 0.0, 0.5, 0.5, 1.0, 1.0]).is_err(), "a discontinuous space");
        assert!(Space::new(0, vec![0.0, 1.0]).is_err());
        assert!(Space::with_breaks(3, &[0.0, 0.5, 0.5, 1.0]).is_err());
        assert!(Space::with_breaks(3, &[0.0, f64::NAN, 1.0]).is_err());
        let s = Space::with_breaks(3, &[0.0, 1.0]).unwrap();
        assert!(s.eval(&[1.0, 2.0], 0.5, 0).is_err(), "wrong control count");
        assert!(s.basis(f64::NAN, 0).is_err());
        // Repeated conditions do not determine a spline.
        assert!(Interpolant::new(s.clone(), vec![Cond { t: 0.5, der: 0 }; 4]).is_err());
        assert!(Interpolant::lowest(vec![Cond { t: 2.0, der: 0 }], 0.0, 1.0).is_err());
    }

    #[test]
    fn kernel_space_failures_keep_existing_public_error_variants() {
        assert!(matches!(Space::polynomial(usize::MAX, 0.0, 1.0), Err(SplineError::Unsupported(_))));
        assert!(matches!(Space::with_breaks(1, &vec![0.0; MAX_SPACE_DIMENSION + 1]), Err(SplineError::TooLarge(_))));
        assert!(matches!(Space::new(1, vec![0.0, 0.0, f64::NAN, 1.0]), Err(SplineError::Invalid(_))));
    }

    #[test]
    fn malformed_fit_and_embed_counts_refuse_before_converting_any_values() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        static CONVERSIONS: AtomicUsize = AtomicUsize::new(0);
        #[derive(Clone, Copy)]
        struct Counted(f64);
        impl Linear for Counted {
            fn zero() -> Self {
                Self(0.0)
            }
            fn plus(self, other: Self) -> Self {
                Self(self.0 + other.0)
            }
            fn times(self, scalar: f64) -> Self {
                Self(self.0 * scalar)
            }
            fn to_h(self) -> HPoint {
                CONVERSIONS.fetch_add(1, Ordering::Relaxed);
                HPoint { x: self.0, y: 0.0, z: 0.0, w: 1.0 }
            }
            fn from_h(h: HPoint) -> Self {
                Self(h.x)
            }
            fn is_finite(self) -> bool {
                self.0.is_finite()
            }
        }
        let space = Space::polynomial(1, 0.0, 1.0).unwrap();
        let operator = Interpolant::new(space.clone(), vec![Cond { t: 0.0, der: 0 }, Cond { t: 1.0, der: 0 }]).unwrap();
        let wrong = vec![Counted(1.0); 3];
        assert!(matches!(operator.fit(&wrong), Err(SplineError::Invalid(_))));
        assert!(matches!(embed(&space, &wrong, &space), Err(SplineError::Invalid(_))));
        assert_eq!(CONVERSIONS.load(Ordering::Relaxed), 0, "shape refusals must precede raw conversion and allocation");
    }
}
