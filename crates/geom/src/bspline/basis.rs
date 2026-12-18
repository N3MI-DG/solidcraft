//! B-spline basis functions, evaluated by scx (`scx_nurbs::KnotVector`'s bases, NURBS Book
//! A2.2/A2.3), in the forms SolidCraft's splines read them: one function from its own local
//! knots (a T-spline's blending functions, a single function of a tensor spline), and all those
//! alive at a parameter.

use scx_nurbs::{Approach, KnotVector};

use super::MAX_SPLINE_DEGREE;

/// Which one-sided limit a basis evaluation takes at a knot. Basis functions live on half-open
/// spans `[uᵢ, uᵢ₊₁)` ([`Side::Right`]); at the right end of a domain the left limit on
/// `(uᵢ, uᵢ₊₁]` ([`Side::Left`]) keeps the closing span.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    Right,
    Left,
}

impl Side {
    fn approach(self) -> Approach {
        match self {
            Side::Right => Approach::Above,
            Side::Left => Approach::Below,
        }
    }
}

/// The highest derivative order a basis evaluation reads in one go.
const ORDERS: usize = MAX_SPLINE_DEGREE;

/// One B-spline basis function of degree `p = knots.len() − 2` given by its local knot vector
/// `[ξ₀ … ξₚ₊₁]`, and its derivatives up to order `n`: element `k` is the `k`-th derivative at
/// `u`. Zero outside its support (on the side `side` names at its ends); a knot vector shorter
/// than two knots, or one scx cannot evaluate, gives zeros.
pub fn local_basis(knots: &[f64], u: f64, side: Side, n: usize) -> Vec<f64> {
    let mut out = vec![0.0; n + 1];
    let ders = local_basis_array(knots, u, side, n);
    for (o, d) in out.iter_mut().zip(ders) {
        *o = d;
    }
    out
}

/// [`local_basis`] into a fixed array: element `k` is the `k`-th derivative, for
/// `k ≤ min(n, MAX_SPLINE_DEGREE)`, the rest zero.
pub fn local_basis_array(knots: &[f64], u: f64, side: Side, n: usize) -> [f64; MAX_SPLINE_DEGREE + 1] {
    let mut out = [0.0; MAX_SPLINE_DEGREE + 1];
    let Some(p) = knots.len().checked_sub(2) else { return out };
    let (Some(&a), Some(&b)) = (knots.first(), knots.last()) else { return out };
    if p == 0 || p > MAX_SPLINE_DEGREE || !u.is_finite() || knots.iter().any(|k| !k.is_finite()) {
        if p == 0 && u.is_finite() {
            // Degree zero: the indicator of the span (scx's bases start at degree one).
            let inside = match side {
                Side::Right => a <= u && u < b,
                Side::Left => a < u && u <= b,
            };
            out[0] = if inside { 1.0 } else { 0.0 };
        }
        return out;
    }
    let inside = match side {
        Side::Right => a <= u && u < b,
        Side::Left => a < u && u <= b,
    };
    if !inside {
        return out;
    }
    // The function is the p-th of a knot vector that pads its local knots with p distinct knots
    // at each end: a basis function depends on its own knots only, and the padded vector's
    // domain is exactly the support [ξ₀, ξₚ₊₁].
    let Some(knots) = padded(knots, p, b - a) else { return out };
    let Ok(vector) = KnotVector::new(p, knots) else { return out };
    let Ok(jet) = vector.basis_jet::<ORDERS>(u, side.approach()) else { return out };
    let Some(j) = p.checked_sub(jet.first()) else { return out };
    for (k, o) in out.iter_mut().enumerate().take(n.min(p) + 1) {
        *o = jet.row(k).and_then(|row| row.get(j)).copied().unwrap_or(0.0);
    }
    out
}

/// `local` with `p` knots before and after it, each `step` apart and strictly beyond its ends.
fn padded(local: &[f64], p: usize, step: f64) -> Option<Vec<f64>> {
    let (&a, &b) = (local.first()?, local.last()?);
    if !(step > 0.0 && step.is_finite()) {
        return None;
    }
    let mut out = Vec::with_capacity(local.len() + 2 * p);
    let mut before = Vec::with_capacity(p);
    let mut at = a;
    for _ in 0..p {
        let next = at - step;
        if !(next < at && next.is_finite()) {
            return None;
        }
        before.push(next);
        at = next;
    }
    out.extend(before.into_iter().rev());
    out.extend_from_slice(local);
    let mut at = b;
    for _ in 0..p {
        let next = at + step;
        if !(next > at && next.is_finite()) {
            return None;
        }
        out.push(next);
        at = next;
    }
    Some(out)
}

/// The `degree + 1` basis functions of a B-spline with `knots` and `count` control points alive
/// at `t`, with their derivatives up to `order`: the index of the first of them and, for each,
/// its value and derivatives (element `k` the `k`-th). On the span used at `t` (the last
/// non-empty span starting at or before it, the domain's last span at its end). `None` outside
/// the domain or where scx cannot evaluate the basis.
pub fn basis_derivatives(knots: &[f64], degree: usize, count: usize, t: f64, order: usize) -> Option<(usize, Vec<Vec<f64>>)> {
    if degree == 0 || count <= degree || knots.len() != count + degree + 1 || !t.is_finite() || order > ORDERS {
        return None;
    }
    if t < *knots.get(degree)? || t > *knots.get(count)? {
        return None;
    }
    let vector = KnotVector::new(degree, knots.to_vec()).ok()?;
    let jet = vector.basis_jet::<ORDERS>(t, Approach::Above).ok()?;
    let ders = (0..=degree)
        .map(|j| {
            (0..=order).map(|k| if k > degree { Some(0.0) } else { jet.row(k).and_then(|row| row.get(j)).copied() }).collect::<Option<Vec<f64>>>()
        })
        .collect::<Option<Vec<_>>>()?;
    Some((jet.first(), ders))
}

/// The basis functions alive at `t` (clamped to the domain) and their first derivatives: the
/// index of the first and the two rows. `None` where scx cannot evaluate the basis.
pub(crate) fn values_and_slopes(knots: &[f64], degree: usize, t: f64) -> Option<(usize, Vec<f64>, Vec<f64>)> {
    let vector = KnotVector::new(degree, knots.to_vec()).ok()?;
    let derivs = vector.basis_derivs::<2>(t, Approach::Above).ok()?;
    Some((derivs.first(), derivs.row(0)?.to_vec(), derivs.row(1)?.to_vec()))
}

/// The binomial coefficient `(n k)` (zero for `k > n`), from scx; `0` past `2^53`, which no
/// spline degree here reaches.
pub fn binomial(n: usize, k: usize) -> f64 {
    scx_nurbs::bezier::binomial(n, k).unwrap_or(0.0)
}
