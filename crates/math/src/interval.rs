//! Rounded interval arithmetic for certified bounds: every result is widened outward past its
//! rounding error, so it holds the exact result of the operation on any numbers in the operands.
//! An undefined result (a division by an interval holding 0, a NaN) is the whole line, which no
//! test passes.
//!
//! The widening and the products whose result is subnormal are computed, where the floating
//! operation would be subnormal, on numbers scaled into the normal range, with bit for bit the
//! same values (a subnormal result costs an Intel core a microcode assist, 17 to 25 times the
//! time of a normal one).

use core::ops::{Add, Div, Mul, Sub};

/// The unit roundoff of `f64`, `2^-53` (half [`f64::EPSILON`]), for rounding to nearest.
pub const UNIT: f64 = f64::EPSILON * 0.5;

/// `gamma_n = n u / (1 - n u)` with `u` = [`UNIT`]: the relative error bound of a chain of `n`
/// correctly rounded floating operations.
#[must_use]
pub fn gamma(n: usize) -> f64 {
    #[allow(clippy::cast_precision_loss)]
    let nu = n as f64 * UNIT;
    nu / (1.0 - nu)
}

/// The next double above `x`; NaN and +infinity are returned as they are, both zeros give the
/// least positive subnormal.
#[must_use]
pub fn next_up(x: f64) -> f64 {
    if x.is_nan() || x == f64::INFINITY {
        x
    } else if x == 0.0 {
        f64::from_bits(1)
    } else if x > 0.0 {
        f64::from_bits(x.to_bits() + 1)
    } else {
        f64::from_bits(x.to_bits() - 1)
    }
}

/// The smaller of `a` and `b`, written `if b < a { b } else { a }`: a NaN `a` is kept.
#[inline]
pub fn cmin(a: f64, b: f64) -> f64 {
    if b < a { b } else { a }
}

/// The larger of `a` and `b`, written `if a < b { b } else { a }`: a NaN `a` is kept.
#[inline]
pub fn cmax(a: f64, b: f64) -> f64 {
    if a < b { b } else { a }
}

/// `x` moved down by twice the rounding error of an operation that gave `x`
/// (`|x| 2^-53`, or `2^-1075` below the normal range).
#[inline]
#[must_use]
pub fn round_down(x: f64) -> f64 {
    x - widening(x)
}

/// `x` moved up by twice the rounding error of an operation that gave `x`.
#[inline]
#[must_use]
pub fn round_up(x: f64) -> f64 {
    x + widening(x)
}

/// The relative part of [`widening`].
const WIDEN_REL: f64 = 2.3e-16;
/// The absolute part of [`widening`].
const WIDEN_ABS: f64 = 1.0e-300;
/// Below this, `|x| WIDEN_REL` is under the normal range (`9e-293 * 2.3e-16 = 2.07e-308`,
/// less than `f64::MIN_POSITIVE`, 2.2250738585072014e-308).
const WIDEN_TINY: f64 = 9.0e-293;

/// `|x| * 2.3e-16 + 1.0e-300`, bit for bit, the amount [`round_down`] and [`round_up`]
/// move `x` by.
///
/// For `0 < |x| <` [`WIDEN_TINY`] (every end of an interval that holds 0 is about 1e-300
/// from it) the product `|x| * 2.3e-16` is subnormal, and an Intel core takes a microcode
/// assist for every subnormal result: 28 ns against 1.6 ns for a normal one, which was
/// most of a G^n certificate's time. There it is computed on numbers scaled into the
/// normal range, as the floating operations round it ([`widening_tiny`]). Every other `x`
/// (0, a normal product, infinities, NaN) takes the expression itself.
#[inline]
fn widening(x: f64) -> f64 {
    let a = x.abs();
    if a > 0.0 && a < WIDEN_TINY {
        return widening_tiny(a);
    }
    a * WIDEN_REL + WIDEN_ABS
}

/// `2^n` for `-1022 <= n <= 1023`, exactly.
const fn pow2(n: i64) -> f64 {
    #[allow(clippy::cast_sign_loss)]
    f64::from_bits(((1023 + n) as u64) << 52)
}

/// Veltkamp's splitter for `f64`, `2^27 + 1`.
const SPLITTER: f64 = 134_217_729.0;

/// `x` as a high part of 26 bits and the rest, `x = hi + lo` exactly (Veltkamp), for `|x|`
/// under `2^995`.
#[inline]
fn split(x: f64) -> (f64, f64) {
    let t = SPLITTER * x;
    let hi = t - (t - x);
    (hi, x - hi)
}

/// `x y` as its rounded product and that product's error, `x y = p + e` exactly (Dekker),
/// for `|x|`, `|y|` under `2^995` with `|x y|` at least `2^-900`: every partial product is
/// then 0 or at least about `2^-106 |x y|`, a normal number, so none is rounded.
#[inline]
fn two_product(x: f64, y: f64) -> (f64, f64) {
    let p = x * y;
    let (xh, xl) = split(x);
    let (yh, yl) = split(y);
    (p, ((xh * yh - p) + xh * yl + xl * yh) + xl * yl)
}

/// `a * b`, bit for bit. Where the product is
/// subnormal, an Intel core takes a microcode assist (41 ns against 2 ns; a G^n
/// certificate meets one wherever an end about 1e-300 from 0 meets a number under about
/// 2e-8): there it is the product of the factors scaled into the normal range, rounded once
/// to the subnormal grid `2^-1074` scaled alike (ties to even; [`product_subnormal`]). Every
/// other product is the floating one.
#[inline]
fn product(a: f64, b: f64) -> f64 {
    let (ba, bb) = (a.to_bits(), b.to_bits());
    let (ea, eb) = ((ba >> 52) & 0x7ff, (bb >> 52) & 0x7ff);
    // |a b| < 2^(ea + eb - 2044): under 2^-1075 (rounds to 0, no assist) for ea + eb <= 969;
    // at least 2^-1022 (normal) for ea + eb >= 1024; subnormal inputs (e = 0) and
    // infinities or NaNs (e = 0x7ff) take the floating product
    if ea == 0 || eb == 0 || ea == 0x7ff || eb == 0x7ff || ea + eb <= 969 || ea + eb >= 1024 {
        return a * b;
    }
    product_subnormal(a, b).unwrap_or(a * b)
}

/// `x y`, positive, whose exact value is under `2^52` units of the grid it is scaled to,
/// rounded to that grid's nearest integer, ties to even: `p` is the rounded product scaled
/// to the grid (`x y 2^s` for a power of two `2^s`, so exactly the rounded `x y 2^s`) and
/// `e` the sign of the product's error. The grid's half units are `f64`s where `p` lies
/// (`p < 2^52`), so rounding the exact product to 53 bits never passes one: the two round
/// alike except where `p` is a half unit itself and the exact product lies off it, to the
/// side `e` says.
#[inline]
fn grid_rounded(p: f64, e: f64) -> f64 {
    // 2^52: adding it rounds a number in [0, 2^52) to an integer, ties to even
    const INTEGER: f64 = 4_503_599_627_370_496.0;
    let n = (p + INTEGER) - INTEGER;
    if e != 0.0 && (p - n).abs() == 0.5 {
        if e > 0.0 { p + 0.5 } else { p - 0.5 }
    } else {
        n
    }
}

/// [`product`] where it may be subnormal, for normal `a`, `b` with `969 < ea + eb < 1024`;
/// `None` where the product is not under the normal range after all (the caller's floating
/// product is then normal). Both factors are scaled by `2^300`, so the product, its error
/// and the grid `2^-1074` (now `2^-474`) are normal numbers, rounded once to that grid as
/// the floating product is (ties to even).
#[cold]
#[inline(never)]
fn product_subnormal(a: f64, b: f64) -> Option<f64> {
    // |a|, |b| < 1 (ea + eb < 1024 with both at least 1), at least 2^-1022: scaled, at
    // least 2^-722 and under 2^300, their product at least 2^-476
    let (p, e) = two_product(a.abs() * pow2(300), b.abs() * pow2(300));
    let units = p * pow2(474);
    if units >= pow2(52) {
        return None;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = grid_rounded(units, e) as u64;
    let sign = (a.to_bits() ^ b.to_bits()) & (1 << 63);
    Some(f64::from_bits(sign | n))
}

/// [`widening`] for a positive finite `a` under [`WIDEN_TINY`]: `a WIDEN_REL` rounded once
/// to the subnormal grid `2^-1074` (ties to even), then its sum with [`WIDEN_ABS`] rounded,
/// as the floating operations round them. Everything is scaled by `2^600`, so no operation
/// meets a subnormal number: `a 2^600` is at least `2^-474`, the grid is `2^-474`, and
/// `a WIDEN_REL 2^600` is under `2^52` of its units (`a WIDEN_REL < 2^-1022`). The sum and
/// the scaling back are of normal numbers, so they round as the unscaled sum does.
#[cold]
#[inline(never)]
fn widening_tiny(a: f64) -> f64 {
    let (p, e) = two_product(a * pow2(600), WIDEN_REL);
    let t = grid_rounded(p * pow2(474), e) * pow2(-474);
    (t + WIDEN_ABS * pow2(600)) * pow2(-600)
}

/// The closed interval `[lo, hi]`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ivl {
    /// The lower end.
    pub lo: f64,
    /// The upper end.
    pub hi: f64,
}

impl From<f64> for Ivl {
    /// The point interval `[d, d]`.
    #[inline]
    fn from(d: f64) -> Self {
        Self { lo: d, hi: d }
    }
}

impl Ivl {
    /// The interval `[lo, hi]`, ends taken as given.
    #[must_use]
    pub const fn new(lo: f64, hi: f64) -> Self {
        Self { lo, hi }
    }

    /// The whole line.
    #[must_use]
    pub const fn whole() -> Self {
        Self::new(f64::NEG_INFINITY, f64::INFINITY)
    }

    /// `[a, b]` rounded outward, or the whole line if either is NaN.
    #[must_use]
    #[inline]
    pub fn checked(a: f64, b: f64) -> Self {
        if a.is_nan() || b.is_nan() { Self::whole() } else { Self::new(round_down(a), round_up(b)) }
    }

    /// The square roots of its non-negative part (the whole line
    /// if it has none).
    #[must_use]
    pub fn sqrt(self) -> Self {
        // !(x.hi >= 0.0): a NaN end fails it too
        let has_non_negative = self.hi >= 0.0;
        if !has_non_negative {
            return Self::whole();
        }
        Self::checked(cmax(self.lo, 0.0).sqrt(), self.hi.sqrt())
    }

    /// The largest magnitude in it.
    #[must_use]
    #[inline]
    pub fn mag(self) -> f64 {
        cmax(self.lo.abs(), self.hi.abs())
    }

    /// Its middle.
    #[must_use]
    #[inline]
    pub fn mid(self) -> f64 {
        0.5 * (self.lo + self.hi)
    }

    /// The smallest interval holding both.
    #[must_use]
    #[inline]
    pub fn hull(self, b: Self) -> Self {
        Self::new(cmin(self.lo, b.lo), cmax(self.hi, b.hi))
    }

    /// Both ends are finite and in order.
    #[must_use]
    pub fn is_finite(self) -> bool {
        self.lo.is_finite() && self.hi.is_finite() && self.lo <= self.hi
    }
}

impl Add for Ivl {
    type Output = Self;
    #[inline]
    fn add(self, b: Self) -> Self {
        Self::checked(self.lo + b.lo, self.hi + b.hi)
    }
}

impl Sub for Ivl {
    type Output = Self;
    #[inline]
    fn sub(self, b: Self) -> Self {
        Self::checked(self.lo - b.hi, self.hi - b.lo)
    }
}

impl Mul for Ivl {
    type Output = Self;
    #[inline]
    fn mul(self, b: Self) -> Self {
        // A point operand (both ends the same bits, as `Ivl::from` makes) gives two distinct
        // end products, not four: the other two are the same products again, which the min
        // and max below take unchanged, so these are the four-product ends bit for bit.
        if b.lo.to_bits() == b.hi.to_bits() || self.lo.to_bits() == self.hi.to_bits() {
            let (p0, p1) = if b.lo.to_bits() == b.hi.to_bits() {
                (product(self.lo, b.lo), product(self.hi, b.lo))
            } else {
                (product(self.lo, b.lo), product(self.lo, b.hi))
            };
            if p0.is_nan() || p1.is_nan() {
                return Self::whole();
            }
            return Self::checked(cmin(p0, p1), cmax(p0, p1));
        }
        let p0 = product(self.lo, b.lo);
        let rest = [product(self.lo, b.hi), product(self.hi, b.lo), product(self.hi, b.hi)];
        let mut lo = p0;
        let mut hi = p0;
        for pi in rest {
            if pi.is_nan() {
                return Self::whole();
            }
            lo = cmin(lo, pi);
            hi = cmax(hi, pi);
        }
        Self::checked(lo, hi)
    }
}

impl Div for Ivl {
    type Output = Self;
    #[inline]
    fn div(self, b: Self) -> Self {
        let excludes_zero = b.lo > 0.0 || b.hi < 0.0;
        if !excludes_zero {
            return Self::whole();
        }
        self * Self::checked(1.0 / b.hi, 1.0 / b.lo)
    }
}

/// The next double below `x`: [`next_up`] of `-x`, negated.
#[must_use]
pub fn next_down(x: f64) -> f64 {
    -next_up(-x)
}

// The ray proof interval, rounded outward by one ulp at each step: main's
// `cad_geom::interval::Interval` and `ray_bounds`, moved here unchanged so a mesh pick tests a
// ray against a box with the same arithmetic.

/// An outward enclosure of a scalar quantity.
#[derive(Clone, Copy, Debug, Default)]
#[must_use]
pub struct Interval {
    /// Lower enclosure endpoint.
    pub lo: f64,
    /// Upper enclosure endpoint.
    pub hi: f64,
}

impl Interval {
    /// Exactly zero.
    pub const ZERO: Self = Self::point(0.0);
    /// The whole line: the enclosure of a value nothing bounds.
    pub const WHOLE: Self = Self {
        lo: f64::NEG_INFINITY,
        hi: f64::INFINITY,
    };
    /// The closed unit interval.
    pub const UNIT: Self = Self { lo: 0.0, hi: 1.0 };
    /// The interval of half-widths about a midpoint, `[-0.5, 0.5]`.
    pub const CENTERED: Self = Self { lo: -0.5, hi: 0.5 };

    /// A singleton with the supplied value as both endpoints.
    pub const fn point(value: f64) -> Self {
        Self {
            lo: value,
            hi: value,
        }
    }

    fn rounded(lo: f64, hi: f64) -> Self {
        if lo.is_finite() && hi.is_finite() && lo <= hi {
            Self {
                lo: -next_up(-lo),
                hi: next_up(hi),
            }
        } else {
            Self::WHOLE
        }
    }

    /// Whether both endpoints are finite and ordered.
    pub fn is_finite(self) -> bool {
        self.lo.is_finite() && self.hi.is_finite() && self.lo <= self.hi
    }

    /// The range of the square, retaining its zero lower bound across the origin.
    pub fn square(self) -> Self {
        if !self.is_finite() {
            return Self::WHOLE;
        }
        let low = if self.lo <= 0.0 && self.hi >= 0.0 {
            0.0
        } else {
            self.lo.abs().min(self.hi.abs())
        };
        let high = self.lo.abs().max(self.hi.abs());
        Self {
            lo: next_down(low * low).max(0.0),
            hi: next_up(high * high),
        }
    }
    /// The positive square root of a nonnegative finite interval.
    pub fn sqrt(self) -> Self {
        if !self.is_finite() || self.lo < 0.0 {
            Self::WHOLE
        } else {
            Self {
                lo: next_down(self.lo.sqrt()).max(0.0),
                hi: next_up(self.hi.sqrt()),
            }
        }
    }

    /// Whether both endpoints are exactly zero.
    pub fn is_zero(self) -> bool {
        self.lo == 0.0 && self.hi == 0.0
    }

    /// Whether zero lies within the closed interval.
    pub fn contains_zero(self) -> bool {
        self.lo <= 0.0 && self.hi >= 0.0
    }

    /// An enclosure of all sums.
    #[allow(clippy::should_implement_trait)]
    pub fn add(self, other: Self) -> Self {
        if self.is_zero() {
            other
        } else if other.is_zero() {
            self
        } else {
            Self::rounded(self.lo + other.lo, self.hi + other.hi)
        }
    }

    fn neg(self) -> Self {
        Self {
            lo: -self.hi,
            hi: -self.lo,
        }
    }

    /// An enclosure of all differences.
    #[allow(clippy::should_implement_trait)]
    pub fn sub(self, other: Self) -> Self {
        if self.is_finite() && self.lo == self.hi && self.lo == other.lo && self.lo == other.hi {
            Self::ZERO
        } else {
            self.add(other.neg())
        }
    }

    fn products(values: [f64; 4]) -> Self {
        if values.iter().any(|value| !value.is_finite()) {
            return Self::WHOLE;
        }
        Self::rounded(
            values.into_iter().fold(f64::INFINITY, f64::min),
            values.into_iter().fold(f64::NEG_INFINITY, f64::max),
        )
    }

    /// An enclosure of all products.
    #[allow(clippy::should_implement_trait)]
    pub fn mul(self, other: Self) -> Self {
        if !self.is_finite() || !other.is_finite() {
            Self::WHOLE
        } else if self.is_zero() || other.is_zero() {
            Self::ZERO
        } else {
            Self::products([
                self.lo * other.lo,
                self.lo * other.hi,
                self.hi * other.lo,
                self.hi * other.hi,
            ])
        }
    }

    /// An enclosure after multiplication by a scalar.
    pub fn scale(self, factor: f64) -> Self {
        if factor == 1.0 {
            self
        } else if factor == -1.0 {
            self.neg()
        } else {
            self.mul(Self::point(factor))
        }
    }

    /// An enclosure of all quotients, unbounded when the divisor contains zero.
    #[allow(clippy::should_implement_trait)]
    pub fn div(self, other: Self) -> Self {
        if !self.is_finite() || !other.is_finite() || other.contains_zero() {
            Self::WHOLE
        } else if other.lo == 1.0 && other.hi == 1.0 {
            self
        } else if other.lo == -1.0 && other.hi == -1.0 {
            self.neg()
        } else if self.is_zero() {
            Self::ZERO
        } else {
            Self::products([
                self.lo / other.lo,
                self.lo / other.hi,
                self.hi / other.lo,
                self.hi / other.hi,
            ])
        }
    }

    /// The smallest interval covering both enclosures.
    pub fn hull(self, other: Self) -> Self {
        Self {
            lo: self.lo.min(other.lo),
            hi: self.hi.max(other.hi),
        }
    }

    /// The overlap, when the intervals have a point in common.
    pub fn intersect(self, other: Self) -> Option<Self> {
        let result = Self {
            lo: self.lo.max(other.lo),
            hi: self.hi.min(other.hi),
        };
        (result.lo <= result.hi).then_some(result)
    }

    /// The midpoint, calculated without overflow for finite endpoints.
    pub fn midpoint(self) -> f64 {
        self.lo * 0.5 + self.hi * 0.5
    }

    /// The endpoints, from low to high.
    pub fn pair(self) -> [f64; 2] {
        [self.lo, self.hi]
    }
}

type I = Interval;

/// Intersect an enclosed box with a ray's parameter range using outward intervals.
pub fn ray_bounds(
    bounds: [I; 3],
    origin: [f64; 3],
    direction: [f64; 3],
    mut depth: I,
) -> Option<I> {
    for ((bound, origin), direction) in bounds.into_iter().zip(origin).zip(direction) {
        if direction == 0.0 {
            if origin < bound.lo || bound.hi < origin {
                return None;
            }
        } else {
            let slab = bound.sub(I::point(origin)).div(I::point(direction));
            depth = depth.intersect(slab)?;
        }
    }
    Some(depth)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The four end products of `a * b`, as the product took them before the point
    /// shortcut: the reference the shortcut must match bit for bit.
    fn four_products(a: Ivl, b: Ivl) -> Ivl {
        let p0 = product(a.lo, b.lo);
        let rest = [product(a.lo, b.hi), product(a.hi, b.lo), product(a.hi, b.hi)];
        let (mut lo, mut hi) = (p0, p0);
        for pi in rest {
            if pi.is_nan() {
                return Ivl::whole();
            }
            lo = cmin(lo, pi);
            hi = cmax(hi, pi);
        }
        Ivl::checked(lo, hi)
    }

    /// A product with a point operand (either side) is the four-product one bit for bit,
    /// signed zeros, infinities, NaN and subnormal products included.
    #[test]
    fn a_point_operand_gives_the_four_product_ends_bit_for_bit() {
        let mut seed = 0x2545_f491_4f6c_dd1d_u64;
        let mut next = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let specials = [0.0, -0.0, 1.0, -1.0, 1e-300, -1e-300, 2e-8, f64::MIN_POSITIVE, f64::INFINITY, f64::NEG_INFINITY, f64::NAN, 1e300];
        let mut values: Vec<f64> = specials.to_vec();
        for _ in 0..400 {
            let x = f64::from_bits(next());
            if x.is_finite() {
                values.push(x);
            }
        }
        let same = |x: Ivl, y: Ivl| x.lo.to_bits() == y.lo.to_bits() && x.hi.to_bits() == y.hi.to_bits();
        for &p in &values {
            let point = Ivl::from(p);
            for &a in &values {
                for &b in specials.iter().chain(values.iter().take(40)) {
                    let other = Ivl::new(a.min(b), a.max(b));
                    let (x, y) = (other * point, four_products(other, point));
                    assert!(same(x, y), "{other:?} * {point:?}: {x:?} against {y:?}");
                    let (x, y) = (point * other, four_products(point, other));
                    assert!(same(x, y), "{point:?} * {other:?}: {x:?} against {y:?}");
                }
            }
        }
    }

    /// The integer product is the floating one bit for bit, over every pair of binades
    /// whose product can be subnormal (random significands and signs, a fixed seed), on
    /// both sides of that window, and on the special values.
    #[test]
    fn the_product_is_the_floating_one_bit_for_bit() {
        let same = |a: f64, b: f64| {
            let (p, e) = (product(a, b), a * b);
            assert!(p.to_bits() == e.to_bits() || (p.is_nan() && e.is_nan()), "{a:e} * {b:e}: {p:e} against {e:e}");
        };
        let mut seed = 0x9e37_79b9_7f4a_7c15_u64;
        let mut next = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        for ea in (1_u64..1030).step_by(7) {
            for d in 960_u64..1030 {
                let Some(eb) = d.checked_sub(ea).filter(|&e| (1..0x7ff).contains(&e)) else {
                    continue;
                };
                for _ in 0..40 {
                    let a = f64::from_bits((next() & (1 << 63)) | (ea << 52) | (next() >> 12));
                    let b = f64::from_bits((next() & (1 << 63)) | (eb << 52) | (next() >> 12));
                    same(a, b);
                }
                // exact powers of two and all-ones significands: the ties and the edges
                same(f64::from_bits(ea << 52), f64::from_bits(eb << 52));
                same(f64::from_bits((ea << 52) | ((1 << 52) - 1)), f64::from_bits((eb << 52) | ((1 << 52) - 1)));
                same(f64::from_bits((ea << 52) | (1 << 51)), f64::from_bits((eb << 52) | 1));
            }
        }
        for (a, b) in [
            (0.0, 1.0e-300),
            (-0.0, 3.0),
            (f64::MIN_POSITIVE, 0.5),
            (f64::MIN_POSITIVE / 8.0, 3.0),
            (1.0e-300, 1.0e-10),
            (-1.0e-300, 1.0e-300),
            (f64::INFINITY, 1.0e-300),
            (f64::NAN, 1.0),
            (1.0e-160, 1.0e-160),
        ] {
            same(a, b);
            same(b, a);
        }
    }

    /// The integer widening is the floating expression bit for bit: over every binade
    /// from the least normal number to past the threshold (random significands, a fixed
    /// seed), at the ends, and on the special values.
    #[test]
    fn the_widening_is_the_expression_bit_for_bit() {
        let expr = |x: f64| x.abs() * WIDEN_REL + WIDEN_ABS;
        let same = |x: f64| {
            let (w, e) = (widening(x), expr(x));
            assert!(w.to_bits() == e.to_bits() || (w.is_nan() && e.is_nan()), "{x:e}: {w:e} against {e:e}");
        };
        let mut seed = 0x2545_f491_4f6c_dd1d_u64;
        // biased exponents 1 (the least normal binade) to 60 (about 1e-290)
        for e in 1_u64..=60 {
            for _ in 0..20_000 {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                let x = f64::from_bits((e << 52) | (seed & ((1 << 52) - 1)));
                same(x);
                same(-x);
            }
            same(f64::from_bits(e << 52));
            same(f64::from_bits((e << 52) | ((1 << 52) - 1)));
        }
        for x in [
            0.0,
            -0.0,
            f64::MIN_POSITIVE,
            f64::MIN_POSITIVE / 4.0,
            f64::from_bits(1),
            f64::from_bits((1 << 52) - 1),
            1.0e-310,
            -3.0e-320,
            WIDEN_TINY,
            f64::from_bits(WIDEN_TINY.to_bits() - 1),
            1.0e-300,
            -1.0e-300,
            1.0,
            f64::INFINITY,
            f64::NAN,
        ] {
            same(x);
        }
    }

    /// The significand and the biased exponent of a positive finite `x`: `x = m 2^(e - 1075)`.
    fn significand_exponent(x: f64) -> (u64, u64) {
        let bits = x.to_bits();
        let e = (bits >> 52) & 0x7ff;
        let f = bits & ((1 << 52) - 1);
        if e == 0 { (f, 1) } else { (f | (1 << 52), e) }
    }

    /// The inverse of an odd `m` modulo `2^64` (Newton's iteration, each step doubling the
    /// bits that are right, from 3).
    fn inverse_odd(m: u64) -> u64 {
        let mut x = m;
        for _ in 0..6 {
            x = x.wrapping_mul(2_u64.wrapping_sub(m.wrapping_mul(x)));
        }
        x
    }

    fn xorshift(seed: &mut u64) -> u64 {
        *seed ^= *seed << 13;
        *seed ^= *seed >> 7;
        *seed ^= *seed << 17;
        *seed
    }

    /// The widening is the expression bit for bit where its rounding is hardest: products
    /// `a WIDEN_REL` that lie on a half unit of the subnormal grid, or a few units of their
    /// last place beside one, and subnormal products whose sum with `WIDEN_ABS` lies on a
    /// half unit of its last place, or beside one.
    #[test]
    fn the_widening_rounds_its_ties_as_the_expression_does() {
        let expr = |x: f64| x * WIDEN_REL + WIDEN_ABS;
        let mut seed = 0x51f1_5eed_0bad_cafe_u64;
        let (mc, ec) = significand_exponent(WIDEN_REL);
        let twos = mc.trailing_zeros();
        let inv = inverse_odd(mc >> twos);
        let mut met = 0;
        // first rounding: a ma mc 2^(ea + ec - 1076) units, a tie where the last
        // sh = 1076 - ea - ec bits of ma mc are 1 then 0s (ma below 2^53 reaches sh <= 52)
        for ea in 1_u64..60 {
            let Some(sh) = 1076_u64.checked_sub(ea + ec).filter(|&s| s > u64::from(twos) + 1 && s <= 52) else {
                continue;
            };
            let sh_odd = sh - u64::from(twos);
            for delta in [-2_i64, -1, 0, 1, 2] {
                for _ in 0..200 {
                    let half = 1_u64 << (sh - 1);
                    let want = half.wrapping_add_signed(delta << twos) >> twos;
                    let low = want.wrapping_mul(inv) & ((1 << sh_odd) - 1);
                    let high = xorshift(&mut seed) & ((1 << 52) - 1) & !((1 << sh_odd) - 1);
                    let ma = (1 << 52) | high | low;
                    let a = f64::from_bits((ea << 52) | (ma & ((1 << 52) - 1)));
                    if (u128::from(ma) * u128::from(mc)) & ((1 << sh) - 1) == u128::from(half) {
                        met += 1;
                    }
                    let (w, e) = (widening(a), expr(a));
                    assert_eq!(w.to_bits(), e.to_bits(), "{a:e}: {w:e} against {e:e}");
                }
            }
        }
        assert!(met > 0, "no product met a tie of the first rounding");
        // second rounding: n units of 2^-1074 against WIDEN_ABS's last place, 2^(ef - 1075),
        // a tie where the last ef - 1 bits of n are 1 then 0s
        let (_, ef) = significand_exponent(WIDEN_ABS);
        let sh2 = ef - 1;
        let mut met = 0;
        for delta in [-1_i64, 0, 1] {
            for _ in 0..2_000 {
                let above = xorshift(&mut seed) % (1 << (51 - sh2));
                let n = ((above << sh2) | (1 << (sh2 - 1))).wrapping_add_signed(delta);
                // a with a WIDEN_REL closest to n units, worked out on scaled numbers
                #[allow(clippy::cast_precision_loss)]
                let a = (n as f64 * pow2(-474) / WIDEN_REL) * pow2(-600);
                for a in [a, f64::from_bits(a.to_bits() + 1), f64::from_bits(a.to_bits() - 1)] {
                    if (a * WIDEN_REL).to_bits() & ((1 << sh2) - 1) == 1 << (sh2 - 1) {
                        met += 1;
                    }
                    let (w, e) = (widening(a), expr(a));
                    assert_eq!(w.to_bits(), e.to_bits(), "{a:e}: {w:e} against {e:e}");
                }
            }
        }
        assert!(met > 0, "no product met a tie of the second rounding");
    }

    /// The product is the floating one bit for bit where its rounding to the subnormal grid
    /// is hardest: exact products on a half unit of the grid, and the nearest products on
    /// either side of one that the factors' significands can make, with every sign.
    #[test]
    fn the_product_rounds_its_ties_as_the_floating_one_does() {
        let mut seed = 0x7e57_ab1e_d00d_f00d_u64;
        let mut met = 0;
        // ma mb 2^(ea + eb - 1076) units of 2^-1074: sh = 1076 - ea - eb from 53 (ea + eb =
        // 1023) up; ma = 2^v oa with v = sh - 50 so that mb's last 50 bits are solved for
        for sh in 53_u64..=101 {
            let v = sh - 50;
            for delta in [-1_i64, 0, 1] {
                for _ in 0..100 {
                    let above_v = xorshift(&mut seed) & ((1 << 52) - 1) & !((1 << (v + 1)) - 1);
                    let ma = (1 << 52) | above_v | (1 << v);
                    let oa = ma >> v;
                    let half = 1_u128 << (sh - 1);
                    let want = (half as i128 + i128::from(delta) * (1_i128 << v)) as u128;
                    let want = u64::try_from((want >> v) & ((1 << 50) - 1)).unwrap_or(0);
                    let low = want.wrapping_mul(inverse_odd(oa)) & ((1 << 50) - 1);
                    let high = xorshift(&mut seed) & ((1 << 52) - 1) & !((1 << 50) - 1);
                    let mb = (1 << 52) | high | low;
                    if (u128::from(ma) * u128::from(mb)) & ((1 << sh) - 1) == half {
                        met += 1;
                    }
                    let sum = 1076 - sh;
                    let ea = 1 + xorshift(&mut seed) % (sum - 1);
                    let eb = sum - ea;
                    for signs in 0..4_u64 {
                        let a = f64::from_bits(((signs & 1) << 63) | (ea << 52) | (ma & ((1 << 52) - 1)));
                        let b = f64::from_bits(((signs >> 1) << 63) | (eb << 52) | (mb & ((1 << 52) - 1)));
                        let (p, e) = (product(a, b), a * b);
                        assert_eq!(p.to_bits(), e.to_bits(), "{a:e} * {b:e}: {p:e} against {e:e}");
                    }
                }
            }
        }
        assert!(met > 0, "no product met a tie");
    }

    #[test]
    fn operations_enclose_their_exact_results() {
        let a = Ivl::new(1.0, 2.0);
        let b = Ivl::new(-3.0, 0.5);
        let s = a + b;
        assert!(s.lo < -2.0 && s.hi > 2.5);
        let d = a - b;
        assert!(d.lo < 0.5 && d.hi > 5.0);
        let m = a * b;
        assert!(m.lo < -6.0 && m.hi > 1.0);
        assert!(m.lo > -6.0 - 1e-14 && m.hi < 1.0 + 1e-14);
        // 1 / 3 is not a double: the quotient's interval straddles it
        let q = Ivl::from(1.0) / Ivl::from(3.0);
        assert!(q.lo < 1.0 / 3.0 && q.hi > 1.0 / 3.0);
        assert!(q.lo > 0.0);
    }

    /// A square root of a negative interval and a quotient by one holding 0 are the whole line.
    #[test]
    fn undefined_results_are_the_whole_line() {
        assert_eq!(Ivl::from(1.0) / Ivl::new(-1.0, 1.0), Ivl::whole());
        assert_eq!(Ivl::new(-2.0, -1.0).sqrt(), Ivl::whole());
        assert_eq!(Ivl::whole() * Ivl::from(0.0), Ivl::whole());
        assert_eq!(Ivl::from(f64::NAN) + Ivl::from(1.0), Ivl::whole());
        // a NaN in the first product is kept by std::min and caught by sm_Checked
        assert_eq!(Ivl::new(f64::NAN, 1.0) * Ivl::from(2.0), Ivl::whole());
    }

    #[test]
    fn next_up_keeps_signed_zero_subnormals_and_extreme_values() {
        let tiny = f64::from_bits(1);
        for (value, expected) in [
            (0.0, tiny),
            (-0.0, tiny),
            (tiny, 2.0 * tiny),
            (-tiny, -0.0),
            (1.0, 1.0 + f64::EPSILON),
            (-1.0, -1.0 + f64::EPSILON / 2.0),
            (f64::MAX, f64::INFINITY),
            (f64::NEG_INFINITY, -f64::MAX),
            (f64::INFINITY, f64::INFINITY),
        ] {
            assert_eq!(next_up(value).to_bits(), expected.to_bits());
        }
        assert!(next_up(f64::NAN).is_nan());
    }

    #[test]
    fn rounding_bounds_keep_the_previous_bits() {
        assert_eq!(UNIT.to_bits(), (f64::EPSILON / 2.0).to_bits());
        let powers = (0..usize::BITS).flat_map(|bit| {
            let n = 1usize << bit;
            [n - 1, n, n + 1]
        });
        for n in (0..=4096).chain(powers).chain([usize::MAX]) {
            let nu = n as f64 * f64::EPSILON / 2.0;
            assert_eq!(gamma(n).to_bits(), (nu / (1.0 - nu)).to_bits());
        }
    }

    #[test]
    fn sqrt_mag_mid_hull() {
        let r = Ivl::new(-1.0, 4.0).sqrt();
        assert!(r.lo < 0.0 && r.lo > -1e-299 && r.hi > 2.0 && r.hi < 2.0 + 1e-15);
        assert_eq!(Ivl::new(-3.0, 2.0).mag(), 3.0);
        assert_eq!(Ivl::new(-3.0, 2.0).mid(), -0.5);
        assert_eq!(Ivl::new(0.0, 1.0).hull(Ivl::new(-1.0, 0.5)), Ivl::new(-1.0, 1.0));
    }
}
