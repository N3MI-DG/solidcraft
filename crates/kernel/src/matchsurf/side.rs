//! Which side of a face a surface match moves: main's `SurfaceEval::match_side` (#34799), which scx
//! has nothing for yet. The surface comes as its point and derivatives.

use solidcraft_math::Vec3Geom as _;
use solidcraft_math::det;
use solidcraft_values::Vec3;

/// Which parameter-rectangle side of a face a surface match moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum MatchSide {
    /// The `u = u0` side (runs along `v`).
    U0,
    /// The `u = u1` side (runs along `v`).
    U1,
    /// The `v = v0` side (runs along `u`).
    V0,
    /// The `v = v1` side (runs along `u`).
    V1,
}

/// Why [`match_side`] could not unambiguously pick a side to move.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum MatchSideError {
    /// The target polyline has no positive-length segments.
    DegenerateTarget,
    /// No non-degenerate side of the face runs along the target chain.
    NoAlignedSide,
    /// Two aligned sides sit equally close to the target chain.
    Ambiguous,
    /// The surface could not be evaluated along one of its boundaries.
    Eval,
}

/// Which parameter-rectangle side of a surface should move to meet `target_poly` in a
/// surface match (#34799).
///
/// `derivs` gives the surface's point and its derivatives along u and v.
///
/// Pairs each non-degenerate side with `target_poly` by arc-length fraction in both
/// orientations (and across cyclic shifts when the target is closed), comparing positions,
/// endpoint-to-corner proximity, exact surface tangents, end-to-end chord direction, and
/// mean alignment and distance against the nearest target segment.
///
/// A side counts as aligned when either its paired alignment (max of mean tangent alignment
/// and chord alignment) or its mean `|cos|` against the nearest target segment reaches `0.5`,
/// so a perpendicular side is never twisted onto the target while a side running along part
/// of a longer open or closed target still qualifies. Aligned sides are ranked by
/// `paired_distance / alignment`; if the top scores lie within `1%` of the best, the tied
/// sides are compared by mean nearest-point distance and [`MatchSideError::Ambiguous`] is
/// returned only when those distances are within `1%` too.
pub(super) fn match_side(
    derivs: impl Fn(f64, f64) -> Option<(Vec3, Vec3, Vec3)>,
    ranges: [(f64, f64); 2],
    target_poly: &[Vec3],
) -> Result<MatchSide, MatchSideError> {
    const SAMPLES: usize = 17;
    const CLOSED_SHIFTS: usize = 16;
    const MIN_ALIGNMENT: f64 = 0.5;
    const AMBIGUITY_REL: f64 = 1e-2;
    const DEGENERATE_LEN: f64 = 1e-9;

    let unit_dir = |v: Vec3| -> Option<Vec3> {
        let max_c = v.x.abs().max(v.y.abs()).max(v.z.abs());
        if !(max_c.is_finite() && max_c > 0.0) {
            return None;
        }
        let scaled = v * (1.0 / max_c);
        let n2 = scaled.dot(scaled);
        if !(n2.is_finite() && n2 > 0.0) {
            return None;
        }
        let u = scaled * (1.0 / det::sqrt(n2));
        (u.x.is_finite() && u.y.is_finite() && u.z.is_finite()).then_some(u)
    };

    let mut segs: Vec<(Vec3, Vec3, f64, f64)> = Vec::new();
    let mut total_len = 0.0_f64;
    for (&a, &b) in target_poly.iter().zip(target_poly.iter().skip(1)) {
        let ab = b - a;
        let len_sq = ab.dot(ab);
        if !(len_sq.is_finite() && len_sq > DEGENERATE_LEN * DEGENERATE_LEN) {
            continue;
        }
        let len = det::sqrt(len_sq);
        let unit = ab * (1.0 / len);
        let start = total_len;
        total_len += len;
        segs.push((a, unit, start, total_len));
    }
    if segs.is_empty() || !(total_len.is_finite() && total_len > DEGENERATE_LEN) {
        return Err(MatchSideError::DegenerateTarget);
    }

    let Some(&(t_start, _, _, _)) = segs.first() else {
        return Err(MatchSideError::DegenerateTarget);
    };
    let Some(&(last_a, last_u, last_s0, last_s1)) = segs.last() else {
        return Err(MatchSideError::DegenerateTarget);
    };
    let t_end = last_a + last_u * (last_s1 - last_s0);
    let t_chord = t_end - t_start;
    let t_chord_len = det::sqrt(t_chord.dot(t_chord));
    let target_closed = t_chord_len <= 1e-6 * total_len;
    let t_chord_unit = if target_closed { None } else { unit_dir(t_chord) };

    let sample_target = |frac: f64| -> (Vec3, Vec3) {
        let s = frac.clamp(0.0, 1.0) * total_len;
        let idx = segs.partition_point(|&(_, _, _, end)| end < s).min(segs.len().saturating_sub(1));
        let Some(&(a, unit, start, end)) = segs.get(idx).or_else(|| segs.last()) else {
            return (t_start, Vec3::ZERO);
        };
        let local = (s - start).max(0.0).min((end - start).max(0.0));
        (a + unit * local, unit)
    };

    let [(u0, u1), (v0, v1)] = ranges;
    let sides = [
        (MatchSide::U0, true, u0, (v0, v1)),
        (MatchSide::U1, true, u1, (v0, v1)),
        (MatchSide::V0, false, v0, (u0, u1)),
        (MatchSide::V1, false, v1, (u0, u1)),
    ];

    let mut candidates: Vec<(f64, f64, MatchSide)> = Vec::new();

    for (side, is_u, fixed, (a0, a1)) in sides {
        let mut side_samples: Vec<(Vec3, Option<Vec3>, f64)> = Vec::new();
        let mut align_samples = 0_usize;
        let mut side_len = 0.0_f64;
        let mut prev_pt: Option<Vec3> = None;
        let dir_sign = if a1 >= a0 { 1.0 } else { -1.0 };

        for k in 0..SAMPLES {
            let frac = (k as f64) / ((SAMPLES - 1) as f64);
            let along = a0 + (a1 - a0) * frac;
            let (u, v) = if is_u { (fixed, along) } else { (along, fixed) };
            let Some((p, du, dv)) = derivs(u, v) else {
                return Err(MatchSideError::Eval);
            };
            if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
                return Err(MatchSideError::Eval);
            }
            if let Some(prev) = prev_pt {
                let dp = p - prev;
                let d2 = dp.dot(dp);
                if d2.is_finite() && d2 > 0.0 {
                    side_len += det::sqrt(d2);
                }
            }
            prev_pt = Some(p);
            let tang = (if is_u { dv } else { du }) * dir_sign;
            let unit_tan = unit_dir(tang);
            if unit_tan.is_some() {
                align_samples += 1;
            }
            side_samples.push((p, unit_tan, side_len));
        }

        if !(side_len.is_finite() && side_len > DEGENERATE_LEN) || align_samples == 0 {
            continue;
        }
        let (Some(&(side_start, _, _)), Some(&(side_end, _, _))) = (side_samples.first(), side_samples.last()) else {
            continue;
        };
        let s_chord = side_end - side_start;
        let s_chord_len = det::sqrt(s_chord.dot(s_chord));
        let s_chord_unit = if s_chord_len > 1e-6 * side_len { unit_dir(s_chord) } else { None };

        let mut sum_nearest_dist = 0.0_f64;
        let mut sum_nearest_align = 0.0_f64;
        for &(pt, tan_opt, _) in &side_samples {
            let mut best_d2 = f64::INFINITY;
            let mut best_unit = Vec3::ZERO;
            for &(a, unit, start, end) in &segs {
                let seg_len = (end - start).max(0.0);
                let proj = (pt - a).dot(unit);
                let clamped = proj.max(0.0).min(seg_len);
                let closest = a + unit * clamped;
                let diff = pt - closest;
                let d2 = diff.dot(diff);
                if !d2.is_finite() {
                    return Err(MatchSideError::Eval);
                }
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_unit = unit;
                }
            }
            if !best_d2.is_finite() {
                return Err(MatchSideError::Eval);
            }
            sum_nearest_dist += det::sqrt(best_d2);
            if let Some(st) = tan_opt {
                let cos_abs = st.dot(best_unit).abs();
                if cos_abs.is_finite() {
                    sum_nearest_align += cos_abs;
                }
            }
        }
        let mean_nearest_dist = sum_nearest_dist / (side_samples.len() as f64);
        let mean_nearest_align = sum_nearest_align / (align_samples as f64);
        if !(mean_nearest_dist.is_finite() && mean_nearest_align.is_finite()) {
            return Err(MatchSideError::Eval);
        }

        let shifts = if target_closed { CLOSED_SHIFTS } else { 1 };
        let mut best_side_score = f64::INFINITY;

        for reversed in [false, true] {
            for sh in 0..shifts {
                let shift = (sh as f64) / (shifts as f64);
                let mut sum_dist = 0.0_f64;
                let mut sum_tan = 0.0_f64;
                for &(pt, tan_opt, cum) in &side_samples {
                    let f = cum / side_len;
                    let mut tf = if reversed { 1.0 - f } else { f };
                    if target_closed {
                        tf = (tf + shift).rem_euclid(1.0);
                    }
                    let (tq, tu) = sample_target(tf);
                    let diff = pt - tq;
                    let d2 = diff.dot(diff);
                    if !d2.is_finite() {
                        return Err(MatchSideError::Eval);
                    }
                    sum_dist += det::sqrt(d2);
                    if let Some(st) = tan_opt {
                        let tu_dir = if reversed { tu * -1.0 } else { tu };
                        let dot = st.dot(tu_dir);
                        if dot.is_finite() {
                            sum_tan += dot;
                        }
                    }
                }

                let mean_dist = sum_dist / (side_samples.len() as f64);
                let mean_tan_align = sum_tan / (align_samples as f64);
                let (signed_align, paired_dist) = if target_closed {
                    (mean_tan_align, mean_dist)
                } else {
                    let chord_align = match (s_chord_unit, t_chord_unit) {
                        (Some(sc), Some(tc)) => sc.dot(if reversed { tc * -1.0 } else { tc }),
                        _ => 0.0,
                    };
                    let (e0, e1) = if reversed { (t_end, t_start) } else { (t_start, t_end) };
                    let d0 = side_start - e0;
                    let d1 = side_end - e1;
                    let end_dist = 0.5 * (det::sqrt(d0.dot(d0)) + det::sqrt(d1.dot(d1)));
                    (mean_tan_align.max(chord_align), 0.5 * mean_dist + 0.5 * end_dist)
                };

                let align = signed_align.max(mean_nearest_align);
                if !(align.is_finite() && align >= MIN_ALIGNMENT) {
                    continue;
                }
                let score = paired_dist / align;
                if score.is_finite() && score < best_side_score {
                    best_side_score = score;
                }
            }
        }

        if best_side_score.is_finite() {
            candidates.push((best_side_score, mean_nearest_dist, side));
        }
    }

    if candidates.is_empty() {
        return Err(MatchSideError::NoAlignedSide);
    }
    candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
    let Some(&(best_score, _, best_side)) = candidates.first() else {
        return Err(MatchSideError::NoAlignedSide);
    };
    let mut tied: Vec<(f64, MatchSide)> = candidates
        .iter()
        .copied()
        .filter(|&(score, _, _)| {
            let scale = score.max(DEGENERATE_LEN);
            score - best_score <= AMBIGUITY_REL * scale
        })
        .map(|(_, nearest_dist, side)| (nearest_dist, side))
        .collect();
    if tied.len() <= 1 {
        return Ok(best_side);
    }
    tied.sort_by(|a, b| a.0.total_cmp(&b.0));
    let Some(&(best_nd, best_nd_side)) = tied.first() else {
        return Ok(best_side);
    };
    if let Some(&(second_nd, _)) = tied.get(1) {
        let scale = second_nd.max(DEGENERATE_LEN);
        if second_nd - best_nd <= AMBIGUITY_REL * scale {
            return Err(MatchSideError::Ambiguous);
        }
    }
    Ok(best_nd_side)
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_math::det::DetMath as _;

    #[test]
    fn match_side_prefers_aligned_side_and_refuses_ambiguous_or_perpendicular() {
        let surf = |u: f64, v: f64| Some((Vec3::new(u, v, 0.0), Vec3::X, Vec3::Y));
        let ranges = [(0.0, 20.0), (0.0, 20.0)];

        // Y-parallel target at x = 12 picks U1 (x = 20), not perpendicular V0 (y = 0).
        let line_at = |x: f64| [Vec3::new(x, -5.0, 3.0), Vec3::new(x, 25.0, 3.0)];
        assert_eq!(match_side(surf, ranges, &line_at(14.0)), Ok(MatchSide::U1));
        assert_eq!(match_side(surf, ranges, &line_at(12.0)), Ok(MatchSide::U1));
        assert_eq!(match_side(surf, ranges, &line_at(8.0)), Ok(MatchSide::U0));
        assert_eq!(match_side(surf, ranges, &line_at(6.0)), Ok(MatchSide::U0));

        // Exact midpoint x = 10 is ambiguous between U0 and U1.
        assert_eq!(match_side(surf, ranges, &line_at(10.0)), Err(MatchSideError::Ambiguous));

        // Purely vertical Z target is perpendicular to every side of the XY plane.
        let vertical = [Vec3::new(12.0, 10.0, 0.0), Vec3::new(12.0, 10.0, 10.0)];
        assert_eq!(match_side(surf, ranges, &vertical), Err(MatchSideError::NoAlignedSide));

        // Zero-length target is rejected cleanly.
        assert_eq!(match_side(surf, ranges, &[Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 2.0, 3.0)]), Err(MatchSideError::DegenerateTarget));

        // A slender 20 x 3000 face with a target coincident with x = 20 picks U1 cleanly:
        // boundary length along the target must not inflate the transverse ambiguity scale.
        assert_eq!(match_side(surf, [(0.0, 20.0), (0.0, 3000.0)], &[Vec3::new(20.0, 0.0, 0.0), Vec3::new(20.0, 3000.0, 0.0)]), Ok(MatchSide::U1));

        // Scaled parameterisation with small derivative magnitude (|dv| = 1e-10) on a
        // physically 20 x 20 face still normalises its tangent and picks U1.
        let scaled_surf = |u: f64, v: f64| Some((Vec3::new(u, v * 1e-10, 0.0), Vec3::X, Vec3::Y * 1e-10));
        assert_eq!(match_side(scaled_surf, [(0.0, 20.0), (0.0, 2e11)], &[Vec3::new(20.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 0.0)]), Ok(MatchSide::U1));

        // Curved targets standing on / running along side y = 0 (V0) must keep V0, never
        // twisting to U0/U1 or refusing as NoAlignedSide/Ambiguous:
        let n = 32_i32;
        // Exact rational semicircle (r = 10, centre x = 10): s in [-1, 1] maps
        // (1 - s^2)/(1 + s^2) and 2s/(1 + s^2) around the full 180-degree arc without trig.
        let semi = |i: i32| -> (f64, f64) {
            let s = 2.0 * f64::from(i) / f64::from(n) - 1.0;
            let d = 1.0 + s * s;
            (10.0 + 10.0 * (2.0 * s / d), 10.0 * ((1.0 - s * s) / d))
        };
        // 1. Semicircle arch (r = 10) standing in XZ on side y = 0.
        let arch_xz: Vec<Vec3> = (0..=n)
            .map(|i| {
                let (x, h) = semi(i);
                Vec3::new(x, 0.0, h)
            })
            .collect();
        assert_eq!(match_side(surf, ranges, &arch_xz), Ok(MatchSide::V0));

        // 2. Semicircle arc (r = 10) lying in the plate's XY plane (bulging into the plate).
        let arc_xy: Vec<Vec3> = (0..=n)
            .map(|i| {
                let (x, h) = semi(i);
                Vec3::new(x, h, 0.0)
            })
            .collect();
        assert_eq!(match_side(surf, ranges, &arc_xy), Ok(MatchSide::V0));

        // 3. Semicircle arc offset below/above the plate at z = 5 (both in XZ and in XY).
        let arc_z5_xy: Vec<Vec3> = arc_xy.iter().map(|&p| Vec3::new(p.x, p.y, 5.0)).collect();
        let arc_z5_xz: Vec<Vec3> = arch_xz.iter().map(|&p| Vec3::new(p.x, p.y, p.z + 5.0)).collect();
        assert_eq!(match_side(surf, ranges, &arc_z5_xy), Ok(MatchSide::V0));
        assert_eq!(match_side(surf, ranges, &arc_z5_xz), Ok(MatchSide::V0));

        // 4. S-wave (amplitude ~6) along side y = 0.
        let s_wave: Vec<Vec3> = (0..=n)
            .map(|i| {
                let t = f64::from(i) / f64::from(n);
                let y = 62.353_829 * t * (1.0 - t) * (1.0 - 2.0 * t);
                Vec3::new(20.0 * t, y, 0.0)
            })
            .collect();
        assert_eq!(match_side(surf, ranges, &s_wave), Ok(MatchSide::V0));

        // 5. Long overhanging target beside a narrow 100 x 2 strip: paired scores fall within
        // 1% because of the 100 mm overhang at each end, so mean nearest-point distance breaks
        // the tie in favour of the nearer long side while exact midpoint stays ambiguous.
        let strip_ranges = [(0.0, 100.0), (0.0, 2.0)];
        assert_eq!(match_side(surf, strip_ranges, &[Vec3::new(-100.0, -1.0, 3.0), Vec3::new(200.0, -1.0, 3.0)]), Ok(MatchSide::V0));
        assert_eq!(match_side(surf, strip_ranges, &[Vec3::new(-100.0, 3.0, 3.0), Vec3::new(200.0, 3.0, 3.0)]), Ok(MatchSide::V1));
        assert_eq!(match_side(surf, strip_ranges, &[Vec3::new(-100.0, 1.0, 3.0), Vec3::new(200.0, 1.0, 3.0)]), Err(MatchSideError::Ambiguous));

        // 6. Quarter cylinder sheet (r = 10, z in [0, 20]) matched to a full circular rim
        // (r = 12 at z = 25): paired alignment over the whole circle is below 0.5, but mean
        // nearest-segment alignment along the quarter arc is ~1.0, picking the top arc V1.
        let cyl_surf = |u: f64, v: f64| {
            let (s, c) = u.det_sin_cos();
            Some((Vec3::new(10.0 * c, 10.0 * s, v), Vec3::new(-10.0 * s, 10.0 * c, 0.0), Vec3::Z))
        };
        let mut full_rim: Vec<Vec3> = Vec::new();
        for half in 0..2 {
            let sign = if half == 0 { 1.0 } else { -1.0 };
            for i in 0..32_i32 {
                let s = 2.0 * f64::from(i) / 32.0 - 1.0;
                let d = 1.0 + s * s;
                let x = sign * 12.0 * ((1.0 - s * s) / d);
                let y = sign * 12.0 * (2.0 * s / d);
                full_rim.push(Vec3::new(x, y, 25.0));
            }
        }
        if let Some(&first) = full_rim.first() {
            full_rim.push(first);
        }
        assert_eq!(match_side(cyl_surf, [(0.0, core::f64::consts::FRAC_PI_2), (0.0, 20.0)], &full_rim), Ok(MatchSide::V1));
    }
}
