//! Joints meeting end to end as one path, and places along it (#24180 W10): main's
//! `cad_geom::chain` (#35311), app maths for the welds' intermittent lengths, copied here (scx has
//! no counterpart and needs none).

/// Joints meeting end to end as one path ([`chain`], #24180 W10).
#[derive(Clone, Debug, PartialEq)]
pub struct Chain {
    /// Each joint's index in the call's lists, in the path's order, and whether the path runs
    /// against the joint's own direction (from its end to its start).
    pub order: Vec<(usize, bool)>,
    /// The path's length, its joints' together.
    pub length: f64,
    /// The path's start and end; the same point where it closes.
    pub ends: [[f64; 3]; 2],
}

/// The path joints with ends `ends` (each its start first) and lengths `lengths` make, each
/// meeting the next end to end within `reach`, through the first joint in its own direction.
/// `None` where they make no one path (a gap, a branch) or a length is not finite and positive.
#[must_use]
pub fn chain(ends: &[[[f64; 3]; 2]], lengths: &[f64], reach: f64) -> Option<Chain> {
    if ends.is_empty()
        || ends.len() != lengths.len()
        || !lengths.iter().all(|l| l.is_finite() && *l > 0.0)
    {
        return None;
    }
    let near = |p: [f64; 3], q: [f64; 3]| {
        let [dx, dy, dz] = [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
        dx * dx + dy * dy + dz * dz <= reach * reach
    };
    // a joint's end where the path leaves it (`out`), else where it enters it
    let tip = |(j, back): (usize, bool), out: bool| {
        ends.get(j).map(|&[s, e]| if back == out { s } else { e })
    };
    let mut order = vec![(0, false)];
    loop {
        let used: Vec<usize> = order.iter().map(|o| o.0).collect();
        // on from the path's end, then back from its start (a closed path has come round)
        let end = tip(*order.last()?, true)?;
        let start = tip(*order.first()?, false)?;
        let free = |p: [f64; 3]| {
            ends.iter()
                .enumerate()
                .filter(|(j, _)| !used.contains(j))
                .find_map(|(j, &[s, e])| (near(s, p) || near(e, p)).then_some((j, [s, e])))
        };
        if let Some((j, [s, _])) = free(end) {
            order.push((j, !near(s, end)));
        } else if let Some((j, [_, e])) = free(start) {
            order.insert(0, (j, !near(e, start)));
        } else {
            break;
        }
    }
    let ends = [tip(*order.first()?, false)?, tip(*order.last()?, true)?];
    (order.len() == lengths.len()).then(|| Chain {
        length: lengths.iter().sum(),
        ends,
        order,
    })
}

/// The shortest piece of a joint [`chain_stretches`] keeps (mm): a length ending at a corner
/// reaches the next joint by no more than rounding.
const LEAST_PIECE: f64 = 1e-3;

/// Each joint's share of `spans`, fractions of `chain`'s path from its start, in order: as
/// fractions of the joint from its own start, in order, one list per joint in the call's order
/// (empty where no span reaches it); `lengths` as [`chain`]'s.
#[must_use]
pub fn chain_stretches(
    chain: &Chain,
    lengths: &[f64],
    spans: &[[f64; 2]],
) -> Vec<Option<Vec<[f64; 2]>>> {
    let mut out = vec![Some(Vec::new()); lengths.len()];
    let mut from = 0.0;
    for &(i, back) in &chain.order {
        let Some(&l) = lengths.get(i) else { continue };
        let mut mine: Vec<[f64; 2]> = spans
            .iter()
            .filter_map(|&[a, b]| {
                let a = (a * chain.length - from).max(0.0);
                let b = (b * chain.length - from).min(l);
                let own = if back {
                    [1.0 - b / l, 1.0 - a / l]
                } else {
                    [a / l, b / l]
                };
                (b - a > LEAST_PIECE).then_some(own)
            })
            .collect();
        if back {
            mine.reverse();
        }
        if let Some(slot) = out.get_mut(i) {
            *slot = Some(mine);
        }
        from += l;
    }
    out
}

/// Joint `i`'s points from where `chain`'s path enters it (`paths`: each joint's points from its
/// own start) with each point's share of the way along them (0 to 1).
fn chain_piece(paths: &[Vec<[f64; 3]>], i: usize, back: bool) -> Vec<([f64; 3], f64)> {
    let mut points = paths.get(i).cloned().unwrap_or_default();
    if back {
        points.reverse();
    }
    let mut run = vec![0.0];
    for (p, q) in points.iter().zip(points.iter().skip(1)) {
        let last = run.last().copied().unwrap_or(0.0);
        run.push(last + distance(*p, *q));
    }
    let total = run.last().copied().unwrap_or(0.0);
    points
        .into_iter()
        .zip(run)
        .map(|(p, r)| (p, if total > 0.0 { r / total } else { 0.0 }))
        .collect()
}

fn distance(p: [f64; 3], q: [f64; 3]) -> f64 {
    let [dx, dy, dz] = [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
    crate::det::sqrt(dx * dx + dy * dy + dz * dz)
}

fn lerp(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    ]
}

/// The point `at` (a fraction of `chain`'s path from its start) on the path, `paths` each
/// joint's points from its own start (its two ends at least) and `lengths` as [`chain`]'s: on the
/// line through the points of the joint it falls on, each joint's share of the path its exact
/// length.
#[must_use]
pub fn chain_point(chain: &Chain, paths: &[Vec<[f64; 3]>], lengths: &[f64], at: f64) -> [f64; 3] {
    let mut left = at * chain.length;
    for &(i, back) in &chain.order {
        let Some(&l) = lengths.get(i) else { continue };
        if left <= l {
            let t = (left / l).clamp(0.0, 1.0);
            let piece = chain_piece(paths, i, back);
            for (&(a, ta), &(b, tb)) in piece.iter().zip(piece.iter().skip(1)) {
                if t <= tb && tb > ta {
                    return lerp(a, b, ((t - ta) / (tb - ta)).clamp(0.0, 1.0));
                }
            }
            return piece.last().map_or(chain.ends[1], |&(p, _)| p);
        }
        left -= l;
    }
    chain.ends[1]
}

/// Where on `chain`'s path the point nearest `p` lies, as a fraction of the path from its start
/// (`paths` and `lengths` as [`chain_point`]'s): a saved point a closed path's lengths start
/// from (#24180 W10; a closed path has no end to start from).
#[must_use]
pub fn chain_place(chain: &Chain, paths: &[Vec<[f64; 3]>], lengths: &[f64], p: [f64; 3]) -> f64 {
    let (mut best, mut place, mut from) = (f64::INFINITY, 0.0, 0.0);
    for &(i, back) in &chain.order {
        let Some(&l) = lengths.get(i) else { continue };
        let piece = chain_piece(paths, i, back);
        for (&(a, ta), &(b, tb)) in piece.iter().zip(piece.iter().skip(1)) {
            let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let dd = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
            let s = if dd > 0.0 {
                (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1] + (p[2] - a[2]) * d[2]) / dd)
                    .clamp(0.0, 1.0)
            } else {
                0.0
            };
            let gap = distance(lerp(a, b, s), p);
            if gap < best {
                (best, place) = (gap, from + (ta + (tb - ta) * s) * l);
            }
        }
        from += l;
    }
    if chain.length > 0.0 {
        (place / chain.length).clamp(0.0, 1.0)
    } else {
        0.0
    }
}
