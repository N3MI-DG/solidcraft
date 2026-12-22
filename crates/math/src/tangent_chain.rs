//! Curves joined end to end where they run on tangentially, read from their ends alone: each end's
//! point and the curve's tangent there, as `[x, y, z]`.

use crate::vector::dot;

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// A point and a unit direction there.
pub type PointDir = ([f64; 3], [f64; 3]);

/// One curve's two ends, each its point and the curve's unit tangent there in the curve's own
/// direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveEnds {
    /// The start and the tangent there.
    pub start: PointDir,
    /// The end and the tangent there.
    pub end: PointDir,
}

/// The chain branches at a point, so it has no one way round.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Branches;

impl std::fmt::Display for Branches {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("the tangent chain branches at a point")
    }
}

impl std::error::Error for Branches {}

fn times(v: [f64; 3], k: f64) -> [f64; 3] {
    [v[0] * k, v[1] * k, v[2] * k]
}

/// The order the chain of `curves` through curve `i` is walked: from the far end of the chain
/// behind `i`, through `i` the way it runs, to the far end ahead, each curve with whether it runs
/// against its own direction. Two curves continue each other where an end of one lies within
/// `tolerance(point)` of an end of the other and the walk's direction there and the next curve's
/// tangent have a dot product of at least `cos`. A closed chain starts where `i` starts. `None`
/// when no curve continues `i` (or `i` is no curve); [`Branches`] when the chain branches.
pub fn tangent_chain_order(
    curves: &[CurveEnds],
    i: usize,
    cos: f64,
    tolerance: impl Fn([f64; 3]) -> f64,
) -> Result<Option<Vec<(usize, bool)>>, Branches> {
    tangent_chain_order_with(curves, i, cos, tolerance, AtBranch::Refuse)
}

/// What to do when two or more curves continue a walk tangentially.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AtBranch {
    /// A path measured by length needs a unique continuation.
    Refuse,
    /// A selection keeps the unambiguous stretch on either side of the pick.
    Stop,
}

/// As [`tangent_chain_order`], choosing how to handle a branch at either end.
pub fn tangent_chain_order_with(
    curves: &[CurveEnds],
    i: usize,
    cos: f64,
    tolerance: impl Fn([f64; 3]) -> f64,
    branch: AtBranch,
) -> Result<Option<Vec<(usize, bool)>>, Branches> {
    let Some(picked) = curves.get(i) else {
        return Ok(None);
    };
    let mut taken = vec![false; curves.len()];
    let mut take = |k: usize| taken.get_mut(k).is_some_and(|t| !std::mem::replace(t, true));
    take(i);
    // Walk on from a point, travelling in a direction, through the curves not yet taken: each
    // entered at the end that meets the point, running on the way the walk goes. Each step takes
    // a curve, so a walk ends.
    let mut walk = |mut at: [f64; 3], mut dir: [f64; 3]| -> Result<Vec<(usize, bool)>, Branches> {
        let mut out: Vec<(usize, bool)> = Vec::new();
        loop {
            let near = |p: [f64; 3]| {
                let d = sub(p, at);
                dot(d, d).sqrt() <= tolerance(at)
            };
            let incoming = out.last().map_or(i, |&(k, _)| k);
            let next: Vec<(usize, bool, PointDir)> = curves
                .iter()
                .enumerate()
                .filter_map(|(k, c)| {
                    if near(c.start.0) && dot(c.start.1, dir) >= cos {
                        Some((k, false, c.end))
                    } else if near(c.end.0) && dot(times(c.end.1, -1.0), dir) >= cos {
                        Some((k, true, (c.start.0, times(c.start.1, -1.0))))
                    } else {
                        None
                    }
                })
                .filter(|&(k, ..)| match branch {
                    // A measured path can only continue along a curve new to this walk.
                    AtBranch::Refuse => k != i && !out.iter().any(|&(o, _)| o == k),
                    // Selection counts a return to the seed as a way on, so a tail is a fork.
                    AtBranch::Stop => k != incoming,
                })
                .collect();
            match next.as_slice() {
                [(k, reversed, on)] if take(*k) => {
                    out.push((*k, *reversed));
                    (at, dir) = *on;
                }
                // Nothing on, or back to a curve already taken (a closed chain's end).
                [] | [_] => return Ok(out),
                _ if branch == AtBranch::Stop => return Ok(out),
                _ => return Err(Branches),
            }
        }
    };
    // A closed chain's walk ahead takes it all and comes back to where `i` starts, so the walk
    // behind meets only taken curves there; a tail leaving there too is a second way on.
    let ahead = walk(picked.end.0, picked.end.1)?;
    let behind = walk(picked.start.0, times(picked.start.1, -1.0))?;
    if ahead.is_empty() && behind.is_empty() {
        return Ok(None);
    }
    let mut order: Vec<(usize, bool)> = behind.into_iter().rev().map(|(k, r)| (k, !r)).collect();
    order.push((i, false));
    order.extend(ahead);
    Ok(Some(order))
}

#[cfg(test)]
mod tests {
    use super::*;

    const X: [f64; 3] = [1.0, 0.0, 0.0];
    const Y: [f64; 3] = [0.0, 1.0, 0.0];

    fn line(a: [f64; 3], b: [f64; 3]) -> CurveEnds {
        let d = sub(b, a);
        let l = dot(d, d).sqrt();
        let t = times(d, 1.0 / l);
        CurveEnds { start: (a, t), end: (b, t) }
    }

    fn tol(_: [f64; 3]) -> f64 {
        1e-6
    }

    #[test]
    fn a_straight_run_is_walked_from_behind_to_ahead_whichever_way_each_curve_points() {
        let curves = [line([1.0, 0.0, 0.0], [2.0, 0.0, 0.0]), line([3.0, 0.0, 0.0], [2.0, 0.0, 0.0]), line([0.0, 0.0, 0.0], [1.0, 0.0, 0.0])];
        assert_eq!(tangent_chain_order(&curves, 0, 0.99, tol), Ok(Some(vec![(2, false), (0, false), (1, true)])));
    }

    #[test]
    fn a_corner_stops_the_chain_and_a_fork_is_refused() {
        let corner = [line([0.0, 0.0, 0.0], X), line(X, [1.0, 1.0, 0.0])];
        assert_eq!(tangent_chain_order(&corner, 0, 0.99, tol), Ok(None));
        let fork = [line([0.0, 0.0, 0.0], X), line(X, [2.0, 0.0, 0.0]), line(X, [2.0, 1e-9, 0.0])];
        assert_eq!(tangent_chain_order(&fork, 0, 0.99, tol), Err(Branches));
        assert_eq!(tangent_chain_order(&fork, 7, 0.99, tol), Ok(None));
    }

    #[test]
    fn stopping_at_a_fork_keeps_the_run_on_both_sides_of_the_pick() {
        let curves = [
            line([-1.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
            line([0.0, 0.0, 0.0], X),
            line(X, [2.0, 0.0, 0.0]),
            line([2.0, 0.0, 0.0], [3.0, 0.0, 0.0]),
            line([2.0, 0.0, 0.0], [3.0, 0.01, 0.0]),
        ];
        assert_eq!(tangent_chain_order(&curves, 1, 0.99, tol), Err(Branches));
        assert_eq!(tangent_chain_order_with(&curves, 1, 0.99, tol, AtBranch::Stop), Ok(Some(vec![(0, false), (1, false), (2, false)])));
    }

    #[test]
    fn a_tangent_tail_at_the_start_of_a_loop_is_a_fork() {
        let left = [-1.0, 0.0, 0.0];
        let down = [0.0, -1.0, 0.0];
        let curves = [CurveEnds { start: (left, down), end: (X, Y) }, CurveEnds { start: (X, Y), end: (left, down) }, line(X, [1.0, 1.0, 0.0])];
        // From 0 both 1 and the tail are unused. From 1 the walk returns
        // to its start via 0, leaving only the tail for a measured path.
        assert_eq!(tangent_chain_order(&curves, 0, 0.99, tol), Err(Branches));
        assert_eq!(tangent_chain_order(&curves, 1, 0.99, tol), Ok(Some(vec![(1, false), (0, false), (2, false)])));
        for i in 0..2 {
            let order = tangent_chain_order_with(&curves, i, 0.99, tol, AtBranch::Stop).unwrap().unwrap();
            assert_eq!(order, [(1, false), (0, false)]);
        }
    }

    #[test]
    fn a_closed_chain_starts_where_the_picked_curve_starts() {
        // a square's sides, each turning 90°: with a cos of -1 any turn continues
        let sq = [line([0.0; 3], X), line(X, [1.0, 1.0, 0.0]), line([1.0, 1.0, 0.0], Y), line(Y, [0.0; 3])];
        assert_eq!(tangent_chain_order(&sq, 1, -1.0, tol), Ok(Some(vec![(1, false), (2, false), (3, false), (0, false)])));
    }
}
