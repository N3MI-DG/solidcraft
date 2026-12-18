//! Reads of faces' exact boundaries that main's router added as `Body` methods (solidcore's
//! `ops` body there): the extreme points of faces' trims along a direction
//! ([`Body::face_boundary_ends`]), whether a cylinder's generator meets trimmed faces
//! ([`Body::cylinder_generator_meets_faces`]), a planar face's loops' areas and openings
//! ([`Body::planar_boundary_openings`]) and whether blends made in one call kept to their
//! copies ([`Body::blends_kept_apart_from`]).
//!
//! Lines and circles are read exactly from scx's edge curves; any other edge curve (an ellipse, a
//! spline) is read as its exact curve's points within the body's tolerance.

use std::collections::{BTreeMap, BTreeSet};

use solidcraft_geom::Aabb3;
use solidcraft_geom::prelude::*;
use solidcraft_math::det;
use solidcraft_values::{Plane, Vec3};

use crate::body::{Body, PointClass};
use crate::{KernelError, Result};

/// One use of an edge in a face's loop, in the loop's direction.
enum Piece {
    /// A straight edge from the first point to the second.
    Line(Vec3, Vec3),
    /// An arc of the circle `centre + radius (cos t x + sin t y)` from `from` to `to` (either
    /// way round).
    Arc { centre: Vec3, x: Vec3, y: Vec3, radius: f64, from: f64, to: f64 },
    /// Any other curve: its exact points, within the body's tolerance, in order.
    Points(Vec<Vec3>),
}

fn v3(p: scx_num::vector3d::Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

fn xv(v: scx_num::vector3d::Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

/// Whether angle `t` lies on the arc from `from` to `to` (any multiple of a turn on).
fn on_arc(t: f64, from: f64, to: f64) -> bool {
    let (lo, hi) = (from.min(to), from.max(to));
    if hi - lo >= std::f64::consts::TAU {
        return true;
    }
    let k = ((lo - t) / std::f64::consts::TAU).ceil();
    let shifted = t + k * std::f64::consts::TAU;
    shifted <= hi + 1e-12
}

impl Body {
    /// The pieces of face `face`'s loops, each loop's uses in order and direction.
    fn boundary_pieces(&self, face: usize) -> Result<Vec<Vec<Piece>>> {
        let loops = self.topology().face_edge_loops(face).ok_or_else(|| KernelError::Invalid(format!("the body has no face {face}")))?;
        let sag = self.tolerance().max(1e-6);
        let q = crate::query::Query::of(self);
        let mut out = Vec::with_capacity(loops.len());
        for uses in loops {
            let mut pieces = Vec::with_capacity(uses.len());
            for (edge, forward) in uses {
                let e = edge as usize;
                let Some((curve, [t0, t1])) = self.edge_exact(e) else { continue };
                let (from, to) = if forward { (t0, t1) } else { (t1, t0) };
                let point =
                    |t: f64| crate::route::curves::curve_point(&curve, t).ok_or_else(|| KernelError::Invalid(format!("edge {e} does not evaluate")));
                pieces.push(match &curve {
                    scx_curve::Curve::Line(_) => Piece::Line(point(from)?, point(to)?),
                    scx_curve::Curve::Circle(c) => {
                        let f = c.frame();
                        Piece::Arc {
                            centre: v3(f.origin()),
                            x: xv(f.x().as_vec()),
                            y: xv(f.y().as_vec()) * c.sense().sign(),
                            radius: c.radius().mm(),
                            from,
                            to,
                        }
                    }
                    _ => {
                        let mut pts: Vec<Vec3> = q
                            .edge_points(e, sag)
                            .ok_or_else(|| KernelError::Invalid(format!("edge {e} cannot be sampled")))?
                            .into_iter()
                            .map(|(_, p)| p)
                            .collect();
                        if !forward {
                            pts.reverse();
                        }
                        Piece::Points(pts)
                    }
                });
            }
            out.push(pieces);
        }
        Ok(out)
    }

    /// Two extreme points of the exact trim curves of `faces` in the direction `axis`: the
    /// lowest and the highest along it. `None` when the faces have no boundary curve.
    ///
    /// # Errors
    /// A mesh body, or a face the body does not have.
    pub fn face_boundary_ends(&self, faces: &[usize], axis: Vec3) -> Result<Option<[Vec3; 2]>> {
        if self.is_mesh() {
            return Err(KernelError::Invalid("face boundary ends need an exact body".into()));
        }
        let mut points = Vec::new();
        for &face in faces {
            for piece in self.boundary_pieces(face)?.into_iter().flatten() {
                match piece {
                    Piece::Line(a, b) => points.extend([a, b]),
                    Piece::Arc { centre, x, y, radius, from, to } => {
                        let at = |t: f64| centre + (x * det::cos(t) + y * det::sin(t)) * radius;
                        points.extend([at(from), at(to)]);
                        // Where the arc turns along `axis`: d/dt (p . axis) = 0.
                        let t = det::atan2(y.dot(axis), x.dot(axis));
                        for t in [t, t + std::f64::consts::PI] {
                            if on_arc(t, from, to) {
                                points.push(at(t));
                            }
                        }
                    }
                    Piece::Points(p) => points.extend(p),
                }
            }
        }
        let order = |p: &&Vec3, q: &&Vec3| p.dot(axis).total_cmp(&q.dot(axis));
        Ok(match (points.iter().min_by(order), points.iter().max_by(order)) {
            (Some(lo), Some(hi)) => Some([*lo, *hi]),
            _ => None,
        })
    }

    /// Whether the cylinder's generator through `through` along `axis` reaches the trimmed
    /// `faces`: a boundary curve of theirs crosses the plane through the generator with normal
    /// `plane_normal` (the plane holds the generator and the cylinder's axis) within `tolerance`
    /// of the generator.
    ///
    /// # Errors
    /// A mesh body, or a face the body does not have.
    pub fn cylinder_generator_meets_faces(&self, faces: &[usize], through: Vec3, axis: Vec3, plane_normal: Vec3, tolerance: f64) -> Result<bool> {
        if self.is_mesh() {
            return Err(KernelError::Invalid("line on faces needs an exact body".into()));
        }
        let (Some(n), Some(a)) = (plane_normal.normalized(), axis.normalized()) else {
            return Err(KernelError::Invalid("line on faces: the axis or the plane has no direction".into()));
        };
        let tol = tolerance.max(0.0);
        let height = |p: Vec3| (p - through).dot(n);
        let off_line = |p: Vec3| {
            let d = p - through;
            (d - a * d.dot(a)).len()
        };
        let near = |p: Vec3| off_line(p) <= tol;
        // Where the segment from `p` to `q` crosses the plane, if it does.
        let crossing = |p: Vec3, q: Vec3| -> Option<Vec3> {
            let (hp, hq) = (height(p), height(q));
            if hp.abs() <= tol {
                return Some(p);
            }
            if hq.abs() <= tol {
                return Some(q);
            }
            (hp * hq < 0.0).then(|| p + (q - p) * (hp / (hp - hq)))
        };
        for &face in faces {
            for piece in self.boundary_pieces(face)?.into_iter().flatten() {
                let meets = match piece {
                    Piece::Line(p, q) => {
                        crossing(p, q).is_some_and(near) || (height(p).abs() <= tol && height(q).abs() <= tol && (near(p) || near(q)))
                    }
                    Piece::Points(pts) => pts.windows(2).any(|w| crossing(w[0], w[1]).is_some_and(near)),
                    Piece::Arc { centre, x, y, radius, from, to } => {
                        // centre + r (cos t x + sin t y) on the plane: A cos t + B sin t = C.
                        let (ca, cb, cc) = (radius * x.dot(n), radius * y.dot(n), -height(centre));
                        let r = det::hypot(ca, cb);
                        if r <= tol {
                            // The circle lies in the plane: any point of it near the generator.
                            let t = det::atan2((through - centre).dot(y), (through - centre).dot(x));
                            on_arc(t, from, to) && near(centre + (x * det::cos(t) + y * det::sin(t)) * radius)
                        } else if cc.abs() > r + tol {
                            false
                        } else {
                            let phase = det::atan2(cb, ca);
                            let spread = det::acos((cc / r).clamp(-1.0, 1.0));
                            [phase + spread, phase - spread]
                                .into_iter()
                                .any(|t| on_arc(t, from, to) && near(centre + (x * det::cos(t) + y * det::sin(t)) * radius))
                        }
                    }
                };
                if meets {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }

    /// The loops of planar face `face` (on `plane`): each loop's area (mm²) and whether it bounds
    /// an opening, a point just inside it and `eps` above the face being outside the body. The
    /// largest loop first. Lines and arcs of circles are read exactly; a rim of any other curve is
    /// refused ([`crate::LipRefusal::RimCurve`]), as main's router does.
    ///
    /// # Errors
    /// A face the body does not have, a rim curve that is not a line or an arc, or a point the
    /// kernel cannot classify.
    pub fn planar_boundary_openings(&self, face: usize, plane: &Plane, eps: f64) -> Result<Vec<(f64, bool)>> {
        let n = plane.x.cross(plane.y).normalized().ok_or_else(|| KernelError::Invalid("rim plane".into()))?;
        let local = |p: Vec3| {
            let d = p - plane.origin;
            (d.dot(plane.x), d.dot(plane.y))
        };
        let cross = |a: Vec3, b: Vec3| {
            let ((ax, ay), (bx, by)) = (local(a), local(b));
            ax * by - ay * bx
        };
        let mut result = Vec::new();
        for pieces in self.boundary_pieces(face)? {
            // Twice the signed area: the chords' cross products and each arc's segment.
            let mut twice: f64 = 0.0;
            let mut mids: Vec<(Vec3, Vec3)> = Vec::new();
            for piece in pieces {
                match piece {
                    Piece::Line(a, b) => {
                        twice += cross(a, b);
                        mids.push(((a + b) * 0.5, b - a));
                    }
                    Piece::Arc { centre, x, y, radius, from, to } => {
                        let at = |t: f64| centre + (x * det::cos(t) + y * det::sin(t)) * radius;
                        let sweep = to - from;
                        let t = (from + to) * 0.5;
                        twice += cross(at(from), at(to)) + radius * radius * (sweep - det::sin(sweep)) * x.cross(y).dot(n);
                        mids.push((at(t), (y * det::cos(t) - x * det::sin(t)) * sweep));
                    }
                    Piece::Points(_) => return Err(crate::LipRefusal::RimCurve("a curve that is not a line or an arc").into()),
                }
            }
            let sign: f64 = if twice < 0.0 { -1.0 } else { 1.0 };
            let mut opening = false;
            for (mid, tangent) in mids.into_iter().take(3) {
                let Some(t) = tangent.normalized() else { continue };
                let probe = mid + n.cross(t) * (sign * eps) + n * eps;
                if self.classify_point(probe)? == PointClass::Outside {
                    opening = true;
                    break;
                }
            }
            result.push((twice.abs() * 0.5, opening));
        }
        result.sort_by(|a, b| b.0.total_cmp(&a.0));
        Ok(result)
    }

    /// Whether blends made in one call on `before`, giving this body, kept to their copies
    /// (#6478): every group of faces they added or changed lies near the picks of exactly one
    /// copy (`copies`, each copy's pick points), judged from both bodies' face boxes within the
    /// larger tolerance. `false` when either body gives no face boxes.
    #[must_use]
    pub fn blends_kept_apart_from(&self, before: &Body, copies: &[Vec<Vec3>]) -> bool {
        let (Some(old), Some(new)) = (before.face_boxes(), self.face_boxes()) else { return false };
        blends_kept_apart(&old, &new, copies, self.tolerance().max(before.tolerance()))
    }
}

/// Whether the faces blends changed (boxes of `new` with no match in `old` within `tol`), grouped
/// where their widened boxes meet, each lie near the picks of exactly one copy. `true` also when
/// nothing changed (main's `blend_groups::blends_kept_apart`).
fn blends_kept_apart(old: &[Aabb3], new: &[Aabb3], copies: &[Vec<Vec3>], tol: f64) -> bool {
    let changed = changed_boxes(old, new, tol);
    let groups = groups_of_meeting(&changed);
    let mut owner: BTreeMap<usize, Option<usize>> = BTreeMap::new();
    for (b, group) in changed.iter().zip(groups.iter()) {
        let near: BTreeSet<usize> =
            copies.iter().enumerate().filter(|(_, picks)| picks.iter().any(|p| b.distance_to(*p) <= tol)).map(|(c, _)| c).collect();
        let slot = owner.entry(*group).or_insert(None);
        for c in near {
            match *slot {
                None => *slot = Some(c),
                Some(o) if o == c => {}
                Some(_) => return false,
            }
        }
    }
    owner.values().all(Option::is_some)
}

/// The boxes of `new` with no match in `old` within `tol`, each widened by `tol`; each box of
/// `old` matches one box of `new` at most.
fn changed_boxes(old: &[Aabb3], new: &[Aabb3], tol: f64) -> Vec<Aabb3> {
    let mut old: Vec<Aabb3> = old.to_vec();
    old.sort_by(|a, b| a.min.x.total_cmp(&b.min.x));
    let mut used = vec![false; old.len()];
    let same = |a: &Aabb3, b: &Aabb3| {
        let (ga, gb) = (a.inflated(tol), b.inflated(tol));
        ga.contains(b.min) && ga.contains(b.max) && gb.contains(a.min) && gb.contains(a.max)
    };
    let mut changed = Vec::new();
    for b in new {
        let grown = b.inflated(tol);
        let from = old.partition_point(|o| o.min.x < grown.min.x);
        let found = old
            .iter()
            .zip(used.iter())
            .enumerate()
            .skip(from)
            .take_while(|(_, (o, _))| o.min.x <= grown.max.x)
            .find(|(_, (o, u))| !**u && same(o, b))
            .map(|(i, _)| i);
        match found.and_then(|i| used.get_mut(i)) {
            Some(u) => *u = true,
            None => changed.push(grown),
        }
    }
    changed
}

/// For each of `boxes`, its group: boxes that meet, directly or through others, share one.
fn groups_of_meeting(boxes: &[Aabb3]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..boxes.len()).collect();
    order.sort_by(|&a, &b| {
        let x = |i: usize| boxes.get(i).map_or(f64::INFINITY, |b| b.min.x);
        x(a).total_cmp(&x(b))
    });
    let mut parent: Vec<usize> = (0..boxes.len()).collect();
    for (k, &i) in order.iter().enumerate() {
        let Some(a) = boxes.get(i) else { continue };
        for &j in order.iter().skip(k + 1) {
            let Some(b) = boxes.get(j) else { continue };
            if b.min.x > a.max.x {
                break;
            }
            if a.meets(b) {
                let (ri, rj) = (root(&mut parent, i), root(&mut parent, j));
                if let Some(slot) = parent.get_mut(ri) {
                    *slot = rj;
                }
            }
        }
    }
    (0..boxes.len()).map(|i| root(&mut parent, i)).collect()
}

/// The root of `i` in the union-find `parent`, halving the path on the way.
fn root(parent: &mut [usize], mut i: usize) -> usize {
    while let Some(&p) = parent.get(i) {
        if p == i {
            break;
        }
        let up = parent.get(p).copied().unwrap_or(p);
        if let Some(slot) = parent.get_mut(i) {
            *slot = up;
        }
        i = p;
    }
    i
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(x: f64, y: f64, z: f64, size: f64) -> Aabb3 {
        Aabb3 { min: Vec3::new(x, y, z), max: Vec3::new(x + size, y + size, z + size) }
    }

    /// Two copies' rounds each about its own pick are apart; grown into each other they are not.
    #[test]
    fn blends_about_their_own_picks_are_apart_and_meeting_ones_are_not() {
        let top = cube(0.0, 0.0, 0.0, 100.0);
        let old = [top];
        let apart = [top, cube(10.0, 10.0, 10.0, 2.0), cube(50.0, 50.0, 50.0, 2.0)];
        let copies = vec![vec![Vec3::new(11.0, 11.0, 11.0)], vec![Vec3::new(51.0, 51.0, 51.0)]];
        assert!(blends_kept_apart(&old, &apart, &copies, 1e-6));
        let meeting = [top, cube(10.0, 10.0, 10.0, 2.0), cube(11.5, 11.5, 11.5, 40.0)];
        assert!(!blends_kept_apart(&old, &meeting, &copies, 1e-6));
    }

    /// A box's extremes along a direction: an arc's turning point between its ends counts.
    #[test]
    fn an_arc_turns_where_its_tangent_is_square_to_the_axis() {
        assert!(on_arc(std::f64::consts::FRAC_PI_2, 0.0, std::f64::consts::PI));
        assert!(!on_arc(-std::f64::consts::FRAC_PI_2, 0.0, std::f64::consts::PI));
        assert!(on_arc(-std::f64::consts::FRAC_PI_2, std::f64::consts::PI, 0.0 + std::f64::consts::TAU));
    }
}
