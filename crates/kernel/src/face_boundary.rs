//! Reads of faces' exact boundaries that main's router added as `Body` methods (solidcore's
//! `ops` body there): the extreme points of faces' trims along a direction
//! ([`Body::face_boundary_ends`]), whether a cylinder's generator meets trimmed faces
//! ([`Body::cylinder_generator_meets_faces`]), a planar face's loops' areas and openings
//! ([`Body::planar_boundary_openings`]) and whether blends made in one call kept to their
//! copies ([`Body::blends_kept_apart_from`]).
//!
//! The first two are scx's ports of the same solidcore reads ([`scx_bodyq::face_boundary_ends`],
//! [`scx_bodyq::cylinder_generator_meets_faces`]), exact on an edge of any curve. A planar face's
//! loops are read from scx's edge curves, lines and circles exactly; a loop with any other curve
//! is refused, as main's router does.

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
    /// Any other curve (an ellipse, a spline): a planar face's loop reads only lines and arcs.
    Other,
}

fn v3(p: scx_num::vector3d::Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

fn xv(v: scx_num::vector3d::Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

impl Body {
    /// The pieces of face `face`'s loops, each loop's uses in order and direction.
    fn boundary_pieces(&self, face: usize) -> Result<Vec<Vec<Piece>>> {
        let loops = self.topology().face_edge_loops(face).ok_or_else(|| KernelError::Invalid(format!("the body has no face {face}")))?;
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
                    _ => Piece::Other,
                });
            }
            out.push(pieces);
        }
        Ok(out)
    }

    /// Two extreme points of the exact trim curves of `faces` in the direction `axis`: the
    /// lowest and the highest along it. `None` when the faces have no boundary curve. Main's
    /// router asks solidcore's `measure::Body::face_boundary_ends` (each edge's
    /// `Curve::directional_ends`); scx's port of it is [`scx_bodyq::face_boundary_ends`]
    /// (each edge's `Curve::ends_along`), read here, so an edge of any curve (the intersection
    /// of a hole with a shaft) gives its exact extremes.
    ///
    /// # Errors
    /// A mesh body, a face the body does not have, an axis with no direction, or an edge whose
    /// extremes scx cannot prove.
    pub fn face_boundary_ends(&self, faces: &[usize], axis: Vec3) -> Result<Option<[Vec3; 2]>> {
        if self.is_mesh() {
            return Err(KernelError::Invalid("face boundary ends need an exact body".into()));
        }
        let brep = self.scx()?;
        let ids = faces.iter().map(|&f| self.face_id(f)).collect::<Result<Vec<_>>>()?;
        // The guard spends the token's work limit when the read runs out of it (`within_polls`).
        let (mut budget, stop) = (crate::scx::budget(), crate::scx::call_stop());
        let ends = scx_bodyq::face_boundary_ends(brep, &ids, crate::scx::vector([axis.x, axis.y, axis.z]), &mut budget, &stop)
            .map_err(|e| crate::body::bodyq_error("face boundary ends", e))?;
        Ok(ends.map(|ends| ends.map(v3)))
    }

    /// Whether the cylinder's generator through `through` along `axis` reaches the trimmed
    /// `faces` (the plane through the generator with normal `plane_normal` holds the cylinder's
    /// axis), each point read within `tolerance`. Main's router asks solidcore's
    /// `measure::Body::cylinder_generator_meets_faces`; scx's port of it is
    /// [`scx_bodyq::cylinder_generator_meets_faces`], read here: the rims' exact cuts of the
    /// plane on the generator first, then whether the generator between two cuts, or at one, lies
    /// on a face.
    ///
    /// # Errors
    /// A mesh body, a face the body does not have, a direction with no length, a tolerance that is
    /// not positive, or scx's refusal of the cuts or of a point on a face.
    pub fn cylinder_generator_meets_faces(&self, faces: &[usize], through: Vec3, axis: Vec3, plane_normal: Vec3, tolerance: f64) -> Result<bool> {
        if self.is_mesh() {
            return Err(KernelError::Invalid("line on faces needs an exact body".into()));
        }
        let brep = self.scx()?;
        let ids = faces.iter().map(|&f| self.face_id(f)).collect::<Result<Vec<_>>>()?;
        // The guard spends the token's work limit when the read runs out of it (`within_polls`).
        let (mut budget, stop) = (crate::scx::budget(), crate::scx::call_stop());
        scx_bodyq::cylinder_generator_meets_faces(
            brep,
            &ids,
            crate::scx::point([through.x, through.y, through.z]),
            crate::scx::vector([axis.x, axis.y, axis.z]),
            crate::scx::vector([plane_normal.x, plane_normal.y, plane_normal.z]),
            scx_num::units::Length::from_mm(tolerance),
            &mut budget,
            &stop,
        )
        .map_err(|e| crate::body::bodyq_error("line on faces", e))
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
                    Piece::Other => return Err(crate::LipRefusal::RimCurve("a curve that is not a line or an arc").into()),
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
pub(crate) fn groups_of_meeting(boxes: &[Aabb3]) -> Vec<usize> {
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

    /// A shaft drilled through at 30° (the drawing tests' `inclined_hole`, #33916): the hole's
    /// wall is trimmed by two curves that are neither lines nor circles, read exactly. Its trims
    /// reach ±43/√3 along its axis from (0, 0, 30) (t cos 30° - 1.5 cos p = ±√(400 - 9 sin² p), at
    /// p = 0 and π), and its generators in the front view's plane lie on it.
    #[test]
    fn a_tilted_holes_trims_are_read_exactly() {
        let axis = Vec3::new(3f64.sqrt() / 2.0, 0.0, 0.5);
        let shaft = crate::cylinder(Vec3::new(0.0, 0.0, 0.0), Vec3::Z, 20.0, 60.0).unwrap();
        let centre = Vec3::new(0.0, 0.0, 30.0);
        let hole = crate::cylinder(centre - axis * 40.0, axis, 3.0, 80.0).unwrap();
        let body = crate::boolean(&shaft, &hole, crate::BoolOp::Cut).unwrap().unwrap();
        let wall: Vec<usize> = (0..body.face_count())
            .filter(|&f| matches!(body.face_exact(f), Some(scx_surface::Surface::Cylinder(c)) if (c.radius().mm() - 3.0).abs() < 1e-9))
            .collect();
        assert!(!wall.is_empty());
        let [low, high] = body.face_boundary_ends(&wall, axis).unwrap().unwrap();
        let reach = 43.0 / 3f64.sqrt();
        let zone = body.tolerance();
        assert!(((high - centre).dot(axis) - reach).abs() <= zone && ((low - centre).dot(axis) + reach).abs() <= zone, "{low:?} {high:?}");
        let u = Vec3::new(-0.5, 0.0, 3f64.sqrt() / 2.0);
        for side in [3.0, -3.0] {
            assert!(body.cylinder_generator_meets_faces(&wall, centre + u * side, axis, Vec3::Y, 1e-6).unwrap(), "side {side}");
        }
    }

    /// A read that runs out of a work limit spends it, as every scx call under the limit does
    /// (`within_polls`): the cylinder's wall read for its ends and for a generator under a limit
    /// of 2 is refused and the limit is spent.
    #[test]
    fn a_boundary_read_past_its_work_limit_spends_it() {
        let body = crate::cylinder(Vec3::new(0.0, 0.0, 0.0), Vec3::Z, 20.0, 60.0).unwrap();
        let wall: Vec<usize> = (0..body.face_count()).filter(|&f| matches!(body.face_exact(f), Some(scx_surface::Surface::Cylinder(_)))).collect();
        assert!(!wall.is_empty());
        let (ends, spent) = crate::stop::within_polls(2, || body.face_boundary_ends(&wall, Vec3::Z));
        assert!(spent && ends.is_err(), "{ends:?}");
        let (meets, spent) =
            crate::stop::within_polls(2, || body.cylinder_generator_meets_faces(&wall, Vec3::new(20.0, 0.0, 0.0), Vec3::Z, Vec3::Y, 1e-6));
        assert!(spent && meets.is_err(), "{meets:?}");
    }
}
