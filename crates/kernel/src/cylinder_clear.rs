//! Whether a body's faces are all clear of a round pencil of space, from the body's exact
//! surfaces and edges (never its mesh): the proof a hole callout takes to skip measuring the
//! material in a hole's space (`solidcraft-doc`, `drawing::hole_callout`).

use scx_brep::{EdgeShape, Face};
use scx_curve::Curve;
use scx_surface::Surface;
use solidcraft_geom::Aabb3;
use solidcraft_values::Vec3;

use crate::Body;

type V3 = [f64; 3];

/// How far an axis may stray from parallel (radians) and still be taken as parallel.
const PARALLEL: f64 = 1e-9;

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn len(a: V3) -> f64 {
    dot(a, a).sqrt()
}

fn unit(a: V3) -> Option<V3> {
    let l = len(a);
    (l.is_finite() && l > 1e-12).then(|| [a[0] / l, a[1] / l, a[2] / l])
}

fn along(p: V3, d: V3, t: f64) -> V3 {
    [p[0] + d[0] * t, p[1] + d[1] * t, p[2] + d[2] * t]
}

fn finite(v: V3) -> bool {
    v.iter().all(|x| x.is_finite())
}

impl Body {
    /// Whether every face of this body is proved to lie more than `margin` from the solid
    /// cylinder of `radius` about the axis segment `top` to `bottom`, and no material of the
    /// body is inside it unless the body swallows it: `true` only when proved, `false` for any
    /// doubt (a mesh body, a tolerance not far under `margin`, a surface or edge it does not
    /// read, a failure of the kernel).
    ///
    /// Each face is placed by its exact surface, which holds the face:
    /// - a plane with the whole cylinder on one side of it by more than `margin`;
    /// - a cylinder with an axis parallel to the segment, with the pencil inside it or outside it
    ///   by more than `margin`;
    /// - a plane square to the axis that the segment crosses, by its trim: every edge of the face
    ///   (lines and circles) is more than `radius + margin` from the point `c` where the plane
    ///   meets the axis, so the disc of `radius` about `c` (all the cylinder there is in the
    ///   plane) is wholly in the face or wholly out of it, and the kernel says `c` is not on the
    ///   face (`point_lies_on_face`).
    ///
    /// Nothing else is placed (cone, sphere, torus, spline, a tilted plane across the axis).
    /// The pencil's inside is connected, so with every face clear of it, it is wholly inside
    /// the material or wholly outside it: the caller must have a point of it (on the axis) that
    /// is not in the material to conclude that the body holds none of it.
    pub fn faces_clear_of_cylinder(&self, top: Vec3, bottom: Vec3, radius: f64, margin: f64) -> bool {
        let (top, bottom) = ([top.x, top.y, top.z], [bottom.x, bottom.y, bottom.z]);
        let tol = self.tolerance();
        if self.is_mesh() || !(tol.is_finite() && tol <= margin / 4.0) || !(radius.is_finite() && radius > 0.0 && margin.is_finite() && margin > 0.0)
        {
            return false;
        }
        let (Ok(brep), Some(ids)) = (self.scx(), self.ids()) else { return false };
        if !finite(top) || !finite(bottom) {
            return false;
        }
        let span = sub(bottom, top);
        let Some(a) = unit(span) else { return false };
        let pencil = Pencil { top, bottom, a, length: len(span), radius, margin };
        ids.faces.iter().enumerate().all(|(i, &f)| brep.face(f).is_some_and(|face| self.face_clear(i, face, &pencil)))
    }

    fn face_clear(&self, i: usize, face: Face<'_>, p: &Pencil) -> bool {
        match face.surface() {
            Surface::Plane(plane) => {
                let fr = plane.frame();
                let o = fr.origin();
                let origin = [o.x, o.y, o.z];
                let z = fr.z();
                if !(finite(origin) && finite([z.x, z.y, z.z])) {
                    return false;
                }
                let Some(n) = unit([z.x, z.y, z.z]) else { return false };
                // How far the axis's ends are from the plane, and how far the round side goes
                // either way of that.
                let (s_top, s_bottom) = (dot(n, sub(p.top, origin)), dot(n, sub(p.bottom, origin)));
                let tilt = len(cross(n, p.a));
                let spread = p.radius * tilt;
                if s_top.min(s_bottom) - spread > p.margin || s_top.max(s_bottom) + spread < -p.margin {
                    return true;
                }
                // A plane across the pencil: only one square to the axis is read, by its trim.
                let cos = dot(n, p.a);
                if !(tilt <= PARALLEL && cos.abs() > 0.5) {
                    return false;
                }
                let c = along(p.top, p.a, -s_top / cos);
                if !finite(c) {
                    return false;
                }
                let near = p.radius + p.margin;
                for u in face.uses() {
                    let EdgeShape::Curve { curve, .. } = u.edge().shape() else { return false };
                    if !edge_beyond(curve, c, p.a, near) {
                        return false;
                    }
                }
                matches!(self.point_lies_on_face(i, Vec3::new(c[0], c[1], c[2]), p.margin), Ok(None))
            }
            Surface::Cylinder(cyl) => {
                let fr = cyl.frame();
                let (o, zv, radius) = (fr.origin(), fr.z(), cyl.radius().mm());
                let origin = [o.x, o.y, o.z];
                if !(finite(origin) && radius.is_finite() && radius > 0.0) {
                    return false;
                }
                let Some(z) = unit([zv.x, zv.y, zv.z]) else { return false };
                let tilt = len(cross(z, p.a));
                if tilt > PARALLEL {
                    return false;
                }
                let d = len(cross(sub(origin, p.top), p.a));
                let drift = tilt * p.length;
                radius - (d + p.radius + drift) > p.margin || (d - p.radius - drift) - radius > p.margin
            }
            _ => false,
        }
    }
}

impl Body {
    /// Whether every face of this body is proved to lie clear of the run-on cylinder (`radius`
    /// about the axis segment from `origin` to `origin + normal * top`, strictly above
    /// `(p - origin) · normal > plane_limit`) within `column_box`: `true` only when every face is
    /// proved either disjoint from `column_box` (its box grown by `margin`), wholly at or below
    /// `plane_limit` along `normal`, or radially clear of the cylinder.
    ///
    /// Combined with a point inside the upper cylinder classifying outside the body, this proves
    /// no material of the body enters the run-on column above `plane_limit`, so a hole's run-on
    /// check can skip `boolean(Intersect)` even when distant features (such as cylindrical lugs
    /// 15 mm away) raise the whole body's box above the entry plane (#2974, the pin's
    /// kernel-solidcore `cylinder_clear.rs`). Each face is placed by its exact surface (a plane,
    /// a cylinder) or by scx's face box, which holds the face and its rim grown by their
    /// accuracies and the body's resolution (`scx_brep` `Face::bounding_box`): the pin read a
    /// record's control-point hull for that. `false` for any doubt (a mesh body, non-finite
    /// inputs, a face scx cannot box).
    #[allow(clippy::too_many_arguments)]
    pub fn faces_clear_above_plane_in_box(
        &self,
        origin: Vec3,
        normal: Vec3,
        radius: f64,
        top: f64,
        column_box: Aabb3,
        plane_limit: f64,
        margin: f64,
    ) -> bool {
        if self.is_mesh()
            || column_box.is_empty()
            || !vec3_finite(column_box.min)
            || !vec3_finite(column_box.max)
            || !(radius.is_finite() && radius > 0.0)
            || !(top.is_finite() && top > 0.0)
            || !(plane_limit.is_finite() && plane_limit >= 0.0)
            || !(margin.is_finite() && margin > 0.0)
        {
            return false;
        }
        let o = [origin.x, origin.y, origin.z];
        let Some(n) = unit([normal.x, normal.y, normal.z]) else { return false };
        if !finite(o) {
            return false;
        }
        let (Ok(brep), Some(ids)) = (self.scx(), self.ids()) else { return false };
        let tol = self.tolerance();
        if !tol.is_finite() {
            return false;
        }
        let col = RunOnColumn { o, n, radius, top, box3: column_box, plane_limit, margin: margin + tol, tol };
        ids.faces.iter().all(|&f| brep.face(f).is_some_and(|face| face_clear_of_run_on(face, &col)))
    }
}

/// The run-on column tested by [`Body::faces_clear_above_plane_in_box`]: `margin` already holds
/// the body's resolution (`tol`).
struct RunOnColumn {
    o: V3,
    n: V3,
    radius: f64,
    top: f64,
    box3: Aabb3,
    plane_limit: f64,
    margin: f64,
    tol: f64,
}

fn vec3_finite(p: Vec3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

/// Whether `face` is proved clear of `col` strictly above `col.plane_limit`: by its plane or
/// cylinder, else by its box.
fn face_clear_of_run_on(face: Face<'_>, col: &RunOnColumn) -> bool {
    match face.surface() {
        Surface::Plane(plane) => {
            let fr = plane.frame();
            let (po, z) = (fr.origin(), fr.z());
            if plane_clear_of_run_on([po.x, po.y, po.z], [z.x, z.y, z.z], col) {
                return true;
            }
        }
        Surface::Cylinder(cyl) => {
            let fr = cyl.frame();
            let (co, zv, r) = (fr.origin(), fr.z(), cyl.radius().mm());
            let origin = [co.x, co.y, co.z];
            if finite(origin)
                && r.is_finite()
                && r > 0.0
                && let Some(z) = unit([zv.x, zv.y, zv.z])
            {
                let c_cross = cross(z, col.n);
                let tilt = len(c_cross);
                if tilt <= PARALLEL {
                    // The distance from the column's axis to the cylinder's axis; along the column
                    // it changes by at most `tilt * top`.
                    let d = len(cross(sub(origin, col.o), z));
                    let drift = tilt * col.top;
                    if d.is_finite() && drift.is_finite() && ((d - col.radius - drift) - r > col.margin || r - (d + col.radius + drift) > col.margin)
                    {
                        return true;
                    }
                } else if let Some(sep_dir) = unit(c_cross) {
                    let sep = dot(sub(origin, col.o), sep_dir).abs();
                    if sep.is_finite() && sep - r - col.radius > col.margin {
                        return true;
                    }
                }
            }
        }
        _ => {}
    }
    face.bounding_box().is_some_and(|e| {
        let (lo, hi) = (e.min(), e.max());
        aabb_clear_of_run_on(Aabb3 { min: Vec3::new(lo.x, lo.y, lo.z), max: Vec3::new(hi.x, hi.y, hi.z) }, col)
    })
}

/// Whether the whole plane through `po` square to `pn` is clear of `col`: wholly on one side of
/// the column, or square to its axis at or below `col.plane_limit`.
fn plane_clear_of_run_on(po: V3, pn: V3, col: &RunOnColumn) -> bool {
    let Some(pn) = unit(pn) else { return false };
    if !finite(po) {
        return false;
    }
    let top_pt = along(col.o, col.n, col.top);
    let (s0, s1) = (dot(pn, sub(col.o, po)), dot(pn, sub(top_pt, po)));
    let tilt = len(cross(pn, col.n));
    let spread = col.radius * tilt;
    if s0.min(s1) - spread > col.margin || s0.max(s1) + spread < -col.margin {
        return true;
    }
    if tilt <= PARALLEL {
        let h = dot(sub(po, col.o), col.n);
        if h.is_finite() && h + col.tol <= col.plane_limit {
            return true;
        }
    }
    false
}

/// Whether a face's box (which holds the face, grown by scx) is clear of `col`: apart from the
/// column's box by more than `col.margin`, or wholly at or below `col.plane_limit` along `col.n`.
fn aabb_clear_of_run_on(aabb: Aabb3, col: &RunOnColumn) -> bool {
    if aabb.is_empty() || !vec3_finite(aabb.min) || !vec3_finite(aabb.max) {
        return false;
    }
    let grown = aabb.inflated(col.margin);
    if vec3_finite(grown.min) && vec3_finite(grown.max) && !grown.meets(&col.box3) {
        return true;
    }
    let mx = if col.n[0] >= 0.0 { aabb.max.x } else { aabb.min.x };
    let my = if col.n[1] >= 0.0 { aabb.max.y } else { aabb.min.y };
    let mz = if col.n[2] >= 0.0 { aabb.max.z } else { aabb.min.z };
    let top_dot = (mx - col.o[0]) * col.n[0] + (my - col.o[1]) * col.n[1] + (mz - col.o[2]) * col.n[2];
    top_dot.is_finite() && top_dot <= col.plane_limit
}

/// The pencil: the axis from `top` to `bottom` (unit direction `a`, `length` long), its radius
/// and the margin the faces must clear it by.
struct Pencil {
    top: V3,
    bottom: V3,
    a: V3,
    length: f64,
    radius: f64,
    margin: f64,
}

/// Whether the curve (the whole line or circle it is a piece of) is more than `near` from the
/// point `c` on the axis `a`: a line by its distance, a circle square to the axis by its radius
/// and the distance of its centre from the axis.
fn edge_beyond(curve: &Curve, c: V3, a: V3, near: f64) -> bool {
    match curve {
        Curve::Line(line) => {
            let (o, dv) = (line.origin(), line.direction());
            let start = [o.x, o.y, o.z];
            if !(finite(start) && finite([dv.x, dv.y, dv.z])) {
                return false;
            }
            let Some(d) = unit([dv.x, dv.y, dv.z]) else { return false };
            let dist = len(cross(sub(c, start), d));
            dist.is_finite() && dist > near
        }
        Curve::Circle(circle) => {
            let fr = circle.frame();
            let (o, zv, radius) = (fr.origin(), fr.z(), circle.radius().mm());
            let origin = [o.x, o.y, o.z];
            if !(finite(origin) && radius.is_finite() && radius > 0.0) {
                return false;
            }
            let Some(z) = unit([zv.x, zv.y, zv.z]) else { return false };
            if len(cross(z, a)) > PARALLEL {
                return false;
            }
            let lateral = len(cross(sub(origin, c), a));
            lateral.is_finite() && (lateral - radius).abs() > near
        }
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use crate::{BoolOp, PointClass, boolean, box_solid, cylinder, fillet};
    use solidcraft_geom::Aabb3;
    use solidcraft_values::Vec3;

    fn column_box(origin: Vec3, radius: f64, top: f64, tol: f64) -> Aabb3 {
        Aabb3 { min: Vec3::new(origin.x - radius, origin.y - radius, origin.z), max: Vec3::new(origin.x + radius, origin.y + radius, origin.z + top) }
            .inflated(2.0 * tol + 1e-6)
    }

    /// #2974 on scx: lugs 15 mm from a hole's run-on column leave it clear by the faces alone; a
    /// lug across it does not; a lug that swallows it is clear by faces and caught by the point.
    #[test]
    fn distant_cylindrical_lugs_leave_run_on_column_clear() {
        let plate = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(80.0, 60.0, 8.0)).unwrap();
        let filleted =
            fillet(&plate, &[Vec3::new(0.0, 0.0, 4.0), Vec3::new(80.0, 0.0, 4.0), Vec3::new(80.0, 60.0, 4.0), Vec3::new(0.0, 60.0, 4.0)], 4.0)
                .unwrap();
        let lug1 = cylinder(Vec3::new(65.0, 15.0, 8.0), Vec3::Z, 5.0, 12.0).unwrap();
        let lug2 = cylinder(Vec3::new(65.0, 45.0, 8.0), Vec3::Z, 5.0, 12.0).unwrap();
        let with_lug1 = boolean(&filleted, &lug1, BoolOp::Union).unwrap().unwrap();
        let body = boolean(&with_lug1, &lug2, BoolOp::Union).unwrap().unwrap();

        let slack = 2.0 * body.tolerance() + 1e-6;
        let plane_limit = 2.0 * slack;
        let top = 1.0;

        let far_origin = Vec3::new(25.0, 20.0, 8.0);
        let far_box = column_box(far_origin, 5.0, top, body.tolerance());
        assert!(body.faces_clear_above_plane_in_box(far_origin, Vec3::Z, 5.0, top, far_box, plane_limit, slack));
        assert_eq!(body.classify_point(far_origin + Vec3::Z * (0.5 * (plane_limit + top))).unwrap(), PointClass::Outside);

        let hit_origin = Vec3::new(62.0, 15.0, 8.0);
        let hit_box = column_box(hit_origin, 5.0, top, body.tolerance());
        assert!(!body.faces_clear_above_plane_in_box(hit_origin, Vec3::Z, 5.0, top, hit_box, plane_limit, slack));

        let wide_lug = cylinder(Vec3::new(25.0, 20.0, 8.0), Vec3::Z, 12.0, 12.0).unwrap();
        let engulfed = boolean(&filleted, &wide_lug, BoolOp::Union).unwrap().unwrap();
        assert!(engulfed.faces_clear_above_plane_in_box(far_origin, Vec3::Z, 5.0, top, far_box, plane_limit, slack));
        assert_eq!(engulfed.classify_point(far_origin + Vec3::Z * (0.5 * (plane_limit + top))).unwrap(), PointClass::Inside);
    }
}
