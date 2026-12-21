//! Services outside the kernel's operations: the sketch solver's dual numbers, the display plan,
//! the ISO 10303-21 parser, the forms helpers and the midsurface feature's helpers. They read
//! scx's values and make no body. The rest of SolidCraft takes them from here, under the module
//! names it has always used.

pub mod form_affine;

/// The midsurface helpers' error.
pub use scx_bodyq::BodyqError as Error;
pub use scx_deform::morph;
pub use scx_forms::guide_curves as form_guide_curves;
pub use scx_forms::transform as form_transform;
/// Source facets and swept profile descriptors, before the importer builds bodies.
pub use scx_interchange as faceted_exchange;
pub use scx_num::mesh_edit;
pub use scx_p21 as p21;
/// The sketch solver's forward-mode dual numbers, and main's three checks of a 3D sketch drag on
/// them (#30541: cad-geom's `constraint` module, which scx's `wire::num` does not have).
pub mod constraint {
    pub use scx_sketch::wire::num::*;

    /// Whether a feasible target correction made measurable progress. The positional threshold is
    /// the caller's constraint acceptance tolerance, in the same units (main's
    /// `constraint::target_progress`, #30541).
    pub fn target_progress(points: impl IntoIterator<Item = (V<f64>, V<f64>, V<f64>)>, tolerance: f64) -> bool {
        let mut movement = 0.0;
        let mut old_cost = 0.0;
        let mut new_cost = 0.0;
        for (before, after, target) in points {
            let moved = after - before;
            let old = target - before;
            let new = target - after;
            movement += moved.dot(moved);
            old_cost += old.dot(old);
            new_cost += new.dot(new);
        }
        movement > tolerance * tolerance && new_cost < old_cost
    }

    /// Whether every point moves to its target by one shared vector (`moves`: each point with its
    /// target), to `tolerance` (a length) (main's `constraint::one_translation`, #30541).
    #[must_use]
    pub fn one_translation(moves: &[([f64; 3], [f64; 3])], tolerance: f64) -> bool {
        let shift = |(from, to): &([f64; 3], [f64; 3])| V::<f64>::of(*to) - V::<f64>::of(*from);
        moves.first().is_none_or(|first| {
            let d = shift(first);
            moves.iter().all(|m| (shift(m) - d).len() <= tolerance)
        })
    }

    /// Up to four of `points` that fix a rigid shape through each point's distances to them: the
    /// first, the one farthest from it, the one farthest from their line and the one farthest from
    /// their plane, each only where it lies more than `tolerance` off the ones before (a line's
    /// points give two, a flat shape's three). Indices into `points` (main's
    /// `constraint::rigid_anchors`, #30541).
    #[must_use]
    pub fn rigid_anchors(points: &[[f64; 3]], tolerance: f64) -> Vec<usize> {
        let Some(&first) = points.first() else {
            return Vec::new();
        };
        let o = V::<f64>::of(first);
        let farthest = |score: &dyn Fn(V<f64>) -> f64| {
            points.iter().enumerate().map(|(i, p)| (score(V::of(*p) - o), i, *p)).max_by(|a, b| a.0.total_cmp(&b.0)).filter(|(d, _, _)| *d > tolerance)
        };
        let mut out = vec![0];
        let Some((d, a, pa)) = farthest(&|q| q.len()) else {
            return out;
        };
        out.push(a);
        let u = (V::<f64>::of(pa) - o).scale(1.0 / d);
        let Some((_, b, pb)) = farthest(&|q| (q - u.scale(q.dot(u))).len()) else {
            return out;
        };
        out.push(b);
        let n = u.cross(V::<f64>::of(pb) - o);
        let n = n.scale(1.0 / n.len());
        if let Some((_, c, _)) = farthest(&|q| q.dot(n).abs()) {
            out.push(c);
        }
        out
    }

    /// main's cad-geom tests of the three helpers (#30541).
    #[cfg(test)]
    #[allow(clippy::unwrap_used)]
    mod tests {
        use super::*;

            #[test]
            fn rigid_anchors_take_as_many_points_as_the_shape_spans() {
                let line = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [4.0, 0.0, 0.0]];
                assert_eq!(rigid_anchors(&line, 1e-9), vec![0, 2]);
                let flat = [
                    [0.0, 0.0, 0.0],
                    [4.0, 0.0, 0.0],
                    [1.0, 2.0, 0.0],
                    [2.0, 1.0, 0.0],
                ];
                assert_eq!(rigid_anchors(&flat, 1e-9), vec![0, 1, 2]);
                // The farthest from the origin is (4, 0, 0), which gives the X axis. Off that axis (1, 1, 3)
                // is sqrt(10) away and (1, 2, 0) only 2, so it comes third; the plane through the three
                // is normal to (0, -3, 1), and (1, 2, 0) lies 6 off it, so it comes last.
                let solid = [
                    [0.0, 0.0, 0.0],
                    [4.0, 0.0, 0.0],
                    [1.0, 2.0, 0.0],
                    [1.0, 1.0, 3.0],
                ];
                assert_eq!(rigid_anchors(&solid, 1e-9), vec![0, 1, 3, 2]);
                assert_eq!(rigid_anchors(&[[1.0, 1.0, 1.0]; 3], 1e-9), vec![0]);
                assert!(rigid_anchors(&[], 1e-9).is_empty());
            }

            #[test]
            fn one_translation_needs_the_same_shift_for_every_point() {
                let moved = [
                    ([0.0, 0.0, 0.0], [3.0, 4.0, 2.0]),
                    ([0.0, 10.0, 0.0], [3.0, 14.0, 2.0]),
                ];
                assert!(one_translation(&moved, 1e-9));
                let turned = [
                    ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
                    ([0.0, 10.0, 0.0], [-10.0, 0.0, 0.0]),
                ];
                assert!(!one_translation(&turned, 1e-9));
                assert!(one_translation(&[], 1e-9));
            }

            #[test]
            fn target_progress_accepts_partial_motion_but_rejects_stationary_or_worse_poses() {
                let before = V::<f64>::of([0.0, 0.0, 0.0]);
                let target = V::<f64>::of([3.0, 4.0, 0.0]);
                // Holding X still permits the Y target: squared error falls from 25 to 9.
                let partial = V::<f64>::of([0.0, 4.0, 0.0]);
                assert!(target_progress([(before, partial, target)], 1e-6));
                assert!(!target_progress([(before, before, target)], 1e-6));
                // Motion alone is insufficient: moving away increases squared error to 100.
                let away = V::<f64>::of([-3.0, -4.0, 0.0]);
                assert!(!target_progress([(before, away, target)], 1e-6));
                // Reaching an already-nearby target below the positional tolerance is noise.
                let nearby = V::<f64>::of([1e-8, 0.0, 0.0]);
                assert!(!target_progress([(before, nearby, nearby)], 1e-6));
                assert!(!target_progress([], 1e-6));
            }
    }
}

/// Faces that face each other: planes and cylinders.
pub mod face_pair {
    pub use scx_bodyq::{
        Apart, CylinderFace, Directions, DraftedPlanes, Facing, FacingCylinders, FacingPlanes, OutwardPlane, axial_range_in, cylinder_face,
        drafted_planes, facing_cylinders, facing_planes, material_toward_axis, outward_plane, round_directions,
    };
}

/// Where two midsurface sheets meet.
pub mod mid_joint {
    pub use scx_bodyq::{Line3, Meeting, Moved, move_edge_onto_line, planes_meeting};
}

/// A midsurface sheet's walls.
pub mod mid_sheet {
    pub use scx_bodyq::{Holds, Wall, from_frame, in_frame, onto_plane, polygon_area, wall_holds};
    pub use scx_num::frame::Frame;
}

pub use solidcraft_kernel_services::FormsError;
pub use solidcraft_kernel_services::form_cage;
pub use solidcraft_kernel_services::form_curves;
pub use solidcraft_kernel_services::form_fill;
pub use solidcraft_kernel_services::form_match;
pub use solidcraft_kernel_services::form_pipe;
pub use solidcraft_kernel_services::form_subdivision;
pub use solidcraft_kernel_services::forms_view_queries;
pub use solidcraft_kernel_services::ordered_solve;
pub use solidcraft_kernel_services::parameter_line;
pub use solidcraft_kernel_services::rational_rim;

pub use crate::placement::Rigid;

/// The display plan and meshes (`scx_tess`).
pub mod tess {
    pub use scx_tess::FacePlan;
    pub use scx_tess::Form as EvalSurface;
    pub use scx_tess::Mesh;
    pub use scx_tess::PoleNode;
    pub use scx_tess::PoleRule;
    pub use scx_tess::TessPlan;
    pub use scx_tess::plan;
}
