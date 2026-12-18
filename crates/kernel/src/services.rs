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
/// The sketch solver's forward-mode dual numbers.
pub use scx_sketch::wire::num as constraint;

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
