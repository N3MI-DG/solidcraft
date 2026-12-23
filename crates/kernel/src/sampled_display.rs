//! A body's sampled display ([`SampledDisplay`]): what a viewport draws a new or changed body
//! from while its proved display ([`Body::mesh`], [`Body::mesh_plan`]) is made beside it
//! (behaviour decision 20 in `docs/scx-behaviour-decisions.md`).
//!
//! It is scx's display plan under [`Proofs::Defer`] (`scx_tess::display_plan`, PF2835): the
//! plan the GPU viewport draws, whose curved faces (NURBS, procedural and, since scx PF4407, as
//! the pin's, analytic) are held to the chord by the sag measured at sample points rather than
//! by bounds proved over each face's net (most of a freeform body's planning time). Those faces are listed as deferred; a plan with none is
//! proved throughout. Its accuracy is measured, not proved. It is its own type, never a [`Mesh`]
//! or plan given out where one is asked for: the only ways to reach it are
//! [`SampledDisplay::drawing_plan`] and [`SampledDisplay::drawing_mesh`], which
//! `cargo xtask mesh-decisions` names as decision sites anywhere in the model crates outside the
//! display modules. Since behaviour decision 42 it is a body's display for good: the display
//! modules make the display plans, their meshes and every refinement from it, and a body is drawn
//! proved only where it has none. The reference mesh picks and the model read, export, mass, the
//! checks and saved caches keep their own meshes ([`Body::mesh`], [`Body::export_mesh`]).

use std::sync::Arc;

use scx_num::cert::Proofs;
use solidcraft_geom::Mesh;

use crate::body::{Body, MeshTolerance};
use crate::{KernelError, Result};

/// A body's display plan with its chord proofs deferred, and its mesh: drawing only, never a
/// decision's input. Made by [`Body::sampled_display`].
#[derive(Clone, Debug)]
pub struct SampledDisplay {
    plan: Arc<scx_tess::TessPlan>,
    mesh: Arc<Mesh>,
    deferred: usize,
}

impl SampledDisplay {
    /// The plan to draw on the GPU, as [`Body::mesh_plan`] gives one. For drawing only.
    #[must_use]
    pub fn drawing_plan(&self) -> &Arc<scx_tess::TessPlan> {
        &self.plan
    }

    /// The plan's triangles and edge lines (what the GPU evaluates it to), in the body's face
    /// and edge numbering, as [`Body::mesh_of`] gives them. For drawing only: what the model
    /// decides is worked out from the exact body or from the proved mesh.
    #[must_use]
    pub fn drawing_mesh(&self) -> &Arc<Mesh> {
        &self.mesh
    }

    /// How many faces are held by measured sag, their proof deferred. None: every face's chord
    /// bound is proved, so the drawing needs no upgrade.
    #[must_use]
    pub fn deferred_faces(&self) -> usize {
        self.deferred
    }
}

/// `body`'s sampled display at `t`; a placed copy's is its original's, moved. A mesh body and a
/// body another kernel draws from its own triangles have none: they are drawn from the mesh they
/// have.
pub(crate) fn make(body: &Body, t: &MeshTolerance) -> Result<SampledDisplay> {
    if body.is_mesh() {
        return Err(KernelError::Invalid("a mesh body is drawn from its own triangles".into()));
    }
    if crate::mesh_cache::held_triangles(body, t).is_some() {
        return Err(KernelError::Invalid("drawn from its own kernel's triangles".into()));
    }
    // A placed copy is drawn from its original's sampled display, moved (PF5448: drawing never
    // makes the proved mesh), made once for every copy. A copy placed other than rigidly is
    // sampled as itself, as it is planned ([`Body::mesh_plan`]).
    if let Some((shared, m)) = body.display_of.as_deref()
        && crate::placement::Rigid::of_matrix(m).is_some()
    {
        let original = shared.sampled_display(t, |original| make(original, t))?;
        let plan = crate::body::transformed_plan(&original.plan, m)?;
        let mesh = crate::body::placed_mesh(&original.mesh, m)
            .ok_or_else(|| KernelError::Failed("a placed copy's sampled display could not be moved".into()))?;
        return Ok(SampledDisplay { plan: Arc::new(plan), mesh: Arc::new(mesh), deferred: original.deferred });
    }
    let (plan, deferred) = crate::mesh_cache::display_plan_with(body, t, Proofs::Defer)?;
    // Converted as a proved plan's mesh is: the same face and edge numbering, seams and smooth
    // edges, so the drawing is the proved one's in all but its triangles.
    let mut mesh = crate::mesh_cache::mesh_of_plan(body, &plan)?;
    body.flag_mesh_edges(&mut mesh);
    Ok(SampledDisplay { plan: Arc::new(plan), mesh: Arc::new(mesh), deferred })
}

/// The bytes `plan` holds on the heap, by capacity: its mesh's lists and each face's nodes and
/// triangles. The surfaces' nets and profiles are shared with the body drawn, so they are not
/// counted. For a cache with a byte budget, as [`Mesh::heap_bytes`] is.
#[must_use]
pub fn plan_heap_bytes(plan: &scx_tess::TessPlan) -> usize {
    fn list<T>(items: &Vec<T>) -> usize {
        items.capacity().saturating_mul(size_of::<T>())
    }
    let m = &plan.mesh;
    let edges = m.edges.iter().fold(list(&m.edges), |n, e| n.saturating_add(list(&e.points)));
    let mesh = [list(&m.positions), list(&m.triangles), list(&m.normals), list(&m.face_of), list(&m.chord_bound), edges];
    let edge_faces = plan.edge_faces.iter().fold(list(&plan.edge_faces), |n, f| n.saturating_add(list(f)));
    let faces = plan.faces.iter().fold(list(&plan.faces), |n, f| {
        [list(&f.uv), list(&f.index), list(&f.fixed), list(&f.normals), list(&f.triangles), list(&f.poles)].into_iter().fold(n, usize::saturating_add)
    });
    mesh.into_iter().chain([edge_faces, faces, list(&plan.surfaces), list(&plan.unmeshed)]).fold(0, usize::saturating_add)
}
