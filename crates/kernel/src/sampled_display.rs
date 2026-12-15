//! A body's sampled display ([`SampledDisplay`]): what a viewport draws a body from (behaviour
//! decisions 20 and 42 in `docs/scx-behaviour-decisions.md`).
//!
//! It is scx's display plan under [`Proofs::Defer`] (`scx_tess::display_plan`, PF2835): the
//! plan the GPU viewport draws, whose NURBS and procedural faces are held to the chord by the
//! sag measured at sample points rather than by bounds proved over each face's net (most of a
//! freeform body's planning time). Those faces are listed as deferred; a plan with none is
//! proved throughout. Its accuracy is measured, not proved. It is its own type, never a [`Mesh`]
//! or plan given out where one is asked for: the only ways to reach it are
//! [`SampledDisplay::drawing_plan`] and [`SampledDisplay::drawing_mesh`], which
//! `cargo xtask mesh-decisions` names as decision sites anywhere in the model crates outside the
//! display modules. Since behaviour decision 42 it is a body's display for good: the display
//! modules make the display plans, their meshes and every refinement from it, and a body is drawn
//! from its own plan ([`Body::mesh_plan`]) only where it has none. The reference mesh picks and
//! the model read, export, mass, the checks and saved caches keep their own meshes
//! ([`Body::mesh`], [`Body::export_mesh`]); since decision 49 [`Body::mesh`] is sampled too,
//! and only a certified export is proved ([`Body::proved_mesh`]).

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
    /// decides is worked out from the exact body or from the reference mesh ([`Body::mesh`]).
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

/// `body`'s sampled display at `t`. A mesh body, a body another kernel draws from its own
/// triangles and a placed copy (drawn from its original's mesh, moved) have none: they are drawn
/// from the mesh they have.
pub(crate) fn make(body: &Body, t: &MeshTolerance) -> Result<SampledDisplay> {
    if body.is_mesh() {
        return Err(KernelError::Invalid("a mesh body is drawn from its own triangles".into()));
    }
    if crate::mesh_cache::held_triangles(body, t).is_some() {
        return Err(KernelError::Invalid("drawn from its own kernel's triangles".into()));
    }
    if body.display_of.is_some() {
        return Err(KernelError::Invalid("a placed copy is drawn from its original's mesh".into()));
    }
    let (plan, deferred) = crate::mesh_cache::display_plan_with(body, t, Proofs::Defer)?;
    // Converted as a proved plan's mesh is: the same face and edge numbering, seams and smooth
    // edges, so the drawing is the proved one's in all but its triangles.
    let mut mesh = crate::mesh_cache::mesh_of_plan(body, &plan)?;
    body.flag_mesh_edges(&mut mesh);
    Ok(SampledDisplay { plan: Arc::new(plan), mesh: Arc::new(mesh), deferred })
}
