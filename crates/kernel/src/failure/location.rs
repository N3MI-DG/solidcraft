//! Where a failure is: the point, edge or face a kernel refusal names, carried in the error value
//! (decision 86 in `docs/scx-behaviour-decisions.md`, tangency-labs/solidcraft#34569).
//!
//! A kernel step that knows the place of its failure makes a [`Site`]: the point, and the edge and
//! face by their index in the body the step worked on, with that body. [`Site::located`] makes it
//! the [`FailureLocation`] the error carries ([`crate::KernelError::at`],
//! [`crate::KernelError::Located`]): the point, and the edge and face with their shapes sampled
//! from that body, so the place can be shown when the body it is on is not the one in view (a
//! feature's result that was never kept). The location travels with the error, across threads
//! and rewordings; it is never read back out of the error's words. `cargo xtask
//! failure-locations` checks that every message that says a point is made with its place.
//!
//! The scx blend's refusals are mapped to sites variant by variant (`crate::scx::ops::blend`);
//! scx PF5415 gives every refusal its point, edge and face as data, which then replaces that
//! mapping ([`Site::of_scx`] is where it lands).

pub use solidcraft_kernel_api::location::{FailureLocation, LocatedEntity};
use solidcraft_values::Vec3;


/// What a kernel step knows of where it failed: a point, and an edge and face by their index in
/// `body`, the body it worked on. Made into a [`FailureLocation`] by [`Site::located`].
#[derive(Clone, Debug, Default)]
pub struct Site {
    /// The point.
    pub point: Option<Vec3>,
    /// The edge, by its index in `body`'s edge order.
    pub edge: Option<usize>,
    /// The face, by its index in `body`'s face order.
    pub face: Option<usize>,
    /// The parameter on the edge.
    pub parameter: Option<f64>,
    /// The body the edge and face are on.
    pub body: Option<crate::Body>,
}

impl Site {
    /// A site of a point alone.
    #[must_use]
    pub fn point(p: Vec3) -> Site {
        Site { point: p.is_finite().then_some(p), ..Site::default() }
    }

    /// A site of a point alone, given by its coordinates.
    #[must_use]
    pub fn at([x, y, z]: [f64; 3]) -> Site {
        Site::point(Vec3::new(x, y, z))
    }

    /// Whether it names no place.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.point.is_none() && self.edge.is_none() && self.face.is_none()
    }

    /// This site, with what it lacks taken from `other` (its body too, where this has none).
    #[must_use]
    pub fn or(self, other: Site) -> Site {
        let mine = self.edge.is_some() || self.face.is_some();
        let (edge, face, body) = if mine { (self.edge, self.face, self.body) } else { (other.edge, other.face, other.body) };
        Site { point: self.point.or(other.point), edge, face, parameter: self.parameter.or(other.parameter), body }
    }

    /// The location this site names, with the edge's line and the face's boundary lines sampled
    /// from its body's exact edges ([`crate::Body::edge_polylines_of`]; an edge or face the body
    /// does not have, or whose edges do not sample, is named by its index alone). The face's
    /// tint is the view's, on the body it is shown on.
    #[must_use]
    pub fn located(&self) -> FailureLocation {
        let arr = |p: &Vec3| [p.x, p.y, p.z];
        let lines = |edges: &[usize]| -> Vec<Vec<[f64; 3]>> {
            let Some(b) = &self.body else { return Vec::new() };
            b.edge_polylines_of(edges).into_iter().filter(|l| !l.is_empty()).map(|l| l.iter().map(arr).collect()).collect()
        };
        let solid = self.body.as_ref().map(crate::Body::solid_id);
        let edge = self.edge.map(|i| LocatedEntity { index: Some(i), solid, lines: lines(&[i]), ..LocatedEntity::default() });
        let face = self.face.map(|i| {
            let bounding: Vec<usize> = self.body.as_ref().map_or_else(Vec::new, |b| {
                let on = |faces: &Vec<u32>| faces.iter().any(|f| usize::try_from(*f).is_ok_and(|f| f == i));
                b.edge_face_lists().iter().enumerate().filter(|(_, faces)| on(faces)).map(|(e, _)| e).collect()
            });
            LocatedEntity { index: Some(i), solid, lines: lines(&bounding), ..LocatedEntity::default() }
        });
        FailureLocation { point: self.point.filter(|p| p.is_finite()).map(|p| arr(&p)), edge, face, parameter: self.parameter }
    }

    /// The site of scx's blend refusal `e` on `body` ([`crate::scx::ops::blend`]): the point it
    /// names, and the edge and face it names that `body` has. The hook for scx PF5415, which
    /// gives every refusal its point, edge and face as data: read them here then.
    #[must_use]
    pub(crate) fn of_scx(
        point: Option<scx_num::vector3d::Point3>,
        edge: Option<scx_brep::EdgeId>,
        face: Option<scx_brep::FaceId>,
        vertex: Option<scx_brep::VertexId>,
        body: &crate::Body,
    ) -> Site {
        let brep = body.scx().ok();
        let vertex_point = vertex.and_then(|v| brep?.vertex(v)).map(|v| v.point());
        let point = point.or(vertex_point).map(|p| Vec3::new(p.x, p.y, p.z));
        let edge = edge.and_then(|e| body.edge_index(e));
        let face = face.and_then(|f| body.face_index(f));
        Site { point: point.filter(|p| p.is_finite()), edge, face, parameter: None, body: (edge.is_some() || face.is_some()).then(|| body.clone()) }
    }
}

impl From<Site> for FailureLocation {
    fn from(site: Site) -> FailureLocation {
        site.located()
    }
}

impl From<&Site> for FailureLocation {
    fn from(site: &Site) -> FailureLocation {
        site.located()
    }
}

/// `r` with its error's place set apart: the error itself, for a caller that reads its kind
/// ([`crate::KernelError::peeled`]), and the place to put back with [`placed_again`].
pub fn set_apart<T>(r: crate::Result<T>) -> (crate::Result<T>, Option<FailureLocation>) {
    match r {
        Ok(v) => (Ok(v), None),
        Err(e) => {
            let (e, at) = e.into_parts();
            (Err(e), at)
        }
    }
}

/// `r` with `at` put back on its error ([`set_apart`]); what the error carries already comes first.
pub fn placed_again<T>(r: crate::Result<T>, at: Option<FailureLocation>) -> crate::Result<T> {
    match (r, at) {
        (Err(e), Some(at)) => Err(e.at(at)),
        (r, _) => r,
    }
}

/// `words`, a message that says a place, with that place: for a message built in parts (a
/// fragment " at (x, y, z)" said inside a longer error), whose place the error it ends in takes
/// ([`crate::KernelError::at`]).
#[must_use]
pub fn place(words: String, site: impl Into<FailureLocation>) -> (String, FailureLocation) {
    (words, site.into())
}

#[cfg(test)]
#[path = "location_tests.rs"]
mod tests;
