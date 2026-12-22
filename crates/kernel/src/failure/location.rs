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
//! The scx blend's refusals give their places as data (`scx_brep::Located`, scx PF5415), read in
//! one function (`crate::scx::ops::blend::site::loci`) and made a site by `site_of`.

pub use solidcraft_kernel_api::location::{CornerStyleRefusal, FailureLocation, LocatedEntity};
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
    /// from its body's exact edges ([`Placed::located`]).
    #[must_use]
    pub fn located(&self) -> FailureLocation {
        Placed::from(self.clone()).located()
    }
}

/// A place an error carries: the location (point, parameter, and the edge and face by index),
/// and the body the edge and face are on, whose shapes [`Placed::located`] samples only when the
/// place is asked for. An error refused and retried in a search carries it for nothing more than
/// a shared body.
#[derive(Clone, Debug, Default)]
pub struct Placed {
    /// The place, its shapes not sampled yet.
    pub at: FailureLocation,
    /// The body its edge and face are on.
    pub body: Option<crate::Body>,
    /// Why the faces there could not be moved, where the kernel's refusal says so
    /// ([`crate::offset_cause`]). Kept with the place: a cause is always some face's or edge's.
    pub cause: Option<crate::OffsetCause>,
}

impl PartialEq for Placed {
    fn eq(&self, other: &Placed) -> bool {
        self.at == other.at
            && self.cause == other.cause
            && match (&self.body, &other.body) {
                (Some(a), Some(b)) => a.same_shape(b),
                (None, None) => true,
                _ => false,
            }
    }
}

impl Placed {
    /// Whether it names no place.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.at.is_empty()
    }

    /// This place, with what it lacks taken from `other` (its body too, where it names no edge
    /// or face of its own).
    #[must_use]
    pub fn or(self, other: Placed) -> Placed {
        let mine = self.at.edge.is_some() || self.at.face.is_some();
        let body = if mine { self.body } else { other.body };
        Placed { at: self.at.or(other.at), body, cause: self.cause.or(other.cause) }
    }

    /// The location, with the edge's line and the face's boundary lines sampled from the body's
    /// exact edges ([`crate::Body::edge_polylines_of`]) where they are not yet: an edge or face
    /// the body does not have, or whose edges do not sample, is named by its index alone. The
    /// face's tint is the view's, on the body it is shown on.
    #[must_use]
    pub fn located(&self) -> FailureLocation {
        let mut at = self.at.clone();
        let Some(b) = &self.body else { return at };
        let arr = |p: &Vec3| [p.x, p.y, p.z];
        let lines = |edges: &[usize]| -> Vec<Vec<[f64; 3]>> {
            b.edge_polylines_of(edges).into_iter().filter(|l| !l.is_empty()).map(|l| l.iter().map(arr).collect()).collect()
        };
        if let Some(e) = at.edge.as_mut().filter(|e| e.lines.is_empty())
            && let Some(i) = e.index
        {
            e.lines = lines(&[i]);
        }
        if let Some(f) = at.face.as_mut().filter(|f| f.lines.is_empty())
            && let Some(i) = f.index
        {
            let on = |faces: &Vec<u32>| faces.iter().any(|x| usize::try_from(*x).is_ok_and(|x| x == i));
            let bounding: Vec<usize> = b.edge_face_lists().iter().enumerate().filter(|(_, faces)| on(faces)).map(|(e, _)| e).collect();
            f.lines = lines(&bounding);
        }
        at
    }
}

impl From<Site> for Placed {
    fn from(site: Site) -> Placed {
        let solid = site.body.as_ref().map(crate::Body::solid_id);
        let entity = |i: usize| LocatedEntity { index: Some(i), solid, ..LocatedEntity::default() };
        let at = FailureLocation {
            point: site.point.filter(|p| p.is_finite()).map(|p| [p.x, p.y, p.z]),
            edge: site.edge.map(entity),
            face: site.face.map(entity),
            parameter: site.parameter,
            corner: None,
            unused_corner_picks: Vec::new(),
            more: Vec::new(),
        };
        let body = site.body.filter(|_| at.edge.is_some() || at.face.is_some());
        Placed { at, body, cause: None }
    }
}

impl From<FailureLocation> for Placed {
    fn from(at: FailureLocation) -> Placed {
        Placed { at, body: None, cause: None }
    }
}

impl From<Placed> for FailureLocation {
    fn from(p: Placed) -> FailureLocation {
        p.located()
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
pub fn set_apart<T>(r: crate::Result<T>) -> (crate::Result<T>, Option<Placed>) {
    match r {
        Ok(v) => (Ok(v), None),
        Err(e) => {
            let (e, at) = e.into_parts();
            (Err(e), at)
        }
    }
}

/// `r` with `at` put back on its error ([`set_apart`]); what the error carries already comes first.
pub fn placed_again<T>(r: crate::Result<T>, at: Option<Placed>) -> crate::Result<T> {
    match (r, at) {
        (Err(e), Some(at)) => Err(e.at(at)),
        (r, _) => r,
    }
}

/// `words`, a message that says a place, with that place: for a message built in parts (a
/// fragment " at (x, y, z)" said inside a longer error), whose place the error it ends in takes
/// ([`crate::KernelError::at`]).
#[must_use]
pub fn place(words: String, site: impl Into<Placed>) -> (String, Placed) {
    (words, site.into())
}

#[cfg(test)]
#[path = "location_tests.rs"]
mod tests;
