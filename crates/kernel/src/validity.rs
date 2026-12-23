//! Is a body one valid solid? The kernel regression rig (`tests/kernel-cases`) asks this of every
//! result: scx's full check of the body (`scx_check::check` at `Scope::Full`).

use crate::Body;

/// What the validity check found for one body. `Err` holds why it failed.
#[derive(Clone, Debug)]
pub struct Validity {
    /// scx's check: structure, then geometry against topology within the body's accuracies.
    pub check: Result<(), String>,
}

impl Validity {
    pub fn ok(&self) -> bool {
        self.check.is_ok()
    }
}

/// Runs every validity check this build has on `body`, strictly: any finding fails, undecided
/// ones too. For the regression rig only; code that keeps or refuses a body uses
/// [`crate::failing_check`] / [`crate::check_kept`], where undecided findings and a lone
/// non-manifold vertex pass with a warning (the swap's ruling).
pub fn validity(body: &Body) -> Validity {
    let check = body.scx().map_err(|e| e.to_string()).and_then(|b| match crate::scx::with_cx(|cx| scx_check::check(b, cx, scx_check::Scope::Full)) {
        Ok(found) if found.is_clean() => Ok(()),
        Ok(found) => {
            Err(format!("check: {} defect(s) {:?}, {} undecided {:?}", found.list.len(), found.list, found.undecided.len(), found.undecided))
        }
        Err(e) => Err(format!("check: {}", e.name())),
    });
    Validity { check }
}

/// Where two faces of a body cross: a point where one runs through the inside of the other
/// (main's `Crossing`, #34131). scx's test names the two faces, not an edge, so `edge` is `None`
/// and `face` is the lower of the two; `other` is the higher.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crossing {
    /// The edge's index in the body (`None`: scx's test names the faces, not an edge).
    pub edge: Option<usize>,
    /// The lower face's index in the body (`None` where the body does not name it).
    pub face: Option<usize>,
    /// The higher face's index in the body (`None` where the body does not name it).
    pub other: Option<usize>,
    /// A point of the crossing, in mm.
    pub at: [f64; 3],
}

impl std::fmt::Display for Crossing {
    /// The two faces; the point is the value's data (`at`), never its words (failure locations).
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let index = |i: Option<usize>| i.map_or_else(|| "?".to_owned(), |i| i.to_string());
        write!(f, "face {} runs through face {}", index(self.other), index(self.face))
    }
}

/// The first two faces of `body` that cross (scx's face-pair test, `scx_check::faces_cross`, the
/// crossing part of the full check). Not part of the check a feature's result gets: asked for on
/// its own, by a check on request and a certified export. A mesh body has no faces to cross.
///
/// # Errors
/// The body cannot be read, the test could not run (out of work or cancelled), or it found no
/// crossing but left pairs undecided: whether those cross is not known.
pub fn crossing(body: &Body) -> Result<Option<Crossing>, String> {
    if body.is_mesh() {
        return Ok(None);
    }
    let b = body.scx().map_err(|e| e.to_string())?;
    let found = crate::scx::with_cx(|cx| scx_check::faces_cross(b, cx)).map_err(|e| format!("the crossing test: {}", e.name()))?;
    let first = found.list.iter().find_map(|f| match f {
        scx_check::Finding::FacesCross { a, b, witness, .. } => {
            Some(Crossing { edge: None, face: body.face_index(*a), other: body.face_index(*b), at: [witness.x, witness.y, witness.z] })
        }
        _ => None,
    });
    if first.is_some() {
        return Ok(first);
    }
    let undecided = found.undecided.iter().filter(|u| matches!(u, scx_check::Undecided::FacesCross { .. })).count();
    if undecided > 0 {
        return Err(format!("{undecided} pair(s) of faces could not be decided"));
    }
    Ok(None)
}

/// How the boundary of one of a body's faces lies on itself ([`lies_on_itself`]).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OnItself {
    /// Two of its edges run along each other and are not joined: where, in plain words (mm).
    Edges(String),
    /// A flat face is folded over itself.
    Folds,
}

/// How the boundary of one of `body`'s faces lies on itself or folds, as scx's check of a feature's result
/// finds it, edges first. `None` where it finds neither; what it leaves undecided is not one. Two edges that cross
/// are another fault, and not told here.
///
/// # Errors
/// The body cannot be read, or the check could not run (out of work or cancelled).
pub fn lies_on_itself(body: &Body) -> Result<Option<OnItself>, String> {
    if body.is_mesh() {
        return Ok(None);
    }
    let b = body.scx().map_err(|e| e.to_string())?;
    let found = crate::scx::with_cx(|cx| scx_check::check(b, cx, scx_check::Scope::Feature)).map_err(|e| format!("check: {}", e.name()))?;
    let at = |p: scx_num::vector3d::Point3| format!("({:.3}, {:.3}, {:.3})", p.x, p.y, p.z);
    let edges = found.list.iter().find_map(|f| match f {
        scx_check::Finding::EdgesOverlap { ends: [p, q], .. } => {
            Some(OnItself::Edges(format!("two edges of one of its faces lie along each other, not joined, from {} to {}", at(*p), at(*q))))
        }
        _ => None,
    });
    let folds = || found.list.iter().any(|f| matches!(f, scx_check::Finding::FaceFolds { .. })).then_some(OnItself::Folds);
    Ok(edges.or_else(folds))
}
