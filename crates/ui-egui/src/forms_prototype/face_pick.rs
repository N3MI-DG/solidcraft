//! Read-only native face picking on a qualified accepted Form snapshot.
use super::{Element, context, live_cad};
use crate::SolveApp;
use solidcraft_engine::doc::kernel::Body;
use solidcraft_engine::geom::Vec3Geom as _;
use solidcraft_kernel::api::Vec3;
use std::collections::BTreeSet;
use std::sync::{Arc, OnceLock};

const RAY_WORK: u64 = 8_000_000;
/// Most native faces the edited body and its context may have together.
pub const MAX_FACES: usize = 8_192;
/// Most opaque context bodies.
pub const MAX_CONTEXT: usize = 64;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Owner {
    Face(usize),
    Surface,
}

/// The front material along a ray.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Answer {
    Miss,
    /// The depth of the nearest hit of the owner.
    Hit {
        owner: Owner,
        depth: [f64; 2],
    },
    /// The front native material has no qualified logical owner.
    Foreign {
        depth: [f64; 2],
    },
    /// The front material belongs to one of the retained context bodies.
    Occluded {
        depth: [f64; 2],
    },
    /// The kernel could not settle the query (an undecided face, or a tie between owners).
    Unresolved,
}

/// Why a ray could not be answered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProofError {
    /// The shared work budget was exhausted.
    WorkExhausted,
    /// The required bounded allocation failed.
    Allocation,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrontError {
    InvalidRay,
    InvalidOwnerMap,
    GeometryBudget,
    Proof(ProofError),
}

impl From<ProofError> for FrontError {
    fn from(error: ProofError) -> Self {
        Self::Proof(error)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CaptureError {
    FormNotReady,
    ContextNotReady,
    ContextWithoutCad,
    GeometryBudget,
    Allocation,
}

/// Cheap source capture for a worker. Callers qualify their camera and input
/// separately before using the result of a viewport gesture.
pub struct Query {
    exact: Arc<live_cad::ExactSelection>,
    allowed: Arc<BTreeSet<Element>>,
    context: RetainedContext,
    prepared: OnceLock<Prepared>,
}

struct RetainedContext {
    version: u64,
    records: Vec<Body>,
}

impl RetainedContext {
    fn capture(app: &SolveApp) -> Result<Self, CaptureError> {
        if !context::complete(app) {
            return Err(CaptureError::ContextNotReady);
        }
        let mut records = Vec::new();
        for entry in context::retained_entries(app) {
            if records.len() >= MAX_CONTEXT {
                return Err(CaptureError::GeometryBudget);
            }
            let body = entry.exact.as_ref().ok_or(CaptureError::ContextWithoutCad)?;
            records.try_reserve(1).map_err(|_| CaptureError::Allocation)?;
            records.push(body.clone());
        }
        Ok(Self { version: app.forms_prototype.context.version, records })
    }

    fn is_current(&self, app: &SolveApp) -> bool {
        if self.version != app.forms_prototype.context.version || !context::complete(app) {
            return false;
        }
        let mut before = self.records.iter();
        for entry in context::retained_entries(app) {
            let (Some(old), Some(new)) = (before.next(), &entry.exact) else { return false };
            if !old.same_shape(new) {
                return false;
            }
        }
        before.next().is_none()
    }
}

impl Query {
    pub fn capture(app: &SolveApp) -> Result<Self, CaptureError> {
        if !usable_form(app) {
            return Err(CaptureError::FormNotReady);
        }
        let exact = live_cad::selection_geometry(app).ok_or(CaptureError::FormNotReady)?;
        let allowed = live_cad::selection_allowed(app).ok_or(CaptureError::FormNotReady)?;
        if exact.faces.len() > MAX_FACES {
            return Err(CaptureError::GeometryBudget);
        }
        Ok(Self { exact: exact.clone(), allowed: allowed.clone(), context: RetainedContext::capture(app)?, prepared: OnceLock::new() })
    }

    /// Checks the accepted CAD source and the opaque context, including the
    /// retained set when Boolean preview changes which bodies are displayed.
    pub fn is_current(&self, app: &SolveApp) -> bool {
        usable_form(app)
            && live_cad::selection_geometry(app).is_some_and(|current| Arc::ptr_eq(&self.exact, current))
            && live_cad::selection_allowed(app).is_some_and(|allowed| Arc::ptr_eq(&self.allowed, allowed))
            && self.context.is_current(app)
    }

    /// Build native bounds and map allowed owners on the worker. Reuse the
    /// prepared scene for this accepted snapshot and retry failed preparation.
    pub fn prepare(&self) -> Result<&Prepared, FrontError> {
        if let Some(prepared) = self.prepared.get() {
            return Ok(prepared);
        }
        let mut owners = Vec::new();
        owners.try_reserve_exact(self.exact.faces.len()).map_err(|_| ProofError::Allocation)?;
        owners.extend(self.exact.faces.iter().map(|face| match face {
            live_cad::ExactFaceOwner::Face(id) if self.allowed.contains(&Element::Face(*id)) => Some(Owner::Face(*id)),
            live_cad::ExactFaceOwner::Surface if self.allowed.contains(&Element::Surface) => Some(Owner::Surface),
            _ => None,
        }));
        if self.exact.body.face_count() != owners.len() {
            return Err(FrontError::InvalidOwnerMap);
        }
        let count = self.context.records.iter().try_fold(owners.len(), |sum, body| sum.checked_add(body.face_count()));
        if count.is_none_or(|count| count > MAX_FACES) {
            return Err(FrontError::GeometryBudget);
        }
        let mut context = Vec::new();
        context.try_reserve_exact(self.context.records.len()).map_err(|_| ProofError::Allocation)?;
        context.extend(self.context.records.iter().cloned());
        let scene = Scene { edited: self.exact.body.clone(), owners, context };
        Ok(self.prepared.get_or_init(|| Prepared { scene }))
    }
}

fn usable_form(app: &SolveApp) -> bool {
    app.session.forms_prototype.as_ref().is_some_and(|form| form.repair.is_none() && !form.has_tool_preview())
}

/// Prepared bounds can be used for repeated rays on the same snapshot.
pub struct Prepared {
    scene: Scene,
}

impl Prepared {
    pub fn front(&self, origin: Vec3, direction: Vec3, range: [f64; 2]) -> Result<Answer, FrontError> {
        self.scene.front(origin, direction, range)
    }
}

/// The edited body with its faces' owners (`None` still blocks a rear pick), and the opaque
/// context bodies in the same world frame.
struct Scene {
    edited: Body,
    owners: Vec<Option<Owner>>,
    context: Vec<Body>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Target {
    Owned(Owner),
    Foreign,
    Context,
}

impl Scene {
    /// The front material along `origin + t * direction`, `t` within `range`: each body's faces
    /// the ray crosses (`scx_bodyq::pick`), the nearest across them. Hits at one depth (within
    /// the bodies' coincidence) of different targets are unresolved, as is a face scx cannot
    /// decide.
    fn front(&self, origin: Vec3, direction: Vec3, range: [f64; 2]) -> Result<Answer, FrontError> {
        if [origin.x, origin.y, origin.z, direction.x, direction.y, direction.z, range[0], range[1]].iter().any(|v| !v.is_finite())
            || direction.len() == 0.0
            || range[0] < 0.0
            || range[0] >= range[1]
        {
            return Err(FrontError::InvalidRay);
        }
        // pick's depth is along the unit direction; the range is along `direction`.
        let scale = direction.len();
        let mut crosser = solidcraft_kernel::face_cross::FaceCrosser::new(RAY_WORK);
        let mut hits: Vec<(f64, f64, Target)> = Vec::new();
        let bodies = std::iter::once((&self.edited, true)).chain(self.context.iter().map(|b| (b, false)));
        for (body, edited) in bodies {
            use solidcraft_kernel::face_cross::{CrossError, Crossed};
            let picked = match crosser.crossings(body, origin, direction) {
                Ok(picked) => picked,
                Err(CrossError::NoBrep | CrossError::Undecided) => return Ok(Answer::Unresolved),
                Err(CrossError::Exhausted) => return Err(ProofError::WorkExhausted.into()),
                Err(CrossError::Refused) => return Err(FrontError::InvalidRay),
            };
            let tie = body.tolerance().max(0.0);
            for p in picked {
                let t = p.depth / scale;
                if p.distance > tie || t < range[0] || t > range[1] {
                    continue;
                }
                let target = if edited {
                    let face = match p.what {
                        Crossed::Face(face) => Some(face),
                        Crossed::UnindexedFace => None,
                        Crossed::Other => continue,
                    };
                    match face.and_then(|i| self.owners.get(i)) {
                        Some(Some(owner)) => Target::Owned(*owner),
                        Some(None) => Target::Foreign,
                        None => return Err(FrontError::InvalidOwnerMap),
                    }
                } else {
                    Target::Context
                };
                hits.try_reserve(1).map_err(|_| ProofError::Allocation)?;
                hits.push((t, tie / scale, target));
            }
        }
        let Some(&(near, _, target)) = hits.iter().min_by(|a, b| a.0.total_cmp(&b.0)) else { return Ok(Answer::Miss) };
        let mut depth = [near, near];
        for &(t, tie, other) in &hits {
            if t <= near + tie {
                if other != target {
                    return Ok(Answer::Unresolved);
                }
                depth[1] = depth[1].max(t);
            }
        }
        Ok(match target {
            Target::Owned(owner) => Answer::Hit { owner, depth },
            Target::Foreign => Answer::Foreign { depth },
            Target::Context => Answer::Occluded { depth },
        })
    }
}

/// The viewport's depth range along a ray, from its column-major view-projection matrix: the
/// renderer keeps `0 <= z <= w` with `w` positive. `range` bounds the search; `contains` asks
/// that a hit lie strictly inside the clip planes.
pub struct ClipDepth {
    outer: [f64; 2],
    inner: [f64; 2],
}

impl ClipDepth {
    pub fn from_projection(matrix: [[f64; 4]; 4], origin: [f64; 3], direction: [f64; 3]) -> Option<Self> {
        if matrix.iter().flatten().chain(&origin).chain(&direction).any(|v| !v.is_finite()) {
            return None;
        }
        // Row `row` of the projection along the ray: value at the origin, and its rate.
        let project = |row: usize| -> [f64; 2] {
            let column = [matrix[0][row], matrix[1][row], matrix[2][row], matrix[3][row]];
            let c = column[3] + (0..3).map(|k| column[k] * origin[k]).sum::<f64>();
            let d = (0..3).map(|k| column[k] * direction[k]).sum::<f64>();
            [c, d]
        };
        let [z, dz] = project(2);
        let [w, dw] = project(3);
        // Rounding margin on each plane's crossing.
        let slack = |t: f64| 1e-9 * (1.0 + t.abs());
        let mut outer = [0.0_f64, f64::MAX];
        let mut inner = outer;
        for [c, d] in [[z, dz], [w - z, dw - dz], [w - 1e-9, dw]] {
            if !c.is_finite() || !d.is_finite() {
                return None;
            }
            if d == 0.0 && c > 0.0 {
                continue;
            }
            if d == 0.0 {
                return None;
            }
            let t = -c / d;
            if !t.is_finite() {
                return None;
            }
            if d > 0.0 {
                outer[0] = outer[0].max(t - slack(t));
                inner[0] = inner[0].max(t + slack(t));
            } else {
                outer[1] = outer[1].min(t + slack(t));
                inner[1] = inner[1].min(t - slack(t));
            }
        }
        outer[0] = outer[0].max(0.0);
        if outer[1] == f64::MAX || inner[0] >= inner[1] {
            return None;
        }
        // The ray stays strictly inside the side planes over the visible interval.
        for [side, slope] in [project(0), project(1)] {
            for t in inner {
                if (w - side) + (dw - slope) * t <= 0.0 || (w + side) + (dw + slope) * t <= 0.0 {
                    return None;
                }
            }
        }
        Some(Self { outer, inner })
    }

    /// The outer depth range for candidate discovery.
    pub fn range(&self) -> [f64; 2] {
        self.outer
    }

    /// Whether the hit depth is strictly inside the clip planes.
    pub fn contains(&self, depth: [f64; 2]) -> bool {
        self.inner[0] < depth[0] && depth[0] <= depth[1] && depth[1] < self.inner[1]
    }
}
