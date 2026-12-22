//! Where a failure is, as data every kernel's errors carry (decision 86 in SolidCraft's
//! `docs/scx-behaviour-decisions.md`, tangency-labs/solidcraft#34569): the point, edge and face a
//! refusal names, so the application can show the place. Kept in the error value itself
//! ([`crate::BackendError::Located`], the kernel's `KernelError::Located`), never read back out of
//! its words.

use serde::{Deserialize, Serialize};

/// Where a failure is, in the frame of the body it is on: a point, and the edge and face the
/// failure names, each with its shape. Any of them may be missing; a location with none is
/// never kept.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct FailureLocation {
    /// The point the failure names.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub point: Option<[f64; 3]>,
    /// The edge the failure names.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub edge: Option<LocatedEntity>,
    /// The face the failure names.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub face: Option<LocatedEntity>,
    /// The parameter on the edge (or curve) the failure names, where it names one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parameter: Option<f64>,
    /// The corner a corner style the user chose cannot be built at, where that is the failure
    /// (decision 93): the refusal's name and the corner's vertex, so the application offers Auto
    /// for that corner. Left out for every other failure, so a location saved without it reads
    /// the same.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner: Option<CornerStyleRefusal>,
    /// The feature's per-corner picks that styled no corner (no vertex within the pick's
    /// tolerance, or one where no blended edge ends), by their indices in the feature's corner
    /// styles (`corner_styles`, the kernel's `CornerStyles::at`), where that is the warning: so
    /// the application lists them for a repair without reading a point of unknown frame (decision
    /// 93). Exact and in no frame; left out for every other place, so a location saved without it
    /// reads the same.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub unused_corner_picks: Vec<usize>,
    /// A warning's other places, after this one, in the order they were said (several picks a
    /// blend did not honour, several faces a split left whole): each a place of its own, with
    /// none further of its own. The application shows them together. Empty for a failure, which
    /// names one place; left out when empty, so a location saved without it reads the same.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub more: Vec<FailureLocation>,
}

/// A corner style the user chose (Rolling ball, Setback) that the kernel cannot build at one
/// corner, refused by name rather than built another way (decision 93, Brett D85): only Auto
/// chooses another construction for itself.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CornerStyleRefusal {
    /// The refusal's stable name, as the kernel gives it: the corner construction's reason
    /// (`rolling_ball_unequal_radii`, `explicit_turn`) or the pick's refusal code
    /// (`blend_corner_pick_inapplicable`).
    pub name: String,
    /// The style that was refused there.
    pub style: crate::modelling::CornerStyle,
    /// The corner's vertex, in the location's frame.
    pub vertex: [f64; 3],
    /// The user's per-corner picks the kernel matched to this vertex (each within its pick
    /// tolerance, so not always at the vertex itself), by their indices in the feature's corner
    /// styles (`corner_styles`, the kernel's `CornerStyles::at`): exact and in no frame. Empty
    /// where the refused style is the feature's own, with no pick there.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub picks: Vec<usize>,
}

/// An edge or face a failure names: the body it is on and its index there, where they are known,
/// and its shape in the location's frame (its lines), sampled when the failure was made.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LocatedEntity {
    /// The body's name in the model, where the application knows it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body: Option<String>,
    /// The edge's or face's index in its body's order.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub index: Option<usize>,
    /// Which body it was sampled from (the kernel's identity of its shared solid, as
    /// `Body::solid_id` gives it): for the application to name that body while it holds it.
    #[serde(skip)]
    pub solid: Option<usize>,
    /// The edge's polyline; a face's boundary edges' polylines.
    #[serde(skip)]
    pub lines: Vec<Vec<[f64; 3]>>,
}

impl LocatedEntity {
    /// Whether it has no shape to show.
    #[must_use]
    pub fn is_shapeless(&self) -> bool {
        self.lines.iter().all(Vec::is_empty)
    }

    fn points(&self) -> impl Iterator<Item = &[f64; 3]> {
        self.lines.iter().flatten()
    }

    fn mapped(&self, map: &impl Fn([f64; 3]) -> [f64; 3]) -> LocatedEntity {
        LocatedEntity {
            body: self.body.clone(),
            index: self.index,
            solid: self.solid,
            lines: self.lines.iter().map(|l| l.iter().map(|p| map(*p)).collect()).collect(),
        }
    }
}

impl FailureLocation {
    /// Whether it names no place.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.point.is_none() && self.edge.is_none() && self.face.is_none()
    }

    /// This location with every point moved by `map` (into the world, by a placement).
    #[must_use]
    pub fn mapped(&self, map: impl Fn([f64; 3]) -> [f64; 3]) -> FailureLocation {
        self.mapped_by(&map)
    }

    /// [`FailureLocation::mapped`], by a map taken as a trait object so that its `more` places
    /// are mapped by the same one.
    fn mapped_by(&self, map: &dyn Fn([f64; 3]) -> [f64; 3]) -> FailureLocation {
        FailureLocation {
            point: self.point.map(map),
            edge: self.edge.as_ref().map(|e| e.mapped(&map)),
            face: self.face.as_ref().map(|f| f.mapped(&map)),
            parameter: self.parameter,
            corner: self.corner.as_ref().map(|c| CornerStyleRefusal { vertex: map(c.vertex), ..c.clone() }),
            unused_corner_picks: self.unused_corner_picks.clone(),
            more: self.more.iter().map(|m| m.mapped_by(map)).collect(),
        }
    }

    /// This place and its [`FailureLocation::more`] places, in order, each without its own
    /// `more`.
    pub fn places(&self) -> impl Iterator<Item = &FailureLocation> {
        std::iter::once(self).chain(&self.more)
    }

    /// This location, with what it lacks taken from `other`.
    #[must_use]
    pub fn or(self, other: FailureLocation) -> FailureLocation {
        FailureLocation {
            point: self.point.or(other.point),
            edge: self.edge.or(other.edge),
            face: self.face.or(other.face),
            parameter: self.parameter.or(other.parameter),
            corner: self.corner.or(other.corner),
            unused_corner_picks: if self.unused_corner_picks.is_empty() { other.unused_corner_picks } else { self.unused_corner_picks },
            more: if self.more.is_empty() { other.more } else { self.more },
        }
    }

    /// The box round every point it names (the point, the edge's and face's shapes, and those of
    /// its [`FailureLocation::more`] places), as its lowest and highest corners; `None` when it
    /// names none.
    #[must_use]
    pub fn bounds(&self) -> Option<([f64; 3], [f64; 3])> {
        let shapes = self.places().flat_map(|l| l.point.iter().chain(l.edge.iter().chain(&l.face).flat_map(LocatedEntity::points)));
        let mut points = shapes.filter(|p| p.iter().all(|x| x.is_finite()));
        let first = *points.next()?;
        Some(points.fold((first, first), |(lo, hi), p| ([0, 1, 2].map(|i| lo[i].min(p[i])), [0, 1, 2].map(|i| hi[i].max(p[i])))))
    }
}
