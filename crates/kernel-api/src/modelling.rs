//! The body-making operations: primitives, extrude and revolve, booleans, blends and offsets
//! ([`Modelling`]), with their inputs.

use serde::{Deserialize, Serialize};
use solidcraft_values::{Plane, Seg2, Vec2, Vec3};

/// Which boolean: the names are saved in designs, so they never change.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BoolOp {
    /// Material in either body.
    Union,
    /// The first body with the second taken away.
    Cut,
    /// Material in both bodies.
    Intersect,
}

/// How two rounds turn where they meet at a sharp side edge on a face they share, such as the
/// rounds along a boss's base at its upright edges.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FilletTurn {
    /// The rounds run on to where they cross and meet in a mitre.
    #[default]
    Mitre,
    /// The rounds end at the side edge and the corner is their section revolved about it, a
    /// torus tangent to both: the rolling ball kept on the side edge. Refused where it is not
    /// built, with the reason: a side edge of the rounds' own convexity (the ball cannot pass
    /// it), unequal or variable rounds, a curved or tangent side edge, a corner of four edges.
    Swept,
    /// Each turn swept where it is built, as [`FilletTurn::Swept`], and mitred where it is not:
    /// decided per corner before anything is built, so never refused where a mitre is made.
    Auto,
    /// Every turn mitred, as [`FilletTurn::Mitre`]; only where that does not build, each turn as
    /// [`FilletTurn::Auto`] turns it. Where the mitre builds it is the mitre, as fast.
    MitreFirst,
}

/// How constant-radius rounds close where two or more of them meet at a vertex.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CornerStyle {
    /// The corner each kind of corner builds by default: a ball's sphere where three equal
    /// rounds meet, a mitre where two rounds turn about a sharp edge, a patch where nothing
    /// simpler fits. What every fillet built before the choice existed.
    #[default]
    Auto,
    /// Each round stops short of the corner and one smooth patch, tangent to every round and
    /// face, fills the gap; a sharp edge entering the corner ends smoothly at the patch.
    Setback,
    /// The surface a ball of the rounds' radius leaves where it rolls through the corner.
    /// Refused, with the reason named, where no single ball rounds the corner: rounds of unequal
    /// radii (but the suitcase, a round at least twice the radius of the equal pair square to it,
    /// builds), or a sharp edge entering the corner that the ball would carry on as a crease.
    RollingBall,
}

/// The corner styles of one blend: `all` for every corner, and `at`, a style for the corner at
/// the vertex nearest each point, which wins there.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CornerStyles {
    /// The style of every corner not listed in `at`.
    pub all: CornerStyle,
    /// Per-corner styles: a point at the corner's vertex, and its style.
    pub at: Vec<(Vec3, CornerStyle)>,
}

impl CornerStyles {
    /// Whether every corner takes [`CornerStyle::Auto`]: the blend is built as before the choice.
    pub fn is_auto(&self) -> bool {
        self.all == CornerStyle::Auto && self.at.iter().all(|(_, s)| *s == CornerStyle::Auto)
    }
}

/// What a lone constant-radius round bigger than a face beside its edge does at that face's far
/// edge (#30466).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FilletOverflow {
    /// The round keeps the far edge: the ball stays tangent to the other face and passes
    /// through the edge, so the edge and the face beyond it stay where they are.
    #[default]
    KeepEdges,
    /// The round rolls past the far edge on the face continued and is trimmed where it meets
    /// the face beyond, swallowing the edge (how fillets were built before #30466).
    RollPast,
}

/// The second side of an unequal chamfer: a distance along the other face, or the angle the
/// chamfer makes with the first face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ChamferSide {
    /// The setback along the other face, in millimetres.
    Distance(f64),
    /// The angle the chamfer makes with the first face, in radians.
    Angle(f64),
}

/// The chamfer of a thread's end, as the thread knows it: the cone through the circle
/// `distance` in from the crest's circle on the end's flat face (out from it in a `bore`) and the
/// circle `depth` down the crest's wall. Millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EndChamfer {
    /// The crest's circle's centre, on the end's flat face.
    pub centre: Vec3,
    /// The end face's outward normal: the way out of the part along the thread's axis.
    pub axis: Vec3,
    /// The crest's radius at the end: a shaft's major, a hole's minor.
    pub radius: f64,
    /// How far the chamfer's foot on the end face lies in from the crest (out from it in a bore).
    pub distance: f64,
    /// How far down the crest's wall the chamfer reaches from the end face.
    pub depth: f64,
    /// Whether the thread is a hole's (the material outside the crest), not a shaft's.
    pub bore: bool,
    /// How far the crest's wall runs on from the end face, along the axis (`f64::INFINITY` where
    /// it does not matter): the cone's cut stays within it, short of a shallow hole's bottom.
    pub wall: f64,
}

/// A primitive solid, in millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Primitive {
    /// The axis-aligned box between two opposite corners.
    Box {
        /// One corner.
        a: Vec3,
        /// The opposite corner.
        b: Vec3,
    },
    /// A cylinder standing on `base`, along `axis`, `height` long.
    Cylinder {
        /// The centre of its base.
        base: Vec3,
        /// The direction it stands along.
        axis: Vec3,
        /// Its radius.
        radius: f64,
        /// Its length along `axis`.
        height: f64,
    },
    /// A sphere about `center`.
    Sphere {
        /// Its centre.
        center: Vec3,
        /// Its radius.
        radius: f64,
    },
    /// A ring torus about the z axis through `center`.
    Torus {
        /// Its centre.
        center: Vec3,
        /// The radius of the ring's centre line.
        major: f64,
        /// The radius of the ring's section.
        minor: f64,
    },
}

/// The axis a profile turns about, in the profile plane's coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axis2 {
    /// A point on the axis.
    pub origin: Vec2,
    /// The axis's direction.
    pub dir: Vec2,
}

/// Whether two neighbouring free-form segments of a profile (conics, Béziers) are pieces of one
/// curve, such as an ellipse's quarters or a spline's spans.
pub type OneCurve<'a> = &'a dyn Fn(&Seg2, &Seg2) -> bool;

/// How an extrusion's side faces follow its profile's segments.
#[derive(Clone, Copy)]
pub enum ExtrudeSides<'a> {
    /// A side face per segment.
    AsDrawn,
    /// Each run of lines that continue one another in a straight line swept into one side face,
    /// and each run of free-form segments the predicate calls one curve swept as that curve into
    /// one wall; the side's history lists every piece under it.
    Whole(OneCurve<'a>),
}

impl std::fmt::Debug for ExtrudeSides<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            ExtrudeSides::AsDrawn => "AsDrawn",
            ExtrudeSides::Whole(_) => "Whole",
        })
    }
}

/// How a revolution's faces follow its profile's segments.
#[derive(Clone, Copy)]
pub enum RevolveSides<'a> {
    /// A face per segment.
    AsDrawn,
    /// Contiguous pieces of one circle joined before the profile turns.
    JoinArcs,
    /// Each run of free-form segments the predicate calls one curve turned as that curve into
    /// one face.
    JoinFreeForm(OneCurve<'a>),
}

impl std::fmt::Debug for RevolveSides<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            RevolveSides::AsDrawn => "AsDrawn",
            RevolveSides::JoinArcs => "JoinArcs",
            RevolveSides::JoinFreeForm(_) => "JoinFreeForm",
        })
    }
}

/// How a tapered extrusion closes the gap its offset opens at a sharp corner of the profile.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DraftCorner {
    /// Each wall continues as itself (a line's plane, an arc's cone) until it meets its
    /// neighbour: every section is the profile's curves offset and continued as themselves.
    #[default]
    PreserveCurvature,
    /// Each offset curve continues straight along its end tangent (a flat face each side).
    Tangent,
    /// An arc about the corner (a cone about it).
    Round,
}

impl DraftCorner {
    /// The three rules, in the order a dialog offers them.
    pub const ALL: [DraftCorner; 3] = [DraftCorner::PreserveCurvature, DraftCorner::Tangent, DraftCorner::Round];
}

/// The inner loops (holes) Untrim takes away from a face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum UntrimHoles<'a> {
    /// Every inner loop of the face.
    All,
    /// The inner loops nearest these points (on or near their edges); none keeps every hole.
    At(&'a [Vec3]),
}

/// A tapered extrusion of one region: from `from` to `to` along `dir_sign` × the plane's normal,
/// the region being the section at 0, its sides sloping by `angle` (radians, positive grows the
/// section). With a `foot` (a height, less than `to - from`) the sides stand straight for that
/// height above `from` and only then slope.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Taper {
    /// Where the solid starts, along the direction.
    pub from: f64,
    /// Where it ends.
    pub to: f64,
    /// The straight height above `from` before the sides slope.
    pub foot: f64,
    /// `1` along the plane's normal, `-1` against it.
    pub dir_sign: f64,
    /// The sides' slope, in radians.
    pub angle: f64,
    /// How sharp corners close.
    pub corner: DraftCorner,
}

/// What splits a body's faces, with `F` the kernel's body.
pub enum SplitTool<'a, F> {
    /// A plane (unbounded).
    Plane(Plane),
    /// The surface of another body's face (`face` in that body's face order), extended. Split
    /// Body by a face of a surface body joined tangentially to others cuts with their smooth
    /// sheet as it is, or with the whole sheet where that does not cut through.
    Face {
        /// The body the face is on.
        body: &'a F,
        /// The face, in that body's face order.
        face: usize,
    },
    /// Sketch curves (chains of segments in `plane`) swept along `along` (none: the plane's
    /// normal); each curve splits on its own, an open one extended past its ends.
    Curves {
        /// The sketch plane.
        plane: Plane,
        /// The chains of segments.
        curves: Vec<Vec<Seg2>>,
        /// The direction they are swept along.
        along: Option<Vec3>,
    },
    /// Curves in space (3D sketch curves), each its exact segments end to end swept along its
    /// own direction; each splits on its own, an open one extended past its ends along its end
    /// tangents.
    Curves3d {
        /// The curves, each with its sweep direction.
        wires: Vec<SweptCurve>,
    },
}

/// A piece of a curve in space.
#[derive(Clone, Debug, PartialEq)]
pub enum SpaceSeg {
    /// A straight line from `a` to `b`.
    Line {
        /// Where it starts.
        a: Vec3,
        /// Where it ends.
        b: Vec3,
    },
    /// An arc about `center`, turning by `angle` (radians) about `axis` (right hand) from `a`.
    Arc {
        /// Where it starts.
        a: Vec3,
        /// Its centre.
        center: Vec3,
        /// The axis it turns about.
        axis: Vec3,
        /// How far it turns.
        angle: f64,
    },
    /// A free-form sketch segment (a Bézier or conic piece): `seg` on `plane`.
    Curve {
        /// The sketch plane.
        plane: Plane,
        /// The segment in that plane.
        seg: Seg2,
    },
    /// A rational Bézier span on 0…1, its homogeneous control points `(x·w, y·w, z·w, w)`.
    Bezier(Vec<[f64; 4]>),
}

/// A curve in space as a split tool: its segments end to end, and the unit direction its sheet
/// is swept along.
#[derive(Clone, Debug, PartialEq)]
pub struct SweptCurve {
    /// The segments, end to end.
    pub segs: Vec<SpaceSeg>,
    /// The unit direction the sheet is swept along.
    pub along: Vec3,
}

impl<F> Clone for SplitTool<'_, F> {
    fn clone(&self) -> Self {
        match self {
            SplitTool::Plane(p) => SplitTool::Plane(*p),
            SplitTool::Face { body, face } => SplitTool::Face { body, face: *face },
            SplitTool::Curves { plane, curves, along } => SplitTool::Curves { plane: *plane, curves: curves.clone(), along: *along },
            SplitTool::Curves3d { wires } => SplitTool::Curves3d { wires: wires.clone() },
        }
    }
}

impl<F: std::fmt::Debug> std::fmt::Debug for SplitTool<'_, F> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SplitTool::Plane(p) => f.debug_tuple("Plane").field(p).finish(),
            SplitTool::Face { body, face } => f.debug_struct("Face").field("body", body).field("face", face).finish(),
            SplitTool::Curves { plane, curves, along } => {
                f.debug_struct("Curves").field("plane", plane).field("curves", curves).field("along", along).finish()
            }
            SplitTool::Curves3d { wires } => f.debug_struct("Curves3d").field("wires", wires).finish(),
        }
    }
}

/// What a trim keeps.
#[derive(Clone, Copy, Debug)]
pub enum TrimKeep<'a> {
    /// Every piece on the side of the tool this point is on. A tool of several sketch curves
    /// has no one side: the region the point picks is kept.
    Side(Vec3),
    /// The regions the points pick (a region: the pieces that hang together once the tool has
    /// cut the body, each picked by the piece nearest a point).
    Regions(&'a [Vec3]),
}

impl TrimKeep<'_> {
    /// The points that pick what is kept.
    pub fn points(&self) -> &[Vec3] {
        match self {
            TrimKeep::Side(p) => std::slice::from_ref(p),
            TrimKeep::Regions(at) => at,
        }
    }
}
