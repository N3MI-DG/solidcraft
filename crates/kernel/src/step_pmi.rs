//! The AP242 semantic PMI records a STEP export may carry (datum features, datums, geometric
//! tolerances and dimensions), as `solidcraft-io`'s `step_pmi` decides them from annotations.
//! Writing them needs scx-step to write PMI entities ([`crate::scx::gaps::Gap::StepPmi`]), so
//! [`crate::step_export_bodies_with_pmi`] refuses any that are not empty.

#![allow(missing_docs)]
// The STEP words and entity rules below are what a PMI writer will use; nothing writes PMI on
// scx yet (Gap::StepPmi).
#![allow(dead_code)]

/// A face the export wrote: input body index and the body's record face index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct PmiFace {
    pub body: usize,
    pub face: usize,
}

/// An edge the export wrote: input body index and the body's record edge index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct PmiEdge {
    pub body: usize,
    pub edge: usize,
}

/// A vertex the export wrote: input body index and the body's record vertex index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct PmiVertex {
    pub body: usize,
    pub vertex: usize,
}

/// A face, an edge or a vertex of a datum feature, a toleranced feature or a dimensioned feature.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum PmiItem {
    Face(PmiFace),
    Edge(PmiEdge),
    Vertex(PmiVertex),
    /// The centre of symmetry of a cylinder face (a hole or boss seen end on): its axis, written
    /// as supplemental geometry derived from the face. Only a dimension's end is a centre, and
    /// only on its own.
    Centre(PmiFace),
}

/// A material modifier, on a tolerance zone or a datum reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PmiMaterial {
    Maximum,
    Least,
}

impl PmiMaterial {
    fn word(self) -> &'static str {
        match self {
            PmiMaterial::Maximum => "MAXIMUM_MATERIAL_REQUIREMENT",
            PmiMaterial::Least => "LEAST_MATERIAL_REQUIREMENT",
        }
    }
}

/// A datum feature and the datum it establishes.
#[derive(Clone, Debug, PartialEq)]
pub struct PmiDatum {
    /// The datum's letters (`A`, `AB`).
    pub label: String,
    /// The faces or edges of its datum feature, at least one.
    pub items: Vec<PmiItem>,
}

/// One compartment of a datum system, primary first.
#[derive(Clone, Debug, PartialEq)]
pub struct PmiDatumRef {
    /// The letters of a [`PmiDatum`] written with the same export.
    pub label: String,
    pub material: Option<PmiMaterial>,
}

/// The geometric tolerance entity a tolerance is written as.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PmiToleranceKind {
    Straightness,
    Flatness,
    Roundness,
    Cylindricity,
    LineProfile,
    SurfaceProfile,
    Parallelism,
    Perpendicularity,
    Angularity,
    Position,
    Coaxiality,
    Concentricity,
    Symmetry,
    CircularRunout,
    TotalRunout,
}

impl PmiToleranceKind {
    fn entity(self) -> &'static str {
        match self {
            Self::Straightness => "STRAIGHTNESS_TOLERANCE",
            Self::Flatness => "FLATNESS_TOLERANCE",
            Self::Roundness => "ROUNDNESS_TOLERANCE",
            Self::Cylindricity => "CYLINDRICITY_TOLERANCE",
            Self::LineProfile => "LINE_PROFILE_TOLERANCE",
            Self::SurfaceProfile => "SURFACE_PROFILE_TOLERANCE",
            Self::Parallelism => "PARALLELISM_TOLERANCE",
            Self::Perpendicularity => "PERPENDICULARITY_TOLERANCE",
            Self::Angularity => "ANGULARITY_TOLERANCE",
            Self::Position => "POSITION_TOLERANCE",
            Self::Coaxiality => "COAXIALITY_TOLERANCE",
            Self::Concentricity => "CONCENTRICITY_TOLERANCE",
            Self::Symmetry => "SYMMETRY_TOLERANCE",
            Self::CircularRunout => "CIRCULAR_RUNOUT_TOLERANCE",
            Self::TotalRunout => "TOTAL_RUNOUT_TOLERANCE",
        }
    }

    /// Whether the entity is a subtype of `GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE`: it needs a
    /// datum system.
    fn needs_datums(self) -> bool {
        matches!(
            self,
            Self::Parallelism
                | Self::Perpendicularity
                | Self::Angularity
                | Self::Coaxiality
                | Self::Concentricity
                | Self::Symmetry
                | Self::CircularRunout
                | Self::TotalRunout
        )
    }

    /// Whether the form tolerance has no datum at all.
    fn takes_no_datums(self) -> bool {
        matches!(self, Self::Straightness | Self::Flatness | Self::Roundness | Self::Cylindricity)
    }

    /// The entity's own explicit attributes after the inherited ones: the circular runout's
    /// optional angle, left unset.
    fn own_params(self) -> &'static str {
        if self == Self::CircularRunout { "$" } else { "" }
    }
}

/// The shape of a tolerance zone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PmiZone {
    /// Between two parallel lines or planes: no zone form is written.
    Width,
    /// Ø: a cylindrical or circular zone.
    Diameter,
    /// SØ: a spherical zone.
    SphericalDiameter,
}

/// A geometric tolerance on faces or edges.
#[derive(Clone, Debug, PartialEq)]
pub struct PmiTolerance {
    pub kind: PmiToleranceKind,
    /// The tolerance's name in the file (the frame's id, say); may be empty.
    pub name: String,
    /// The zone's size, mm.
    pub value_mm: f64,
    pub zone: PmiZone,
    pub material: Option<PmiMaterial>,
    /// Primary, secondary and tertiary, as many as it has (at most three).
    pub datums: Vec<PmiDatumRef>,
    /// The toleranced faces or edges, at least one.
    pub items: Vec<PmiItem>,
}

/// The size a `DIMENSIONAL_SIZE` gives, written as its name.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PmiSize {
    Diameter,
    Radius,
}

impl PmiSize {
    fn name(self) -> &'static str {
        match self {
            PmiSize::Diameter => "diameter",
            PmiSize::Radius => "radius",
        }
    }
}

/// What a dimension measures.
#[derive(Clone, Debug, PartialEq)]
pub enum PmiMeasured {
    /// A size of one feature (`DIMENSIONAL_SIZE`), on its faces or edges.
    Size { size: PmiSize, items: Vec<PmiItem> },
    /// One size of two or more like features (`4X Ø6`): a `DIMENSIONAL_SIZE` on a pattern of
    /// features, each feature given by its faces or edges.
    PatternSize { size: PmiSize, features: Vec<Vec<PmiItem>> },
    /// A linear distance between two features (`DIMENSIONAL_LOCATION`, `linear distance`).
    Distance { from: Vec<PmiItem>, to: Vec<PmiItem> },
    /// An angle between two features (`ANGULAR_LOCATION`): the dimension's value and deviations
    /// are radians.
    Angle { from: Vec<PmiItem>, to: Vec<PmiItem> },
}

/// What kind of dimension it is, beside its plain toleranced value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PmiQualifier {
    /// Basic (ASME) or theoretically exact (ISO): no tolerance of its own.
    Theoretical,
    /// Reference (ASME) or auxiliary (ISO): for information only.
    Auxiliary,
}

impl PmiQualifier {
    fn word(self) -> &'static str {
        match self {
            PmiQualifier::Theoretical => "theoretical",
            PmiQualifier::Auxiliary => "auxiliary",
        }
    }
}

/// An ISO 286 tolerance class, `H7` as deviation `H` and grade `7`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PmiFit {
    /// The fundamental deviation's letters: upper case for a hole, lower case for a shaft.
    pub deviation: String,
    /// The tolerance grade (`01`, `0`, `1` to `18`).
    pub grade: String,
}

/// A dimension and its tolerance.
#[derive(Clone, Debug, PartialEq)]
pub struct PmiDimension {
    pub measured: PmiMeasured,
    /// The nominal value: mm, or radians for an angle (more than π for a reflex angle).
    pub value: f64,
    /// The deviations from the nominal, in the value's unit, upper first (`+0.1 / -0.05` is `[0.1, -0.05]`);
    /// none for a dimension the general tolerance covers.
    pub deviations: Option<[f64; 2]>,
    /// Basic or reference; none for a plain dimension.
    pub qualifier: Option<PmiQualifier>,
    /// Its ISO 286 class, for a dimension toleranced by one in place of deviations.
    pub fit: Option<PmiFit>,
    /// The letters of the datum a size's feature also establishes: the size is then written as
    /// one `DIMENSIONAL_SIZE_WITH_DATUM_FEATURE` with its `DATUM`, and frames may name the letters.
    pub datum: Option<String>,
}

/// The semantic PMI to write with an export.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StepPmi {
    pub datums: Vec<PmiDatum>,
    pub tolerances: Vec<PmiTolerance>,
    pub dimensions: Vec<PmiDimension>,
}

impl StepPmi {
    pub fn is_empty(&self) -> bool {
        self.datums.is_empty() && self.tolerances.is_empty() && self.dimensions.is_empty()
    }
}

/// The PMI a STEP file holds, on the imported bodies, and what of it was not read.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ReadPmi {
    /// Items are indices into the bodies given to [`step_read_pmi`] and their records.
    pub pmi: StepPmi,
    /// One line for each record left out, saying which and why.
    pub not_read: Vec<String>,
}

/// The semantic PMI of `text`, the STEP file `bodies` were imported from. Refused: scx-step reads
/// no PMI entities ([`crate::scx::gaps::Gap::StepPmi`]).
///
/// # Errors
/// The unported refusal.
pub fn step_read_pmi(text: &str, bodies: &[crate::ImportedBody]) -> crate::Result<ReadPmi> {
    let _ = (text, bodies);
    Err(crate::scx::gaps::unported(
        crate::scx::gaps::Gap::StepPmi,
        "reading AP242 semantic PMI (datums, geometric tolerances, dimensions) from a STEP file",
    )
    .into())
}
