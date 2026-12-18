//! DXF geometry ([`Dxf`]): a path's pieces converted for a DXF file, their bounds, a drawing's
//! scale and translation, and the checks a read or written entity must pass. The kernel keeps
//! the original piece indices, admission rules and precision checks; the values here are plain
//! data in the record's vectors, and refusals carry the kernel's words.

use solidcraft_values::Vec2;

/// A refused path conversion, with the original piece's index and the path's piece count where
/// it is about one piece.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("{reason}")]
pub struct PathRefusal {
    /// Zero-based source piece index and original piece count, when applicable.
    pub piece: Option<(usize, usize)>,
    /// The kernel's words, format-neutral.
    pub reason: String,
}

/// How the writer encodes the numbers it writes, used only to certify that a shape is
/// representable. Each callback is deterministic and returns the decoded value actually written.
#[derive(Clone, Copy, Debug)]
pub struct ScalarEncoding {
    /// Encode and decode one length (a coordinate, axis or radius), or refuse it.
    pub length: fn(f64) -> Option<f64>,
    /// Encode and decode one dimensionless scalar (an angle, parameter or weight), or refuse it.
    pub dimensionless: fn(f64) -> Option<f64>,
    /// Smallest minor-to-major ratio the writer represents.
    pub min_ellipse_ratio: f64,
    /// Parameters this close to a full turn are written as zero.
    pub turn_snap_radians: f64,
}

/// How a path's curves are represented. Coordinates and tolerances are in millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PathStyle {
    /// Preserve analytic curves and the original polynomial/rational spline controls.
    Exact,
    /// Collect consecutive lines and circular arcs into polylines with signed bulges. Other
    /// curves retain their exact representation and interrupt the polyline run. An arc that
    /// cannot preserve its support as a bulge retains its ARC entity instead.
    Polyline,
    /// Fit free-form pieces with the existing bounded line/arc fitter. Its sampling is not an
    /// analytic, uniform error certificate.
    Arcs {
        /// Requested distance in millimetres.
        tolerance_mm: f64,
    },
}

/// A polyline vertex and the signed bulge of the edge leaving it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vertex {
    /// Stored vertex.
    pub at: Vec2,
    /// Signed bulge of the departing edge.
    pub bulge: f64,
}

/// Exact export geometry.
#[derive(Clone, Debug, PartialEq)]
pub enum PathShape {
    /// A line with its stored endpoints.
    Line(Vec2, Vec2),
    /// A circle with a centre and positive radius.
    Circle {
        /// Centre.
        c: Vec2,
        /// Radius.
        r: f64,
    },
    /// A counterclockwise arc in degrees.
    Arc {
        /// Centre.
        c: Vec2,
        /// Radius.
        r: f64,
        /// Start angle.
        a0: f64,
        /// End angle.
        a1: f64,
    },
    /// An ellipse in its axis frame.
    Ellipse {
        /// Centre.
        c: Vec2,
        /// Major axis vector.
        major: Vec2,
        /// Minor-to-major ratio.
        ratio: f64,
        /// Start parameter.
        t0: f64,
        /// End parameter.
        t1: f64,
    },
    /// A spline retaining its original control values.
    Spline {
        /// Polynomial degree.
        degree: u8,
        /// Clamped knots.
        knots: Vec<f64>,
        /// Control points.
        ctrl: Vec<Vec2>,
        /// Rational weights when present.
        weights: Option<Vec<f64>>,
    },
    /// A run of circular arcs and lines.
    BulgedPolyline {
        /// Vertices in input order.
        vertices: Vec<Vertex>,
        /// Whether the last edge ends at the first vertex.
        closed: bool,
    },
}

/// Conservative bounds in record coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    /// Minimum coordinates.
    pub min: Vec2,
    /// Maximum coordinates.
    pub max: Vec2,
}

/// Whether a read ellipse's supporting axes can be taken as they are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EllipseSupport {
    /// Finite, nondegenerate supporting axes.
    Valid,
    /// Invalid centre, major axis or ratio.
    InvalidMajor,
    /// The minor axis collapses in represented units.
    CollapsedMinor,
}
