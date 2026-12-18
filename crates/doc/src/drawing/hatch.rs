//! Hatch patterns: named sets of line families in paper millimetres at scale 1, with angles in
//! radians, and their original presets. A pattern travels with its drawing (`PatternSnapshot`);
//! PAT files read into it (`solidcraft_io::pat`). Its marks come from the kernel's line-family
//! clipping (`solidcraft_kernel::hatch::clip_line_family`), which holds the family's geometry and
//! its limits; pattern lengths do not inherit a drawing view's scale. A family is saved as
//! [`LineFamily`], SolidCraft's own record of it.
//!
//! Validate after deserialization and before use: these records are mutable, and serde does not
//! call the validators. Readers must also bound encoded bytes and allocations before constructing
//! the records.

use std::f64::consts::FRAC_PI_4;

use serde::{Deserialize, Serialize};
use solidcraft_kernel::hatch::{Dash, clip_line_family};
pub use solidcraft_kernel::hatch::{MAX_DASHES, MAX_FAMILIES};
use solidcraft_values::{Region2, Vec2};

/// The largest stored coordinate, delta or dash magnitude, in millimetres.
pub const MAX_LENGTH_MM: f64 = solidcraft_kernel::hatch::MAX_LENGTH;
/// The largest stored angle magnitude, in radians.
pub const MAX_ANGLE_RAD: f64 = solidcraft_kernel::hatch::MAX_ANGLE;

/// One family of parallel lines and its repeating dash sequence, as saved: lengths in
/// millimetres, angles in radians. With tangent `u` at its angle and left normal `n`, member `k`
/// passes through `origin + k * (delta_x * u + delta_y * n)`. Empty dashes mean a continuous
/// line; otherwise positive lengths draw, negative lengths leave gaps and zero places a dot.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LineFamily {
    /// Counterclockwise direction of each line, in radians.
    pub angle: f64,
    /// A point on member zero, in the region's XY frame, in millimetres.
    pub origin: Vec2,
    /// Signed shift along the line from one member to the next, in millimetres.
    pub delta_x: f64,
    /// Signed perpendicular spacing from one member to the next, in millimetres.
    pub delta_y: f64,
    /// Signed draw/gap lengths and zero dots; empty means continuous.
    pub dashes: Vec<f64>,
}

impl LineFamily {
    /// Check stored values without normalizing angles, changing signs or discarding dots.
    pub fn validate(&self) -> Result<()> {
        self.kernel().map(|_| ())
    }

    /// The family as the kernel takes it, or why it cannot be one.
    fn kernel(&self) -> Result<solidcraft_kernel::hatch::LineFamily> {
        let length = |v: f64| v.is_finite() && v.abs() <= MAX_LENGTH_MM;
        require(self.dashes.len() <= MAX_DASHES, "more than 6 dash entries")?;
        require(self.angle.is_finite() && self.angle.abs() <= MAX_ANGLE_RAD, "angle must be finite and within +/-1000000 radians")?;
        require(length(self.origin.x) && length(self.origin.y), "origin must be finite and within +/-100000 mm")?;
        require(length(self.delta_x) && length(self.delta_y), "deltas must be finite and within +/-100000 mm")?;
        require(self.delta_y != 0.0, "perpendicular spacing must be nonzero")?;
        require(self.dashes.iter().copied().all(length), "dash lengths must be finite and within +/-100000 mm")?;
        if !self.dashes.is_empty() {
            let period: f64 = self.dashes.iter().map(|d| d.abs()).sum();
            require(period.is_finite() && period > 0.0, "a nonempty dash sequence must have a positive finite period")?;
        }
        let dashes: Vec<Dash> = self.dashes.iter().map(|&d| Dash::from_signed(d)).collect();
        let origin = scx_num::vector2d::Point2::new(self.origin.x, self.origin.y);
        solidcraft_kernel::hatch::LineFamily::new(self.angle, origin, self.delta_x, self.delta_y, &dashes).map_err(|e| Invalid(e.name()))
    }
}

/// One complete mark in millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mark {
    /// A stroke between its clipped endpoints.
    Line {
        /// First clipped endpoint in millimetres.
        a: Vec2,
        /// Last clipped endpoint in millimetres.
        b: Vec2,
    },
    /// A dot at its centre.
    Dot {
        /// Centre in millimetres.
        at: Vec2,
    },
}

/// The longest pattern name, in ASCII bytes.
pub const MAX_NAME_BYTES: usize = 31;
/// The longest description, in Unicode scalar values.
pub const MAX_DESCRIPTION_CHARS: usize = 80;

/// A named pattern whose definition can travel with a drawing.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pattern {
    pub name: String,
    pub description: String,
    pub families: Vec<LineFamily>,
}

#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("hatch pattern: {0}")]
pub struct Invalid(pub &'static str);

type Result<T> = std::result::Result<T, Invalid>;

fn require(condition: bool, message: &'static str) -> Result<()> {
    if condition { Ok(()) } else { Err(Invalid(message)) }
}

fn continuous(angle: f64) -> LineFamily {
    LineFamily { angle, origin: Vec2::ZERO, delta_x: 0.0, delta_y: 1.0, dashes: Vec::new() }
}

impl Pattern {
    /// Check metadata and every family. A solid fill is a separate paint, not an empty pattern.
    pub fn validate(&self) -> Result<()> {
        require(!self.families.is_empty() && self.families.len() <= MAX_FAMILIES, "a pattern needs 1 to 64 families")?;
        require(!self.name.is_empty() && self.name.len() <= MAX_NAME_BYTES, "name must have 1 to 31 ASCII characters")?;
        let valid_name = self.name.as_bytes().split_first().is_some_and(|(first, rest)| {
            first.is_ascii_alphanumeric() && rest.iter().all(|b| b.is_ascii_alphanumeric() || matches!(*b, b'_' | b'-' | b'$'))
        });
        require(valid_name, "name must start with an ASCII letter or digit and contain only ASCII letters, digits, _, - or $")?;
        // A Unicode scalar takes at most four UTF-8 bytes. Bound traversal before counting it.
        require(self.description.len() <= MAX_DESCRIPTION_CHARS * 4, "description exceeds 80 characters")?;
        require(self.description.chars().count() <= MAX_DESCRIPTION_CHARS, "description exceeds 80 characters")?;
        require(!self.description.chars().any(char::is_control), "description contains a control character")?;
        self.families.iter().try_for_each(LineFamily::validate)
    }

    /// The pattern's complete marks over a region in paper millimetres, or a refusal without
    /// partial geometry.
    ///
    /// # Errors
    /// Invalid patterns, unsupported boundaries, uncertain arithmetic or exhausted budgets.
    pub fn marks(&self, region: &Region2) -> Result<Vec<Mark>> {
        self.validate()?;
        let families = self.families.iter().map(LineFamily::kernel).collect::<Result<Vec<_>>>()?;
        let v = |p: scx_num::vector2d::Point2| Vec2::new(p.x, p.y);
        let marks = clip_line_family(&families, region).map_err(|error| Invalid(error.name()))?;
        Ok(marks
            .into_iter()
            .map(|m| match m {
                solidcraft_kernel::hatch::Mark::Line { a, b } => Mark::Line { a: v(a), b: v(b) },
                solidcraft_kernel::hatch::Mark::Dot { at } => Mark::Dot { at: v(at) },
            })
            .collect())
    }

    /// Original continuous 45-degree lines spaced 1 mm apart in the pattern's paper frame.
    pub fn lines_45() -> Self {
        Self { name: "LINES_45".into(), description: "Parallel lines at 45 degrees, 1 mm apart".into(), families: vec![continuous(FRAC_PI_4)] }
    }

    /// Original crossed 45- and 135-degree lines, each family spaced 1 mm apart.
    pub fn cross_hatch() -> Self {
        Self {
            name: "CROSS_HATCH".into(),
            description: "Crossed lines at 45 and 135 degrees, 1 mm apart".into(),
            families: vec![continuous(FRAC_PI_4), continuous(3.0 * FRAC_PI_4)],
        }
    }
}

#[cfg(test)]
#[path = "hatch_tests.rs"]
mod tests;
