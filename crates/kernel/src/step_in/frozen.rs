//! What a design keeps beside the record of a body frozen by Remove History, whose record is all
//! that is left of it: which scx wrote it and what the body measured then.

use super::records::{ImportRecords, SharedRecords};
use crate::measure::MASS_ACCURACY;
use crate::{Body, scx};

/// Written once, when the body is frozen, and kept as it is on every save after. Which scx it was
/// only explains a refusal; the measures are kept for a later check. No record is read or refused
/// by any of it.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FrozenBody {
    /// The scx that wrote the record ([`crate::scx_epoch`]: its record format and the digest of its
    /// kernel source).
    pub scx: String,
    /// The accuracy the volume and area were integrated to, as a share of their size.
    pub accuracy: f64,
    /// mm³; none for a sheet, or where it could not be measured.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub volume: Option<Measured>,
    /// mm²; none where it could not be measured.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub area: Option<Measured>,
    /// mm, in the record's coordinates; none where it could not be measured.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bounds: Option<MeasuredBox>,
}

/// A value and the error scx states for it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Measured {
    pub value: f64,
    pub error: f64,
}

/// The box of the points scx reached on the body, and the most its certified box, which holds the
/// whole body, stands out from it on any side.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MeasuredBox {
    pub min: [f64; 3],
    pub max: [f64; 3],
    pub error: f64,
}

impl FrozenBody {
    /// `body` measured, its record written by this build's scx.
    fn of(body: &Body) -> Self {
        let (volume, area) = sizes(body);
        Self { scx: crate::scx_epoch(), accuracy: MASS_ACCURACY, volume, area, bounds: bounds(body) }
    }

    /// The scx that wrote the record, as a message shows it: short printable text only, as the
    /// file is hostile input.
    pub(super) fn writer(&self) -> Option<&str> {
        Some(self.scx.as_str()).filter(|by| (1..=100).contains(&by.len()) && by.bytes().all(|b| b == b' ' || b.is_ascii_graphic()))
    }
}

/// `records`, those of `body` alone, with what is kept beside a frozen body's record.
#[must_use]
pub fn records_frozen(records: &ImportRecords, body: &Body) -> SharedRecords {
    let mut frozen = records.clone();
    if let [only] = frozen.bodies.as_mut_slice()
        && only.scx.is_some()
    {
        only.frozen = Some(FrozenBody::of(body));
    }
    frozen.invalidate_digest();
    SharedRecords::new(frozen)
}

/// A finite value with a finite error, since JSON holds no other.
fn finite(value: f64, error: f64) -> Option<Measured> {
    (value.is_finite() && error.is_finite()).then_some(Measured { value, error })
}

/// The volume (none for a sheet) and the area of `body`; its area alone where the volume can't be
/// measured. The volume's error includes what operations left out below the resolution.
fn sizes(body: &Body) -> (Option<Measured>, Option<Measured>) {
    let (Ok(brep), Ok(accuracy)) = (body.scx(), scx_mass::RelAccuracy::new(MASS_ACCURACY)) else { return (None, None) };
    let stop = scx::call_stop();
    let mut scratch = scx_brep::op::Scratch::new();
    let mut budget = scx_num::budget::Budget::new(crate::measure::MASS_WORK);
    if let Ok(m) = scx_mass::mass(brep, &scx_mass::MassSpec::new(accuracy), &mut scratch, &mut budget, &stop) {
        let volume = if super::part::closed(brep) { finite(m.volume, m.error.volume + m.removed) } else { None };
        return (volume, finite(m.area, m.error.area));
    }
    let mut budget = scx_num::budget::Budget::new(crate::measure::MASS_WORK);
    let area = scx_mass::area(brep, accuracy, &mut scratch, &mut budget, &stop).ok();
    (None, area.and_then(|a| finite(a.value, a.error)))
}

fn bounds(body: &Body) -> Option<MeasuredBox> {
    let brep = body.scx().ok()?;
    let got = scx::with_cx(|cx| scx_bodyq::tight_body_boxes(brep, cx)).ok()?;
    let at = |p: scx_num::vector3d::Point3| [p.x, p.y, p.z];
    let (min, max) = (at(got.inner.min()), at(got.inner.max()));
    let (least, most) = (at(got.outer.min()), at(got.outer.max()));
    let error = (0..3).map(|k| (min[k] - least[k]).max(most[k] - max[k])).fold(0.0, f64::max);
    let whole = min.iter().chain(&max).chain([&error]).all(|x| x.is_finite()) && (0..3).all(|k| min[k] <= max[k]);
    whole.then_some(MeasuredBox { min, max, error })
}
