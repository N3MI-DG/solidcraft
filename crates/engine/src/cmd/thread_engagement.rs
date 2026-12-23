//! Thread engagement in `inspect.clearance` and `inspect.interference` (#24110): a threaded part
//! of the library seated in a tapped hole of its own thread shares the thread's volume with the
//! hole's wall by design, so the two checks tell such a pair apart from a real collision.
//!
//! A pair is a thread engagement when one body carries an external thread and the other an
//! internal one ([`solidcraft_doc::ThreadInfo`], in the world state, placed with their bodies:
//! `ModelState::threads` for a cosmetic thread, recorded by `parts.insert` for a screw, by
//! `solid.hole` with `thread` for a tapped hole and by `solid.thread`, and
//! `ModelState::modelled_threads` for a thread cut into the body, `modeled: true`), the two are
//! the same thread (series, hand, starts, nominal diameter and pitch: so `M6` and `M6x1` are one)
//! and lie on one axis (`solidcraft_kernel::coaxial_overlap`). The engagement length is how far
//! the two threaded stretches overlap along that axis. A modelled thread counts as a cosmetic one
//! does, on either side of the pair (#27481): its groove and the other thread's ridge share the
//! thread's volume by design too.
//!
//! A screw on the axis of a tapped hole of its size and pitch but of the other hand stays a
//! collision: a right-hand screw does not go into a left-hand thread. Such a pair is listed apart
//! (`thread_hand_mismatches`) so that the hand is given as the reason: a body mirror makes a
//! mirror image of each thread, so the mirrored copy of a right-hand tapped part is tapped
//! left-hand.

use std::collections::HashMap;

use serde_json::Value;
use solidcraft_doc::thread_forms::ThreadHand;
use solidcraft_doc::{ModelState, ThreadInfo};

use crate::Result;
use crate::params::bad;
use crate::schema::clearance::{
    AssumedThreadEngagement, IGNORE_THREAD_ENGAGEMENT_MESSAGE, THREAD_FROM_DRILL_MESSAGE, ThreadEngagement, ThreadHandMismatch,
};

/// How far two thread axes may lie apart and still be one (mm).
const AXIS_DISTANCE_TOL: f64 = 0.01;
/// How far two thread axes may turn from parallel or antiparallel (the sine of the angle between
/// them, about the angle in radians).
const AXIS_ANGLE_TOL: f64 = 1e-4;
/// Nominal diameters and pitches that differ by less than this are the same (mm).
const SIZE_TOL: f64 = 1e-3;
/// Threaded stretches that overlap by no more than this do not engage (mm).
const MIN_ENGAGEMENT_MM: f64 = 1e-6;

/// The `ignore_thread_engagement` parameter: true leaves thread engagements out of the findings.
pub(super) fn ignore_requested(p: &Value, cmd: &str) -> Result<bool> {
    match p.get("ignore_thread_engagement") {
        None | Some(Value::Null) => Ok(false),
        Some(Value::Bool(b)) => Ok(*b),
        Some(_) => Err(bad(cmd, IGNORE_THREAD_ENGAGEMENT_MESSAGE)),
    }
}

/// How far a plain hole may be larger than its thread's tap drill and still be read as its (mm).
const DRILL_SLACK_MM: f64 = 0.1;

/// The `thread_from_drill` parameter: true reads a screw in a plain drilled hole as a guess.
pub(super) fn from_drill_requested(p: &Value, cmd: &str) -> Result<bool> {
    match p.get("thread_from_drill") {
        None | Some(Value::Null) => Ok(false),
        Some(Value::Bool(b)) => Ok(*b),
        Some(_) => Err(bad(cmd, THREAD_FROM_DRILL_MESSAGE)),
    }
}

/// The bore of `body` (a cylindrical face that is a hole) on the axis of `screw` whose diameter is
/// between `lo` and `hi` mm and whose extent overlaps the screw's threaded stretch the most: its
/// diameter and how far the two overlap along the axis. `None` when no such bore overlaps it; an
/// error for a thread whose axis is not finite.
fn bore_on_axis(body: &solidcraft_kernel::Body, screw: &ThreadInfo, lo: f64, hi: f64) -> Result<Option<(f64, f64)>> {
    let mut best: Option<(f64, f64)> = None;
    for face in 0..body.face_count() {
        let Some(c) = solidcraft_kernel::exact_cylinder_face(body, face) else { continue };
        if !c.internal || !(lo..=hi).contains(&(2.0 * c.radius)) {
            continue;
        }
        let length = overlap(screw, &axis_span(c.axis_point, c.axis.vec(), (c.start, c.end)))?;
        if length > MIN_ENGAGEMENT_MM && best.is_none_or(|b| length > b.1) {
            best = Some((2.0 * c.radius, length));
        }
    }
    Ok(best)
}

/// The threads of a world state, cosmetic and modelled, by the body they are on.
pub(super) struct ThreadIndex<'a> {
    by_body: HashMap<&'a str, Vec<&'a ThreadInfo>>,
}

impl<'a> ThreadIndex<'a> {
    pub(super) fn new(st: &'a ModelState) -> Self {
        let mut by_body: HashMap<&str, Vec<&ThreadInfo>> = HashMap::new();
        for t in st.threads.iter().chain(st.modelled_threads.values().flatten()) {
            by_body.entry(t.body.as_str()).or_default().push(t);
        }
        Self { by_body }
    }

    /// The engagement of bodies `a` and `b`, when one is a threaded part in a tapped hole of the
    /// other; its `a` is the body with the external thread. The longest, when there are several.
    pub(super) fn engagement(&self, a: &str, b: &str) -> Result<Option<ThreadEngagement>> {
        let mut best: Option<ThreadEngagement> = None;
        for (outer, inner, screw, hole) in self.facing(a, b) {
            let length = engaged_length(screw, hole)?;
            if length > MIN_ENGAGEMENT_MM && best.as_ref().is_none_or(|e| length > e.engagement_length_mm) {
                best = Some(ThreadEngagement {
                    a: outer.to_string(),
                    b: inner.to_string(),
                    designation: screw.designation.clone(),
                    engagement_length_mm: length,
                });
            }
        }
        Ok(best)
    }

    /// When bodies `a` and `b` are no thread engagement but one is a screw on the axis of a tapped
    /// hole of the other whose thread is the screw's in all but the hand: the pair, its `a` the
    /// screw. The longest overlap along the axis, when there are several.
    pub(super) fn hand_mismatch(&self, a: &str, b: &str) -> Result<Option<ThreadHandMismatch>> {
        if self.engagement(a, b)?.is_some() {
            return Ok(None);
        }
        let mut best: Option<ThreadHandMismatch> = None;
        for (outer, inner, screw, hole) in self.facing(a, b) {
            if screw.hand == hole.hand || !same_size(screw, hole) {
                continue;
            }
            let length = axial_overlap(screw, hole)?;
            if length > MIN_ENGAGEMENT_MM && best.as_ref().is_none_or(|m| length > m.overlap_length_mm) {
                best = Some(ThreadHandMismatch {
                    a: outer.to_string(),
                    b: inner.to_string(),
                    designation: screw.designation.clone(),
                    screw_hand: hand_name(screw.hand).to_string(),
                    hole_hand: hand_name(hole.hand).to_string(),
                    overlap_length_mm: length,
                });
            }
        }
        Ok(best)
    }

    /// The pairs of `pairs` (two bodies by name) that are a screw in a tapped hole of the other
    /// hand ([`Self::hand_mismatch`]).
    pub(super) fn hand_mismatches<'p>(&self, pairs: impl IntoIterator<Item = (&'p str, &'p str)>) -> Result<Vec<ThreadHandMismatch>> {
        if self.by_body.is_empty() {
            return Ok(Vec::new());
        }
        pairs.into_iter().filter_map(|(a, b)| self.hand_mismatch(a, b).transpose()).collect()
    }

    /// Each external thread on one of `a` and `b` with each internal thread on the other: the
    /// screw's body, the tapped body, the screw's thread and the hole's.
    fn facing<'s>(&'s self, a: &'s str, b: &'s str) -> impl Iterator<Item = (&'s str, &'s str, &'a ThreadInfo, &'a ThreadInfo)> + 's {
        [(a, b), (b, a)].into_iter().flat_map(move |(outer, inner)| {
            let screws = self.by_body.get(outer).map_or(&[][..], Vec::as_slice);
            let holes = self.by_body.get(inner).map_or(&[][..], Vec::as_slice);
            screws
                .iter()
                .copied()
                .filter(|t| !t.internal)
                .flat_map(move |screw| holes.iter().copied().filter(|t| t.internal).map(move |hole| (outer, inner, screw, hole)))
        })
    }

    /// `items` (pairs of two bodies and the volume they share, read by `names`) without the pairs
    /// that are a threaded part of the library in a plain hole of the other body, a guess: no thread
    /// is declared on the screw's axis in the other body, a bore on it is between the thread's minor
    /// diameter and its tap drill ([`DRILL_SLACK_MM`] over), as the thread service gives them, and
    /// the volume shared is no more than the thread's ring holds over the length the bore and the
    /// threaded stretch overlap. A hole under the minor diameter, or more volume than that, stays.
    /// Each pair left out is added to `found`.
    pub(super) fn assume_from_drill<T>(
        &self,
        st: &ModelState,
        items: Vec<T>,
        names: impl Fn(&T) -> (&str, &str, f64),
        found: &mut Vec<AssumedThreadEngagement>,
    ) -> Result<Vec<T>> {
        let guess = |outer: &str, inner: &str, volume: f64| -> Result<Option<AssumedThreadEngagement>> {
            let (Some(body), Some(threads)) = (st.body(inner), self.by_body.get(outer)) else { return Ok(None) };
            // A thread declared on the screw's own axis in the other body is no guess: its
            // engagement is `thread_engagements`' to say. One elsewhere on the body does not matter.
            let taps: Vec<&ThreadInfo> = self.by_body.get(inner).into_iter().flatten().copied().filter(|t| t.internal).collect();
            for screw in threads.iter().filter(|t| !t.internal) {
                let mut declared = false;
                for tap in &taps {
                    declared |= axial_overlap(screw, tap)? > MIN_ENGAGEMENT_MM;
                }
                if declared {
                    continue;
                }
                let Some((minor, drill)) =
                    solidcraft_doc::thread_forms::read_thread(&screw.designation).ok().and_then(|thread| thread.drill_range(None).ok())
                else {
                    continue;
                };
                let Some((hole, length)) = bore_on_axis(&body.body, screw, minor - SIZE_TOL, drill + DRILL_SLACK_MM)? else { continue };
                // The most the thread's ring can share with the bore's wall over the length they
                // overlap; more is something else colliding (a sunk head, a bore too short).
                let ring = std::f64::consts::FRAC_PI_4 * (screw.major_diameter * screw.major_diameter - hole * hole).max(0.0) * length;
                if volume <= ring * 1.01 + 0.01 {
                    return Ok(Some(AssumedThreadEngagement {
                        a: outer.to_string(),
                        b: inner.to_string(),
                        assumed_thread: screw.designation.clone(),
                        hole_diameter_mm: hole,
                        engagement_length_mm: length,
                        volume_mm3: volume,
                        assumption: format!(
                            "assumed, not declared: {inner} has no thread on this axis, only a plain hole of {hole:.3} mm, within the {minor:.3} to {drill:.3} mm drill range of {} (up to {DRILL_SLACK_MM} mm over)",
                            screw.designation
                        ),
                    }));
                }
            }
            Ok(None)
        };
        if self.by_body.is_empty() {
            return Ok(items);
        }
        let mut kept = Vec::with_capacity(items.len());
        for item in items {
            let (a, b, volume) = names(&item);
            let read = match guess(a, b, volume)? {
                Some(g) => Some(g),
                None => guess(b, a, volume)?,
            };
            match read {
                Some(g) => found.push(g),
                None => kept.push(item),
            }
        }
        Ok(kept)
    }

    /// `items` (pairs of bodies, named by `names`) without the thread engagements when `ignore`;
    /// each engagement found is added to `found` either way.
    pub(super) fn sift<T>(
        &self,
        items: Vec<T>,
        names: impl Fn(&T) -> (&str, &str),
        ignore: bool,
        found: &mut Vec<ThreadEngagement>,
    ) -> Result<Vec<T>> {
        if self.by_body.is_empty() {
            return Ok(items);
        }
        let mut kept = Vec::with_capacity(items.len());
        for item in items {
            let (a, b) = names(&item);
            match self.engagement(a, b)? {
                Some(e) => {
                    found.push(e);
                    if !ignore {
                        kept.push(item);
                    }
                }
                None => kept.push(item),
            }
        }
        Ok(kept)
    }
}

/// How far an external thread `screw` and an internal thread `hole` overlap along their axis:
/// 0 when they are not the same thread, or not on one axis; an error for a thread whose axis
/// is not finite.
fn engaged_length(screw: &ThreadInfo, hole: &ThreadInfo) -> Result<f64> {
    if screw.hand != hole.hand || !same_size(screw, hole) {
        return Ok(0.0);
    }
    axial_overlap(screw, hole)
}

/// Whether two threads are one size: series, starts, nominal diameter and pitch (not the hand).
fn same_size(screw: &ThreadInfo, hole: &ThreadInfo) -> bool {
    screw.series == hole.series
        && screw.starts == hole.starts
        && (screw.major_diameter - hole.major_diameter).abs() <= SIZE_TOL
        && (screw.pitch - hole.pitch).abs() <= SIZE_TOL
}

/// How far two threaded stretches overlap along their common axis: 0 when they are not on one
/// axis; an error for a thread whose axis is not finite.
fn axial_overlap(screw: &ThreadInfo, hole: &ThreadInfo) -> Result<f64> {
    overlap(screw, &axis_span(hole.axis_point, hole.axis.vec(), (hole.start, hole.end)))
}

/// How far `screw`'s threaded stretch overlaps `other` along their common axis: 0 when they are
/// not on one axis.
fn overlap(screw: &ThreadInfo, other: &solidcraft_kernel::AxisSpan) -> Result<f64> {
    let mine = axis_span(screw.axis_point, screw.axis.vec(), (screw.start, screw.end));
    solidcraft_kernel::coaxial_overlap(&mine, other, AXIS_DISTANCE_TOL, AXIS_ANGLE_TOL)
        .map_err(|e| crate::EngineError::Other(format!("thread engagement of `{}`: {e}", screw.designation)))
}

/// The stretch `span` of the axis through `p` along `d`.
fn axis_span(p: solidcraft_values::Vec3, d: solidcraft_values::Vec3, span: (f64, f64)) -> solidcraft_kernel::AxisSpan {
    solidcraft_kernel::AxisSpan { origin: scx_num::vector3d::Point3::new(p.x, p.y, p.z), dir: scx_num::vector3d::Vec3::new(d.x, d.y, d.z), span }
}

/// A thread's hand as the replies write it.
fn hand_name(hand: ThreadHand) -> &'static str {
    match hand {
        ThreadHand::Right => "right",
        ThreadHand::Left => "left",
        ThreadHand::Both => "both",
    }
}
