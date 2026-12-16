//! scx's refusal of a blend, sorted once for both the kernel's errors ([`super::imp`]) and the
//! held kernel's ([`super::held`]), so the two cannot drift apart.
//!
//! Decision 38 (`docs/scx-behaviour-decisions.md`): a refusal of the input's geometry is shown
//! as a refusal with scx's own reason (a blend too large for its faces, a knife edge, faces that
//! fold, a rail that grazes an edge); "unported" is kept for what scx does not build yet.

use scx_blend::{GeomError, InsertError, PlanError, TraceError};
use scx_num::error::ErrorKind;

/// What became of a blend scx refused.
#[derive(Debug, Clone, PartialEq)]
pub(super) enum Refusal {
    /// Too large for the faces around it: the words, and the largest size scx names that
    /// builds (mm), where it names one (for a chamfer by two sides, none: its fit is a scale).
    TooLarge { why: String, largest: Option<f64> },
    /// Too small to change the part.
    TooSmall(String),
    /// The input's geometry refuses the blend, in scx's own words.
    Refused(String),
    /// What scx does not build yet.
    Unported(String),
    /// Stopped.
    Cancelled,
    /// scx's budget ran out.
    Exhausted(String),
    /// Any other failure (a defect in scx).
    Failed(String),
}

/// The word for a blend's size: a chamfer's distance, a chord round's width, a round's radius.
pub(super) fn size_word(what: &str) -> &'static str {
    if what.contains("chamfer") {
        "distance"
    } else if what.contains("chord") {
        "chord width"
    } else {
        "radius"
    }
}

/// The trace's cause, where the plan refused a chain or an edge for one.
fn trace_cause(e: &InsertError) -> Option<&TraceError> {
    match e {
        InsertError::Plan(PlanError::Trace { cause, .. } | PlanError::Read { cause, .. }) => Some(cause),
        InsertError::EndFaces { cause, .. } => trace_cause(cause),
        _ => None,
    }
}

/// Whether a trace cause scx files as not built ([`ErrorKind::Unsupported`]) is the input's
/// geometry all the same: a round that fades where the faces touch, a face with no normal at
/// the edge, faces that meet tangentially at an end, a closed rail across a face's own seam,
/// stations' planes that fold, setbacks not shown to stay in their wedge, and a rail that
/// leaves its face where no boundary edge is crossed cleanly or that grazes one. scx files the
/// other geometric causes (a knife edge, osculating faces, a wedge that turns over, ...) as
/// [`ErrorKind::Refused`] itself since PF3727. The rest (a roll-on piece, a crease on a closed
/// chain, a procedural face, a station or rail span not certified, a march that stalls, ...)
/// stay unported.
fn geometric(cause: &TraceError) -> bool {
    matches!(
        cause,
        TraceError::RoundFades { .. }
            | TraceError::NoFoot { .. }
            | TraceError::TangentEnd { .. }
            | TraceError::AtSeam { .. }
            | TraceError::Folds { .. }
            | TraceError::LeavesWedge { .. }
            | TraceError::NoCrossing { .. }
            | TraceError::Grazing { .. }
    )
}

/// scx's refusal `e` of a blend (`what`: "fillet", "chamfer", "chord fillet", …), recorded as
/// this thread's failed call. `scale`: a chamfer by two sides, whose largest fit is a scale of its
/// distances rather than one size.
pub(super) fn sort(what: &str, scale: bool, e: &InsertError) -> Refusal {
    crate::failure::record_blend(e);
    let word = size_word(what);
    let fit = |fits: f64| (!scale).then_some(fits);
    let too_large = |why: String, largest: Option<f64>| Refusal::TooLarge { why, largest };
    match e {
        InsertError::TooLarge { fits, .. } => {
            let note = if scale {
                format!("the largest that fits is {} mm on the larger side", crate::blend::trimmed_mm(*fits))
            } else {
                crate::blend::largest_fit_note(word, *fits)
            };
            too_large(format!("the {what} is larger than the faces beside its edges allow; {note}"), Some(*fits))
        }
        InsertError::BandsCross { .. } => too_large(
            format!("the {what} is larger than the faces beside its edges allow: the blends of two edges overlap on a face they share ({e})"),
            None,
        ),
        InsertError::BreaksThrough(b) => {
            let largest = b.fit().map(scx_num::units::Length::mm);
            let note = largest.map(|f| format!("; {}", crate::blend::largest_fit_note(word, f))).unwrap_or_default();
            let at = b.at();
            let at = format!("({:.3}, {:.3}, {:.3})", at.x, at.y, at.z);
            too_large(
                format!(
                    "the {what} is larger than the faces beside its edges allow: it would cut through into the hollow at {at} and open the part ({e}){note}"
                ),
                largest,
            )
        }
        InsertError::TooSmall { .. } => Refusal::TooSmall(format!("the {what} is too small to change the part ({e})")),
        // A blend wider than a face curving tighter than it, or than a face as wide as it, or
        // past the part beside its run-on, or whose rolling ball folds over itself: too large,
        // scx naming the size that fits.
        InsertError::Plan(
            PlanError::Trace {
                cause:
                    TraceError::TooTight { fits, .. }
                    | TraceError::OffsetCollapses { fits, .. }
                    | TraceError::RollsPastEnd { fits: Some(fits), .. }
                    | TraceError::BallFolds { fits: Some(fits), .. },
                ..
            }
            | PlanError::IntoThePart { fits, .. },
        ) if *fits > 0.0 => {
            let note = if scale { String::new() } else { format!("; {}", crate::blend::largest_fit_note(word, *fits)) };
            too_large(format!("the {what} is larger than the faces beside its edges allow ({e}){note}"), fit(*fits))
        }
        // The same refusals where scx names no size that builds (PF3343: a fit is named only
        // where the blend builds at it): still too large, with no size offered.
        InsertError::Plan(PlanError::Trace {
            cause: TraceError::TooTight { .. } | TraceError::OffsetCollapses { .. } | TraceError::RollsPastEnd { .. },
            ..
        }) => too_large(format!("the {what} is larger than the faces beside its edges allow ({e})"), None),
        // A varying round whose balls fold over one another: its radius is too large there.
        InsertError::Plan(PlanError::Trace { cause: TraceError::Blend { cause: scx_surface::blend::BlendError::BallsFold { .. } }, .. }) => {
            too_large(format!("the {what} is larger than the faces beside its edges allow ({e})"), None)
        }
        // A blend that runs on past the face it ends on, or past that face's side edge, is
        // too large, and scx names the size below which it ends there.
        InsertError::Geom { cause: GeomError::PassesOverEndFace { fits, .. }, .. } if *fits > 0.0 => too_large(
            format!(
                "the {what} is larger than the faces beside its edges allow: the round passes over the face it ends on ({e}); {}",
                crate::blend::largest_fit_note(word, *fits)
            ),
            Some(*fits),
        ),
        InsertError::Geom { cause: GeomError::PastSideEdge { fits, .. } | GeomError::OverflowsSideEdge { fits, .. }, .. } if *fits > 0.0 => {
            too_large(
                format!(
                    "the {what} is larger than the faces beside its edges allow: it runs past the side edge of the face it ends on ({e}); \
                 only a {word} below {} mm can end there",
                    crate::blend::trimmed_mm(*fits)
                ),
                None,
            )
        }
        // A lone round bigger than a face beside its edge that keeps the face's far edge (scx's
        // default, PF3892) and whose region or Boolean does not finish: the input's geometry
        // refuses keeping that edge, so a refusal in scx's words, whatever kind scx files the
        // cause as; a stop or a spent budget stays what it is.
        InsertError::KeptEdge { .. } => match e.kind() {
            ErrorKind::Cancelled => Refusal::Cancelled,
            ErrorKind::Exhausted => Refusal::Exhausted(failed_words(what, e, e.name())),
            ErrorKind::Refused | ErrorKind::Unsupported | ErrorKind::Defect => Refusal::Refused(refused_words(what, e, e.name())),
        },
        _ => {
            let cause = trace_cause(e);
            // The trace's own cause names the refusal (the plan's name is only "plan_trace").
            let name = cause.map_or(e.name(), TraceError::name);
            // An open rim, as the pin explains it: what to pick instead, then scx's words.
            if let Some(why @ TraceError::NotTwoFaces { .. }) = cause {
                return Refusal::Refused(format!("{OPEN_RIM} ({why}, {name})"));
            }
            match e.kind() {
                ErrorKind::Refused => Refusal::Refused(refused_words(what, e, name)),
                ErrorKind::Unsupported if cause.is_some_and(geometric) => Refusal::Refused(refused_words(what, e, name)),
                ErrorKind::Unsupported => Refusal::Unported(failed_words(what, e, name)),
                ErrorKind::Cancelled => Refusal::Cancelled,
                ErrorKind::Exhausted => Refusal::Exhausted(failed_words(what, e, name)),
                ErrorKind::Defect => Refusal::Failed(failed_words(what, e, name)),
            }
        }
    }
}

/// The pin's words for a blend on an edge of one face only (a sheet's open rim).
const OPEN_RIM: &str = "This open rim belongs to only one face. Pick an edge shared by two faces, or thicken the surface first.";

/// A refusal of the geometry: what cannot be built, scx's reason, and scx's name for it.
fn refused_words(what: &str, e: &InsertError, name: &str) -> String {
    let reason = match e {
        // The cause itself, without the plan's "a chain of ask 0: ".
        InsertError::Plan(PlanError::Trace { cause, .. }) => cause.to_string(),
        e => e.to_string(),
    };
    format!("the {what} cannot be built on the faces beside its edge: {reason} ({name})")
}

/// What scx does not build, or failed at: its name and the plan row that builds it.
fn failed_words(what: &str, e: &InsertError, name: &str) -> String {
    let row = e.row().map(|r| format!(", row {r}")).unwrap_or_default();
    format!("scx refuses the {what} ({name}{row}): {e}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use scx_num::vector3d::Point3;

    /// An edge id of a real body, for refusals built by hand.
    fn an_edge() -> scx_brep::EdgeId {
        let cube = crate::box_solid(solidcraft_values::Vec3::new(0.0, 0.0, 0.0), solidcraft_values::Vec3::new(1.0, 1.0, 1.0)).unwrap();
        cube.scx().unwrap().edges().next().unwrap().id()
    }

    fn traced(cause: TraceError) -> InsertError {
        InsertError::Plan(PlanError::Trace { ask: 0, cause })
    }

    /// Every geometric trace cause is a refusal naming scx's reason and the cause's own name,
    /// never "unported" or "not supported"; what scx truly does not build stays unported.
    #[test]
    fn geometric_trace_causes_are_refusals_in_scxs_words() {
        let edge = an_edge();
        let face = crate::box_solid(solidcraft_values::Vec3::new(0.0, 0.0, 0.0), solidcraft_values::Vec3::new(1.0, 1.0, 1.0))
            .unwrap()
            .scx()
            .unwrap()
            .faces()
            .next()
            .unwrap()
            .id();
        let at = Point3::new(1.0, 2.0, 3.0);
        for cause in [
            TraceError::KnifeEdge { edge },
            TraceError::Osculating { edge },
            TraceError::RoundFades { edge, at },
            TraceError::NoFoot { edge, face },
            TraceError::TangentEnd { edge, t: 0.5 },
            TraceError::AtSeam { edge, face },
            TraceError::Folds { edge, t: 0.5 },
            TraceError::LeavesWedge { edge, t: [0.0, 1.0], turns: true },
            TraceError::LeavesWedge { edge, t: [0.0, 1.0], turns: false },
            TraceError::NoCrossing { edge, face },
            TraceError::Grazing { edge, boundary: edge },
            TraceError::NotTwoFaces { edge },
            TraceError::StartsOutside { edge, face },
            TraceError::ContinuesTangentially { edge, boundary: edge, next: edge },
        ] {
            for e in [traced(cause), InsertError::Plan(PlanError::Read { edge, cause })] {
                let Refusal::Refused(words) = sort("fillet", false, &e) else { panic!("{cause:?}: {:?}", sort("fillet", false, &e)) };
                assert!(words.contains(&cause.to_string()), "{words}");
                assert!(words.contains(cause.name()), "{words}");
                assert!(!words.contains("unported") && !words.contains("not supported") && !words.contains("ask 0"), "{words}");
            }
        }
        for cause in [TraceError::RollOn { edge, boundary: edge, face }, TraceError::Procedural { face }] {
            assert!(matches!(sort("fillet", false, &traced(cause)), Refusal::Unported(_)), "{cause:?}");
        }
    }

    /// A lone round that keeps a face's far edge and does not finish (PF3892) is a refusal of
    /// the geometry in scx's words and name, even where scx files its cause as a defect; a stop
    /// stays a stop.
    #[test]
    fn a_kept_edge_that_does_not_finish_is_a_refusal() {
        let e = InsertError::KeptEdge { chain: 0, cause: scx_blend::CreaseError::NoRound };
        let Refusal::Refused(words) = sort("fillet", false, &e) else { panic!("{:?}", sort("fillet", false, &e)) };
        assert!(words.contains("blend_kept_edge") && words.contains("PF3892"), "{words}");
        assert!(!words.contains("unported") && !words.contains("scx refuses"), "{words}");
        let stopped = InsertError::KeptEdge { chain: 0, cause: scx_blend::CreaseError::Stopped };
        assert_eq!(sort("fillet", false, &stopped), Refusal::Cancelled);
    }

    /// A ball that folds over itself, scx naming the radius that fits, is too large and names
    /// it; a chamfer by two sides names no single size.
    #[test]
    fn a_ball_that_folds_is_too_large_naming_the_fit() {
        let e = traced(TraceError::BallFolds { edge: an_edge(), radius: 3.0, fits: Some(1.5) });
        let Refusal::TooLarge { why, largest } = sort("fillet", false, &e) else { panic!() };
        assert_eq!(largest, Some(1.5));
        assert_eq!(crate::named_fit(&why), Some(1.5), "{why}");
        let Refusal::TooLarge { largest, .. } = sort("chamfer", true, &e) else { panic!() };
        assert_eq!(largest, None);
        let none = traced(TraceError::BallFolds { edge: an_edge(), radius: 3.0, fits: None });
        assert!(matches!(sort("fillet", false, &none), Refusal::Refused(_)));
    }
}
