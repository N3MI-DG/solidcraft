//! scx boolean errors as the kernel's. The booleans themselves run through the held kernel
//! (`crate::route::boolean`).

use scx_boolean::{BooleanError, BooleanRefusal};

use crate::KernelError;
use crate::scx::gaps::{Gap, unported};

/// An scx boolean error as the kernel's: what scx does not answer yet tagged as a gap.
pub(crate) fn boolean_error(stage: &str, e: &BooleanError) -> KernelError {
    match e {
        // PF6219: a sphere's pole between two faces of the other operand, nearer one than the
        // resolution, in plain words (the held Boolean also locates it at the pole).
        BooleanError::Unsupported(scx_boolean::BooleanUnsupported::PoleBetweenFaces { .. }) => {
            KernelError::Invalid(format!("{stage}: {}", crate::POLE_BETWEEN_FACES))
        }
        BooleanError::Unsupported(_) => unported(Gap::ScxRefuses, format!("{stage}: {e}")).into(),
        // Brett's 12-10 sub-resolution ruling, clause (f) (PF2789): touches closer than the
        // resolution merge only where one place holds them; a chain carried farther is refused.
        BooleanError::Refused(BooleanRefusal::SpreadPastCoincidence { .. }) => KernelError::Invalid(format!(
            "{stage}: the bodies touch at points that are within the resolution of each other only one after another, \
             too far apart in all to be one point; move one body so they clearly overlap or clearly stay apart ({e})"
        )),
        BooleanError::Refused(BooleanRefusal::CollapsedPastResolution { .. }) => KernelError::Invalid(format!(
            "{stage}: faces of the two bodies lie within the resolution of each other one after another, \
             and merging them would move an edge farther than the resolution; move one body so they clearly overlap or clearly stay apart ({e})"
        )),
        BooleanError::Refused(_) => KernelError::Invalid(format!("{stage}: {e}")),
        _ => KernelError::Failed(format!("scx {stage}: {e}")),
    }
}
