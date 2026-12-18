//! Is a body one valid solid? The kernel regression rig (`tests/kernel-cases`) asks this of every
//! result: scx's full check of the body (`scx_check::check` at `Scope::Full`).

use crate::Body;

/// What the validity check found for one body. `Err` holds why it failed.
#[derive(Clone, Debug)]
pub struct Validity {
    /// scx's check: structure, then geometry against topology within the body's accuracies.
    pub check: Result<(), String>,
}

impl Validity {
    pub fn ok(&self) -> bool {
        self.check.is_ok()
    }
}

/// Runs every validity check this build has on `body`, strictly: any finding fails, undecided
/// ones too. For the regression rig only; code that keeps or refuses a body uses
/// [`crate::failing_check`] / [`crate::check_kept`], where undecided findings and a lone
/// non-manifold vertex pass with a warning (the swap's ruling).
pub fn validity(body: &Body) -> Validity {
    let check = body.scx().map_err(|e| e.to_string()).and_then(|b| match crate::scx::with_cx(|cx| scx_check::check(b, cx, scx_check::Scope::Full)) {
        Ok(found) if found.is_clean() => Ok(()),
        Ok(found) => {
            Err(format!("check: {} defect(s) {:?}, {} undecided {:?}", found.list.len(), found.list, found.undecided.len(), found.undecided))
        }
        Err(e) => Err(format!("check: {}", e.name())),
    });
    Validity { check }
}
