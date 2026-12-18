//! A failed kernel call's stable code, kept with the error it became: a feature's result, a
//! command's error, a report. The code ([`ErrorCode`]) names the call, the kernel's numbered kind
//! of failure and the kernel routine, nothing from the model, so two reports of one failure
//! carry equal codes whatever the design, its numbers or its names (RFC 0016).
//!
//! The kernel leaves the code of the last call that failed on each thread
//! ([`crate::route::runtime::take_failure_code`]). The application takes it for work that failed in the kernel
//! ([`clear`] before the work, [`last`] after it failed); [`code_in`] gives it only for an error
//! whose text carries that call's error word for word. A failure on another thread (a pool thread
//! of a feature that works on its bodies side by side) leaves its code there: the work's failure
//! then has none. At the blend and offset adapters, translated errors retain their association
//! with the original failure even when their user-facing wording changes.

use serde::{Deserialize, Serialize};
use std::cell::RefCell;

pub mod location;

thread_local! {
    static TRANSLATED: RefCell<Option<(crate::KernelError, ErrorCode)>> = const { RefCell::new(None) };
    /// The words of the error the last failed call became, with that call's code: what
    /// [`code_in`] reads an error's text against, so only an error carrying them takes the code.
    static WORDS: RefCell<Option<(String, ErrorCode)>> = const { RefCell::new(None) };
}

/// A failed kernel call's code as data to keep and send: the call (`"blend"`), the kernel's
/// stable number for the kind of failure (`kind`, 0 for a failure the operations decided
/// themselves), the kernel routine that failed (`operation`, a module path; for kind 0, the name
/// of the operations' error) and the kernel's class of the error (`class`: `refusal`, `defect`,
/// `port_failure` or `unclassed`), copied from the kernel's code, never derived here.
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct ErrorCode {
    pub call: String,
    pub kind: u16,
    pub operation: String,
    /// A code saved before the class was kept (#22148) has none: it reads as `unclassed`, the
    /// class that claims nothing, so a report or result saved then still opens.
    #[serde(default = "unclassed")]
    pub class: String,
    /// The kernel's own row for the case that failed (scx's plan row), where it names one: kept
    /// here and in the log, never in the error's words. Left out when there is none, so a code
    /// saved without it reads the same.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub row: Option<String>,
}

/// The class of a code saved without one: `unclassed`.
pub(crate) fn unclassed() -> String {
    "unclassed".to_owned()
}

impl From<solidcraft_kernel_api::runtime::FailureCode> for ErrorCode {
    fn from(c: solidcraft_kernel_api::runtime::FailureCode) -> Self {
        ErrorCode {
            call: c.call.to_owned(),
            kind: c.kind,
            operation: c.operation.to_owned(),
            class: c.class.name().to_owned(),
            row: c.row.map(str::to_owned),
        }
    }
}

/// `call · kind · operation`, as a failure signature writes it.
impl std::fmt::Display for ErrorCode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} · {} · {}", self.call, self.kind, self.operation)
    }
}

/// scx's kind of failure as a code's kind: its `ErrorKind` numbered in declared order from 1
/// (refused 1, unsupported 2, exhausted 3, cancelled 4, defect 5), so a code from scx is never
/// [`FailureCode::OPS`](solidcraft_kernel_api::runtime::FailureCode::OPS).
pub(crate) const fn scx_kind(kind: scx_num::error::ErrorKind) -> u16 {
    use scx_num::error::ErrorKind;
    match kind {
        ErrorKind::Refused => 1,
        ErrorKind::Unsupported => 2,
        ErrorKind::Exhausted => 3,
        ErrorKind::Cancelled => 4,
        ErrorKind::Defect => 5,
    }
}

/// scx's kind of failure as the error class a code carries.
pub(crate) const fn scx_class(kind: scx_num::error::ErrorKind) -> solidcraft_kernel_api::runtime::ErrorClass {
    use scx_num::error::ErrorKind;
    use solidcraft_kernel_api::runtime::ErrorClass;
    match kind {
        ErrorKind::Refused => ErrorClass::Refusal,
        ErrorKind::Unsupported => ErrorClass::PortFailure,
        ErrorKind::Defect => ErrorClass::Defect,
        ErrorKind::Exhausted | ErrorKind::Cancelled => ErrorClass::Unclassed,
    }
}

/// Records scx's refusal of a blend as this thread's last failed call (`blend`, its kind, scx's
/// name for the error).
pub(crate) fn record_blend(e: &scx_blend::InsertError) {
    let kind = e.kind();
    crate::route::runtime::record_failure(solidcraft_kernel_api::runtime::FailureCode {
        call: "blend",
        kind: scx_kind(kind),
        operation: e.name(),
        class: scx_class(kind),
        row: e.row(),
    });
}

/// A fillet or chamfer whose corner the kernel could not compute: scx's blend refusing a corner
/// no builder takes (`blend_corner`) or one whose closed form does not close
/// (`blend_corner_solve`), told by the failed call's code, never its words.
#[must_use]
pub fn corner_edges_not_computed(code: &ErrorCode) -> bool {
    code.call == "blend" && matches!(code.operation.as_str(), "blend_corner" | "blend_corner_solve")
}

/// Forgets the last failed call on this thread: before the work whose failure [`code_in`] is
/// asked about.
pub fn clear() {
    let _ = crate::route::runtime::take_failure_code();
    let _ = TRANSLATED.try_with(|entry| entry.replace(None));
    let _ = WORDS.try_with(|w| w.replace(None));
}

/// The code of the last kernel call that failed on this thread since [`clear`]: for work that
/// failed in the kernel, the call it failed with.
#[must_use]
pub fn last() -> Option<ErrorCode> {
    let code = crate::route::runtime::take_failure_code()?;
    // Read, not taken: put back for the next reader.
    crate::route::runtime::record_failure(code);
    Some(ErrorCode::from(code))
}

/// The code of the last kernel call that failed on this thread, for `error` (an error's text, as
/// the application words it): only where `error` carries, word for word, the words that call's
/// failure became ([`said`], [`remember`]), so the failure `error` was made from. An error the
/// work met after it recovered from that call (unrelated input, say) takes no code (sc-911 G1
/// [116]).
#[must_use]
pub fn code_in(error: &str) -> Option<ErrorCode> {
    WORDS
        .try_with(|w| w.borrow().as_ref().filter(|(words, _)| !words.is_empty() && error.contains(words.as_str())).map(|(_, code)| code.clone()))
        .ok()
        .flatten()
}

/// Keeps `words`, the words the last failed call's failure became, with that call's code
/// ([`last`]): an error carrying them is that failure ([`code_in`]). Nothing is kept when no
/// call has failed since [`clear`].
pub(crate) fn said(words: &str) {
    if let Some(code) = last() {
        let _ = WORDS.try_with(|w| w.replace(Some((words.to_owned(), code))));
    }
}

/// The code associated with this error, including an adapter's translated refusal.
#[must_use]
pub fn code_for(error: &crate::KernelError) -> Option<ErrorCode> {
    TRANSLATED
        .try_with(|entry| entry.borrow().as_ref().filter(|(mapped, _)| mapped == error).map(|(_, code)| code.clone()))
        .ok()
        .flatten()
        .or_else(|| code_in(&error.to_string()))
}

/// Associate a translated error with a code captured before changing its wording.
pub(crate) fn remember(error: crate::KernelError, code: Option<ErrorCode>) -> crate::KernelError {
    if let Some(code) = &code {
        let _ = WORDS.try_with(|w| w.replace(Some((error.to_string(), code.clone()))));
    }
    let _ = TRANSLATED.try_with(|entry| entry.replace(code.map(|code| (error.clone(), code))));
    error
}

/// `error` kept with `code` ([`code_for`] gives it for `error`), a code read before the error was
/// reworded and before other kernel calls failed after it: the code of the failure `error` tells
/// of, in the application's words. With no code, no error keeps one by association (its text may
/// still carry the last failed call's, [`code_in`]).
#[must_use]
pub fn with_code(error: crate::KernelError, code: Option<ErrorCode>) -> crate::KernelError {
    remember(error, code)
}

/// `error` with `words` said after its own: [`crate::KernelError::failed_and`] for a refusal of the
/// input or the size as well, and for a fold, which says them after its operation. It keeps its
/// kind and its code ([`code_for`]).
pub fn and_said(error: crate::KernelError, words: &str) -> crate::KernelError {
    use crate::KernelError as E;
    let code = code_for(&error);
    if matches!(error, E::Located(_)) {
        let said = error.map_peeled(|e| and_said(e, words));
        return remember(said, code);
    }
    let error = match error {
        E::Invalid(m) => E::Invalid(m + words),
        E::TooLarge(m) => E::TooLarge(m + words),
        E::WallFolds { op, largest, at } => E::WallFolds { op: op + words, largest, at },
        e => e.failed_and(words),
    };
    remember(error, code)
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_kernel_api::runtime::{ErrorClass, FailureCode};

    /// #22148: the code keeps the kernel's class by its name, for every class, without deriving
    /// it from the kind (a refusal of kind 6 stays a refusal).
    #[test]
    fn the_code_keeps_the_kernels_class_by_name() {
        for (class, name) in [
            (ErrorClass::Refusal, "refusal"),
            (ErrorClass::Defect, "defect"),
            (ErrorClass::PortFailure, "port_failure"),
            (ErrorClass::Unclassed, "unclassed"),
        ] {
            let code = ErrorCode::from(FailureCode { call: "blend", kind: 6, operation: "blend::op", class, row: None });
            assert_eq!(code, ErrorCode { call: "blend".into(), kind: 6, operation: "blend::op".into(), class: name.into(), row: None });
            assert_eq!(serde_json::to_value(&code).unwrap()["class"], name);
        }
    }

    #[test]
    fn translated_blend_code_survives_continuation_and_restored_error() {
        use crate::KernelError;
        use solidcraft_values::Vec3;

        clear();
        let code = ErrorCode::from(FailureCode { call: "blend", kind: 6, operation: "blend::original", class: ErrorClass::Refusal, row: None });
        let original = remember(KernelError::Failed("original refusal".into()), Some(code.clone()));
        let saved = code_for(&original);
        let fallback_code =
            ErrorCode::from(FailureCode { call: "blend", kind: 7, operation: "blend::fallback", class: ErrorClass::Refusal, row: None });
        let fallback = remember(KernelError::Failed("fallback refusal".into()), Some(fallback_code.clone()));
        assert_eq!(code_for(&fallback), Some(fallback_code));
        let restored = remember(original, saved);
        assert_eq!(code_for(&restored), Some(code.clone()));
        assert!(code_for(&fallback).is_none());
        let continued = crate::blend::with_continuation(restored, Some(Vec3::new(1.0, 2.0, 3.0)));
        assert_eq!(code_for(&continued), Some(code));
        assert!(continued.to_string().contains("continues tangentially"));
        clear();
        assert!(code_for(&continued).is_none());
    }

    /// #24961: words said after an error leave its kind and its code.
    #[test]
    fn an_error_with_more_said_keeps_its_kind_and_code() {
        use crate::KernelError as E;
        let code = ErrorCode::from(FailureCode { call: "shell", kind: 5, operation: "offset::face", class: ErrorClass::Refusal, row: None });
        let folds = |op: &str| E::WallFolds { op: op.into(), largest: Some(1.6), at: None };
        for (error, said) in [
            (E::Invalid("no".into()), E::Invalid("no (as it is)".into())),
            (E::TooLarge("no".into()), E::TooLarge("no (as it is)".into())),
            (E::Failed("no".into()), E::Failed("no (as it is)".into())),
            (folds("shell"), folds("shell (as it is)")),
        ] {
            let error = and_said(remember(error, Some(code.clone())), " (as it is)");
            assert_eq!((code_for(&error), error), (Some(code.clone()), said));
        }
        clear();
    }

    /// A code saved before #22148 has no `class`: it still reads, as `unclassed`.
    #[test]
    fn a_code_saved_before_the_class_still_reads_as_unclassed() {
        let saved = r#"{"call":"blend","kind":7,"operation":"smlib::blend::rolling"}"#;
        let code: ErrorCode = serde_json::from_str(saved).expect("an old code reads");
        assert_eq!(
            code,
            ErrorCode { call: "blend".into(), kind: 7, operation: "smlib::blend::rolling".into(), class: "unclassed".into(), row: None }
        );
    }
}
