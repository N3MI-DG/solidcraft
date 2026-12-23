//! The router: SolidCraft's entry points for the operations of the kernel interface, one module
//! per family ([`modelling`], [`exchange`], [`projection`], [`affine`], [`axes`], [`curves`],
//! [`developables`], [`evaluate`], [`lines`], [`mesh_edit`], [`points`], [`probe`], [`query`],
//! [`planar`], [`hatch`], [`threads`], [`dxf`], [`sections`], [`tessellate`], [`runtime`],
//! [`profiles`]).
//!
//! scx is the kernel. Body-making operations go through the active [`held_kernel`] (scx unless a
//! test or the composition root names another); everything else calls scx directly.

use solidcraft_kernel_api::{BackendError, OpKind};

use crate::KernelError;

pub mod affine;
pub mod axes;
pub mod curves;
pub mod developables;
pub mod dxf;
pub mod evaluate;
pub mod hatch;
pub mod held_kernel;
pub mod lines;
pub mod mesh_edit;
pub mod planar;
pub mod points;
pub mod probe;
pub mod profiles;
pub mod projection;
pub mod query;
pub mod runtime;
pub mod sections;
pub mod tessellate;
pub mod threads;

mod exchange;
mod modelling;

pub use exchange::*;
pub use modelling::*;

/// A kernel compiled into this build.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Which {
    /// scx: the kernel SolidCraft runs.
    Scx,
}

/// The kernel that runs `op`: scx runs every operation.
pub const fn which(_op: OpKind) -> Which {
    Which::Scx
}

/// The words of `e` after the prefix its kind adds ("the operation failed: ", "invalid input: "),
/// so a round trip through [`BackendError`] reads the same.
fn bare_words(e: &KernelError) -> String {
    let words = e.to_string();
    for prefix in ["the operation failed: ", "invalid input: "] {
        if let Some(rest) = words.strip_prefix(prefix) {
            return rest.to_owned();
        }
    }
    words
}

impl From<KernelError> for BackendError {
    fn from(e: KernelError) -> BackendError {
        match e {
            KernelError::Invalid(m) => BackendError::Invalid(m),
            KernelError::TooLarge(why) => {
                let largest = crate::blend::named_fit(&why);
                BackendError::TooLarge { why: why.into(), largest }
            }
            KernelError::Internal(m) => BackendError::Internal(m),
            KernelError::Failed(m) => BackendError::Failed(m),
            KernelError::Refused(m) => BackendError::Refused(m),
            KernelError::Unsupported(m) => BackendError::Unsupported(m),
            KernelError::Unported { gap, why } => BackendError::Unported { gap, why },
            e @ KernelError::HalfSpaceOutOfRange => BackendError::Invalid(e.to_string()),
            // The interface's `Cancelled` names an operation, not these words: a stop crossing
            // back keeps its words as a failure (main's).
            KernelError::Stopped(m) => BackendError::Failed(m),
            KernelError::ContactUndecided(m) => BackendError::ContactUndecided(m),
            // The same error, with where it is (decision 86).
            KernelError::Located(l) => {
                let crate::LocatedError { error, at } = *l;
                BackendError::from(error).at(at.located())
            }
            other => {
                let words = bare_words(&other);
                if other.to_string().starts_with("invalid input: ") { BackendError::Invalid(words) } else { BackendError::Failed(words) }
            }
        }
    }
}

impl From<BackendError> for KernelError {
    fn from(e: BackendError) -> KernelError {
        match e {
            BackendError::Invalid(m) => KernelError::Invalid(m),
            BackendError::TooLarge { why, largest } => {
                let why = match largest {
                    Some(size) if size.is_finite() && size > 0.0 && !crate::blend::names_largest_fit(&why) => {
                        format!("{why}; {}", crate::blend::largest_fit_note("radius", size))
                    }
                    _ => why,
                };
                KernelError::TooLarge(why.into())
            }
            BackendError::Internal(m) => KernelError::Internal(m),
            // Each its own kind, so its words carry one prefix (decision 38).
            BackendError::Refused(m) => KernelError::Refused(m),
            BackendError::Unsupported(m) => KernelError::Unsupported(m),
            BackendError::Unported { gap, why } => KernelError::Unported { gap, why },
            BackendError::ContactUndecided(m) => KernelError::ContactUndecided(m),
            e @ BackendError::Cancelled(_) => KernelError::Failed(e.to_string()),
            BackendError::NoRoom { why: m, .. }
            | BackendError::Numerical(m)
            | BackendError::InvalidResult(m)
            | BackendError::Failed(m)
            | BackendError::Exchange(m) => KernelError::Failed(m),
            // The same error, with where it is (decision 86).
            BackendError::Located(l) => {
                let (e, at) = *l;
                KernelError::from(e).at(at)
            }
        }
    }
}

/// The error for a router entry point scx has no counterpart for yet (`gap`), `why` saying what.
pub(crate) fn unported(gap: crate::scx::gaps::Gap, why: impl std::fmt::Display) -> KernelError {
    KernelError::from(crate::scx::gaps::unported(gap, why))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn this_build_runs_every_operation_on_scx() {
        for &op in OpKind::ALL {
            assert_eq!(which(op), Which::Scx, "{}", op.name());
        }
    }

    #[test]
    fn errors_keep_their_words_both_ways() {
        for e in [
            KernelError::Invalid("radius must be positive".into()),
            KernelError::Failed("boolean cancelled".into()),
            KernelError::TooLarge("the radius is too large for the faces".into()),
            KernelError::Internal("caught a panic".into()),
            KernelError::Refused("the edge is a knife edge".into()),
            KernelError::Unsupported("swept corners".into()),
            KernelError::Unported { gap: "adapter ScxRefuses".into(), why: "a roll-on piece".into() },
        ] {
            assert_eq!(KernelError::from(BackendError::from(e.clone())), e);
        }
    }

    /// Decision 38: a missing feature, an unported step and a refusal of the geometry each carry
    /// one prefix of their own, never "the operation failed: " before it.
    #[test]
    fn unsupported_reads_as_not_supported_yet() {
        assert_eq!(KernelError::from(BackendError::Unsupported("swept corners".into())).to_string(), "not supported yet: swept corners");
        let unported = BackendError::Unported { gap: "adapter ScxRefuses".into(), why: "a roll-on piece".into() };
        assert_eq!(KernelError::from(unported).to_string(), "unported (adapter ScxRefuses): a roll-on piece");
        assert_eq!(KernelError::from(BackendError::Refused("the edge is a knife edge".into())).to_string(), "refused: the edge is a knife edge");
        assert_eq!(
            KernelError::TooLarge("the fillet is larger than the faces beside its edges allow".into()).to_string(),
            "too large: the fillet is larger than the faces beside its edges allow"
        );
    }
}
