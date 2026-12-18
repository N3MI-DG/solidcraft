//! File exchange: what a STEP writer refuses. Foreign formats come in through the application's
//! readers (RFC 0021, `docs/rfcs/0021-cadmpeg-boundary.md`); kernels hand bodies to each other
//! through [`crate::handover`].

/// Why a body could not be written as native STEP geometry.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("{0}")]
pub struct StepRefused(pub String);
