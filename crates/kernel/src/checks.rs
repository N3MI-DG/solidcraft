//! The checks of a blend's sizes the fillets and chamfers share (main's
//! `solidcraft_kernel_solidcore::checks`, #35285).

use crate::KernelError;

/// The smallest and the largest size, in mm, that a fillet or a chamfer takes.
const BLEND_SIZE: (f64, f64) = (1e-6, 1e6);

/// Whether `x` is a size, in mm, that a fillet or a chamfer takes: finite, over 0.000001 and under 1000000.
pub(crate) fn blend_size_ok(x: f64) -> bool {
    x.is_finite() && x > BLEND_SIZE.0 && x < BLEND_SIZE.1
}

/// The refusal of `x`, a size that [`blend_size_ok`] turned down. A number that is not positive
/// is refused in the words `positive`, which names the size; a positive number outside the range
/// is refused with the range, as `subject` ("the chord length") must lie in it.
pub(crate) fn blend_size_refusal(x: f64, subject: &str, positive: &str) -> KernelError {
    KernelError::Invalid(blend_size_words(x, subject, positive))
}

/// The words of [`blend_size_refusal`].
pub(crate) fn blend_size_words(x: f64, subject: &str, positive: &str) -> String {
    if x.is_finite() && x > 0.0 { format!("{subject} must be between {} mm and {} mm", BLEND_SIZE.0, BLEND_SIZE.1) } else { positive.to_owned() }
}
