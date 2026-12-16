//! The router's runtime, as `solidcraft_kernel::runtime`: the cancel token work outside the
//! kernel polls to stop with it (a sketch solve), and the code of the last failed call on this
//! thread.
//!
//! scx's own stop (`scx_num::budget::Stop`) is a flag each scx call takes
//! ([`crate::scx::call_stop`]); this token is the same flag for SolidCraft's own work, tied to the
//! stop over the kernel's work on this thread ([`stop_token`]).

use std::cell::Cell;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

pub use solidcraft_kernel_api::runtime::{ErrorClass, FailureCode};

/// A shared, cooperative stop: clones share it, cancelling any clone stops every one, and work
/// polls it at points fixed by the work itself, never by a clock.
#[derive(Clone, Default)]
pub struct CancelToken {
    flag: Arc<scx_num::budget::Stop>,
    /// Counted polls, and the poll from which the token reads cancelled (0: never).
    polls: Option<Arc<(AtomicU64, u64)>>,
    /// Other tokens whose cancellation this one reads.
    also: Vec<CancelToken>,
    /// Keeps the hook that cancels this token alive while it is held ([`stop_token`]).
    _hook: Option<Arc<dyn Fn() + Send + Sync>>,
}

impl std::fmt::Debug for CancelToken {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CancelToken").field("cancelled", &self.flag.is_set()).finish_non_exhaustive()
    }
}

impl CancelToken {
    /// A token that is not cancelled.
    #[must_use]
    pub fn new() -> Self {
        CancelToken::default()
    }

    /// A token that counts its polls and is cancelled from its `n`-th on (0 or 1: from the
    /// first). Clones share the count.
    #[must_use]
    pub fn after_polls(n: u64) -> Self {
        CancelToken { polls: Some(Arc::new((AtomicU64::new(0), n.max(1)))), ..CancelToken::default() }
    }

    /// Cancels this token and every clone of it.
    pub fn cancel(&self) {
        self.flag.set();
    }

    /// Whether the token is cancelled. A token that counts its polls counts this one.
    #[must_use]
    pub fn is_cancelled(&self) -> bool {
        if let Some(polls) = &self.polls {
            let seen = polls.0.fetch_add(1, Ordering::SeqCst).saturating_add(1);
            if seen >= polls.1 {
                self.flag.set();
            }
        }
        self.flag.is_set() || self.also.iter().any(CancelToken::is_cancelled)
    }

    /// A token cancelled when this one or `other` is. Cancelling it cancels this one, not `other`.
    #[must_use]
    pub fn either(&self, other: &CancelToken) -> CancelToken {
        CancelToken { flag: Arc::clone(&self.flag), polls: self.polls.clone(), also: vec![other.clone()], _hook: None }
    }

    /// The scx stop flag this token sets, for an scx call made under it.
    #[must_use]
    pub fn scx_stop(&self) -> &scx_num::budget::Stop {
        &self.flag
    }
}

thread_local! {
    static FAILURE: Cell<Option<FailureCode>> = const { Cell::new(None) };
}

/// Records `code` as this thread's last failed call ([`take_failure_code`]).
pub(crate) fn record_failure(code: FailureCode) {
    FAILURE.with(|f| f.set(Some(code)));
}

/// Runs `f`, work that calls the kernel and may refuse its input, guarded as the kernel guards
/// its own calls: a refusal comes back as it is (the inner `Err`) and is this call's failure, its
/// failure code ([`take_failure_code`]) naming `call` with `kind` for the refusal; a panic in `f`
/// comes back as the kernel's error.
///
/// # Errors
/// The kernel's error for a panic in `f`.
pub fn guarded_refusable<T, R: std::fmt::Display>(
    call: &'static str,
    kind: &'static str,
    f: impl FnOnce() -> Result<T, R>,
) -> crate::Result<Result<T, R>> {
    let done = crate::guard(call, || Ok(f()))?;
    match &done {
        Ok(_) => FAILURE.with(|c| c.set(None)),
        Err(refused) => {
            record_failure(FailureCode { call, kind: FailureCode::OPS, operation: kind, class: ErrorClass::Refusal, row: None });
            crate::failure::said(&refused.to_string());
        }
    }
    Ok(done)
}

/// The cancel token over the kernel's work on this thread (`crate::Stop::within`), for work
/// outside the kernel that stops with it (a sketch solve). None outside such work.
#[must_use]
pub fn stop_token() -> Option<CancelToken> {
    let stop = crate::Stop::current()?;
    let token = CancelToken::new();
    if stop.is_stopped() {
        token.cancel();
    }
    let flag = Arc::clone(&token.flag);
    let hook: Arc<dyn Fn() + Send + Sync> = Arc::new(move || flag.set());
    stop.on_stop(&hook);
    Some(CancelToken { _hook: Some(hook), ..token })
}

/// The code of the last kernel call that failed on this thread, taken: the next ask gives None
/// until another call fails, and a call that succeeds clears it.
#[must_use]
pub fn take_failure_code() -> Option<FailureCode> {
    FAILURE.with(Cell::take)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Cancelling `either` stops it and the token it was made from, never the other one; a
    /// counting token turns cancelled at its `n`-th poll.
    #[test]
    fn tokens_cancel_as_they_say() {
        let (a, b) = (CancelToken::new(), CancelToken::new());
        let both = a.either(&b);
        assert!(!both.is_cancelled());
        b.cancel();
        assert!(both.is_cancelled() && !a.is_cancelled());
        let c = CancelToken::new();
        let joined = c.either(&a);
        joined.cancel();
        assert!(c.is_cancelled() && !a.is_cancelled());
        let counted = CancelToken::after_polls(3);
        assert_eq!([counted.is_cancelled(), counted.is_cancelled(), counted.is_cancelled()], [false, false, true]);
        assert!(stop_token().is_none(), "no work runs on this thread");
    }

    #[test]
    fn refusable_work_records_its_refusal_as_the_calls_failure() {
        let _ = take_failure_code();
        assert_eq!(guarded_refusable("sum", "Sum", || Ok::<_, String>(2 + 2)), Ok(Ok(4)));
        assert_eq!(take_failure_code(), None);
        let refused = guarded_refusable("sum", "Sum", || Err::<u8, _>("no sum".to_string()));
        assert_eq!(refused, Ok(Err("no sum".to_string())));
        let code = take_failure_code().unwrap();
        assert_eq!((code.call, code.kind, code.operation), ("sum", FailureCode::OPS, "Sum"));
    }
}
