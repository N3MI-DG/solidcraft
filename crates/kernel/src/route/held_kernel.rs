//! The kernel that makes bodies ([`HeldKernel`]): scx ([`crate::scx::ScxKernel`]) unless the
//! composition root registers another ([`register`]) or a thread runs under one ([`with`]). Its
//! bodies are held in its own form ([`solidcraft_kernel_api::HeldBody`]). There is no fallback:
//! an operation the kernel does not take, or fails at, is the step's error, counted per thread
//! ([`unported_counts`]).

use std::cell::RefCell;
use std::sync::{Arc, OnceLock, PoisonError, RwLock};

use solidcraft_kernel_api::{BackendError, HeldKernel};

static REGISTERED: RwLock<Option<Arc<dyn HeldKernel>>> = RwLock::new(None);

/// The kernels the program may be switched to while it runs ([`offer`], [`switch`]).
static OFFERED: RwLock<Vec<Arc<dyn HeldKernel>>> = RwLock::new(Vec::new());

/// The kernel registered before the first [`switch`] ([`switch_to_start`]): `None` before any
/// switch, `Some(None)` when scx ran everything.
static START: RwLock<Option<Option<Arc<dyn HeldKernel>>>> = RwLock::new(None);

thread_local! {
    static SCOPED: RefCell<Option<Arc<dyn HeldKernel>>> = const { RefCell::new(None) };
}

/// Registers `kernel` for the whole program: from now on the router asks it first for the
/// operations it takes. The composition root calls this once, at start.
pub fn register(kernel: Arc<dyn HeldKernel>) {
    *REGISTERED.write().unwrap_or_else(PoisonError::into_inner) = Some(kernel);
}

/// The environment variable that names the kernel a run uses (`SOLIDCRAFT_KERNEL=probe`, say).
pub const KERNEL_ENV: &str = "SOLIDCRAFT_KERNEL";

/// The kernel the router runs by default, never registered by name: scx.
const BUILT_IN: &[&str] = &[crate::scx::NAME];

/// Whether `name` is one the router handles itself ([`BUILT_IN`]): a kernel registered from
/// outside the tree may not take it.
pub fn reserved(name: &str) -> bool {
    BUILT_IN.contains(&name.trim())
}

/// The kernels the program may be switched to while it runs (Preferences' Kernel), scx not among
/// them: the composition root's [`install`] offers every kernel the binary has.
pub fn offer(kernels: Vec<Arc<dyn HeldKernel>>) {
    *OFFERED.write().unwrap_or_else(PoisonError::into_inner) = kernels;
}

/// The names of the kernels the program may be switched to ([`offer`]), scx not among them: none
/// in the builds we ship.
pub fn offered() -> Vec<&'static str> {
    OFFERED.read().unwrap_or_else(PoisonError::into_inner).iter().map(|k| k.backend().0).collect()
}

/// Switches the program to the offered kernel `name`: every operation from now on is asked of it
/// ([`register`]). `None`, an empty name or scx's switches back to scx. The bodies already made
/// stay whose they are: a design is built again to move to the new kernel. An error names a
/// kernel the program was not offered, and changes nothing.
///
/// # Errors
/// `name` is no kernel the program was offered.
pub fn switch(name: Option<&str>) -> Result<(), String> {
    {
        let mut start = START.write().unwrap_or_else(PoisonError::into_inner);
        if start.is_none() {
            *start = Some(REGISTERED.read().unwrap_or_else(PoisonError::into_inner).clone());
        }
    }
    let Some(name) = name.map(str::trim).filter(|n| !n.is_empty() && !BUILT_IN.contains(n)) else {
        *REGISTERED.write().unwrap_or_else(PoisonError::into_inner) = None;
        return Ok(());
    };
    let kernel = OFFERED.read().unwrap_or_else(PoisonError::into_inner).iter().find(|k| k.backend().0 == name).cloned();
    match kernel {
        Some(kernel) => {
            register(kernel);
            Ok(())
        }
        None => Err(format!("no kernel {name} to switch to (this program has {:?} besides scx)", offered())),
    }
}

/// Switches the program back to the kernel it started with (the composition root's [`install`]
/// or [`register`]), as it was before the first [`switch`]. `false`, changing nothing, when no
/// switch was made or the program runs it already; `true` when it switched, and a design is built
/// again to move back.
pub fn switch_to_start() -> bool {
    let Some(start) = START.read().unwrap_or_else(PoisonError::into_inner).clone() else { return false };
    let name = |k: &Option<Arc<dyn HeldKernel>>| k.as_ref().map(|k| k.backend().0);
    let mut registered = REGISTERED.write().unwrap_or_else(PoisonError::into_inner);
    if name(&registered) == name(&start) {
        return false;
    }
    *registered = start;
    true
}

/// The kernel the program asks for every operation, by name, when one is registered: `None` while
/// scx runs them ([`switch`], [`install`]).
pub fn first() -> Option<String> {
    REGISTERED.read().unwrap_or_else(PoisonError::into_inner).as_ref().map(|k| k.backend().0.to_owned())
}

/// What a kernel did with an operation asked of it, as the op sink hears it ([`OpEvent`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// It made the result.
    Made,
    /// It does not take the operation (or these operands): the step's error.
    Declined,
    /// It failed or panicked: the step's error.
    Failed,
}

/// One operation the router asked of a kernel other than scx and what came of it, as the op sink
/// receives it ([`set_op_sink`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OpEvent<'a> {
    /// The feature being built on this thread when it was asked ([`feature_scope`]), if any. It is
    /// the user's own name for the feature: a sink that reports anything off the machine leaves it
    /// out.
    pub feature: Option<&'a str>,
    /// The operation, as the router names it (`fillet`, `boolean`).
    pub op: &'a str,
    /// The kernel asked, by name.
    pub kernel: &'a str,
    /// What it did ([`Outcome`]).
    pub outcome: Outcome,
    /// When it did not make it, the router's words for why. `None` when it made it.
    pub reason: Option<&'a str>,
}

/// Where each operation asked of a kernel other than scx is reported ([`set_op_sink`]).
pub type OpSink = Box<dyn Fn(&OpEvent<'_>) + Send + Sync>;

static OP_SINK: OnceLock<OpSink> = OnceLock::new();

thread_local! {
    static FEATURE: RefCell<Option<String>> = const { RefCell::new(None) };
}

/// Reports every operation asked of a kernel other than scx to `sink` from now on, with the
/// feature it was asked for. Set once per program: a second sink is refused.
///
/// # Errors
/// A sink was set already.
pub fn set_op_sink(sink: OpSink) -> Result<(), String> {
    OP_SINK.set(sink).map_err(|_| "an operation sink is set already".to_owned())
}

/// The feature named `name` is being built on this thread until the returned guard drops: the
/// operations asked meanwhile are reported with it ([`OpEvent::feature`]). Nothing is kept when no
/// op sink is set ([`set_op_sink`]).
pub fn feature_scope(name: &str) -> FeatureScope {
    if OP_SINK.get().is_none() {
        return FeatureScope(None);
    }
    FeatureScope(Some(FEATURE.with(|f| f.borrow_mut().replace(name.to_owned()))))
}

/// The feature reported before a [`feature_scope`], back when the scope ends, even when the
/// feature's build panics.
#[must_use = "the feature is reported only while the scope lives"]
pub struct FeatureScope(Option<Option<String>>);

impl Drop for FeatureScope {
    fn drop(&mut self) {
        if let Some(before) = self.0.take() {
            FEATURE.with(|f| *f.borrow_mut() = before);
        }
    }
}

/// Tells the op sink, if one is set, what `kernel` did with `op`; scx's own work is not reported.
fn report(op: &str, kernel: &dyn HeldKernel, outcome: Outcome, reason: Option<&str>) {
    let name = kernel.backend().0;
    if BUILT_IN.contains(&name) {
        return;
    }
    if let Some(sink) = OP_SINK.get() {
        let feature = FEATURE.with(|f| f.borrow().clone());
        sink(&OpEvent { feature: feature.as_deref(), op, kernel: name, outcome, reason });
    }
}

/// Of the kernels a binary is built with (`compiled`), the one `name` asks for; `None` for no
/// name, a kernel the router handles itself ([`BUILT_IN`]), or one this binary does not have.
pub fn choose(name: Option<&str>, compiled: &[Arc<dyn HeldKernel>]) -> Option<Arc<dyn HeldKernel>> {
    let name = name.map(str::trim).filter(|n| !n.is_empty() && !BUILT_IN.contains(n))?;
    compiled.iter().find(|k| k.backend().0 == name).cloned()
}

/// The composition root's one call: of the kernels this binary is built with (`compiled`, none
/// in the builds we ship), registers the one [`KERNEL_ENV`] names, and says which. A name this
/// binary has no kernel for is logged and scx runs every operation.
pub fn install(compiled: Vec<Arc<dyn HeldKernel>>) -> Option<&'static str> {
    // Every kernel this binary has may be switched to while it runs (Preferences' Kernel).
    offer(compiled.clone());
    let name = std::env::var(KERNEL_ENV).ok();
    match choose(name.as_deref(), &compiled) {
        Some(kernel) => {
            let chosen = kernel.backend().0;
            log::info!("{KERNEL_ENV}={chosen}: the kernel {chosen} makes the bodies");
            register(kernel);
            Some(chosen)
        }
        None => {
            if let Some(name) = name.as_deref().map(str::trim).filter(|n| !n.is_empty() && !BUILT_IN.contains(n)) {
                let have: Vec<&str> = compiled.iter().map(|k| k.backend().0).collect();
                log::warn!("{KERNEL_ENV}={name}: this build has no such kernel (it has {have:?}); scx runs every operation");
            }
            None
        }
    }
}

/// `f` run with `kernel` as the kernel on this thread only, whatever is registered: for a test, or
/// work that compares kernels side by side. The thread's earlier choice comes back after, even
/// when `f` panics.
pub fn with<R>(kernel: Arc<dyn HeldKernel>, f: impl FnOnce() -> R) -> R {
    struct Restore(Option<Arc<dyn HeldKernel>>);
    impl Drop for Restore {
        fn drop(&mut self) {
            let before = self.0.take();
            SCOPED.with(|s| *s.borrow_mut() = before);
        }
    }
    let _restore = Restore(SCOPED.with(|s| s.borrow_mut().replace(kernel)));
    f()
}

/// The kernel on this thread: the one [`with`] set, else the registered one, else scx.
fn active() -> Arc<dyn HeldKernel> {
    SCOPED
        .with(|s| s.borrow().clone())
        .or_else(|| REGISTERED.read().unwrap_or_else(PoisonError::into_inner).clone())
        .unwrap_or_else(|| Arc::new(crate::scx::ScxKernel))
}

/// The active kernel's name.
pub(crate) fn active_backend() -> solidcraft_kernel_api::BackendId {
    active().backend()
}

/// The active kernel itself.
pub(crate) fn active_kernel() -> Arc<dyn HeldKernel> {
    active()
}

/// `kernel`'s answer to `ask`, `what` naming the operation, or `None` when it does not take the
/// operation (not counted: the caller decides what runs it instead). A failure is counted
/// ([`unported_counts`]).
pub(crate) fn run_with<T>(
    kernel: &dyn HeldKernel,
    what: &str,
    ask: impl FnOnce(&dyn HeldKernel) -> Option<Result<T, BackendError>>,
) -> Option<crate::Result<T>> {
    match crate::guard(what, || ask(kernel).transpose().map_err(crate::KernelError::from)) {
        Ok(made) => {
            let outcome = if made.is_some() { Outcome::Made } else { Outcome::Declined };
            report(what, kernel, outcome, made.is_none().then_some("does not take it"));
            made.map(Ok)
        }
        // Stopped by the token over this work (a closed design, a cancelled dialog): the
        // kernel's own stop, not a gap.
        Err(_) if crate::Stop::current().is_some_and(|s| s.is_stopped()) => {
            Some(Err(crate::KernelError::from(BackendError::Cancelled(what.to_owned()))))
        }
        Err(e) => {
            unported(&format!("{what}: {} failed", kernel.backend()));
            report(what, kernel, Outcome::Failed, Some(&format!("failed ({e})")));
            Some(Err(e))
        }
    }
}

/// The active kernel's answer to `ask`, `what` naming the operation. An operation the kernel
/// does not take, or fails at, is the step's error (an `unported (<gap>)` error names what is
/// missing), counted ([`unported_counts`]).
pub(crate) fn run<T>(what: &str, ask: impl FnOnce(&dyn HeldKernel) -> Option<Result<T, BackendError>>) -> crate::Result<T> {
    let kernel = active();
    run_with(&*kernel, what, ask).unwrap_or_else(|| {
        unported(&format!("{what}: {} does not take it", kernel.backend()));
        Err(crate::KernelError::Failed(format!("unported ({}): {what}: the kernel does not take it", kernel.backend())))
    })
}

thread_local! {
    /// The steps this thread could not make ([`unported_counts`]); per thread, so tests running
    /// side by side count only their own.
    static UNPORTED: RefCell<std::collections::BTreeMap<String, u64>> = const { RefCell::new(std::collections::BTreeMap::new()) };
}

/// Counts one step that failed because the active kernel did not make it ([`unported_counts`]).
pub(crate) fn unported(what: &str) {
    UNPORTED.with(|u| *u.borrow_mut().entry(what.to_owned()).or_insert(0) += 1);
}

/// Every step on this thread that failed because the active kernel did not make it, by kind,
/// with counts.
pub fn unported_counts() -> Vec<(String, u64)> {
    UNPORTED.with(|u| u.borrow().iter().map(|(k, &n)| (k.clone(), n)).collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_kernel_api::BackendId;

    #[derive(Debug)]
    struct Named(&'static str);

    impl HeldKernel for Named {
        fn backend(&self) -> BackendId {
            BackendId(self.0)
        }
    }

    /// The composition root picks the kernel the environment names from those it is built with;
    /// scx's own name and names it has no kernel for pick none.
    #[test]
    fn the_named_compiled_kernel_is_chosen() {
        let compiled: Vec<Arc<dyn HeldKernel>> = vec![Arc::new(Named("probe")), Arc::new(Named("other"))];
        let pick = |name: Option<&str>| choose(name, &compiled).map(|k| k.backend().0);
        assert_eq!(pick(Some("probe")), Some("probe"));
        assert_eq!(pick(Some(" other ")), Some("other"));
        for none in [None, Some(""), Some("scx"), Some("missing")] {
            assert_eq!(pick(none), None, "{none:?}");
        }
        assert!(choose(Some("probe"), &[]).is_none(), "a build with no kernels compiled in picks none");
    }

    /// The count of unported steps is the thread's own.
    #[test]
    fn unported_counts_are_per_thread() {
        unported("here");
        let there = std::thread::spawn(unported_counts).join().unwrap();
        assert!(there.is_empty(), "{there:?}");
        assert!(unported_counts().iter().any(|(k, n)| k == "here" && *n >= 1));
    }
}
