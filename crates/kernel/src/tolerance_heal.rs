//! Healing a part's tolerance-scale defects (edges shorter than their accuracy, the sliver
//! faces between two edges that lie within accuracy of each other, curve pieces of no length):
//! `scx_repair::heal`, which does each item only when every edit is certified and grows no
//! accuracy. Run when a STEP part is read and by Repair. The healed body stands only when its
//! check ([`crate::validation::failing_check`]) fails fewer tests than the body's and no kind of
//! test more often (or passes). An import that has already run that check on the part hands it
//! over ([`heal_given_check`]) rather than have it run again.
//!
//! Whether imports and Repair heal at all is the app's preference
//! ([`set_heals_tolerance_defects`]): on by default; off, an import keeps a part its check
//! fails as read (with the check's warning) and Repair starts from the part as it is, as
//! before the heal.

use std::cell::Cell;
use std::collections::BTreeMap;
use std::marker::PhantomData;
use std::sync::atomic::{AtomicBool, Ordering};

use crate::body::Body;
use crate::validation::CheckFailure;
use crate::{KernelError, Result};

/// Whether imports and Repair heal tolerance-scale defects ([`heals_tolerance_defects`]).
static HEALS: AtomicBool = AtomicBool::new(true);

thread_local! {
    /// The preference a test holds on this thread ([`heal_preference_for_tests`]), in place of
    /// [`HEALS`]: `None` unless one is held, so always in the app.
    static HELD: Cell<Option<bool>> = const { Cell::new(None) };
}

/// Whether a STEP read from now on heals the parts the check fails, and Repair heals a part
/// first (as the app sets [`crate::RepairOptions::heal_first`]): the preference
/// `heal_tolerance_defects`, on unless [`set_heals_tolerance_defects`] turned it off.
pub fn heals_tolerance_defects() -> bool {
    HELD.with(Cell::get).unwrap_or_else(|| HEALS.load(Ordering::Relaxed))
}

/// Heal (`true`, the default) or keep as read the parts of the STEP files read from now on, and
/// have Repair heal first or not ([`heals_tolerance_defects`]). A read already done keeps what it
/// was read with: the cache of recent reads keeps the two apart. On a thread where a test holds
/// the preference ([`heal_preference_for_tests`]) it turns that thread's alone.
pub fn set_heals_tolerance_defects(on: bool) {
    let held = HELD.with(|h| {
        let held = h.get().is_some();
        if held {
            h.set(Some(on));
        }
        held
    });
    if !held {
        HEALS.store(on, Ordering::Relaxed);
    }
}

/// Holds the tolerance heal preference for a test that turns it ([`heal_preference_for_tests`]),
/// on the test's own thread; the thread has the preference it had before when it drops.
#[doc(hidden)]
pub struct HealPreferenceForTests {
    before: Option<bool>,
    /// Held by the thread it turns.
    _thread: PhantomData<*const ()>,
}

impl Drop for HealPreferenceForTests {
    fn drop(&mut self) {
        HELD.with(|h| h.set(self.before));
    }
}

/// For tests that turn the preference: sets it to `on` for the calling thread alone (turn it
/// again with [`set_heals_tolerance_defects`] while held). Under `cargo test` a crate's tests
/// run on threads of one process, and a test turning the process's switch changed the
/// evaluations of the tests running beside it (their cost tests saw work no change asked
/// for). The kernel reads the preference on the thread a read or Repair starts on, and its
/// workers take it from there, so the whole of the test's work sees what it holds.
#[doc(hidden)]
pub fn heal_preference_for_tests(on: bool) -> HealPreferenceForTests {
    let before = HELD.with(|h| h.replace(Some(on)));
    HealPreferenceForTests { before, _thread: PhantomData }
}

/// The calling thread's held heal preference override (`None` outside tests that hold one),
/// so worker threads started by [`crate::par::map_on_threads`] inherit the same setting.
pub(crate) fn held_current() -> Option<bool> {
    HELD.with(Cell::get)
}

/// Run `f` with this thread's held heal preference set to `held`, restoring it on exit.
pub(crate) fn within_held<R>(held: Option<bool>, f: impl FnOnce() -> R) -> R {
    let before = HELD.with(|h| h.replace(held));
    struct Restore(Option<bool>);
    impl Drop for Restore {
        fn drop(&mut self) {
            HELD.with(|h| h.set(self.0));
        }
    }
    let _restore = Restore(before);
    f()
}

/// What [`heal_tolerance_defects`] did.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ToleranceHeal {
    /// Edges whose tolerance tightened around their original curves.
    pub tightened_edges: usize,
    /// Vertices whose tolerance tightened around their original points.
    pub tightened_vertices: usize,
    /// Edges squeezed into one of their vertices.
    pub squeezed_edges: usize,
    /// Edges re-ended at a vertex a squeeze kept.
    pub re_ended_edges: usize,
    /// Sliver faces between two coincident edges removed.
    pub collapsed_faces: usize,
    /// Pieces of no length cut out of edge curves.
    pub cut_pieces: usize,
    /// The largest certified distance any of those edits moved the part's boundary, mm.
    pub largest_bound: f64,
    /// Failed tests of the check before and after (the check of the healed
    /// body as kept).
    pub failed: [usize; 2],
    /// For each face of the healed part, the face of the part it was.
    pub face_source: Vec<usize>,
    /// The check of the healed body as kept ([`crate::validation::failing_check`]): what
    /// it fails, `None` when it passes. A caller that checks the same body reads it here
    /// rather than checking again.
    pub check: Option<CheckFailure>,
}

impl ToleranceHeal {
    /// The heal in a line, for an import note or a repair report.
    pub fn summary(&self) -> String {
        let mut done = Vec::new();
        if self.tightened_edges > 0 {
            done.push(format!("tolerances tightened on {} edges and {} vertices", self.tightened_edges, self.tightened_vertices));
        }
        if self.squeezed_edges > 0 {
            done.push(format!("{} edges shorter than their tolerance collapsed into their vertices", self.squeezed_edges));
        }
        if self.collapsed_faces > 0 {
            done.push(format!("{} sliver faces between coincident edges removed", self.collapsed_faces));
        }
        if self.cut_pieces > 0 {
            done.push(format!("{} curve pieces of no length cut out", self.cut_pieces));
        }
        format!(
            "{} (nothing moved more than {:.2e} mm; no tolerance raised); the check fails {} tests, was {}",
            done.join(", "),
            self.largest_bound,
            self.failed[1],
            self.failed[0]
        )
    }
}

/// Why [`heal_tolerance_defects`] gave no answer ([`KernelError::Heal`]). Either way the body
/// stands as it was: a heal that did not finish says nothing about the body.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum HealFailure {
    /// The stop over this thread's work stopped it.
    #[error("the heal was stopped")]
    Stopped,
    /// The heal, or the check it runs, failed, and this is why.
    #[error("the heal could not run: {0}")]
    CouldNotRun(String),
}

/// `body` healed of its tolerance-scale defects (module docs) and what was done, or `None`
/// when there is nothing the heal can prove or its result would not be better (the body as it
/// is then stands). A mesh body is `None`. So is a healed body whose check (module docs)
/// fails as many tests as the body's, or some kind of test more often.
///
/// The heal runs under the stop over this thread's work ([`crate::scx::with_cx`]).
///
/// # Errors
/// [`KernelError::Heal`]: [`HealFailure::Stopped`] when the stop is set,
/// [`HealFailure::CouldNotRun`] for the heal's other failures, and for the check of the
/// healed body that cannot run.
pub fn heal_tolerance_defects(body: &Body) -> Result<Option<(Body, ToleranceHeal)>> {
    heal_given_check(body, None)
}

/// [`heal_tolerance_defects`], given the check of `body` when the caller has already run it
/// on this very body: `own` is what [`crate::validation::failing_check`] of `body` found failing
/// (`None`: not known, so it is run here when the heal needs it).
///
/// # Errors
/// As [`heal_tolerance_defects`].
pub(crate) fn heal_given_check(body: &Body, own: Option<&CheckFailure>) -> Result<Option<(Body, ToleranceHeal)>> {
    let Ok(held) = body.scx_held() else {
        return Ok(None);
    };
    let brep = held.brep();
    let items = scx_repair::items(brep);
    if items.is_empty() {
        return Ok(None);
    }
    let done = crate::scx::with_cx(|cx| scx_repair::heal(brep, scx_repair::OnItemFailure::Skip, cx)).map_err(|e| match e {
        scx_repair::RepairError::Cancelled => KernelError::Heal(HealFailure::Stopped),
        e => KernelError::Heal(HealFailure::CouldNotRun(e.to_string())),
    })?;
    let skipped: std::collections::BTreeSet<usize> = done.report.skipped.iter().map(|s| s.item).collect();
    let mut heal = ToleranceHeal::default();
    for (i, item) in items.iter().enumerate() {
        if skipped.contains(&i) {
            continue;
        }
        match item {
            scx_repair::Item::Cluster(c) => {
                heal.squeezed_edges += c.edges.len();
            }
            scx_repair::Item::Pieces(p) => heal.cut_pieces += p.pieces.len(),
            scx_repair::Item::Sliver(_) => heal.collapsed_faces += 1,
            _ => {}
        }
    }
    if skipped.len() == items.len() {
        log::debug!(target: "repair", "tolerance heal not kept: every item failed ({} items)", items.len());
        return Ok(None);
    }
    heal.largest_bound = done.report.raised.iter().map(|r| r.after.length().mm()).fold(0.0, f64::max);
    // The ids a heal keeps are the body's own, so each healed face is the face it was.
    let old_faces = held.ids();
    heal.face_source = done.body.faces().enumerate().map(|(i, f)| old_faces.face_index(f.id()).unwrap_or(i)).collect();
    let out = Body::held(crate::scx::made(done.body, &done.changes, &[held])?).with_color(body.color()).inherit_regularization_protection(body);
    let check = crate::validation::failing_check(&out)
        .map_err(|e| match e {
            e @ KernelError::Internal(_) => e,
            e => KernelError::Heal(HealFailure::CouldNotRun(format!("the check of the healed body: {e}"))),
        })?
        .into_failure();
    // The healed body stands only when its check is better than the body's.
    if check.is_some() {
        let checked;
        let own = match own {
            Some(own) => Some(own),
            None => {
                checked = crate::validation::failing_check(body)
                    .map_err(|e| match e {
                        e @ KernelError::Internal(_) => e,
                        e => KernelError::Heal(HealFailure::CouldNotRun(format!("the check of the body: {e}"))),
                    })?
                    .into_failure();
                checked.as_ref()
            }
        };
        if let Some(why) = own.map_or(Some("the check passes the body".to_string()), |own| worse_than(own, check.as_ref())) {
            log::debug!(target: "repair", "tolerance heal not kept: {why}");
            return Ok(None);
        }
        heal.failed = [own.map_or(0, |o| o.failures), check.as_ref().map_or(0, |c| c.failures)];
    } else {
        heal.failed = [own.map_or(0, |o| o.failures), 0];
    }
    heal.check = check;
    Ok(Some((out, heal)))
}

/// What [`heal_curve_cusps`] did.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CurveCuspHeal {
    /// Edges whose curve was cut to their interval, or spread over their length: the same points.
    pub trimmed_edges: usize,
    /// Edges split at interior cusps or sharp ends.
    pub split_edges: usize,
    /// Edges whose 3D curves were smoothly refitted within tolerance.
    pub refit_edges: usize,
    /// 2D UV trim curves rebuilt smoothly within tolerance.
    pub healed_trims: usize,
    /// The largest distance a rebuilt UV trim is certified to lie within of its 3D edge curve
    /// (its edge's tolerance), mm.
    pub largest_gap: f64,
    /// Failed tests before and after, by the check.
    pub failed: [usize; 2],
    /// For each face of the healed part, the face of the part it was.
    pub face_source: Vec<usize>,
    /// The check of the healed body as kept (`None` when it passes).
    pub check: Option<crate::CheckFailure>,
}

impl CurveCuspHeal {
    /// The curve-cusp heal in a line, for an import note or a repair report.
    pub fn summary(&self) -> String {
        let mut done = Vec::new();
        if self.trimmed_edges > 0 {
            done.push(format!("{} edge curves trimmed", self.trimmed_edges));
        }
        if self.split_edges > 0 {
            done.push(format!("{} cusp edges split", self.split_edges));
        }
        if self.refit_edges > 0 {
            done.push(format!("{} cusp edges refitted within tolerance", self.refit_edges));
        }
        if self.healed_trims > 0 {
            done.push(format!("{} UV trims rebuilt", self.healed_trims));
        }
        format!(
            "{} (max trim gap {:.2e} mm; no tolerance raised); the check fails {} tests, was {}",
            done.join(", "),
            self.largest_gap,
            self.failed[1],
            self.failed[0]
        )
    }
}

/// Heals curve cusps on `body` (an edge curve or a UV trim turning more sharply than its edge's
/// tolerance: `scx_repair::heal_cusps`) without raising any edge, vertex, or face tolerance,
/// returning `None` when nothing can be healed or the check is not strictly improved.
///
/// # Errors
/// As [`heal_tolerance_defects`].
pub fn heal_curve_cusps(body: &Body) -> Result<Option<(Body, CurveCuspHeal)>> {
    heal_curve_cusps_given_check(body, None)
}

/// [`heal_curve_cusps`], reusing `own` (`crate::validation::failing_check(body)`) when the
/// caller already ran the check.
///
/// # Errors
/// As [`heal_curve_cusps`].
pub(crate) fn heal_curve_cusps_given_check(body: &Body, own: Option<&CheckFailure>) -> Result<Option<(Body, CurveCuspHeal)>> {
    let Ok(held) = body.scx_held() else {
        return Ok(None);
    };
    let brep = held.brep();
    let done = crate::scx::with_cx(|cx| scx_repair::heal_cusps(brep, scx_repair::OnItemFailure::Skip, cx)).map_err(|e| match e {
        scx_repair::RepairError::Cancelled => KernelError::Heal(HealFailure::Stopped),
        e => KernelError::Heal(HealFailure::CouldNotRun(e.to_string())),
    })?;
    if done.changes.is_empty() {
        log::debug!(target: "repair", "curve cusp heal not kept: nothing healed ({} items failed)", done.report.skipped.len());
        return Ok(None);
    }
    let mut heal = cusp_edits(brep, &done);
    let old_faces = held.ids();
    heal.face_source = done.body.faces().enumerate().map(|(i, f)| old_faces.face_index(f.id()).unwrap_or(i)).collect();
    let out = Body::held(crate::scx::made(done.body, &done.changes, &[held])?).with_color(body.color()).inherit_regularization_protection(body);
    let checked = |b: &Body, what: &str| {
        crate::validation::failing_check(b).and_then(crate::validation::Checked::gate).map_err(|e| match e {
            e @ KernelError::Internal(_) => e,
            e => KernelError::Heal(HealFailure::CouldNotRun(format!("the check of {what}: {e}"))),
        })
    };
    let check = checked(&out, "the cusp-healed body")?;
    let before = match own {
        Some(own) => Some(own.clone()),
        None => checked(body, "the body")?,
    };
    let Some(before) = before else {
        log::debug!(target: "repair", "curve cusp heal not kept: the check passes the body");
        return Ok(None);
    };
    if let Some(why) = worse_than(&before, check.as_ref()) {
        log::debug!(target: "repair", "curve cusp heal not kept: {why}");
        return Ok(None);
    }
    heal.failed = [before.failures, check.as_ref().map_or(0, |c| c.failures)];
    heal.check = check;
    Ok(Some((out, heal)))
}

/// What a cusp heal of `was` changed, counted from the edges themselves: scx's report lists the
/// items it could not mend, not which of its edits mended the others.
fn cusp_edits(was: &scx_brep::Brep, done: &scx_brep::op::Done<scx_repair::CuspCause>) -> CurveCuspHeal {
    use scx_brep::EdgeShape;
    let mut heal = CurveCuspHeal { split_edges: done.changes.edges.split.len(), ..CurveCuspHeal::default() };
    for new in done.body.edges() {
        let Some(old) = was.edge(new.id()) else { continue };
        let (EdgeShape::Curve { curve: c0, interval: i0 }, EdgeShape::Curve { curve: c1, interval: i1 }) = (old.shape(), new.shape()) else {
            continue;
        };
        if c0 != c1 {
            // Cut to its interval, or its parameter spread over its length; else another curve.
            if i0 != i1 || c0.restrict(*i0).is_ok_and(|cut| cut == *c1) {
                heal.trimmed_edges += 1;
            } else {
                heal.refit_edges += 1;
            }
            continue;
        }
        let rebuilt =
            new.uses().filter(|u| old.uses().any(|v| v.face().id() == u.face().id() && v.sense() == u.sense() && v.geom() != u.geom())).count();
        if rebuilt > 0 {
            heal.healed_trims += rebuilt;
            let within = new.accuracy().map_or(done.body.resolution().zone().mm(), |a| a.acc.length().mm());
            heal.largest_gap = heal.largest_gap.max(within);
        }
    }
    heal
}

/// What a bad-gap repair did. scx records each edge's and vertex's certified gap as its
/// accuracy when a body is made, so no repair of SolidCraft's makes one now; the type stays for
/// the report ([`crate::RepairReport::gap_repaired`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GapRepair {
    /// Vertices moved onto the center of their incident curve ends.
    pub moved_vertices: usize,
    /// Edges whose tolerances were grown to a certified edge-to-face gap bound.
    pub grown_edges: usize,
    /// Vertices whose tolerances were grown to cover certified vertex gaps or incident edge
    /// tolerances.
    pub grown_vertices: usize,
    /// The largest certified gap covered, mm.
    pub largest_gap: f64,
    /// The largest entity record tolerance set, mm.
    pub largest_tolerance: f64,
    /// Failed tests of the check before and after.
    pub failed: [usize; 2],
    /// The check of the repaired body as kept: what it fails, `None` when it passes.
    pub check: Option<CheckFailure>,
}

impl GapRepair {
    /// The bad-gap repair in a line, for a repair report.
    pub fn summary(&self) -> String {
        let mut done = Vec::new();
        if self.moved_vertices > 0 {
            done.push(format!("{} vertices re-centered", self.moved_vertices));
        }
        if self.grown_edges > 0 {
            done.push(format!("{} edges covered", self.grown_edges));
        }
        if self.grown_vertices > 0 {
            done.push(format!("{} vertices covered", self.grown_vertices));
        }
        format!(
            "{} (largest certified gap {:.2e} mm, largest tolerance {:.2e} mm); the check fails {} tests, was {}",
            done.join(", "),
            self.largest_gap,
            self.largest_tolerance,
            self.failed[1],
            self.failed[0]
        )
    }
}

/// Why the check of the body kept (`after`, `None` when it passes) is not better than the
/// body's own check (`before`), or `None` when it is: it fails fewer tests, and no kind of
/// test more often.
fn worse_than(before: &CheckFailure, after: Option<&CheckFailure>) -> Option<String> {
    let mut was: BTreeMap<String, usize> = BTreeMap::new();
    for t in &before.tests {
        *was.entry(kind(&t.name)).or_insert(0) += t.times;
    }
    let after = after?;
    let mut now: BTreeMap<String, usize> = BTreeMap::new();
    for t in &after.tests {
        *now.entry(kind(&t.name)).or_insert(0) += t.times;
    }
    let more: Vec<String> = now.into_iter().filter(|(k, n)| *n > was.get(k).copied().unwrap_or(0)).map(|(k, _)| k).collect();
    if !more.is_empty() {
        return Some(format!("the check of the healed body fails more tests of a kind than the body's: {}", more.join(", ")));
    }
    (after.failures >= before.failures)
        .then(|| format!("the check of the healed body fails {} tests, the body's {}", after.failures, before.failures))
}

/// A failed test's kind: `SmEdge::Test #7` from an old check's name, else the name up to its
/// first colon.
fn kind(line: &str) -> String {
    let line = line.trim();
    if let Some((owner, rest)) = line.split_once("::Test #") {
        let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
        if !digits.is_empty() {
            return format!("{owner}::Test #{digits}");
        }
    }
    line.split(':').next().unwrap_or(line).trim().to_string()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::validation::FailedTest;

    fn failed(tests: &[(&str, usize)]) -> CheckFailure {
        CheckFailure {
            failures: tests.iter().map(|t| t.1).sum(),
            tests: tests.iter().map(|&(name, times)| FailedTest { name: name.into(), number: None, owners: Vec::new(), times }).collect(),
        }
    }

    /// A test that turns the preference turns it on its own thread alone. `cargo test` runs a
    /// crate's tests on threads of one process, and one test turning the process's switch off
    /// made every evaluation running beside it see another context: their cost tests counted a
    /// whole timeline evaluated again, or a STEP file read again, that no change asked for.
    #[test]
    fn a_test_turning_the_heal_preference_turns_it_for_its_own_thread_alone() {
        let off = heal_preference_for_tests(false);
        assert!(!heals_tolerance_defects(), "held off on this thread");
        set_heals_tolerance_defects(true);
        assert!(heals_tolerance_defects(), "turned again while held");
        set_heals_tolerance_defects(false);
        let beside = std::thread::spawn(heals_tolerance_defects).join().unwrap();
        assert!(beside, "a test running beside it keeps the preference on");
        drop(off);
        assert!(heals_tolerance_defects(), "on again once the hold drops");
    }

    /// #17708 review: the healed body is also compared with the check of the body as it
    /// was, by the same rule.
    #[test]
    fn a_healed_body_is_kept_only_when_better_than_the_bodys_own_check() {
        let own = failed(&[("SmEdge::Test #7 Bad Edge Length", 2), ("SmFace::Test #34 Face has", 1)]);
        assert_eq!(worse_than(&own, None), None);
        assert_eq!(worse_than(&own, Some(&failed(&[("SmEdge::Test #7 Bad Edge Length", 1)]))), None);
        assert!(worse_than(&own, Some(&failed(&[("SmLoop::Test #2 Bad Loop Orient", 1)]))).is_some_and(|w| w.contains("SmLoop::Test #2")));
        assert!(worse_than(&own, Some(&failed(&[("SmFace::Test #34 Face has", 2)]))).is_some_and(|w| w.contains("SmFace::Test #34")));
        assert!(worse_than(&own, Some(&failed(&[("SmEdge::Test #7 Bad Edge Length", 3)]))).is_some_and(|w| w.contains("SmEdge::Test #7")));
    }

    #[test]
    fn curve_cusp_heal_summary_mentions_actions_and_check_counts() {
        let heal = CurveCuspHeal {
            trimmed_edges: 1,
            split_edges: 2,
            refit_edges: 1,
            healed_trims: 3,
            largest_gap: 0.0025,
            failed: [4, 0],
            face_source: vec![0, 1],
            check: None,
        };
        let s = heal.summary();
        assert!(s.contains("1 edge curves trimmed"), "{s}");
        assert!(s.contains("2 cusp edges split"), "{s}");
        assert!(s.contains("1 cusp edges refitted within tolerance"), "{s}");
        assert!(s.contains("3 UV trims rebuilt"), "{s}");
        assert!(s.contains("no tolerance raised"), "{s}");
        assert!(s.contains("fails 0 tests, was 4"), "{s}");
    }
}
