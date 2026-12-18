//! The router's thread catalogue, as `solidcraft_kernel::threads`: scx-threads' catalogue of
//! standard threads (`scx_threads::catalogue`), its series, the sizes of a series, a thread found
//! by its designation with its dimensions, classes, limits of size, tap drills and grooves, and a
//! custom thread's designation. The Hole and Thread tools read their threads here.
//!
//! Lengths come in and go out in millimetres; the catalogue's own values and refusals are scx's
//! (`scx_threads`), named here under the names SolidCraft used for them.

pub use scx_threads::catalogue::{Class as ThreadClass, Item as CatalogueItem};
pub use scx_threads::catalogue::{
    ClassLimits, DefaultDrill, Dimensions as ThreadDimensions, Family as ThreadFamily, FitRule, Groove as ThreadGroove, Group as ThreadGroup,
    Item as ThreadItem, Profile as ThreadProfile, TapDrill, TapDrillFrom, Thread as CatalogueThread, Tip as TipStandard, Unit as ThreadUnit,
};
/// A designation read as written, and why one does not read.
pub use scx_threads::catalogue::{FamilyThread, Misread, Reading, SeriesFamily, read_as_written};
pub use scx_threads::custom::Profile as CustomProfile;
pub use scx_threads::tap_drills::{Class as DrillClass, Series as DrillTable};
pub use scx_threads::{Side as ThreadSide, ThreadError as ThreadRefusal};

use scx_num::units::Length;
use scx_threads::catalogue;

fn mm(x: f64) -> Length {
    Length::from_mm(x)
}

/// The ISO 965-1 class named `name` (`6H`, `6g`, …), any the metric series works out limits for,
/// whether or not a thread lists it; `None` for any other name.
#[must_use]
pub fn metric_class(name: &str) -> Option<ThreadClass> {
    scx_threads::metric::Class::from_name(name).map(ThreadClass::Metric)
}

/// Every item of the catalogue, in its order: the standards' series, then `Custom` alone in the
/// last group. Each item names itself, its group, its family of series, its sides, its unit and
/// its profile.
#[must_use]
pub fn items() -> Vec<CatalogueItem> {
    ThreadItem::ALL.to_vec()
}

/// One item of the catalogue, as [`items`] lists it.
#[must_use]
pub fn item(item: ThreadItem) -> CatalogueItem {
    item
}

/// The threads of `item` by their designations, in the catalogue's order. None for `Custom`.
#[must_use]
pub fn designations(item: ThreadItem) -> Vec<String> {
    item.threads().into_iter().map(CatalogueThread::designation).collect()
}

/// The threads of `item` as a side takes them, by their designations, in the catalogue's order.
#[must_use]
pub fn designations_on(item: ThreadItem, side: ThreadSide) -> Vec<String> {
    item.designations_on(side)
}

/// The listed size of `item` at this major diameter and pitch (mm), by its designation.
#[must_use]
pub fn size_of(item: ThreadItem, major_mm: f64, pitch_mm: f64) -> Option<String> {
    item.size_of(mm(major_mm), mm(pitch_mm)).map(CatalogueThread::designation)
}

/// The listed sizes of `item` at this major diameter (mm), by their designations.
#[must_use]
pub fn sizes_at(item: ThreadItem, major_mm: f64) -> Vec<String> {
    item.sizes_at(mm(major_mm)).into_iter().map(CatalogueThread::designation).collect()
}

/// The largest major diameter (mm) `item` lists.
#[must_use]
pub fn largest_major(item: ThreadItem) -> Option<f64> {
    item.largest_major().map(|l| l.mm())
}

/// The designation of `item` at this major diameter and pitch (mm), listed or not.
///
/// # Errors
/// The catalogue's refusal.
pub fn write_size(item: ThreadItem, major_mm: f64, pitch_mm: f64) -> Result<String, ThreadRefusal> {
    item.write_size(mm(major_mm), mm(pitch_mm))
}

/// The thread of `item` a cylinder of `diameter_mm` on `side` takes, by `rule`.
#[must_use]
pub fn fit(item: ThreadItem, diameter_mm: f64, side: ThreadSide, rule: FitRule) -> Option<String> {
    item.fit(mm(diameter_mm), side, rule).map(CatalogueThread::designation)
}

/// The thread a designation names.
///
/// # Errors
/// The catalogue's refusal: a designation it does not read, or one whose symbol names another series.
pub fn find(designation: &str) -> Result<CatalogueThread, ThreadRefusal> {
    catalogue::find(designation)
}

/// The full spelling of a designation, with its class and hand.
///
/// # Errors
/// As [`find`].
pub fn spell(designation: &str, class: Option<&str>, left_hand: bool) -> Result<String, ThreadRefusal> {
    find(designation)?.spelled(class, left_hand)
}

/// Whether a face of `diameter_mm` on `side` takes the thread.
///
/// # Errors
/// As [`find`].
pub fn fits(designation: &str, side: ThreadSide, diameter_mm: f64) -> Result<bool, ThreadRefusal> {
    find(designation)?.fits(side, mm(diameter_mm))
}

/// The radii (mm) the thread spans on `side`.
///
/// # Errors
/// As [`find`].
pub fn span(designation: &str, side: ThreadSide) -> Result<(f64, f64), ThreadRefusal> {
    find(designation)?.span(side).map(|(a, b)| (a.mm(), b.mm()))
}

/// The limits of size of one class.
///
/// # Errors
/// As [`find`]; a class the thread does not have.
pub fn limits(designation: &str, class: &ThreadClass) -> Result<ClassLimits, ThreadRefusal> {
    find(designation)?.limits(*class)
}

/// The thread's tap drills.
///
/// # Errors
/// As [`find`].
pub fn tap_drills(designation: &str) -> Result<Vec<TapDrill>, ThreadRefusal> {
    find(designation)?.tap_drill()
}

/// The basic groove of one side.
///
/// # Errors
/// As [`find`].
pub fn groove(designation: &str, side: ThreadSide) -> Result<ThreadGroove, ThreadRefusal> {
    find(designation)?.groove(side)
}

/// The groove a modelled thread cuts on `side`, of `class` where given.
///
/// # Errors
/// As [`find`].
pub fn modelled_groove(designation: &str, side: ThreadSide, class: Option<&ThreadClass>) -> Result<ThreadGroove, ThreadRefusal> {
    find(designation)?.modelled_groove(side, class)
}

/// The face diameter (mm) of a modelled thread on `side`.
///
/// # Errors
/// As [`find`].
pub fn modelled_crest_diameter(designation: &str, side: ThreadSide, class: Option<&ThreadClass>) -> Result<f64, ThreadRefusal> {
    find(designation)?.modelled_crest_diameter(side, class).map(|l| l.mm())
}

/// The tap drill (mm) a tapped hole takes by default.
///
/// # Errors
/// As [`find`].
pub fn default_tap_drill(designation: &str) -> Result<f64, ThreadRefusal> {
    find(designation)?.default_tap_drill().map(|l| l.mm())
}

/// The one drill a tapped hole takes.
///
/// # Errors
/// As [`find`].
pub fn default_drill(designation: &str) -> Result<DefaultDrill, ThreadRefusal> {
    find(designation)?.default_drill()
}

/// The drills (mm) a tapped hole of `class` accepts, smallest and largest.
///
/// # Errors
/// As [`find`].
pub fn tap_drill_range(designation: &str, class: Option<&ThreadClass>) -> Result<(f64, f64), ThreadRefusal> {
    find(designation)?.tap_drill_range(class).map(|(a, b)| (a.mm(), b.mm()))
}

/// The groove's width (mm) at radius `r` (mm).
#[must_use]
pub fn groove_width(g: &ThreadGroove, r: f64) -> f64 {
    g.width(mm(r)).mm()
}

/// The groove's extents (mm) at radius `r` (mm).
#[must_use]
pub fn groove_extents(g: &ThreadGroove, r: f64) -> (f64, f64) {
    let (a, b) = g.extents(mm(r));
    (a.mm(), b.mm())
}

/// The radius (mm) of the groove's major diameter.
#[must_use]
pub fn groove_major_r(g: &ThreadGroove) -> f64 {
    g.major_r().mm()
}

/// The groove moved to a major diameter (mm).
#[must_use]
pub fn groove_at_major(g: &ThreadGroove, major_diameter: f64) -> ThreadGroove {
    g.at_major(mm(major_diameter))
}

/// The major diameter (mm) the groove starts at.
#[must_use]
pub fn groove_start_major(g: &ThreadGroove) -> f64 {
    g.start_major().mm()
}

/// How far (mm) the groove reaches.
#[must_use]
pub fn groove_reach(g: &ThreadGroove) -> f64 {
    g.reach().mm()
}

/// The section that cuts the groove into a face of radius `face_r` (mm), and its depth (mm).
#[must_use]
pub fn groove_section(g: &ThreadGroove, face_r: f64) -> (Vec<[f64; 2]>, f64) {
    let (section, depth) = g.section(mm(face_r));
    (section, depth.mm())
}

/// A custom thread's designation.
///
/// # Errors
/// scx's refusal of the profile or size.
pub fn custom_designation(profile: CustomProfile, major_mm: f64, pitch_mm: f64) -> Result<String, ThreadRefusal> {
    scx_threads::custom::Thread::of_mm(profile, mm(major_mm), mm(pitch_mm)).map(scx_threads::custom::Thread::designation)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_thread_is_found_by_its_designation() {
        let t = find("1/4-20 UNC").unwrap();
        assert_eq!(t.item(), ThreadItem::Unc);
        assert!(!tap_drills("1/4-20 UNC").unwrap().is_empty());
        assert!(designations(ThreadItem::Unc).iter().any(|d| d == "1/4-20 UNC"));
        assert_eq!(items().last(), Some(&ThreadItem::Custom));
        assert!(designations(ThreadItem::Custom).is_empty());
        assert!(find("a screw").is_err());
    }

    #[test]
    fn sizes_and_grooves_read_in_millimetres() {
        assert_eq!(size_of(ThreadItem::IsoMetricCoarse, 8.0, 1.25).as_deref(), Some("M8"));
        assert_eq!(largest_major(ThreadItem::IsoMetricCoarse), Some(68.0));
        assert_eq!(modelled_crest_diameter("M6", ThreadSide::External, None).ok(), Some(6.0));
        let g = groove("M10", ThreadSide::External).unwrap();
        assert_eq!(groove_start_major(&g), 10.0);
        assert!(groove_width(&g, 4.5) > 0.0);
    }
}
