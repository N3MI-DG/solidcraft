//! #1080: fillets and chamfers that would run past the faces beside their edge. A convex blend
//! running over a face's far edge into a pocket or a hole (a cliff) is built as if its faces went
//! on and what it removes is cut from the body, so it never bridges the opening (the owner's
//! blend-overflow decision, 237f0ae74); equal blends that cross each other on a face between
//! parallel sides build a ridge or a pointed arch (decision 39, rule B); blends genuinely too
//! large are refused, and the largest size that fits is found by searching
//! ([`crate::fillet_max`], [`crate::chamfer_max`]).

use solidcraft_values::Vec3;
use solidcraft_math::det::DetMath;

use crate::{Body, BoolOp, ChamferSide, KernelError, boolean, box_solid};

fn cut(a: &Body, lo: [f64; 3], hi: [f64; 3]) -> Body {
    let t = box_solid(Vec3::new(lo[0], lo[1], lo[2]), Vec3::new(hi[0], hi[1], hi[2])).unwrap();
    boolean(a, &t, BoolOp::Cut).unwrap().unwrap()
}

/// A 40 × 20 × 20 block with a 10 × 10 pocket, 10 deep, 4 mm in from its top edge at x = 40.
fn pocketed() -> Body {
    let b = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 20.0, 20.0)).unwrap();
    cut(&b, [26.0, 5.0, 10.0], [36.0, 15.0, 20.0])
}

const EDGE: Vec3 = Vec3 { x: 40.0, y: 10.0, z: 20.0 };

/// The pocketed block's volume: 16000 less the 1000 mm³ pocket.
const POCKETED: f64 = 15000.0;

/// The 6 mm chamfer runs 2 mm past the pocket's rim at x = 36: its triangle
/// (40 − x) + (20 − z) <= 6, area 18 along the 20 mm edge, less its part over the pocket
/// (x in [34, 36], z >= 54 − x: area 2, along the pocket's 10 mm), is cut away: 360 − 20.
#[test]
fn chamfer_into_a_pocket_is_cut_by_it() {
    let p = pocketed();
    let b = crate::chamfer(&p, &[EDGE], 6.0).unwrap();
    assert!(b.validity().is_empty(), "{:?}", b.validity());
    let v = crate::measure(&b).unwrap().volume;
    assert!((v - (POCKETED - 340.0)).abs() < 1e-6, "{v}");
    // Up to the pocket's rim it builds: the triangle along the 20 mm edge.
    for s in [2.0, 4.0] {
        let b = crate::chamfer(&p, &[EDGE], s).unwrap();
        let v = b.volume_at(0.01).unwrap();
        assert!((p.volume_at(0.01).unwrap() - v - 0.5 * s * s * 20.0).abs() < 1e-6, "{s}: {v}");
    }
    // Unequal sides, 6 along the top and 2 down the side: the triangle
    // (40 − x) / 6 + (20 − z) / 2 <= 1, area 6 along 20, less its part over the pocket
    // (x in [34, 36], a triangle 2 by 2/3), along 10: 120 − 20/3. The other way round it stays
    // clear of the pocket: 120.
    let b = crate::chamfer_sides(&p, &[EDGE], 6.0, ChamferSide::Distance(2.0), false).unwrap();
    let v = crate::measure(&b).unwrap().volume;
    assert!((v - (POCKETED - (120.0 - 20.0 / 3.0))).abs() < 1e-6, "{v}");
    let b = crate::chamfer_sides(&p, &[EDGE], 2.0, ChamferSide::Distance(6.0), false).unwrap();
    let v = crate::measure(&b).unwrap().volume;
    assert!((v - (POCKETED - 120.0)).abs() < 1e-6, "{v}");
}

/// R5 runs 1 mm past the pocket's rim: the round's section (1 − π/4)·25 along 20, less its part
/// over the pocket, the square [35, 36] × [15, 20] outside the circle about (35, 15) of radius 5,
/// ∫₀¹ (5 − √(25 − t²)) dt = 5 − (√24 / 2 + (25/2)·asin(1/5)), along 10.
#[test]
fn fillet_into_a_pocket_is_cut_by_it_and_one_that_fits_builds() {
    let p = pocketed();
    let over = 5.0 - (24f64.sqrt() / 2.0 + 12.5 * (0.2f64).det_asin());
    let want = POCKETED - ((1.0 - std::f64::consts::FRAC_PI_4) * 25.0 * 20.0 - over * 10.0);
    let b = crate::fillet(&p, &[EDGE], 5.0).unwrap();
    assert!(b.validity().is_empty(), "{:?}", b.validity());
    let v = crate::measure(&b).unwrap().volume;
    assert!((v - want).abs() < 1e-6 * want, "{v} vs {want}");
    let b = crate::fillet(&p, &[EDGE], 3.0).unwrap();
    assert!(b.validity().is_empty(), "{:?}", b.validity());
    assert_eq!(b.face_count(), p.face_count() + 1);
}

/// A rib 4 mm wide: chamfers of its two top edges meet in the middle of its top face at 2 mm.
///
/// Test change (decision 39 / rule B, Brett's 12-14 ruling via scx RB3 80e0e45151 and row
/// PF3953, docs/12 `equal-crossing-rounds-built-a-and-b`): past 2 mm the two blends cross on the
/// top and used to be refused as too large, the search naming 2. Equal chamfers past their face
/// now build a sharp ridge where the two chamfer planes meet, and equal rounds their `A ∩ B`,
/// a pointed arch; the size asked is the size built. (The fit searches, `chamfer_max` and
/// `fillet_max`, now serve sizes still too large: `fillet_max_finds_the_largest_radius_that_works`.)
/// Chamfers: each takes the triangle `d² / 2` of the section; past half the width both take the
/// triangle on the base `2d − w` under the ridge, `(2d − w)² / 4`, once, so the section loses
/// `d² − (2d − w)² / 4` (8 at d = 3: 2880 along 40). The planes `z = 17 + y` and
/// `z = 17 + (4 − y)` meet at the ridge y = 2, z = 19: the top face is gone (7 faces) and the rib
/// is 19 high. Rounds: the section loses `crossing_corners(3, 4)` (the kernel tests' closed
/// form): 3050.008305 along 40; the arcs about (y, z) = (3, 17) and (1, 17) meet at y = 2,
/// z = 17 + √(9 − 1). The faces are exact planes and cylinders, integrated exactly: 1e-9.
#[test]
fn chamfers_crossing_each_other_build_a_ridge() {
    let rib = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 4.0, 20.0)).unwrap();
    let edges = [Vec3::new(20.0, 0.0, 20.0), Vec3::new(20.0, 4.0, 20.0)];
    let rel = |a: f64, b: f64| (a - b).abs() / b.abs();
    let _ = crate::take_feature_notices();
    let c = crate::chamfer(&rib, &edges, 3.0).unwrap_or_else(|e| panic!("chamfer 3: {e}"));
    assert!(c.validity().is_empty(), "{:?}", c.validity());
    let m = crate::measure(&c).unwrap();
    let want = 3200.0 - 40.0 * (3.0 * 3.0 - (2.0 * 3.0 - 4.0f64).det_powi(2) / 4.0);
    assert!(rel(m.volume, want) < 1e-9, "chamfer: {} vs {want}", m.volume);
    assert_eq!(m.faces, 7, "the top face is gone under the ridge: {m:?}");
    assert!((m.bbox.max.z - 19.0).abs() < 1e-9, "the ridge at z = 19: {:?}", m.bbox);
    let r = crate::fillet(&rib, &edges, 3.0).unwrap_or_else(|e| panic!("round 3: {e}"));
    assert!(r.validity().is_empty(), "{:?}", r.validity());
    let m = crate::measure(&r).unwrap();
    let want = 3200.0 - 40.0 * crate::tests::crossing_corners(3.0, 4.0);
    assert!(rel(m.volume, want) < 1e-9, "round: {} vs {want}", m.volume);
    assert!((m.bbox.max.z - (17.0 + 8f64.sqrt())).abs() < 1e-9, "the crease: {:?}", m.bbox);
    assert!(crate::take_feature_notices().is_empty(), "every pick is honoured");
    // Below half the width both build as before, apart.
    let b = crate::chamfer(&rib, &edges, 1.5).unwrap();
    assert!((b.volume_at(0.01).unwrap() - (3200.0 - 2.0 * 0.5 * 1.5 * 1.5 * 40.0)).abs() < 1e-6);
    // Two rounds of radius 1.5 along 40: each removes (1 − π/4)·1.5² of section.
    let b = crate::fillet(&rib, &edges, 1.5).unwrap();
    let want = 3200.0 - 2.0 * (1.0 - std::f64::consts::FRAC_PI_4) * 2.25 * 40.0;
    let v = crate::measure(&b).unwrap().volume;
    assert!((v - want).abs() < 1e-6 * want, "{v} vs {want}");
}

/// Edges meeting at a corner mitre: their chamfers overlap there and are not refused for it.
#[test]
fn chamfers_meeting_at_a_corner_still_build() {
    let b = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 20.0)).unwrap();
    let edges = [Vec3::new(10.0, 0.0, 20.0), Vec3::new(20.0, 10.0, 20.0), Vec3::new(10.0, 20.0, 20.0), Vec3::new(0.0, 10.0, 20.0)];
    // The chamfers leave the 20 x 20 x 15 block under a frustum from 20 x 20 to 10 x 10, 5 high:
    // 6000 + (5/3)(400 + 100 + √(400·100)).
    let v = crate::measure(&crate::chamfer(&b, &edges, 5.0).unwrap()).unwrap().volume;
    let want = 6000.0 + 5.0 / 3.0 * (400.0 + 100.0 + 200.0);
    assert!((v - want).abs() < 1e-6 * want, "{v} vs {want}");
    // The rounds: (1 − π/4)·25 of section along each edge's 10 mm between the corners, and in each
    // 5 mm corner cube the two cylinders' intersection is kept, ∫₀⁵ (25 − w²) dw = 250/3 of 125.
    let v = crate::measure(&crate::fillet(&b, &edges, 5.0).unwrap()).unwrap().volume;
    let want = 8000.0 - 4.0 * (1.0 - std::f64::consts::FRAC_PI_4) * 25.0 * 10.0 - 4.0 * (125.0 - 250.0 / 3.0);
    assert!((v - want).abs() < 1e-6 * want, "{v} vs {want}");
}

/// A round that would cut through the wall above a closed cavity into it is refused as too large,
/// naming where it opens; a smaller one builds. The 40 × 20 × 20 block's cavity (x 30 to 38,
/// y 2 to 18, z 10 to 18) has its corner edge 2 mm in from both faces of the top edge at x = 40:
/// in the section the round's centre is at (40 − r, 20 − r), and its arc reaches the corner
/// (38, 18) where (r − 2)² · 2 = r², r = 4 + 2√2 ≈ 6.83, at the middle of the 16 mm the corner
/// runs along. The cavity's other corners and the block's own edges open only much later
/// (r ≈ 18 and beyond), so a small round classifies none of their points.
#[test]
fn a_round_through_the_wall_into_a_cavity_is_refused_and_a_smaller_one_builds() {
    let b = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 20.0, 20.0)).unwrap();
    let hollow = cut(&b, [30.0, 2.0, 10.0], [38.0, 18.0, 18.0]);
    // Test change (round 26, solidcorex step 4: outcomes, not words; 42c2a33b10 had re-pinned
    // this to the pin's wording): the refusal is the TooLarge kind, read from the typed error.
    let e = crate::fillet(&hollow, &[EDGE], 7.0).unwrap_err();
    assert!(matches!(e, KernelError::TooLarge(_)), "{e}");
    // Its typed fit is the radius it opens at, 4 + 2√2, less the fit margin: scx's FIT_MARGIN
    // (1000) accuracies of the round's rails, the block's straight edges held to the zone 1e-5,
    // so 0.01 mm. Carried to 6 decimals (`trimmed_mm`): within half a unit there, 5e-7.
    let opens = 4.0 + 2.0 * std::f64::consts::SQRT_2;
    let Some(crate::BlendFit::Radius(fit)) = e.blend_fit() else { panic!("no typed radius fit: {e}") };
    assert!((fit - (opens - 1000.0 * 1e-5)).abs() <= 5e-7, "{fit} vs {}", opens - 0.01);
    // A round at that radius builds and passes the full check.
    let at_fit = crate::fillet(&hollow, &[EDGE], fit).unwrap();
    assert_eq!(crate::validation::full_check_findings(&at_fit).unwrap(), None, "r {fit}");
    // Where the r 7 round first opens it: its arc, centre (33, 13) in the section, crosses the
    // cavity's top z = 18 at x = 33 + √(7² − 5²) = 37.899, just short of the corner, in the
    // middle of the edge (y 10). Named to 3 decimals (no typed point in KernelError yet): within
    // half a unit there, 5e-4, plus the zone.
    let x = 33.0 + 24f64.sqrt();
    let Some(p) = crate::blend::named_point(&e.to_string()) else { panic!("no point named: {e}") };
    let near = |a: f64, b: f64| (a - b).abs() <= 5e-4 + 1e-5;
    assert!(near(p.x, x) && near(p.y, 10.0) && near(p.z, 18.0), "{p:?} vs ({x}, 10, 18)");
    // Well under the radius it opens at it builds, the round removing
    // (1 − π/4) r² of section along the 20 mm edge.
    let r = 5.0;
    let f = crate::fillet(&hollow, &[EDGE], r).unwrap();
    assert!(f.validity().is_empty(), "{:?}", f.validity());
    assert_eq!(crate::validation::full_check_findings(&f).unwrap(), None, "r {r}");
    let want = 16000.0 - 8.0 * 16.0 * 8.0 - (1.0 - std::f64::consts::FRAC_PI_4) * r * r * 20.0;
    let v = crate::measure(&f).unwrap().volume;
    assert!((v - want).abs() < 1e-6 * want, "{v} vs {want}");
}
