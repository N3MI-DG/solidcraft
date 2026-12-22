//! #1080: fillets and chamfers that would run past the faces beside their edge. A convex blend
//! running over a face's far edge into a pocket or a hole (a cliff) is built as if its faces went
//! on and what it removes is cut from the body, so it never bridges the opening (the owner's
//! blend-overflow decision, 237f0ae74); equal blends that cross each other on a face between
//! parallel sides build a ridge or a pointed arch (decision 39, rule B); blends genuinely too
//! large are refused, and the largest size that fits is found by searching
//! ([`crate::fillet_max`], [`crate::chamfer_max`]).

use solidcraft_math::det::DetMath;
use solidcraft_values::Vec3;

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

/// What a chamfer `d` takes off the rim of a ball's pocket of radius `r` centred in a plate's
/// top, `gap` from the plate's side. At the depth `z` the chamfer's cone has the radius `r + d`
/// on the top falling to `r cos(t)` at `r sin(t)`, `d` from the rim round the ball's meridian
/// (`t = d / r`), and the ball `sqrt(r² − z²)`: their discs, both cut off at the side, summed
/// over the depth by Simpson's rule.
/// Test change (decision 99, scx PF5783): the foot on the ball is `d` along its meridian,
/// the section square to the rim, not the chord `d` (`t = 2 asin(d / 2r)`, the pin's law); the
/// foot on the plate's top is `d` from the rim in either law. Ball 5, 4 from the side: chamfer
/// 2.3 takes off 62.876847 mm³ (63.293350 with the chord), 3.1 109.668750 (110.738169).
fn open_pocket_chamfer(r: f64, gap: f64, d: f64) -> f64 {
    let disc = |rho: f64| {
        let past = if rho > gap { rho * rho * (gap / rho).det_acos() - gap * (rho * rho - gap * gap).sqrt() } else { 0.0 };
        std::f64::consts::PI * rho * rho - past
    };
    let (sin, cos) = (d / r).det_sin_cos();
    let n = 20_000;
    let step = r * sin / f64::from(n);
    (0..=n)
        .map(|i| {
            let weight = if i == 0 || i == n {
                1.0
            } else if i % 2 == 1 {
                4.0
            } else {
                2.0
            };
            let z = step * f64::from(i);
            let cone = r + d + (r * cos - r - d) * z / (r * sin);
            weight * step / 3.0 * (disc(cone) - disc((r * r - z * z).sqrt()))
        })
        .sum()
}

/// A plate 60 × 40 × 20 with a ball's pocket in its top, `gap` from each side of it in turn,
/// the rim chamfered at each of `sizes`: every one is a valid solid with as many faces as a
/// chamfer of 1, and takes off the closed form ([`open_pocket_chamfer`]).
fn chamfers_of_an_open_pocket(r: f64, gap: f64, sizes: &[f64]) {
    let plate = box_solid(Vec3::new(-30.0, -20.0, 0.0), Vec3::new(30.0, 20.0, 20.0)).unwrap();
    for (x, y) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
        let c = Vec3::new(x * (30.0 - gap), y * (20.0 - gap), 20.0);
        let pocketed = boolean(&plate, &crate::build::sphere(c, r).unwrap(), BoolOp::Cut).unwrap().unwrap();
        // a pick every 20 degrees takes each of the arcs the rim is split into
        let rim: Vec<Vec3> = (0..18)
            .map(|i| {
                let (sin, cos) = (f64::from(i) * 20.0 + 7.0).to_radians().det_sin_cos();
                c + Vec3::new(r * cos, r * sin, 0.0)
            })
            .filter(|p| p.x.abs() < 30.0 && p.y.abs() < 20.0)
            .collect();
        let faces = crate::chamfer(&pocketed, &rim, 1.0).unwrap().face_count();
        let before = crate::measure(&pocketed).unwrap().volume;
        for &d in sizes {
            let case = format!("ball {r}, {gap} from the side at ({x}, {y}), chamfer {d}");
            let b = crate::chamfer(&pocketed, &rim, d).unwrap_or_else(|e| panic!("{case}: {e}"));
            assert!(b.validity().is_empty(), "{case}: {:?}", b.validity());
            let (v, want) = (crate::measure(&b).unwrap().volume, before - open_pocket_chamfer(r, gap, d));
            assert!((v - want).abs() < 1e-5, "{case}: {v} vs {want}");
            assert_eq!(b.face_count(), faces, "{case}");
        }
    }
}

/// #32020: the rim of a ball's pocket that opens through a plate's side, chamfered so wide that
/// the chamfer's edge on the ball no longer reaches the side while the ball still does. The
/// chamfer takes the whole edge between the ball and the side; a thin piece of wall stayed, or
/// one of no thickness, between two flat faces at the side.
/// Test change (decision 99, scx PF5783): each foot on the ball is `d` along its meridian,
/// not the chord `d` ([`open_pocket_chamfer`]). Which sizes leave the chamfer's edge on the ball
/// short of the side (`r cos t < gap`) is the same in either law for every size here.
#[test]
fn a_chamfer_past_a_ball_pocket_s_opening_leaves_no_wall_in_it() {
    chamfers_of_an_open_pocket(5.0, 4.0, &[3.1, 3.3, 3.5, 3.8]);
    chamfers_of_an_open_pocket(6.0, 4.8, &[4.2]);
    chamfers_of_an_open_pocket(10.0, 8.0, &[7.0, 7.5]);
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

/// A round that cuts through the wall above a closed cavity opens into it. The 40 × 20 × 20
/// block's cavity (x 30 to 38, y 2 to 18, z 10 to 18) has its corner edge 2 mm in from both faces
/// of the top edge at x = 40: in the section the round's centre is at (40 − r, 20 − r), and its arc
/// reaches the corner (38, 18) where (r − 2)² · 2 = r², r = 4 + 2√2 ≈ 6.83.
///
/// R 5 stays clear of it and removes (1 − π/4) r² of section along the 20 mm edge. R 7 passes it:
/// from its centre (33, 13) the cavity's corner is at (5, 5), 0.07 outside the arc, so of the
/// section the round removes, the part x, y <= 5 outside the circle is cavity already, along the
/// cavity's 16 mm: ∫ (5 − √(49 − x²)) dx over [√24, 5] = 5 (5 − √24) − (49/2) (asin(5/7) −
/// asin(√24/7)), the terms x √(49 − x²) / 2 at both ends being equal.
#[test]
fn a_round_through_the_wall_into_a_cavity_opens_into_it() {
    let b = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 20.0, 20.0)).unwrap();
    let hollow = cut(&b, [30.0, 2.0, 10.0], [38.0, 18.0, 18.0]);
    let root = 24f64.sqrt();
    let over = 5.0 * (5.0 - root) - 24.5 * ((5.0f64 / 7.0).det_asin() - (root / 7.0).det_asin());
    for (r, open) in [(5.0, 0.0), (7.0, over * 16.0)] {
        let f = crate::fillet(&hollow, &[EDGE], r).unwrap();
        assert!(f.validity().is_empty(), "{r}: {:?}", f.validity());
        let want = 16000.0 - 8.0 * 16.0 * 8.0 - ((1.0 - std::f64::consts::FRAC_PI_4) * r * r * 20.0 - open);
        let v = crate::measure(&f).unwrap().volume;
        // well under what the opening gives back at R 7, 0.081 mm³
        assert!((v - want).abs() < 1e-6, "{r}: {v} vs {want}");
    }
}

/// A chamfer that cuts through the wall above the same cavity opens into it. With u and v the
/// distances in from the two faces of the edge, a chamfer of c takes u + v <= c, c² / 2 of section
/// along the 20 mm edge; the cavity (16 mm long) is u, v >= 2 there, its corner edge at u + v = 4.
/// 3 stays clear of it; 6 passes it by the triangle (6 − 4)² / 2 = 2, which was cavity already.
#[test]
fn a_chamfer_through_the_wall_into_a_cavity_opens_into_it() {
    let b = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 20.0, 20.0)).unwrap();
    let hollow = cut(&b, [30.0, 2.0, 10.0], [38.0, 18.0, 18.0]);
    for (c, open) in [(3.0, 0.0), (6.0, 2.0 * 16.0)] {
        let f = crate::chamfer(&hollow, &[EDGE], c).unwrap();
        assert!(f.validity().is_empty(), "{c}: {:?}", f.validity());
        let want = 16000.0 - 8.0 * 16.0 * 8.0 - (0.5 * c * c * 20.0 - open);
        let v = crate::measure(&f).unwrap().volume;
        assert!((v - want).abs() < 1e-6, "{c}: {v} vs {want}");
    }
}

/// The same r 7 round where the caller keeps cavities closed ([`crate::with_voids_kept`], as a
/// reduced or tapered blend does): refused, naming the largest radius that stays clear and where
/// the round would open the cavity.
#[test]
fn a_round_that_would_open_a_cavity_kept_closed_names_the_radius_that_stays_clear() {
    let b = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 20.0, 20.0)).unwrap();
    let hollow = cut(&b, [30.0, 2.0, 10.0], [38.0, 18.0, 18.0]);
    // Test change (round 26, solidcorex step 4: outcomes, not words; 42c2a33b10 had re-pinned
    // this to the pin's wording): the refusal is the TooLarge kind, read from the typed error.
    let e = crate::with_voids_kept(|| crate::fillet(&hollow, &[EDGE], 7.0)).unwrap_err();
    assert!(matches!(e.peeled(), KernelError::TooLarge(_)), "{e}");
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

/// A chamfer at the foot of a ring standing on a plate (major radius 17, minor 3, its centre on
/// the plate's top). In the section (rho, z) the tube is the circle about (17, 0) of radius 3, the
/// plate's foot P = (20 + d, 0) and the tube's foot Q at d round the tube from E = (20, 0):
/// t = d / 3, Q = (17 + 3 cos t, 3 sin t). Up to d = 3.1961 the line PQ clears the tube (there it
/// touches it at Q: (P − Q)·(Q − (17, 0)) = 0); from there to the tube's top, 3π/2 = 4.71239 mm
/// round it from the edge, it enters the tube before Q and the chamfer is built to the feet
/// asked, the tube's sliver above its line taken off. Past the top there is no chamfer on the
/// tube's curve: refused, and the largest that fits named just short of the top.
///
/// Test change (decision 99, scx PF5783): the tube's foot is `d` round the tube, not the chord
/// `d` (cos t = 1 − d²/18, the pin's law, which reached the top at 3√2 = 4.24264 and touched at
/// 3). What the chamfer adds, the tube's sliver taken off included, is 2π ∫∫ rho dA over the
/// loop E → P → Q → (round the tube) → E, a lobe the line cuts off the tube counting negative; by
/// Green's theorem 2π ∮ rho²/2 dz: nothing on E P; on P Q, rho = P + s (Q − P), z = s Q_z,
/// `Q_z (P² + P (Q − P) + (Q − P)²/3) / 2` in rho; round the tube from Q back to E,
/// −(F(t) − F(0)) with F(θ) = 3/2 (289 sin θ + 102 (θ/2 + sin 2θ/4) + 9 (sin θ − sin³θ/3)).
/// With the chord's t this gives the 517.168111233 asserted before (51027.217584600); with
/// t = 4/3 it is 558.931016695, so 51068.980490061 in all, and at 4.3 (t = 1.43333, past the
/// chord's top) 588.790363441, 51098.839836808. The body before is the plate's 49000 and the
/// ring's upper half π² 153 = 1510.049473367.
#[test]
fn a_chamfer_short_of_a_ring_s_top_builds_to_its_feet_and_past_it_names_the_one_that_fits() {
    let plate = box_solid(Vec3::new(-35.0, -35.0, -10.0), Vec3::new(35.0, 35.0, 0.0)).unwrap();
    let ring = crate::build::torus(Vec3::ZERO, 17.0, 3.0).unwrap();
    let body = boolean(&plate, &ring, BoolOp::Union).unwrap().unwrap();
    let edge = [Vec3::new(20.0, 0.0, 0.0)];
    // Test change (PF5488 from scx PF5476; scx PF4599/PF4822, as SolidCraft's own 5.5 and 12 mm
    // boss chamfer): 4 mm builds to its feet. The body is 50510.049473367 before; the chamfer adds
    // 2π ∫∫ rho dA over the section above, the tube's sliver above the line PQ taken off. The pin
    // (solidcore 3c52d2d4a3) refuses 3.01 to 4.24 as its solver fails (scx docs/12
    // chamfer-line-through-bending-face-solver-fails), which is where the 3 mm asserted here before
    // came from; it builds the same shape on the boss. Since PF5783 (decision 99) 4 and 4.3 are both
    // short of the top, 3π/2, and build: 51068.980490061 and 51098.839836808 (see above).
    for (d, want) in [(4.0, 51068.980490061), (4.3, 51098.839836808)] {
        let built = crate::chamfer(&body, &edge, d).unwrap_or_else(|e| panic!("{d}: {e}"));
        assert_eq!(built.shell_count(), 1, "{d}");
        assert!(built.validity().is_empty(), "{d}: {:?}", built.validity());
        let v = crate::measure(&built).unwrap().volume;
        assert!((v - want).abs() <= 1e-9 * want, "{d}: {v} vs {want}");
    }
    // Past the tube's top: refused (#31445: there it once built at another size than the one
    // asked), the largest that fits named below 3π/2 = 4.71239 (to three significant digits, 4.71).
    let top = 1.5 * std::f64::consts::PI;
    for d in [5.0, 6.0, 7.0] {
        assert!(crate::chamfer(&body, &edge, d).is_err(), "{d}");
        let fit = crate::chamfer_max(&body, &edge, d).unwrap().map(|x| x.0);
        assert!(fit.is_some_and(|f| (4.71..top).contains(&f)), "{d}: {fit:?}");
    }
}
