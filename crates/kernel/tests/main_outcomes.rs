//! What SolidCraft main fixed in solidcore and tested there only, asked of the kernel through this
//! interface: #34720 (cross holes at 60 m), #38344 (a screw along a side face), #38517 (a round on
//! a spring's moved wall), #38305 (a shell under a bulging face), #38212 (a law round that ends at
//! a curved side) and #38105 (a shell where two short walls close up beside each other).
//!
//! The bodies are the smallest with each cause, in numbers of our own, and what is expected is
//! worked out from them here. A volume may be off by [`LINEAR_TOL`] over the body's whole surface,
//! which is what the design tolerance allows.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::indexing_slicing)]

use std::f64::consts::{PI, TAU};

use solidcraft_geom::LINEAR_TOL;
use solidcraft_geom::bspline::NurbsSurface;
use solidcraft_kernel::{
    Body, BoolOp, RadiusSpline, Result, boolean, box_solid, check_kept, cylinder, extrude, fillet, fillet_variable_spline, measure_mass,
    offset_faces, shell, swept_volume,
};
use solidcraft_kernel_api::sweep::SolidMotion;
use solidcraft_kernel_api::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use solidcraft_math::det::DetMath as _;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn region(segs: Vec<Seg2>) -> Region2 {
    Region2 { outer: Loop2 { segs }, holes: Vec::new() }
}

/// The prism over the polygon `at`, from `z` to `z + height`.
fn prism(at: &[[f64; 2]], z: f64, height: f64) -> Body {
    let points: Vec<Vec2> = at.iter().map(|p| Vec2::new(p[0], p[1])).collect();
    extrude(&Plane { origin: v(0.0, 0.0, z), ..Plane::XY }, &[Region2 { outer: Loop2::polygon(&points), holes: Vec::new() }], 0.0, height)
        .unwrap()
        .remove(0)
}

/// `made` is a solid that passes the full check and has the volume `want`, to [`LINEAR_TOL`] over its surface.
fn holds(what: &str, made: Result<Body>, want: f64) -> Body {
    let made = made.unwrap_or_else(|e| panic!("{what}: {e}"));
    check_kept(&made).unwrap_or_else(|e| panic!("{what}: {e}"));
    assert!(!made.is_surface(), "{what}: not a solid");
    let m = measure_mass(&made).unwrap();
    assert!((m.volume - want).abs() <= LINEAR_TOL * m.area, "{what}: volume {} for {want}, area {}", m.volume, m.area);
    made
}

/// The integral of `f` from `a` to `b` by Simpson's rule in `n` steps (even).
fn simpson(f: impl Fn(f64) -> f64, a: f64, b: f64, n: u32) -> f64 {
    let h = (b - a) / f64::from(n);
    let weight = |i: u32| match i {
        0 => 1.0,
        i if i == n => 1.0,
        i if i % 2 == 1 => 4.0,
        _ => 2.0,
    };
    (0..=n).map(|i| weight(i) * f(a + h * f64::from(i))).sum::<f64>() * h / 3.0
}

/// #34720: two holes of radius `r`, one along z and one along y, whose walls overlap by `d` =
/// 0.00002 mm where they cross, cut from a 60 x 40 x 25 block at 1 mm and at 1 m a unit, there also
/// turned and moved far off. Near the crossing the walls stand `d - y²/2r - z²/2r` into each other:
/// a cap over a disc of radius `√(2rd)`, volume `π r d²`. So the holes open into each other through a
/// lens, 0.9 mm across at 60 m, and the block loses `π r² (25 + 40)` less the lens. Eight faces: the
/// block's six and one wall a hole.
///
/// The block can't tell whether the lens was seen, as it is far below what its volume may be off
/// by. Two rods crossed the same way can: they share the lens and nothing else.
#[test]
fn cross_holes_that_overlap_by_a_hair_cut_at_every_scale() {
    let d = 2.0e-5;
    // Turned by the triangles 3-4-5 about z, then 5-12-13 about x.
    let turned = [v(0.6, 4.0 / 13.0, 48.0 / 65.0), v(-0.8, 3.0 / 13.0, 36.0 / 65.0), v(0.0, -12.0 / 13.0, 5.0 / 13.0)];
    let square = [v(1.0, 0.0, 0.0), v(0.0, 1.0, 0.0), v(0.0, 0.0, 1.0)];
    let far = v(100_000.0, -200_000.0, 50_000.0);
    for (what, s, [x, y, z], origin) in [
        ("60 mm", 1.0, square, Vec3::ZERO),
        ("60 m", 1000.0, square, Vec3::ZERO),
        ("60 m, turned", 1000.0, turned, Vec3::ZERO),
        ("60 m, turned and far", 1000.0, turned, far),
    ] {
        let r = 5.0 * s;
        let corners = [Vec2::ZERO, Vec2::new(60.0 * s, 0.0), Vec2::new(60.0 * s, 40.0 * s), Vec2::new(0.0, 40.0 * s)];
        let base = Region2 { outer: Loop2::polygon(&corners), holes: Vec::new() };
        let block = extrude(&Plane { origin, x, y }, &[base], 0.0, 25.0 * s).unwrap().remove(0);
        let down = cylinder(origin + x * (20.0 * s) + y * (20.0 * s), z, r, 25.0 * s).unwrap();
        let along = cylinder(origin + x * (20.0 * s + 2.0 * r - d) + z * (12.5 * s), y, r, 40.0 * s).unwrap();
        let once = boolean(&block, &down, BoolOp::Cut).unwrap().unwrap();
        let made = boolean(&once, &along, BoolOp::Cut).map(|b| b.expect("the block is not used up"));
        let want = 60.0 * 40.0 * 25.0 * s * s * s - PI * r * r * 65.0 * s + PI * r * d * d;
        let made = holds(what, made, want);
        assert_eq!(made.face_count(), 8, "{what}");
    }

    let (r, h) = (5000.0, 25_000.0);
    let up = cylinder(Vec3::ZERO, v(0.0, 0.0, 1.0), r, h).unwrap();
    let across = cylinder(v(2.0 * r - d, -0.5 * h, 0.5 * h), v(0.0, 1.0, 0.0), r, h).unwrap();
    let (rod, lens) = (PI * r * r * h, PI * r * d * d);
    for (op, want, faces) in [(BoolOp::Union, 2.0 * rod - lens, 6), (BoolOp::Cut, rod - lens, 4), (BoolOp::Intersect, lens, 2)] {
        let what = format!("rods, {op:?}");
        let made = holds(&what, boolean(&up, &across, op).map(|b| b.expect("the rods share the lens")), want);
        assert_eq!(made.face_count(), faces, "{what}");
    }
}

/// #38344: a bar screwed half a turn about z, its side on x = 2 reaching `past` beyond y = 0. The
/// screw carries the points of a plane x = 2 along that plane where y = 0, so there it runs along
/// the side, `past` from the corner, and the short piece of edge from there to the corner sweeps a
/// wall that parts from the side very slowly.
///
/// The volume, by layers: the bar is 10 high and rises 40. Its corners (2, past), (2, -6), (6, -6),
/// (6, -1) lie so that every circle about z from radius 2 to √72 meets the section in one arc. At a
/// height the bar passes during a turn of `w`, that arc is `w` longer. All the heights together
/// count the section 10 + 40 times, and `w` over them adds up to 10 π (each angle of the half turn
/// has the bar's 10 mm), so the volume is `50 area + 10 π ∫ρ dρ`, the integral (72 - 4) / 2.
#[test]
fn a_screw_that_runs_along_a_side_near_a_corner_builds() {
    for past in [0.05, 0.01] {
        let bar = prism(&[[2.0, past], [2.0, -6.0], [6.0, -6.0], [6.0, -1.0]], 0.0, 10.0);
        let area = 4.0 * ((6.0 + past) + 5.0) / 2.0;
        let want = 50.0 * area + 10.0 * PI * (72.0 - 4.0) / 2.0;
        let motion = SolidMotion::Screw { point: Vec3::ZERO, axis: v(0.0, 0.0, 1.0), angle: PI, rise: 40.0 };
        holds(&format!("{past} past the foot"), swept_volume(&bar, &motion), want);
    }
}

/// The wall a helicoid leaves when it is moved `by` along its normal, cut by a half-plane through
/// its axis: at what radius and how far up the point stands that comes from radius `q`. The
/// helicoid rises `c` a radian from the half-plane's height 0. Its normal at angle 0 is
/// `(0, -c, q) / w`, `w = √(q² + c²)`, so the moved point is `(q, -by c / w, by q / w)`, and turned
/// back into the half-plane along the screw it rises by `c` for each radian turned.
fn moved_helicoid(q: f64, c: f64, by: f64) -> [f64; 2] {
    let w = (q * q + c * c).sqrt();
    let side = by * c / w;
    [q.det_hypot(side), by * q / w + c * side.det_atan2(q)]
}

/// The radius `q` whose point [`moved_helicoid`] puts at `radius`.
fn moved_from(radius: f64, c: f64, by: f64) -> f64 {
    (0..100).fold(radius, |q, _| (radius * radius - (by * c) * (by * c) / (q * q + c * c)).sqrt())
}

/// #38517: a spring of square wire, 1 x 1 from radius 2 to 3, two turns at a pitch of 3, its top
/// wall moved up by 0.1 and the wall's outer edge rounded by 0.2. The moved wall is a net along the
/// helix, whose knots can come nearly together, and the round's contact runs along them.
///
/// Every step commutes with the screw, so each body is `2 turns 2π ∫ρ dA` over its cut by a
/// half-plane through the axis. The move adds what lies under [`moved_helicoid`]. The round's ball
/// has its centre at radius 3 - 0.2 on the wall moved by 0.1 - 0.2, and touches the round along a
/// circle square to the centre's helix, from the wall's normal to the direction away from the axis;
/// each of its points is turned back into the half-plane along the screw. What the round takes is
/// between that curve, the wall and the cylinder: `∫ρ dA = ∮ρ²/2 dz` round it.
#[test]
fn a_round_on_a_small_springs_moved_wall_builds() {
    let (inner, outer, pitch, turns, by, r) = (2.0, 3.0, 3.0, 2.0, 0.1, 0.2);
    let c = pitch / TAU;
    let wall = |radius: f64| 1.0 + moved_helicoid(moved_from(radius, c, by), c, by)[1];

    let wire = Loop2::polygon(&[Vec2::new(inner, 0.0), Vec2::new(outer, 0.0), Vec2::new(outer, 1.0), Vec2::new(inner, 1.0)]);
    let half_plane = Plane { origin: Vec3::ZERO, x: v(1.0, 0.0, 0.0), y: v(0.0, 0.0, 1.0) };
    let wire = Region2 { outer: wire, holes: Vec::new() };
    let spring = solidcraft_kernel::sweep_helix(&half_plane, &wire, Vec3::ZERO, v(0.0, 0.0, 1.0), pitch, turns);
    let whole = TAU * turns;
    let plain = (outer * outer - inner * inner) / 2.0;
    let spring = holds("the spring", spring, whole * plain);

    // Half a turn on, the wire stands at -x, half a pitch up.
    let moved = offset_faces(&spring, &[v(-2.5, 0.0, 1.0 + pitch / 2.0)], by);
    let grown = plain + simpson(|radius| radius * (wall(radius) - 1.0), inner, outer, 200);
    let moved = holds("its wall moved", moved, whole * grown);

    let q = moved_from(outer - r, c, by - r);
    let w = (q * q + c * c).sqrt();
    let centre = [q, -(by - r) * c / w, 1.0 + (by - r) * q / w];
    let (up, out) = ([0.0, -c / w, q / w], [centre[0] / (outer - r), centre[1] / (outer - r), 0.0]);
    let between = (up[1] * out[1]).det_acos();
    let touch = |t: f64| {
        let (a, b) = (((1.0 - t) * between).det_sin() / between.det_sin(), (t * between).det_sin() / between.det_sin());
        let [x, y, z] = std::array::from_fn(|i| centre[i] + r * (a * up[i] + b * out[i]));
        [x.det_hypot(y), z - c * y.det_atan2(x)]
    };
    let steps = 4000;
    let ball: Vec<[f64; 2]> = (0..=steps).map(|i| touch(f64::from(i) / f64::from(steps))).collect();
    let (on_wall, on_cylinder) = (ball[0], ball[ball.len() - 1]);
    assert!((on_wall[1] - wall(on_wall[0])).abs() < 1e-12 && (on_cylinder[0] - outer).abs() < 1e-12, "{on_wall:?}, {on_cylinder:?}");
    let along_ball: f64 = ball.windows(2).map(|p| (0.5 * (p[0][0] + p[1][0])).det_powi(2) / 2.0 * (p[1][1] - p[0][1])).sum();
    // ∫ρ²/2 dz along the wall, by parts.
    let under_wall = simpson(|radius| radius * wall(radius), on_wall[0], outer, 200);
    let along_wall = outer * outer / 2.0 * wall(outer) - on_wall[0] * on_wall[0] / 2.0 * on_wall[1] - under_wall;
    let down_cylinder = outer * outer / 2.0 * (on_cylinder[1] - wall(outer));
    let taken = (along_wall + down_cylinder - along_ball).abs();

    let edge = v(-outer, 0.0, wall(outer) + pitch / 2.0);
    holds("its edge rounded", fillet(&moved, &[edge], r), whole * (grown - taken));
}

/// #38305: a block 20 x 20 x 4 under a roof that bulges out between its edges, `z = 0.008 x (20 - x)
/// y` up to y = 10 and its mirror image past it: quadratic along x, straight along y but for the
/// ridge at y = 10, where it is 8 high. All four of its edges lie at z = 0, so nothing about them
/// tells of the bulge.
///
/// Closed, with walls of 1, the hollow is what lies 1 or more from every face. Its top over (x, y)
/// is the point 1 in from the roof along the normal there; the foot is found by repeating
/// `foot = (x, y) - slope / √(1 + slope²)`. The ridge is convex, so each half of the hollow is under
/// its own half of the roof.
///
/// The roomiest ball under the ridge's middle touches the floor and both slopes there, which fall 8
/// in 10: `r = (8 + 4) k / (1 + k)`, `k = 1 / √1.64`, 5.26. So walls of 5.4 leave no hollow.
#[test]
fn a_shell_sees_a_roof_that_bulges_out_between_its_edges() {
    let heights = [[0.0, 0.0, 0.0], [0.0, 16.0, 0.0], [0.0, 0.0, 0.0]];
    let net: Vec<Vec3> = (0..3).flat_map(|j| (0..3).map(move |i| (i, j))).map(|(i, j)| v(10.0 * i as f64, 10.0 * j as f64, heights[j][i])).collect();
    let knots = [vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![0.0, 0.0, 0.5, 1.0, 1.0]];
    let roof = NurbsSurface::new([2, 1], knots, &net, &[1.0; 9]).unwrap();
    let mut faces = vec![solidcraft_kernel::nurbs_sheet(&roof).unwrap()];
    let flat = |origin: Vec3, x: Vec3, y: Vec3, height: f64| {
        let corners = [Vec2::ZERO, Vec2::new(20.0, 0.0), Vec2::new(20.0, height), Vec2::new(0.0, height)];
        solidcraft_kernel::patch_region(&Plane { origin, x, y }, &Region2 { outer: Loop2::polygon(&corners), holes: Vec::new() }).unwrap()
    };
    let (x, y, z) = (v(1.0, 0.0, 0.0), v(0.0, 1.0, 0.0), v(0.0, 0.0, 1.0));
    let low = v(0.0, 0.0, -4.0);
    faces.push(flat(low, x, y, 20.0));
    faces.extend([(low, x), (low + y * 20.0, x), (low, y), (low + x * 20.0, y)].map(|(at, along)| flat(at, along, z, 4.0)));
    let block = solidcraft_kernel::stitch(&faces.iter().collect::<Vec<_>>(), LINEAR_TOL);
    // The roof's mean height is 2/3 of its middle's along x and half along y.
    let solid = 20.0 * 20.0 * (4.0 + 8.0 / 3.0);
    let block = holds("the block", block, solid);

    let wall = 1.0;
    let top = |x: f64, y: f64| {
        let (mut a, mut b, mut lean) = (x, y, 1.0);
        for _ in 0..200 {
            let slope = [0.008 * (20.0 - 2.0 * a) * b, 0.008 * a * (20.0 - a)];
            lean = (1.0 + slope[0] * slope[0] + slope[1] * slope[1]).sqrt();
            (a, b) = (x - wall * slope[0] / lean, y - wall * slope[1] / lean);
        }
        0.008 * a * (20.0 - a) * b - wall / lean
    };
    let hollow = 2.0 * simpson(|y| simpson(|x| top(x, y) + 4.0 - wall, wall, 20.0 - wall, 160), wall, 10.0, 160);
    holds("walls of 1", shell(&block, &[], wall), solid - hollow);

    let thick = shell(&block, &[], 5.4);
    assert!(thick.is_err(), "walls of 5.4 leave no room, yet a shell of volume {:?} was made", thick.map(|b| measure_mass(&b).unwrap().volume));
}

/// #38212: a round of a varying radius along a straight edge 20 long, at the foot of a boss and on
/// the floor of a pocket, that ends at corners with curved sides. The radius is 2 at the ends and
/// 1.5 in the middle, `2 - 2t + 2t²`; run on past the edge's ends it soon is many times that, 19.5 at
/// 2.5 lengths, and a round carried on that far was refused.
///
/// The round is the envelope of the balls whose radius the law gives, as our variable fillet has
/// been since decision 2, and as main's test of this case has it. The other reading is a round
/// whose section square to the edge is a circle of the law's radius: scx builds that too when it is
/// asked for it (`LawRound::CrossSection`), and its own test of #38212 does. It would fill 0.014 mm³
/// more here, which this test tells apart.
///
/// The part is 20 long between its corners and 10 wide; its ends are arcs of radius 13 about (∓2, 0),
/// through the corners by the triangle 5-12-13. So at `v` from the edge the end stands at
/// `-2 + √(169 - (5 ± v)²)`, `+` outside the boss and `-` in the pocket. A ball of radius `r(t)`
/// that touches floor and wall has its centre at `(t, r, r)`. A point `(x, v, z)` of the envelope is
/// on the ball, and square to how the ball changes: `x - t + r' (v - r) + r' (z - r) = -r r'`. So
/// `t = x + r' (v + z - r)` and `z = r - √(r² - (v - r)² - (x - t)²)`, repeated until they settle.
/// The volume is `∫∫z dx dv` out to the contact, where `v = r`.
#[test]
fn a_law_round_that_ends_at_curved_sides_builds() {
    let law = |x: f64| {
        let t = (x + 10.0) / 20.0;
        [2.0 - 2.0 * t + 2.0 * t * t, (4.0 * t - 2.0) / 20.0]
    };
    let height = |x: f64, v: f64| {
        let (mut t, mut z) = (x, 0.0);
        for _ in 0..60 {
            let [r, slope] = law(t);
            z = r - (r * r - (v - r) * (v - r) - (x - t) * (x - t)).max(0.0).sqrt();
            let next = x + slope * (v + z - r);
            let settled = (next - t).abs() < 1e-14;
            t = next;
            if settled {
                break;
            }
        }
        if v < law(t)[0] { z } else { 0.0 }
    };
    // Midpoint sums, v = 2.2 s² (no contact is farther out), in which z is smooth at the wall.
    let sum = |side: f64, n: u32| {
        let step = 1.0 / f64::from(n);
        let row = |i: u32| {
            let s = (f64::from(i) + 0.5) * step;
            let v = 2.2 * s * s;
            let end = -2.0 + (169.0 - (5.0 + side * v) * (5.0 + side * v)).sqrt();
            let heights: f64 = (0..n).map(|j| height(end * (2.0 * (f64::from(j) + 0.5) * step - 1.0), v)).sum();
            heights * 2.0 * end * step * 4.4 * s * step
        };
        (0..n).map(row).sum::<f64>()
    };

    let half = 5.0_f64.det_atan2(12.0);
    let part = |z: f64| {
        let outline = region(vec![
            Seg2::Line { a: Vec2::new(-10.0, -5.0), b: Vec2::new(10.0, -5.0) },
            Seg2::Arc { center: Vec2::new(-2.0, 0.0), radius: 13.0, start: -half, sweep: 2.0 * half },
            Seg2::Line { a: Vec2::new(10.0, 5.0), b: Vec2::new(-10.0, 5.0) },
            Seg2::Arc { center: Vec2::new(2.0, 0.0), radius: 13.0, start: PI - half, sweep: 2.0 * half },
        ]);
        extrude(&Plane { origin: v(0.0, 0.0, z), ..Plane::XY }, &[outline], 0.0, 4.0).unwrap().remove(0)
    };
    let plate = box_solid(v(-15.0, -10.0, 0.0), v(15.0, 10.0, 6.0)).unwrap();
    // The outline: the rectangle and two circle segments.
    let area = 200.0 + 169.0 * (2.0 * half - (2.0 * half).det_sin());
    let radius = RadiusSpline { degree: 2, knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], radii: vec![2.0, 1.0, 2.0] };
    for (what, op, z, side) in [("boss", BoolOp::Union, 6.0, 1.0), ("pocket", BoolOp::Cut, 2.0, -1.0)] {
        let sharp = 30.0 * 20.0 * 6.0 + side * 4.0 * area;
        let body = holds(what, boolean(&plate, &part(z), op).map(Option::unwrap), sharp);
        let made = fillet_variable_spline(&body, v(0.0, -5.0, z), v(-10.0, -5.0, z), &radius);
        // Halving the steps quarters the sums' error.
        let (coarse, fine) = (sum(side, 200), sum(side, 400));
        holds(&format!("{what}, rounded"), made, sharp + fine + (fine - coarse) / 3.0);
    }
}

/// #38105: a block 28 x 28 x 20 with two slots at half height, one square to it and one turned by
/// the triangle 3-4-5, hollowed from the top with walls of 2. Between the slots a corner of the
/// block is left at (0, 0), and two of its sides lie beside each other, 1.25 and 1.67 long, both
/// shorter than the walls: both close up in the hollow, and with one of them taken out alone the
/// walls beside it don't meet.
///
/// The hollow is the block's outline moved in by 2, from 2 up, less each slot moved out by 2 to all
/// sides. The first slot is x to 10, y 2 to 12; the second has a corner at (3, 1), 10 along (0.6,
/// 0.8) and 20 along (0.8, -0.6). In the block they are 100, and 250/3 of which 25 is in the first:
/// 475/3 together, 2 high. Moved out by 2, inside the moved outline, the first is 10 x 12, and past
/// it, x from 12, the second is the triangle under `3x + 4y = 73` above y = 2: 29/3 long and 29/4
/// high. So 120 + 841/24 together, 6 high.
#[test]
fn a_shell_closes_up_two_short_walls_beside_each_other() {
    let block = box_solid(Vec3::ZERO, v(28.0, 28.0, 20.0)).unwrap();
    let straight = prism(&[[-10.0, 2.0], [10.0, 2.0], [10.0, 12.0], [-10.0, 12.0]], 6.0, 2.0);
    let turned = prism(&[[3.0, 1.0], [19.0, -11.0], [25.0, -3.0], [9.0, 9.0]], 6.0, 2.0);
    let once = boolean(&block, &straight, BoolOp::Cut).unwrap().unwrap();
    let solid = 28.0 * 28.0 * 20.0 - 2.0 * 475.0 / 3.0;
    let part = holds("the slots", boolean(&once, &turned, BoolOp::Cut).map(Option::unwrap), solid);
    let hollow = 24.0 * 24.0 * 18.0 - 6.0 * (120.0 + 841.0 / 24.0);
    holds("the shell", shell(&part, &[v(14.0, 20.0, 20.0)], 2.0), solid - hollow);
}
