use super::*;

/// The one body's name, volume (within `within` mm³) and number of faces.
#[track_caller]
fn holds(s: &mut Session, when: &str, volume: f64, within: f64) {
    let m = run(s, "inspect.measure", json!({}));
    let bodies = m["bodies"].as_array().unwrap();
    assert!(bodies.len() == 1 && bodies[0]["name"] == "Body1" && bodies[0]["faces"] == 5, "{when}: {m}");
    let got = bodies[0]["volume_mm3"].as_f64().unwrap();
    assert!((got - volume).abs() < within, "{when}: {got} against {volume}");
}

/// A cylinder of radius 100 and height 100 turned `turn` degrees about its own axis, the side past
/// the plane `y + 0.8 z = 70` cut away, and a chamfer of 3.5 on the slanted edge at `x = 95.4`.
fn chamfered(turn: f64) -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.cylinder", json!({"base": [0, 0, 0], "axis": [0, 0, 1], "radius": 100, "height": 100, "operation": "new"}));
    run(&mut s, "solid.move", json!({"bodies": ["Body1"], "axis": [0, 0, 1], "origin": [0, 0, 0], "angle": format!("{turn} deg")}));
    run(&mut s, "sketch.create", json!({"plane": "YZ", "name": "F"}));
    run(&mut s, "sketch.line", json!({"points": [[74, -5], [300, -5], [300, 105], [-14, 105], [74, -5]]}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "solid.extrude", json!({"sketch": "F", "distance": 600, "direction": "symmetric", "operation": "cut"}));
    run(&mut s, "solid.chamfer", json!({"edges": [[95.39392, 30, 50]], "distance": 3.5}));
    s
}

/// What a chamfer of `d` on that edge leaves of the part, worked out from the part's own sizes. At
/// each point `E` of the edge the chamfer is held at `d` along each face, in the plane square to
/// the edge there (scx PF7481, PF8804): `d` straight along the flat, and an arc length of `d` along
/// the cut of that plane through the cylinder. The chamfer's face is the straight lines between the
/// two. The part is summed over heights `z`: a circle cut off at `y = 70 - 0.8 z`, less the corner
/// between that line, the circle and the chamfer's face at that height.
///
/// Its error is under 0.01 mm³, nearly all from the 40 straight steps each corner's curve is drawn
/// in: 20 steps give a volume within 0.03 of it, and the error falls with the square of the steps.
fn left_by_a_chamfer(d: f64, steps: u32) -> f64 {
    const R: f64 = 100.0;
    // Eight-point Gauss: the places in -1..1, each with its weight.
    let half = [
        (0.183_434_642_495_649_8, 0.362_683_783_378_362),
        (0.525_532_409_916_329, 0.313_706_645_877_887_3),
        (0.796_666_477_413_626_7, 0.222_381_034_453_374_5),
        (0.960_289_856_497_536_3, 0.101_228_536_290_376_3),
    ];
    let gauss: Vec<(f64, f64)> = half.iter().flat_map(|&(x, w)| [(-x, w), (x, w)]).collect();
    // Where the chamfer meets the flat and the cylinder, for the edge's point at `y`.
    let rails = |y: f64| {
        let (x, z) = ((R * R - y * y).sqrt(), (70.0 - y) / 0.8);
        // Along the edge, not of unit length: only its direction counts.
        let t = [-y / x, 1.0, -1.25];
        // Along the flat, square to the edge, into the part.
        let e = [t[2] - 0.8 * t[1], 0.8 * t[0], -t[0]];
        let into = d.copysign(-e[0]) / (e[0] * e[0] + e[1] * e[1] + e[2] * e[2]).sqrt();
        let flat = [x + into * e[0], y + into * e[1], z + into * e[2]];
        // The cylinder's points at the angle `a` in the plane through `E` square to the edge, and
        // how far round that curve is from `E`. The part is on the side of smaller `y + 0.8 z`.
        let from = y.det_atan2(x);
        let height = |a: f64| z - ((R * a.det_cos() - x) * t[0] + (R * a.det_sin() - y) * t[1]) / t[2];
        let rise = |a: f64| R * (a.det_sin() * t[0] - a.det_cos() * t[1]) / t[2];
        let way = if R * (from + 1e-5).det_sin() + 0.8 * height(from + 1e-5) < 70.0 { 1.0 } else { -1.0 };
        let speed = |a: f64| (R * R + rise(a) * rise(a)).sqrt();
        let round = |u: f64| gauss.iter().map(|&(p, w)| 0.5 * w * u * speed(from + way * u * 0.5 * (p + 1.0))).sum::<f64>();
        let turn = root(|u| round(u) - d, d / R / 1.5, d / R);
        let a = from + way * turn;
        (flat, [R * a.det_cos(), R * a.det_sin(), height(a)])
    };
    let slice = |z: f64| {
        let cut = 70.0 - 0.8 * z;
        let edge = [(R * R - cut * cut).sqrt(), cut];
        let mut corner = vec![edge];
        for k in 0..=steps {
            let q = f64::from(k) / f64::from(steps);
            let at = |y: f64| {
                let (a, b) = rails(y);
                [0, 1, 2].map(|i| (1.0 - q) * a[i] + q * b[i])
            };
            let [x, y, _] = at(root(|y| at(y)[2] - z, cut, cut + 0.5));
            corner.push([x, y]);
        }
        let last = corner[corner.len() - 1];
        let next = corner.iter().cycle().skip(1);
        let straight = 0.5 * corner.iter().zip(next).map(|(a, b)| a[0] * b[1] - b[0] * a[1]).sum::<f64>().abs();
        let turn = (last[1].det_atan2(last[0]) - edge[1].det_atan2(edge[0])).abs();
        let whole = R * R * (std::f64::consts::FRAC_PI_2 + (cut / R).det_asin()) + cut * edge[0];
        whole - straight - 0.5 * R * R * (turn - turn.det_sin())
    };
    let places = (0..8).flat_map(|band| gauss.iter().map(move |&(p, w)| (12.5 * (f64::from(band) + 0.5 * (p + 1.0)), 6.25 * w)));
    places.map(|(z, w)| w * slice(z)).sum()
}

/// Where `f`, nearly straight between `a` and `b`, is zero.
fn root(f: impl Fn(f64) -> f64, a: f64, b: f64) -> f64 {
    let (mut a, mut b) = (a, b);
    let (mut fa, mut fb) = (f(a), f(b));
    for _ in 0..12 {
        if fa == fb || fb.abs() < 1e-13 {
            break;
        }
        (a, b, fa) = (b, b - fb * (b - a) / (fb - fa), fb);
        fb = f(b);
    }
    b
}

/// #36895: `chamfer-on-a-slanted-flat-beside-a-seam-0.69.0.sc`, saved by SolidCraft 0.69.0, is
/// [`chamfered`] with a turn of 217 degrees, which puts the cylinder's seam across the edges beside
/// the chamfered one. The turn leaves the part as it is, but there 0.69.0's chamfer took 919.690 of
/// it, where it took 773.958 at a turn of 35, whose seam is in the part cut away. Held at 3.5 along
/// each face it takes 780.415.
///
/// The design opens as saved, the note says Body1 came out differently, and Undo shows the chamfer
/// of the size asked for, which the part also gets at a turn of 35.
///
/// Test change: main's test wants 2143595.471 for both, the volume 0.69.0 made at a turn of 35,
/// which is 6.456 more than a chamfer of 3.5 leaves by either way to measure it (along the
/// cylinder, or straight across, 0.02 apart). scx holds the distance along each face at every point
/// of the edge (PF7481, PF8804), and [`left_by_a_chamfer`] works that volume out. Allowed off it:
/// 1e-6 mm over the part's 103277 mm² of faces, and the sum's own 0.01.
#[test]
fn a_chamfer_0_69_0_made_too_wide_beside_a_seam_gets_its_size() {
    let want = left_by_a_chamfer(3.5, 40);
    assert!((want - left_by_a_chamfer(3.5, 20)).abs() < 0.03, "the sum's error is as small as said: {want}");
    let within = 1e-6 * 103_277.0 + 0.01;
    let saved = 2143449.740029117;
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures/chamfer-on-a-slanted-flat-beside-a-seam-0.69.0.sc");
    let mut s = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut s, "doc.open", json!({"path": path}));
    holds(&mut s, "shown as saved", saved, 1e-3);
    let said = s.settle_recheck(true).join(" ");
    assert!(said.contains("Body1 came out differently"), "{said}");
    holds(&mut s, "kept as saved", saved, 1e-3);
    run(&mut s, "edit.undo", json!({}));
    assert!(s.model.results.iter().all(|r| r.error.is_none()), "{:?}", s.model.results);
    holds(&mut s, "rebuilt", want, within);
    holds(&mut chamfered(35.0), "turned 35", want, within);
}
