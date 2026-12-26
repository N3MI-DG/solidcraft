use super::*;
use solidcraft_derive::json;

/// What the fillet of 3.672 at the wall's foot, 40 long, adds over the tube with its two bores, and
/// what stands above the floor within 0.6 of the tube's axis afterwards. The wall goes 4.8 out for
/// each 12 up; the tube's axis is 1.8487 from the foot. The fillet covers the tube's ring and leaves
/// both bores open, and what of the tip stands out of it stays (behaviour decision 170).
fn fillet_over_the_tube(tube: f64, bore: f64, tip: f64) -> [f64; 2] {
    // `turn` is what the fillet's arc turns through, and `reach` is how far from the foot it
    // touches the floor
    let r = 3.672_f64;
    let slope = (4.8_f64 * 4.8 + 12.0 * 12.0).sqrt();
    let turn = (4.8 / slope).det_acos();
    let reach = r * (12.0 / slope) / (1.0 + 4.8 / slope);
    let section = reach * r - r * r * turn / 2.0;
    // the fillet's height over the floor, `y` from the foot
    let fill = |y: f64| if y < reach { r - (r * r - (reach - y) * (reach - y)).sqrt() } else { 0.0 };
    // `height` over the circle of `radius` round the tube's axis, in strips along the wall
    let over = |radius: f64, height: &dyn Fn(f64) -> f64| -> f64 {
        let strips = 20_000_u32;
        (0..strips)
            .map(|i| {
                let across = radius * (2.0 * (f64::from(i) + 0.5) / f64::from(strips) - 1.0);
                height(1.8487 + across) * 2.0 * (radius * radius - across * across).sqrt() * 2.0 * radius / f64::from(strips)
            })
            .sum()
    };
    let ring = |radius: f64, height: &dyn Fn(f64) -> f64| over(radius, height) - 2.0 * over(bore, height);
    let own = ring(tube, &|y| fill(y).min(tip));
    [40.0 * section - 2.0 * over(bore, &fill) - own, ring(0.6, &|y| fill(y).max(tip))]
}

/// A block with a wall that leans over its floor, and a tube on the floor beside the wall's foot
/// whose tip pokes 0.0544 out of the floor, with two bores right through the part. A fillet of
/// 3.672 along the foot runs over the tube: it covers the tube's ring, and both bores stay open.
/// Built with the wall carried on past its foot, the fillet once filled both bores from there up to
/// the floor, 1.03 mm³ of it.
///
/// Test change: main (#38336) leaves the ring open too and adds 44.07919 mm³. By behaviour decision
/// 170 the fillet covers it and adds 44.11619, by [`fillet_over_the_tube`]; scx c1155d612a builds
/// that (PF8695, PF8899).
#[test]
fn a_fillet_over_a_tube_leaves_nothing_in_its_bores() {
    let mut s = Session::default();
    run(&mut s, "sketch.create", json!({"plane": "YZ", "name": "S"}));
    run(&mut s, "sketch.line", json!({"points": [[-30, 0], [0, 0], [0, 22], [-5.2, 22], [-10, 10], [-30, 10]], "closed": true}));
    run(&mut s, "solid.extrude", json!({"sketch": "S", "distance": 40, "body_name": "B"}));
    let (tube, bore, tip) = (0.628_f64, 0.1884_f64, 0.0544);
    run(
        &mut s,
        "solid.cylinder",
        json!({"radius": tube, "height": 1.0 + tip, "base": [8.7405, -11.8487, 9], "axis": [0, 0, 1], "operation": "join"}),
    );
    for x in [8.4265, 9.0545] {
        run(&mut s, "solid.cylinder", json!({"radius": bore, "height": 65, "base": [x, -11.8487, -5], "axis": [0, 0, 1], "operation": "cut"}));
    }
    // the block's section by its corners is 391.2 mm², and the bores run from its underside to the
    // tube's top
    let bores = 2.0 * PI * bore * bore;
    let before = 391.2 * 40.0 + PI * tube * tube * tip - bores * (10.0 + tip);
    let built = volume(&mut s);
    assert!((built - before).abs() < 1e-5, "{built} against {before}");

    run(&mut s, "solid.fillet", json!({"edges": [[3, -10, 10]], "radius": 3.672}));
    let [added, above] = fillet_over_the_tube(tube, bore, tip);
    let expected = before + added;
    let filleted = volume(&mut s);
    assert!((filleted - expected).abs() < 1e-5, "{filleted} against {expected}");

    // only what is inside a column of 0.6 around the tube's axis, which holds both bores: the block,
    // the tube's tip and the fillet over it, less the bores, so nothing in them
    run(&mut s, "solid.cylinder", json!({"radius": 0.6, "height": 13, "base": [8.7405, -11.8487, -1], "axis": [0, 0, 1], "operation": "intersect"}));
    let (inside, column) = (volume(&mut s), (PI * 0.36 - bores) * 10.0 + above);
    assert!((inside - column).abs() < 1e-6, "{inside} against {column}");
}

/// What a chamfer of `d` along a wall's foot, 40 long, adds over a tube whose bore stays open: the wall leans
/// over the floor, 3 up for each 1 out, and the tube, of radius 0.5 with a bore of 0.25, stands 0.2 above
/// the floor, its axis 1 from the foot. The chamfer's wedge less the bore's column through it and the ring
/// that was there.
fn chamfer_over_a_tube(d: f64) -> f64 {
    let slope = 3.0 / 10.0_f64.sqrt();
    let strips = 20_000_u32;
    // what the chamfer's wedge holds above `floor` within `r` of the tube's axis, in strips across it
    let column = |r: f64, floor: f64| -> f64 {
        (0..strips)
            .map(|i| {
                let across = r * (2.0 * (f64::from(i) + 0.5) / f64::from(strips) - 1.0);
                let y = 1.0 - across;
                let top = (3.0 * y).min((d - y) * d * slope / (d - d / 10.0_f64.sqrt()));
                2.0 * (r * r - across * across).sqrt() * (top - floor).max(0.0) * 2.0 * r / f64::from(strips)
            })
            .sum()
    };
    let own = (column(0.5, 0.0) - column(0.25, 0.0)) - (column(0.5, 0.2) - column(0.25, 0.2));
    0.5 * d * d * slope * 40.0 - column(0.25, 0.0) - own
}

/// A block under a wall that leans over its floor, 3 up for each 1 out, and a tube of radius 0.5 standing 0.2
/// above the floor, 1 from the wall's foot, with a bore of radius 0.25 through the part. A chamfer along
/// the foot covers the tube's ring and leaves the bore open (behaviour decision 170), or it is refused.
/// Built with the floor carried on under it, which closes the bore's mouth, it left the ring out and
/// came out short with nothing said: 168.866 mm³ for 170.127 at 3.
#[test]
fn a_chamfer_over_a_tube_is_never_built_short() {
    for d in [3.0, 4.0] {
        let mut s = Session::default();
        run(&mut s, "sketch.create", json!({"plane": "YZ", "name": "S"}));
        run(&mut s, "sketch.line", json!({"points": [[-20, -5], [15, -5], [15, 12], [-4, 12], [0, 0], [-20, 0]], "closed": true}));
        run(&mut s, "solid.extrude", json!({"sketch": "S", "distance": 40, "body_name": "B"}));
        run(&mut s, "solid.cylinder", json!({"base": [20, -1, -1], "axis": [0, 0, 1], "radius": 0.5, "height": 1.2, "operation": "join"}));
        run(&mut s, "solid.cylinder", json!({"base": [20, -1, -5], "axis": [0, 0, 1], "radius": 0.25, "height": 30, "operation": "cut"}));
        let before = volume(&mut s);
        let want = chamfer_over_a_tube(d);
        match s.execute("solid.chamfer", &json!({"edges": [[5, 0, 0]], "distance": d})) {
            Ok(_) => assert!((volume(&mut s) - before - want).abs() < 1e-4, "{d}: {} for {want}", volume(&mut s) - before),
            Err(_) => assert!((volume(&mut s) - before).abs() < 1e-9, "{d}: the part is as it was"),
        }
    }
}

/// A wall leaning 50° over a floor, and a hole right through the floor whose cut ends 1 above it,
/// so it nicks the wall too. A chamfer of 2 along the wall's foot runs over the hole and keeps it
/// open: the chamfer adds its own triangle less the hole's column through it. While it is built,
/// material reaches below the floor and is trimmed off again, which is no reason to refuse it.
#[test]
fn a_chamfer_over_a_hole_that_nicks_the_wall_is_built() {
    let mut s = Session::default();
    let lean = 50_f64.to_radians();
    let top = [-10.0 * lean.det_cos(), 10.0 * lean.det_sin()];
    run(&mut s, "sketch.create", json!({"plane": "YZ", "name": "S"}));
    run(&mut s, "sketch.line", json!({"points": [[-25, -12], [25, -12], [25, top[1]], top, [0, 0], [-25, 0]], "closed": true}));
    run(&mut s, "solid.extrude", json!({"sketch": "S", "distance": 30, "body_name": "B"}));
    run(&mut s, "solid.cylinder", json!({"radius": 0.5, "height": 15, "base": [12, -1.25, -14], "axis": [0, 0, 1], "operation": "cut"}));
    let before = volume(&mut s);
    run(&mut s, "solid.chamfer", json!({"edges": [[3, 0, 0]], "distance": 2}));
    // the hole's column in strips across it, each `y` from the foot: up to the wall, or to the
    // chamfer, whichever is lower
    let strips = 20_000_u32;
    let column: f64 = (0..strips)
        .map(|i| {
            let across = (f64::from(i) + 0.5) / f64::from(strips) - 0.5;
            let y = 1.25 - across;
            let height = (y * lean.det_tan()).min((2.0 - y) * lean.det_sin() / (1.0 - lean.det_cos()));
            2.0 * (0.25 - across * across).sqrt() * height / f64::from(strips)
        })
        .sum();
    let added = volume(&mut s) - before;
    let expected = 0.5 * 2.0 * 2.0 * lean.det_sin() * 30.0 - column;
    assert!((added - expected).abs() < 1e-4, "{added} against {expected}");
}

/// `chamfer-filled-tube-bore-0.70.0.sc`, saved by SolidCraft 0.70.0 (`solidcraft-cli run --save`):
/// the block under a wall that leans over its floor, with a tube of radius 0.5 standing 0.2 above
/// the floor, a bore of radius 0.25 from 5 below the floor up through the wall, and a chamfer of
/// 3, which filled the bore under the floor with no error. Opened, it is shown as saved. The
/// rebuild says it came out differently and keeps the saved one. Undo shows the rebuild.
///
/// Test change: the rebuilt chamfer was refused, and is built since scx c1155d612a (PF8899): it covers
/// the tube's ring and leaves the bore open (behaviour decision 170), by [`chamfer_over_a_tube`].
#[test]
fn a_chamfer_0_70_0_filled_a_bore_with_says_so_when_opened() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures/chamfer-filled-tube-bore-0.70.0.sc");
    let mut s = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut s, "doc.open", json!({"path": path}));
    let saved = volume(&mut s);
    // the block and its wall, 444 mm² in section, with the tube and less the bore: 5 of it below
    // the floor, 0.2 in the tube, and from where it meets the wall (3 up for each 1 out, at its
    // axis) to the top
    let (bore, tube) = (PI * 0.0625, PI * 0.25 * 0.2);
    let before = 444.0 * 40.0 + tube - bore * (5.0 + 0.2 + 12.0 - 3.0);
    assert!(saved - before > 150.0, "saved with its chamfer: {saved} against {before}");
    let said = s.settle_recheck(true).join(" ");
    assert!(said.contains("came out differently"), "{said}");
    assert!((volume(&mut s) - saved).abs() < 1e-9, "kept as saved");
    run(&mut s, "edit.undo", json!({}));
    let errors: Vec<&String> = s.model.results.iter().filter_map(|r| r.error.as_ref()).collect();
    assert!(errors.is_empty(), "the chamfer is built: {errors:?}");
    let (rebuilt, want) = (volume(&mut s), before + chamfer_over_a_tube(3.0));
    assert!((rebuilt - want).abs() < 1e-4, "{rebuilt} against {want}");
}

/// The step's wall is `h` high and stands `w` back from the block's front, and both its long edges
/// are rounded by `r` at once, 2 `r` being more than `h`: the top edge's round takes the wall's
/// upper part away, and the round at its foot rolls onto that round, behind the wall's plane. The
/// two circles touch halfway up, their centres 2 `r` apart. The foot's round runs past the block's
/// front, which cuts it off. SolidCraft 0.70.0 built these; main refused them for the material
/// behind the wall's plane.
#[test]
fn both_edges_of_a_low_step_are_rounded_where_the_rounds_meet() {
    for (w, h, r) in [(1.742_f64, 7.558_f64, 4.355_f64), (2.409, 6.598, 4.818)] {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 30, "width": 20, "height": 10, "body_name": "A"}));
        run(&mut s, "solid.box", json!({"corner": [0, w, 10], "length": 30, "width": 20.0 - w, "height": h, "operation": "join", "targets": ["A"]}));
        run(&mut s, "solid.fillet", json!({"edges": [[5, w, 10], [5, w, 10.0 + h]], "radius": r}));
        // the section over the floor in strips up the wall: where its front is, `y` from the
        // block's front
        let square = |x: f64| x * x;
        let top = w + r;
        let foot = top - (square(2.0 * r) - square(h - 2.0 * r)).sqrt();
        let strips = 200_000_u32;
        let section: f64 = (0..strips)
            .map(|i| {
                let z = h * (f64::from(i) + 0.5) / f64::from(strips);
                let front = if z < h / 2.0 { foot + (square(r) - square(z - r)).sqrt() } else { top - (square(r) - square(z - (h - r))).sqrt() };
                (20.0 - front.max(0.0)) * h / f64::from(strips)
            })
            .sum();
        let expected = 30.0 * (200.0 + section);
        let built = volume(&mut s);
        assert!((built - expected).abs() < 1e-3, "{built} against {expected}");
    }
}

/// The part of [`a_fillet_over_a_tube_leaves_nothing_in_its_bores`] with the wall's top edge
/// rounded by 3 first, so that the wall runs on into a face that turns back. The fillet over the
/// tube at the wall's foot adds what it adds there without that round: it covers the tube's ring and
/// both bores stay open.
///
/// Test change: main (#38410) leaves the ring open too; here the fillet covers it (behaviour decision
/// 170, [`fillet_over_the_tube`]).
#[test]
fn a_round_on_the_wall_s_top_does_not_let_the_bores_be_filled() {
    let mut s = Session::default();
    run(&mut s, "sketch.create", json!({"plane": "YZ", "name": "S"}));
    run(&mut s, "sketch.line", json!({"points": [[-30, 0], [0, 0], [0, 22], [-5.2, 22], [-10, 10], [-30, 10]], "closed": true}));
    run(&mut s, "solid.extrude", json!({"sketch": "S", "distance": 40, "body_name": "B"}));
    run(&mut s, "solid.fillet", json!({"edges": [[3, -5.2, 22]], "radius": 3}));
    let (tube, bore, tip) = (0.628_f64, 0.1884_f64, 0.0544);
    run(
        &mut s,
        "solid.cylinder",
        json!({"radius": tube, "height": 1.0 + tip, "base": [8.7405, -11.8487, 9], "axis": [0, 0, 1], "operation": "join"}),
    );
    for x in [8.4265, 9.0545] {
        run(&mut s, "solid.cylinder", json!({"radius": bore, "height": 65, "base": [x, -11.8487, -5], "axis": [0, 0, 1], "operation": "cut"}));
    }
    // the wall goes 4.8 out for each 12 up, so the round at its top and the fillet at its foot turn
    // through the same angle, `turn`, and touch the two faces `half` times their radius from the edge
    let slope = (4.8_f64 * 4.8 + 12.0 * 12.0).sqrt();
    let turn = (4.8 / slope).det_acos();
    let half = (12.0 / slope) / (1.0 + 4.8 / slope);
    let bores = 2.0 * PI * bore * bore;
    let before = (391.2 - 9.0 * (half - turn / 2.0)) * 40.0 + PI * tube * tube * tip - bores * (10.0 + tip);
    let built = volume(&mut s);
    assert!((built - before).abs() < 1e-5, "{built} against {before}");

    run(&mut s, "solid.fillet", json!({"edges": [[3, -10, 10]], "radius": 3.672}));
    let [added, above] = fillet_over_the_tube(tube, bore, tip);
    let expected = before + added;
    let filleted = volume(&mut s);
    assert!((filleted - expected).abs() < 1e-5, "{filleted} against {expected}");

    // inside a column of 0.6 around the tube's axis, which holds both bores: the block, the tube's
    // tip and the fillet over it, less the bores
    run(&mut s, "solid.cylinder", json!({"radius": 0.6, "height": 13, "base": [8.7405, -11.8487, -1], "axis": [0, 0, 1], "operation": "intersect"}));
    let (inside, column) = (volume(&mut s), (PI * 0.36 - bores) * 10.0 + above);
    assert!((inside - column).abs() < 1e-6, "{inside} against {column}");
}
