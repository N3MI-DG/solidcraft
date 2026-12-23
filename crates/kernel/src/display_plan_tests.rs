use solidcraft_math::det::DetMath;
use std::collections::HashMap;

use solidcraft_geom::Mesh;
use solidcraft_values::{Loop2, Plane, Region2, Vec2, Vec3};

use scx_tess::{PlanStats, TessPlan};
use solidcraft_geom::prelude::*;

use crate::history::BodyHistory;
use crate::{Body, BoolOp};

/// The export mesh of `b` at chord tolerance `tol` and, when given, a facet angle: watertight,
/// faces sharing their edges' points, strict on a face it cannot mesh.
fn plan(b: &Body, tol: f64, angle: Option<f64>) -> crate::Result<(Mesh, PlanStats)> {
    crate::mesh_cache::export_mesh(b, &crate::MeshTolerance { chord: tol, angle }, None, None, crate::FaceModes::default())
}

/// scx's display plan of `b` at `t`, with what it left out.
fn display_plan(b: &Body, t: &crate::MeshTolerance) -> Result<(TessPlan, PlanStats), String> {
    let brep = ok(b.scx());
    let spec = scx_tess::MeshTolerance { chord: t.chord, angle: t.angle }.spec(b.size(), brep.resolution()).map_err(|e| e.to_string())?;
    let stop = crate::scx::call_stop();
    let mut budget = scx_num::budget::Budget::new(1 << 32);
    scx_tess::display_plan(brep, &spec, scx_num::cert::Proofs::Prove, &mut budget, &stop).map_err(|e| e.to_string())
}

/// Every triangle edge, with vertices merged by exact position, is shared by exactly two
/// triangles: the mesh is closed and its faces meet exactly (no cracks, no T-junctions).
fn assert_watertight(m: &Mesh, name: &str) {
    // By value: −0.0 and 0.0 are one position (adding 0.0 makes −0.0 into 0.0).
    let key = |i: u32| m.positions.get(i as usize).map(|p| [(p.x + 0.0).to_bits(), (p.y + 0.0).to_bits(), (p.z + 0.0).to_bits()]);
    let mut uses: HashMap<([u64; 3], [u64; 3]), i32> = HashMap::new();
    for t in &m.triangles {
        for e in 0..3 {
            let (Some(a), Some(b)) = (key(t[e]), key(t[(e + 1) % 3])) else { panic!("{name}: bad index") };
            if a == b {
                continue;
            }
            // Directed: a closed, consistently oriented mesh uses each edge once each way.
            *uses.entry((a, b)).or_default() += 1;
            *uses.entry((b, a)).or_default() -= 1;
        }
    }
    let open: Vec<_> = uses.iter().filter(|(_, n)| **n != 0).collect();
    assert!(open.is_empty(), "{name}: {} unmatched directed edges, e.g. {:?}", open.len(), open.first());
}

fn plan_body(b: &Body, tol: f64) -> (Mesh, PlanStats) {
    match plan(b, tol, Some(crate::DISPLAY_ANGLE)) {
        Ok(r) => r,
        Err(e) => panic!("plan: {e}"),
    }
}

fn check(name: &str, b: &Body, tol: f64, volume: f64) -> PlanStats {
    let (m, stats) = plan_body(b, tol);
    assert_watertight(&m, name);
    let got = m.measure().volume;
    // Chord error tol over the surface: the volume is short by at most about area · tol.
    let area = m.measure().area;
    assert!((got - volume).abs() <= area * tol * 1.5 + 1e-9, "{name}: volume {got} vs {volume} (area {area}, tol {tol})");
    // Outward normals: the divergence theorem gives a positive volume only if they are.
    assert!(got > 0.0, "{name}: inside out");
    let faces = b.face_count();
    assert_eq!(stats.planar + stats.curved + stats.grid, faces, "{name}: every face planned");
    stats
}

fn ok<T>(r: crate::Result<T>) -> T {
    match r {
        Ok(v) => v,
        Err(e) => panic!("{e}"),
    }
}

fn cut(a: &Body, b: &Body) -> Body {
    match crate::boolean(a, b, BoolOp::Cut) {
        Ok(Some(r)) => r,
        other => panic!("cut: {other:?}"),
    }
}

const PI: f64 = std::f64::consts::PI;

/// A flat face is exact for any triangulation of its boundary, so a box is two triangles a
/// face whatever its size (it was a grid capped at a fifth of the body's diagonal: 124
/// triangles for 20 x 10 x 5).
#[test]
fn a_box_is_two_triangles_a_face() {
    for (name, size) in [("20 x 10 x 5", Vec3::new(20.0, 10.0, 5.0)), ("40 x 30 x 20", Vec3::new(40.0, 30.0, 20.0))] {
        let b = ok(crate::box_solid(Vec3::ZERO, size));
        let (m, s) = plan_body(&b, 0.05);
        assert_eq!(s.planar, 6);
        assert_watertight(&m, name);
        assert_eq!(m.triangles.len(), 12, "{name}: {:?}", (0..6).map(|i| m.tri_face.iter().filter(|t| **t == i).count()).collect::<Vec<_>>());
        assert!(max_chord(&b, &m) <= 1e-9, "{name}: flat faces are exact");
    }
}

/// Flat faces beside curved ones stay joined: the straight edge between a plane and a fillet
/// takes the fillet's spacing, and the plane's boundary uses those nodes.
#[test]
fn flat_faces_beside_curved_ones_stay_watertight_and_within_the_chord() {
    let tol = 0.01;
    let bx = ok(crate::box_solid(Vec3::ZERO, Vec3::new(20.0, 10.0, 5.0)));
    let rounded =
        ok(crate::fillet(&bx, &[Vec3::new(10.0, 0.0, 5.0), Vec3::new(20.0, 5.0, 5.0), Vec3::new(10.0, 10.0, 5.0), Vec3::new(0.0, 5.0, 5.0)], 1.5));
    let pin = ok(crate::cylinder(Vec3::new(10.0, 5.0, -1.0), Vec3::Z, 2.0, 7.0));
    let holed = cut(&bx, &pin);
    for (name, body) in [("filleted box", &rounded), ("box with a hole", &holed)] {
        let m = closed_display_mesh(name, body, tol);
        let chord = max_chord(body, &m);
        assert!(chord <= tol * 1.05, "{name}: chord {chord}");
        // The flat faces carry no interior nodes: a plane triangulated on its V boundary nodes
        // alone, with H holes, has V + 2H - 2 triangles (each interior node adds two more).
        let brep = ok(body.scx());
        for i in 0..body.face_count() {
            if !matches!(crate::face_surface(body, i), Some(crate::FaceSurface::Plane { .. })) {
                continue;
            }
            let tris: Vec<&[u32; 3]> = m.triangles.iter().zip(&m.tri_face).filter(|(_, f)| **f as usize == i).map(|(t, _)| t).collect();
            let key = |k: u32| {
                let p = m.positions[k as usize];
                [p.x, p.y, p.z].map(|x| (x + 0.0).to_bits())
            };
            let nodes: std::collections::HashSet<[u64; 3]> = tris.iter().flat_map(|t| t.iter().map(|&k| key(k))).collect();
            let holes = brep.face(ok(body.face_id(i))).expect("the face").loops().count() - 1;
            assert_eq!(tris.len(), nodes.len() + 2 * holes - 2, "{name}: flat face {i} has interior nodes");
        }
    }
}

#[test]
fn primitives_are_watertight_with_the_right_volume() {
    for tol in [0.05, 0.005] {
        let s = check("box", &ok(crate::box_solid(Vec3::ZERO, Vec3::new(10.0, 6.0, 4.0))), tol, 240.0);
        assert_eq!(s, PlanStats { planar: 6, ..PlanStats::default() });
        check("cylinder", &ok(crate::cylinder(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 1.0, 1.0), 2.5, 7.0)), tol, PI * 2.5 * 2.5 * 7.0);
        check("torus", &ok(crate::torus(Vec3::ZERO, 6.0, 1.5)), tol, 2.0 * PI * PI * 6.0 * 1.5 * 1.5);
    }
}

#[test]
fn holes_and_trimmed_faces_are_watertight() {
    let tol = 0.01;
    let bx = ok(crate::box_solid(Vec3::ZERO, Vec3::new(10.0, 10.0, 4.0)));
    let pin = ok(crate::cylinder(Vec3::new(5.0, 5.0, -1.0), Vec3::Z, 2.0, 6.0));
    check("box with a hole", &cut(&bx, &pin), tol, 400.0 - PI * 4.0 * 4.0);
    // A cylinder with a cross hole: trimmed cylinder halves and intersection-curve walls.
    let cyl = ok(crate::cylinder(Vec3::new(5.0, 5.0, -1.0), Vec3::Z, 2.0, 6.0));
    let cross = ok(crate::cylinder(Vec3::new(5.0, -1.0, 2.0), Vec3::Y, 1.0, 12.0));
    let body = cut(&cyl, &cross);
    let (m, _) = plan_body(&body, tol);
    assert_watertight(&m, "cross hole");
    // Against the body's mesh at a fifth of the tolerance (no closed form for the two-cylinder
    // intersection).
    let Ok(reference) = body.mesh(&crate::MeshTolerance::chord(tol * 0.2)) else { panic!("finer mesh") };
    let (a, b) = (m.measure().volume, reference.measure().volume);
    assert!((a - b).abs() < 0.01 * b, "cross hole volume {a} vs {b}");
}

/// Through holes in pairs whose circles touch at one point (rig booleans/307): the plate's faces
/// have one loop round each pair, through their common vertex twice. Both passes are one point of
/// the face's (u, v), not two nodes the pcurves put 1e-14 apart, whose constraints crossed
/// ("boundary crosses itself").
#[test]
fn holes_touching_at_a_point_are_watertight() {
    let mut body = ok(crate::box_solid(Vec3::new(-50.0, -50.0, 0.0), Vec3::new(50.0, 50.0, 5.0)));
    for (x, y) in [(25.0, 0.0), (-25.0, 0.0), (0.0, 25.0), (0.0, -25.0), (15.0, 0.0), (-15.0, 0.0), (0.0, 15.0), (0.0, -15.0)] {
        body = cut(&body, &ok(crate::cylinder(Vec3::new(x, y, -1.0), Vec3::Z, 5.0, 7.0)));
    }
    check("holes touching at a point", &body, 0.01, 10000.0 * 5.0 - 8.0 * PI * 25.0 * 5.0);
}

#[test]
fn faces_and_edges_keep_the_body_order() {
    let body = ok(crate::cylinder(Vec3::ZERO, Vec3::Z, 2.0, 5.0));
    let (m, _) = plan_body(&body, 0.01);
    // Body::mesh, the body's display mesh: the same faces and edges, in its order.
    let Ok(reference) = body.mesh(&crate::MeshTolerance::chord(0.01)) else { panic!("body mesh") };
    assert_eq!(m.edges.len(), reference.edges.len());
    assert_eq!(m.edge_faces, reference.edge_faces);
    // Same faces in the same order: each face's area agrees with the body mesh's.
    let face_area = |m: &Mesh, f: u32| -> f64 {
        m.triangles
            .iter()
            .zip(&m.tri_face)
            .filter(|(_, tf)| **tf == f)
            .map(|(t, _)| {
                let p = |i: u32| m.positions.get(i as usize).copied().unwrap_or_default();
                (p(t[1]) - p(t[0])).cross(p(t[2]) - p(t[0])).len() * 0.5
            })
            .sum()
    };
    for f in 0..body.face_count() as u32 {
        let (a, b) = (face_area(&m, f), face_area(&reference, f));
        assert!((a - b).abs() < 0.01 * b.max(1e-9), "face {f}: {a} vs {b}");
    }
    // Each edge polyline ends on the same points as the body mesh's.
    for (a, b) in m.edges.iter().zip(&reference.edges) {
        assert!(a.first().zip(b.first()).is_some_and(|(p, q)| p.dist(*q) < 1e-9));
        assert!(a.last().zip(b.last()).is_some_and(|(p, q)| p.dist(*q) < 1e-9));
    }
}

/// Side-by-side wireframes, the body's mesh at the chord alone (left) and the plan at the
/// display angle (right):
/// `SOLIDCRAFT_TESS_SVG=<dir> cargo test -p solidcraft-kernel render_wireframes -- --ignored`.
#[test]
#[ignore]
fn render_wireframes() {
    let Ok(dir) = std::env::var("SOLIDCRAFT_TESS_SVG") else { return };
    let tol = 0.02;
    let bx = ok(crate::box_solid(Vec3::ZERO, Vec3::new(10.0, 10.0, 4.0)));
    let pin = ok(crate::cylinder(Vec3::new(5.0, 5.0, -1.0), Vec3::Z, 2.0, 6.0));
    let cross = ok(crate::cylinder(Vec3::new(5.0, -1.0, 2.0), Vec3::Y, 1.0, 12.0));
    let filleted =
        ok(crate::fillet(&bx, &[Vec3::new(5.0, 0.0, 4.0), Vec3::new(10.0, 5.0, 4.0), Vec3::new(5.0, 10.0, 4.0), Vec3::new(0.0, 5.0, 4.0)], 1.5));
    let shapes = [
        ("box_hole", cut(&bx, &pin)),
        ("cylinder", pin.clone()),
        ("cross_hole", cut(&pin, &cross)),
        ("torus", ok(crate::torus(Vec3::ZERO, 6.0, 1.5))),
        ("fillet", filleted),
    ];
    for (name, body) in shapes {
        let t0 = std::time::Instant::now();
        let Ok(old) = body.mesh(&crate::MeshTolerance::chord(tol)) else { panic!("body mesh") };
        let t_old = t0.elapsed().as_secs_f64() * 1e3;
        let t0 = std::time::Instant::now();
        let new = match plan(&body, tol, Some(crate::DISPLAY_ANGLE)) {
            Ok(r) => Some(r),
            Err(e) => {
                println!("{name}: no plan ({e})");
                None
            }
        };
        let t_new = t0.elapsed().as_secs_f64() * 1e3;
        let mut svg = String::from("<svg xmlns='http://www.w3.org/2000/svg' width='1600' height='860' style='background:#fff'>");
        let label = |x: f64, text: String| format!("<text x='{x}' y='40' font-family='sans-serif' font-size='26'>{text}</text>");
        svg += &label(20.0, format!("chord alone: {} tris, {t_old:.1} ms", old.triangles.len()));
        svg += &draw(&old, 0.0);
        if let Some((m, st)) = &new {
            svg += &label(
                820.0,
                format!("plan: {} tris, {t_new:.1} ms  [{} planar, {} curved, {} grid]", m.triangles.len(), st.planar, st.curved, st.grid),
            );
            svg += &draw(m, 800.0);
        }
        svg += "</svg>";
        let _ = std::fs::write(format!("{dir}/{name}.svg"), svg);
    }
}

/// Isometric, painter-sorted, flat-shaded triangles with their edges, in an 800×800 panel.
fn draw(m: &Mesh, x0: f64) -> String {
    let (c30, s30) = (30f64.to_radians().det_cos(), 30f64.to_radians().det_sin());
    let proj = |p: Vec3| -> (f64, f64, f64) {
        // Turn 45° about Z, tilt 30° about X; depth along the view.
        let (x, y) = ((p.x - p.y) * std::f64::consts::FRAC_1_SQRT_2, (p.x + p.y) * std::f64::consts::FRAC_1_SQRT_2);
        (x, p.z * c30 - y * s30, y * c30 + p.z * s30)
    };
    let pts: Vec<(f64, f64, f64)> = m.positions.iter().map(|p| proj(*p)).collect();
    let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
    for p in &pts {
        lo = (lo.0.min(p.0), lo.1.min(p.1));
        hi = (hi.0.max(p.0), hi.1.max(p.1));
    }
    let k = 700.0 / (hi.0 - lo.0).max(hi.1 - lo.1).max(1e-9);
    let sx = |p: (f64, f64, f64)| (x0 + 50.0 + (p.0 - lo.0) * k, 800.0 - (p.1 - lo.1) * k);
    let mut tris: Vec<(f64, [u32; 3], u32)> =
        m.triangles.iter().zip(&m.tri_face).map(|(t, f)| (t.iter().map(|&i| pts[i as usize].2).sum::<f64>(), *t, *f)).collect();
    tris.sort_by(|a, b| b.0.total_cmp(&a.0));
    let light = Vec3::new(0.3, -0.5, 0.8).normalized().unwrap_or(Vec3::new(0.0, 0.0, 1.0));
    let mut out = String::new();
    let tint = [(1.0, 1.0, 1.15), (1.15, 1.0, 1.0), (1.0, 1.15, 1.0), (1.1, 1.1, 0.9), (0.9, 1.1, 1.1), (1.1, 0.9, 1.1)];
    for (_, t, f) in tris {
        let (tr, tg, tb) = tint[f as usize % tint.len()];
        let [a, b, c] = t.map(|i| m.positions[i as usize]);
        let n = (b - a).cross(c - a).normalized().unwrap_or(Vec3::new(0.0, 0.0, 1.0));
        let shade = (90.0 + 150.0 * n.dot(light).max(0.0)) as u8;
        let q: Vec<(f64, f64)> = t.iter().map(|&i| sx(pts[i as usize])).collect();
        // Back faces away (screen y points down, so outward triangles wind clockwise here).
        if (q[1].0 - q[0].0) * (q[2].1 - q[0].1) - (q[2].0 - q[0].0) * (q[1].1 - q[0].1) > 0.0 {
            continue;
        }
        let pp: Vec<String> = q.iter().map(|(x, y)| format!("{x:.1},{y:.1}")).collect();
        out += &format!(
            "<polygon points='{}' fill='rgb({},{},{})' stroke='#1d3557' stroke-width='0.5'/>",
            pp.join(" "),
            (f64::from(shade) * tr).min(255.0) as u8,
            (f64::from(shade) * tg).min(255.0) as u8,
            (f64::from(shade) * tb).min(255.0) as u8,
        );
    }
    out
}

/// Blind drilled holes (a box cut by a revolved drill with a 118° point, as the hole feature
/// builds it): the point's apex is a pole of the cone faces, two copies of one boundary node.
/// The plan is closed and has no triangle on both copies (no zero-area triangles), also where
/// such a triangle carried a boundary side of the cone.
#[test]
fn a_drill_point_apex_leaves_no_zero_area_triangles() {
    use solidcraft_values::{Loop2, Plane, Region2, Vec2};
    // (box size, hole position, radius, depth)
    let cases =
        [(Vec3::new(40.0, 30.0, 15.0), Vec3::new(20.0, 15.0, 15.0), 3.4, 8.0), (Vec3::new(60.0, 40.0, 15.0), Vec3::new(50.0, 20.0, 15.0), 3.0, 10.0)];
    for (size, at, r, depth) in cases {
        let bx = ok(crate::box_solid(Vec3::ZERO, size));
        let tip = r / (118f64 / 2.0).to_radians().det_tan();
        let Some(rp) = Plane::new(at, Vec3::X, Vec3::Z) else { panic!("plane") };
        let pts = [Vec2::new(0.0, 0.6), Vec2::new(r, 0.6), Vec2::new(r, -depth), Vec2::new(0.0, -depth - tip)];
        let region = Region2 { outer: Loop2::polygon(&pts), holes: vec![] };
        let Some(drill) = ok(crate::revolve(&rp, &[region], Vec2::ZERO, Vec2::Y, std::f64::consts::TAU)).pop() else { panic!("drill") };
        let body = cut(&bx, &drill);
        let name = format!("hole r {r} depth {depth}");
        let (m, _) = plan_body(&body, 0.02);
        assert_watertight(&m, &name);
        for t in &m.triangles {
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            assert!((b - a).cross(c - a).len() > 1e-12, "{name}: zero-area triangle {a:?} {b:?} {c:?}");
        }
    }
}

#[test]
fn a_placed_body_meshes_like_the_original() {
    let b = ok(crate::box_solid(Vec3::ZERO, Vec3::new(2.0, 3.0, 4.0)));
    let placed = ok(crate::transform(&b, Vec3::new(15.0, -2.0, 8.0), Vec3::ZERO, Vec3::X, 0.7));
    let (m, _) = plan_body(&b, 0.005);
    let (p, _) = plan_body(&placed, 0.005);
    assert_eq!(m.tri_face, p.tri_face);
}

/// Distance of `p` from the analytic surface `fs`.
fn off_surface(fs: &crate::FaceSurface, p: Vec3) -> f64 {
    use crate::FaceSurface as F;
    match *fs {
        F::Plane { normal, point } => (p - point).dot(normal.vec()).abs(),
        F::Cylinder { origin, axis, radius } => {
            let v = p - origin;
            ((v - axis.vec() * v.dot(axis.vec())).len() - radius).abs()
        }
        F::Cone { apex, axis, half_angle } => {
            let v = p - apex;
            let h = v.dot(axis.vec());
            ((v - axis.vec() * h).len() * half_angle.det_cos() - h * half_angle.det_sin()).abs()
        }
        F::Sphere { center, radius } => ((p - center).len() - radius).abs(),
        F::Torus { center, axis, major, minor } => {
            let v = p - center;
            let h = v.dot(axis.vec());
            (((v - axis.vec() * h).len() - major.abs()).det_hypot(h) - minor).abs()
        }
    }
}

/// The farthest a triangle's centroid lies from its face's analytic surface, over the faces
/// that have one.
fn max_chord(b: &Body, m: &Mesh) -> f64 {
    let surfs: Vec<Option<crate::FaceSurface>> = (0..b.face_count()).map(|f| crate::face_surface(b, f)).collect();
    m.triangles
        .iter()
        .zip(&m.tri_face)
        .filter_map(|(t, f)| {
            let fs = surfs.get(*f as usize).copied().flatten()?;
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            Some(off_surface(&fs, (a + b + c) * (1.0 / 3.0)))
        })
        .fold(0.0, f64::max)
}

/// The display plan of `b` at `tol` (and the display angle), evaluated: closed, with no
/// zero-area or needle triangle.
fn closed_display_mesh(name: &str, b: &Body, tol: f64) -> Mesh {
    let plan = ok(b.mesh_plan(&crate::MeshTolerance { chord: tol, angle: Some(crate::DISPLAY_ANGLE) }));
    let m = ok(b.mesh_of(&plan));
    assert_watertight(&m, &format!("{name} at {tol}"));
    for t in &m.triangles {
        let [a, b, c] = t.map(|i| m.positions[i as usize]);
        let longest = (b - a).len().max((c - b).len()).max((a - c).len());
        assert!((b - a).cross(c - a).len() > 1e-6 * longest * longest, "{name} at {tol}: degenerate triangle {a:?} {b:?} {c:?}");
    }
    m
}

/// A sphere cut through its centre: the half sphere is bounded by its rim and its seam from the
/// pole up to the rim, used both ways. The seam's two uses share their nodes, so the mesh has no
/// crack along it and nothing degenerate at the pole.
#[test]
fn a_half_sphere_is_closed_along_its_seam() {
    let ball = ok(crate::sphere(Vec3::ZERO, 12.0));
    let lid = ok(crate::box_solid(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 20.0)));
    let body = cut(&ball, &lid);
    for tol in [0.1, 0.01] {
        let m = closed_display_mesh("half sphere", &body, tol);
        let chord = max_chord(&body, &m);
        assert!(chord <= tol * 1.05, "half sphere at {tol}: chord {chord}");
    }
}

/// Every triangle of a display plan lies within the chord tolerance of its face, whatever
/// layout the face got: on a doubly curved grid the sags along both directions add up at a
/// cell's middle, and a trimmed sphere face round a pocket is not a grid at all.
#[test]
fn display_plans_stay_within_the_chord_tolerance() {
    let ball = ok(crate::sphere(Vec3::ZERO, 12.0));
    let pocket = cut(&ok(crate::sphere(Vec3::ZERO, 10.0)), &ok(crate::box_solid(Vec3::new(-2.0, -2.0, 5.0), Vec3::new(2.0, 2.0, 11.0))));
    let ring = ok(crate::torus(Vec3::ZERO, 22.0, 4.0));
    for (name, body) in [("sphere", &ball), ("pocket in a sphere", &pocket), ("torus", &ring)] {
        for tol in [0.1, 0.01] {
            let m = closed_display_mesh(name, body, tol);
            let chord = max_chord(body, &m);
            assert!(chord <= tol * 1.05, "{name} at {tol}: chord {chord}");
        }
    }
}

/// Behaviour decision 20: the sampled display a viewport draws first (the display plan with its
/// chord proofs deferred) is the proved display's drawing in all but its triangles: closed, every
/// face with triangles, the same edges in the same order with the same faces and seams, within
/// the chord, its plan the one its mesh is of, and never the proved mesh itself (its own
/// allocation, not kept as the body's mesh). Its curved faces, analytic ones included, are held
/// by measured sag as the pin's display samples them (scx PF4407), so each is named deferred;
/// a plane's triangles are exact and are not.
#[test]
fn the_sampled_display_draws_the_body_as_the_proved_one_does() {
    let ball = ok(crate::sphere(Vec3::ZERO, 12.0));
    let pocket = cut(&ok(crate::sphere(Vec3::ZERO, 10.0)), &ok(crate::box_solid(Vec3::new(-2.0, -2.0, 5.0), Vec3::new(2.0, 2.0, 11.0))));
    let ring = ok(crate::torus(Vec3::ZERO, 22.0, 4.0));
    for (name, body) in [("sphere", &ball), ("pocket in a sphere", &pocket), ("torus", &ring)] {
        let tol = 0.05;
        let t = crate::MeshTolerance { chord: tol, angle: Some(crate::DISPLAY_ANGLE) };
        let sampled = ok(body.sampled_display(&t));
        let m = sampled.drawing_mesh();
        let proved = ok(body.mesh(&t));
        assert_watertight(m, &format!("{name} sampled"));
        let faces = |m: &Mesh| {
            let mut f: Vec<u32> = m.tri_face.clone();
            f.sort_unstable();
            f.dedup();
            f
        };
        assert_eq!(faces(m), faces(&proved), "{name}: every face drawn");
        assert_eq!(m.edges.len(), proved.edges.len(), "{name}: the same edges");
        assert_eq!(m.edge_faces, proved.edge_faces, "{name}: on the same faces");
        assert_eq!(m.seams, proved.seams, "{name}: the same seams");
        let chord = max_chord(body, m);
        assert!(chord <= tol * 1.05, "{name}: sampled chord {chord}");
        // Test change (scx PF4407, behaviour decision 20 amended): this read "analytic faces are
        // proved", deferred_faces() == 0. scx now holds an analytic curved face's display
        // triangles by the sag measured at sample points, as the pin's display does, and names
        // every such face drawn as deferred; a plane's triangles are exact. So the faces deferred
        // are the body's curved faces with triangles: the sphere's and the torus's one face each,
        // and the pocketed sphere's sphere face, not the box's flat pocket walls. The chord
        // assertion above still holds every face to the tolerance as drawn.
        let curved_drawn = faces(m).iter().filter(|&&f| body.planar_face(f as usize).is_none()).count();
        assert!(curved_drawn > 0, "{name}: a curved face is drawn");
        assert_eq!(sampled.deferred_faces(), curved_drawn, "{name}: each curved face is held by measured sag, as the pin's display holds it");
        assert_eq!(sampled.drawing_plan().mesh.triangles.len(), m.triangles.len(), "{name}: the mesh is the plan's");
        let again = ok(body.sampled_display(&t));
        assert!(!std::sync::Arc::ptr_eq(again.drawing_mesh(), m), "{name}: made for drawing, kept by no cache a mesh is asked from");
    }
    // A body that has no surfaces of its own to sample has none.
    let coarse = ok(ball.mesh(&crate::MeshTolerance::chord(0.5)));
    let mesh_body = ok(crate::meshbody::mesh_body(&coarse.positions, &coarse.triangles));
    assert!(mesh_body.sampled_display(&crate::MeshTolerance::chord(0.5)).is_err(), "a mesh body is drawn from its own triangles");
}

/// scx PF2907: a display plan returned with a face scx could not mesh draws the rest, and the
/// body keeps a line naming the face for the UI ([`Body::display_holes`]), shared by its clones.
/// The sampled display's holes are the ones drawn once it is made (behaviour decision 42); a body
/// drawn only from a proved plan shows that plan's. A mesh with the face left out is
/// named by [`Body::mesh_holes`], what an export checks.
///
/// Test change (port, behaviour decision 98, APP-1): the notes name faces and edges by their
/// numbers counted from 1: the face at index `last` is "face {last + 1}" (main: "face {last}").
#[test]
fn a_face_a_display_plan_leaves_out_is_kept_with_the_body() {
    let block = ok(crate::box_solid(Vec3::ZERO, Vec3::new(2.0, 3.0, 4.0)));
    let t = crate::MeshTolerance::display_of(block.size());
    let last = block.face_count() - 1;
    let hole = format!("face {}: no triangles (", last + 1);
    assert!(block.display_holes().is_empty(), "nothing drawn, nothing noted");

    let sampled = crate::with_last_display_face_refused_for_test(|| ok(block.sampled_display(&t)));
    let drawn = sampled.drawing_mesh();
    assert!(!drawn.tri_face.contains(&(last as u32)), "the refused face has no triangles");
    assert!((0..last).all(|f| drawn.tri_face.contains(&(f as u32))), "the rest are drawn");
    let holes = block.display_holes();
    assert!(matches!(holes.as_slice(), [only] if only.starts_with(&hole)), "{holes:?}");
    assert_eq!(block.clone().display_holes(), holes, "a clone shares its body's notes");
    assert_eq!(block.mesh_holes(drawn), vec![format!("face {}: no triangles", last + 1)]);

    let proved = ok(block.mesh(&t));
    assert!(block.mesh_holes(&proved).is_empty(), "the proved mesh is whole");
    // Test change (behaviour decision 42): this read "the whole proved display replaces the holed
    // sampled one". The display is the sampled plan now, a proved plan drawn only where a body
    // has none, so a whole proved mesh made beside it does not hide the hole that is drawn.
    assert_eq!(block.display_holes(), holes, "the sampled display is what is drawn: its hole stays named");

    let other = ok(crate::box_solid(Vec3::new(10.0, 0.0, 0.0), Vec3::new(12.0, 3.0, 4.0)));
    let holed = crate::with_last_display_face_refused_for_test(|| ok(other.mesh(&t)));
    assert_eq!(other.mesh_holes(&holed), vec![format!("face {}: no triangles", last + 1)]);
    let holes = other.display_holes();
    assert!(matches!(holes.as_slice(), [only] if only.starts_with(&hole)), "{holes:?}");
}

/// Behaviour decision 42: an export mesh is proved only for a certified export. With "Certify
/// geometry" off (`Rigor::Fast`) it is the plan under `Proofs::Sample`, as the design was built:
/// no proved plan is made, and the mesh is still whole and strict. Certified, it is the proved
/// plan. Counted by [`Body::display_plans_made`].
#[test]
fn an_export_mesh_is_proved_only_when_certified() {
    let pin = ok(crate::cylinder(Vec3::ZERO, Vec3::Z, 4.0, 10.0));
    let spec = crate::MeshSpec::chord(0.05);
    assert_eq!(pin.display_plans_made(), (0, 0), "nothing meshed yet");
    let (fast, _) = ok(crate::with_rigor(crate::rigor::Rigor::Fast, || pin.export_mesh(&spec)));
    assert_eq!(pin.display_plans_made(), (0, 1), "with the setting off, sampled: no proved plan");
    assert!(pin.mesh_holes(&fast).is_empty() && !fast.triangles.is_empty(), "a whole mesh");
    let (certified, _) = ok(crate::with_rigor(crate::rigor::Rigor::Certified, || pin.export_mesh(&spec)));
    assert_eq!(pin.display_plans_made(), (1, 1), "certified, proved");
    assert!(pin.mesh_holes(&certified).is_empty() && !certified.triangles.is_empty());
}

// Modelled threads: a screw-swept groove cut from a bore or a shaft. The groove's walls wind
// once per pitch for the thread's whole length, and they split the bore or shaft into one face
// per turn.

/// A groove of trapezoid `section` (radius, axial offset) in the plane through the z axis along
/// y, carried `turns` turns of `pitch` about z from `base`.
fn groove(section: [(f64, f64); 4], base: f64, pitch: f64, turns: f64) -> Body {
    screw(Loop2::polygon(&section.map(|(r, z)| Vec2::new(r, z))), base, pitch, turns)
}

/// The `section` (radius, axial offset) in the plane through the z axis along y, carried
/// `turns` turns of `pitch` about z from `base`.
fn screw(section: Loop2, base: f64, pitch: f64, turns: f64) -> Body {
    let origin = Vec3::new(0.0, 0.0, base);
    let plane = Plane { origin, x: Vec3::Y, y: Vec3::Z };
    let region = Region2 { outer: section, holes: Vec::new() };
    ok(crate::sweep_helix(&plane, &region, origin, Vec3::Z, pitch, turns))
}

/// The ISO basic profile's groove for pitch `p` and major diameter `d`: internal, from 0.1 p
/// inside the hole wall of radius `wall` out to the major radius; external, from the root out
/// past the shaft's surface (radius `wall`).
fn iso_groove(p: f64, d: f64, wall: f64, internal: bool) -> [(f64, f64); 4] {
    let h = p * 3f64.sqrt() / 2.0;
    let slope = (PI / 6.0).det_tan();
    let (r0, w0, r1, w1) = if internal {
        let r_in = wall.min(d / 2.0 - 5.0 * h / 8.0) - 0.1 * p;
        (r_in, (p / 8.0 + 2.0 * (d / 2.0 - r_in) * slope) / 2.0, d / 2.0, p / 16.0)
    } else {
        let (r_root, r_out) = (d / 2.0 - 5.0 * h / 8.0, wall.max(d / 2.0) + 0.05 * p);
        (r_root, p / 8.0, r_out, (p / 4.0 + 2.0 * (r_out - r_root) * slope) / 2.0)
    };
    [(r0, -w0), (r1, -w1), (r1, w1), (r0, w0)]
}

/// Each face's display triangles cover as much area as the face, within 5% and the sails
/// along its boundary: nothing zigzags across the face, which multiplies its area. The face's
/// area is its mesh at an eighth of the tolerance. A face's boundary sides are its edges'
/// chords, each up to `tol` off its edge, and between a chord of length L and its edge lies a
/// sail of at most 2/3 L tol that flat triangles bridge rather than follow.
fn assert_faces_lie_flat(name: &str, body: &Body, tol: f64) {
    let display = ok(body.mesh(&crate::MeshTolerance { chord: tol, angle: Some(crate::DISPLAY_ANGLE) }));
    let fine = ok(body.mesh(&crate::MeshTolerance::chord(tol / 8.0)));
    let areas = |m: &Mesh| {
        let mut out = vec![0.0; body.face_count()];
        for (t, &f) in m.triangles.iter().zip(&m.tri_face) {
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            if let Some(slot) = out.get_mut(f as usize) {
                *slot += 0.5 * (b - a).cross(c - a).len();
            }
        }
        out
    };
    let boundary = |f: usize| -> f64 {
        display
            .face_edges(f as u32)
            .into_iter()
            .filter_map(|e| display.edges.get(e))
            .map(|l| l.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>())
            .sum()
    };
    for (f, (flat, surface)) in areas(&display).into_iter().zip(areas(&fine)).enumerate() {
        let sails = 2.0 / 3.0 * boundary(f) * tol;
        assert!(
            (flat - surface).abs() <= 0.05 * surface + sails,
            "{name}: face {f} has {flat} mm² of triangles over {surface} mm² of surface (its boundary's sails {sails})"
        );
    }
}

/// #1995: an M8x1 thread through a 7 mm hole in a 20 mm block, both ends open. Truck meshed the
/// groove's winding walls with triangles reaching past both ends of the block; the body's mesh
/// now comes from the display plan, inside the block and with the analytic volume.
#[test]
fn a_modelled_thread_in_a_bore_meshes_inside_its_block() {
    let block = ok(crate::box_solid(Vec3::new(-10.0, -10.0, 0.0), Vec3::new(10.0, 10.0, 10.0)));
    let bore = ok(crate::cylinder(Vec3::new(0.0, 0.0, -1.0), Vec3::Z, 3.5, 12.0));
    let body = cut(&cut(&block, &bore), &groove(iso_groove(1.0, 8.0, 3.5, true), -1.0, 1.0, 12.0));
    let m = ok(body.mesh(&crate::MeshTolerance::chord(0.01)));
    let (lo, hi) = m
        .positions
        .iter()
        .fold((Vec3::new(f64::MAX, f64::MAX, f64::MAX), Vec3::new(f64::MIN, f64::MIN, f64::MIN)), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
    // Within the body's resolution (1e-5 mm): the groove's edges on the end faces are
    // intersection curves, held to it.
    assert!(lo.z > -1e-5 && hi.z < 10.0 + 1e-5 && lo.x > -10.0 - 1e-5 && hi.x < 10.0 + 1e-5, "mesh outside the block: {lo:?} {hi:?}");
    // Block less the bore less ten turns of the groove where it is in the material (as the
    // kernel case works it out from the ISO profile).
    let volume = m.measure().volume;
    assert!((volume - 3567.1757).abs() < 0.002 * 3567.1757, "volume {volume}");
    for tol in [0.1, 0.01] {
        let m = closed_display_mesh("thread in a bore", &body, tol);
        let chord = max_chord(&body, &m);
        assert!(chord <= tol * 1.05, "thread in a bore at {tol}: chord {chord}");
        assert_faces_lie_flat("thread in a bore", &body, tol);
    }
}

/// An M10 thread over the lower half of a 30 mm shaft. The groove's root band leaves the shaft's
/// end face obliquely: a strip a quarter pitch wide winding ten turns, narrower everywhere than
/// a triangle's side, with no four corners to blend. The butterfly of a round face made it a
/// grid of ~200 000 points whose triangles zigzagged along the strip (six times the band's area,
/// and off the surface by more than the tolerance); it is its boundary nodes alone now.
#[test]
fn a_thread_root_band_running_out_through_an_end_face_lies_on_its_surface() {
    let shaft = ok(crate::cylinder(Vec3::ZERO, Vec3::Z, 5.0, 30.0));
    let case = "perf_thread_runout_band";
    let tool = groove(iso_groove(1.5, 10.0, 5.0, false), -1.5, 1.5, 11.0);
    crate::test_repro::dump(case, &[("shaft", &shaft), ("groove", &tool)]);
    let body = crate::test_repro::timed(case, "boolean cut shaft - groove", || cut(&shaft, &tool));
    crate::test_repro::dump(case, &[("body", &body)]);
    crate::test_repro::time_queries(case, "body", &body);
    for tol in [0.1, 0.01] {
        let n = crate::test_repro::timed(case, &format!("display mesh chord {tol} angle DISPLAY_ANGLE"), || {
            closed_display_mesh("thread run out", &body, tol).triangles.len()
        });
        crate::test_repro::note(case, &format!("display mesh chord {tol}: {n} triangles"));
    }
    let m = ok(body.mesh(&crate::MeshTolerance::chord(0.01)));
    let (lo, hi) = m
        .positions
        .iter()
        .fold((Vec3::new(f64::MAX, f64::MAX, f64::MAX), Vec3::new(f64::MIN, f64::MIN, f64::MIN)), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
    // Within the body's resolution (1e-5 mm), as for the thread in a bore.
    assert!(lo.z > -1e-5 && hi.z < 30.0 + 1e-5 && hi.x < 5.0 + 1e-5, "mesh outside the shaft: {lo:?} {hi:?}");
    for tol in [0.1, 0.01] {
        let m = closed_display_mesh("thread run out", &body, tol);
        let chord = max_chord(&body, &m);
        assert!(chord <= tol * 1.05, "thread run out at {tol}: chord {chord}");
        assert!(m.triangles.len() < 60_000, "thread run out at {tol}: {} triangles", m.triangles.len());
        assert_faces_lie_flat("thread run out", &body, tol);
    }
}

/// #33086: a ball screw's groove flank (`ball_screw_flank`, tests/step-regressions), as the
/// viewport draws it: one helicoidal band 0.45 mm wide (radius 7.55 to 8 mm) winding 120 turns
/// of 5 mm, at the display tolerance of its size (a 0.6 mm chord, 20 degrees). The band has more
/// boundary nodes than a face may have at 20 degrees, so its two helices were sampled again at a
/// coarser angle, their chords sagged up to the 0.6 mm chord, past the band's other side, and its
/// triangles turned over onto each other (stacked, shaded the wrong way, flickering): 1023 of
/// its 2052 triangles faced against the surface. Every triangle must face the way the surface
/// does on average at its corners (the sum of its corners' normals): near the band's run-out,
/// where its surface has a pole, the normal turns by more than a right angle within one triangle,
/// so one corner's normal alone does not tell a turned triangle. The band's inner helix leads the outer by 11.25 degrees, so the nodes of
/// its two sides fall at different angles, as on a real screw's lands.
#[test]
fn a_long_narrow_thread_band_s_display_triangles_all_face_the_surface_s_way() {
    let imp = ok(crate::step_import(include_str!("../../../tests/step-regressions/ball_screw_flank.step")));
    let body = &imp.bodies[0].body;
    let m = ok(body.mesh(&crate::display_tolerance(body.size())));
    // A flank that lost its triangles would have none turned: it must be drawn at all.
    assert!(!m.triangles.is_empty(), "the flank has no display triangles");
    let turned = m
        .triangles
        .iter()
        .filter(|t| {
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            let n = t.iter().fold(Vec3::new(0.0, 0.0, 0.0), |s, &i| s + m.normals[i as usize]);
            (b - a).cross(c - a).dot(n) < 0.0
        })
        .count();
    assert_eq!(turned, 0, "{turned} of {} triangles face against the surface", m.triangles.len());
}

/// #793: a coil (a 1 mm wire at 20 mm, six turns of pitch 4) cut in two across its axis. Its
/// halves go to the display plan for their mesh; at the measuring tolerance a half's wall wants
/// more cells than a grid may have, and its cut grid gave up for an under-refined Delaunay (the
/// halves measured 1.5% short of the whole). The cut grid now thins its lines to fit.
#[test]
fn the_halves_of_a_split_coil_measure_as_the_whole() {
    let coil = screw(Loop2::circle(Vec2::new(20.0, 0.0), 1.0), 0.0, 4.0, 6.0);
    let top = ok(crate::box_solid(Vec3::new(-30.0, -30.0, 12.5), Vec3::new(30.0, 30.0, 42.5)));
    let (upper, lower) = (crate::boolean(&coil, &top, BoolOp::Intersect), crate::boolean(&coil, &top, BoolOp::Cut));
    let (Ok(Some(upper)), Ok(Some(lower))) = (&upper, &lower) else { panic!("split: {upper:?} {lower:?}") };
    let volume = |b: &Body| ok(crate::measure(b)).volume;
    // π r² · 2πR · turns.
    let (whole, analytic) = (volume(&coil), PI * 2.0 * PI * 20.0 * 6.0);
    assert!((whole - analytic).abs() < 3e-3 * analytic, "coil {whole} vs {analytic}");
    // The halves are held to the closed form itself: the whole coil's one wall is meshed
    // within 3e-3 of it, which made the whole a looser yardstick than the truth.
    let halves = volume(upper) + volume(lower);
    assert!((halves - analytic).abs() < 1e-3 * analytic, "halves {halves} vs {analytic} (the whole measures {whole})");
}

/// Whatever the chord tolerance, no edge segment spans more than a quarter turn of its curve:
/// a 1 mm hole through a 990 mm plate, at a 2 mm chord and no facet angle, keeps a polygon with
/// area. Each half arc of the hole was one chord, two chords on one line: a hole of no area.
#[test]
fn a_hole_far_below_the_tolerance_keeps_its_area() {
    let plate = ok(crate::box_solid(Vec3::ZERO, Vec3::new(990.0, 990.0, 10.0)));
    let (axis, r) = (Vec3::new(495.0, 495.0, 0.0), 0.5);
    let body = cut(&plate, &ok(crate::cylinder(axis - Vec3::Z, Vec3::Z, r, 12.0)));
    let (m, _) = ok(plan(&body, 2.0, None));
    let brep = ok(body.scx());
    let mut rims = 0;
    for (ei, &id) in body.ids().unwrap().edges.iter().enumerate() {
        if matches!(brep.edge(id).unwrap().shape(), scx_brep::EdgeShape::Curve { curve: scx_curve::Curve::Line(_), .. }) {
            continue;
        }
        let pts = &m.edges[ei];
        // On the hole's rim: every chord at most a quarter turn's, r·√2.
        let off = |q: &Vec3| (Vec3::new(q.x, q.y, 0.0).dist(axis) - r).abs();
        assert!(pts.iter().all(|q| off(q) < 1e-6), "edge {ei} is not on the hole");
        for w in pts.windows(2) {
            assert!(w[0].dist(w[1]) <= r * 2f64.sqrt() * (1.0 + 1e-6), "edge {ei}: a chord of {} spans more than a quarter turn", w[0].dist(w[1]));
        }
        rims += 1;
    }
    assert!(rims >= 2, "{rims} rim edges");
    assert_watertight(&m, "plate with a small hole");
    // The hole's wall: π · 1 · 10 less its chords' shortfall (a square: 2√2 · 0.5 · 10 at least).
    let wall = m.measure().area - 2.0 * (990.0 * 990.0 + 2.0 * 990.0 * 10.0) + 2.0 * PI * r * r;
    assert!(wall > 4.0 * 2f64.sqrt() * r * 10.0 * 0.99, "the hole's wall measures {wall}");
}

/// A face whose loop is a thin lune meshes: a half disc of radius 2.5 less a circle through the
/// same ends 0.03 mm inside it at the middle, its inner side split at 11.25°. Each edge is
/// sampled to the 0.1 mm chord on its own: the outer arc's chords (every 22.5°) sag 0.048 mm,
/// more than the curves are apart, so the one from 0° to 22.5° passes inside the inner side's
/// node at 11.25° and crosses its chords; no triangulation follows a boundary that crosses
/// itself (the sliver caps of a joined ring of cylinder segments). The crossing chords are
/// halved on their edges until none cross.
#[test]
fn a_thin_lune_whose_chords_cross_meshes() {
    use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2};
    let (r, gap, h, tol) = (2.5, 0.03, 5.0, 0.1);
    // The inner circle: centre (−d, 0) and radius r + d·…, through (0, ±r), its middle at r − gap.
    let d = (r * r - (r - gap) * (r - gap)) / (2.0 * (r - gap));
    let (centre, r2) = (Vec2::new(-d, 0.0), r - gap + d);
    let top = r.det_atan2(d);
    let split = 11.25f64.to_radians();
    let segs = vec![
        Seg2::Arc { center: Vec2::ZERO, radius: r, start: -0.5 * PI, sweep: PI },
        Seg2::Arc { center: centre, radius: r2, start: top, sweep: split - top },
        Seg2::Arc { center: centre, radius: r2, start: split, sweep: -top - split },
    ];
    let lune = Region2 { outer: Loop2 { segs }, holes: vec![] };
    let Some(body) = ok(crate::extrude(&Plane::XY, &[lune], 0.0, h)).pop() else { panic!("one body") };
    let (m, stats) = match plan(&body, tol, None) {
        Ok(r) => r,
        Err(e) => panic!("lune: {e}"),
    };
    assert_eq!(stats.planar + stats.curved + stats.grid, body.face_count(), "every face planned");
    assert_watertight(&m, "lune");
    assert!(m.measure().volume > 0.0, "inside out");
}

#[test]
fn guided_display_refuses_unqualified_chart_routes_without_changing_the_ordinary_plan() {
    let body = ok(crate::box_solid(Vec3::ZERO, Vec3::new(2.0, 3.0, 4.0))).keeping_meshes();
    let tolerance = crate::MeshTolerance::chord(0.01);
    let before = ok(body.mesh_plan(&tolerance));
    let guides = [crate::DisplayGuide {
        face: scx_tess::face_index(ok(body.face_id(0))),
        points: vec![
            crate::DisplayGuidePoint::Surface(scx_num::vector2d::Point2::new(0.25, 0.25)),
            crate::DisplayGuidePoint::Surface(scx_num::vector2d::Point2::new(0.75, 0.75)),
        ],
    }];
    let error = match body.mesh_with_guides(&tolerance, &guides) {
        Ok(_) => panic!("analytic planes are outside this certified spline-quilt route"),
        Err(error) => error,
    };
    // scx's words for it: "not a guided chart: the surface is not a spline".
    assert!(error.to_string().contains("not a spline"), "{error}");
    assert_eq!(ok(body.mesh_plan(&tolerance)), before);
}

/// A whole sphere as one face (its seam the only edge) in a body many times its size: at the
/// body's chord the seam gets two segments, pole to equator to pole, and every node off the poles
/// follows a pole. The loop used to start at a pole and close across the other, which unwrapped
/// to a whole turn: "boundary winds around the surface", and the sphere was left out (a sealed
/// void r 2 in a 60 mm block). It meshes closed.
#[test]
fn a_small_sphere_void_in_a_large_block_meshes() {
    let block = ok(crate::box_solid(Vec3::new(-30.0, -30.0, 0.0), Vec3::new(30.0, 30.0, 60.0)));
    let ball = ok(crate::sphere(Vec3::new(0.0, 0.0, 30.0), 2.0));
    let hollow = cut(&block, &ball);
    let tol = hollow.size() * 0.01;
    let (m, stats) = match plan(&hollow, tol, None) {
        Ok(r) => r,
        Err(e) => panic!("plan: {e}"),
    };
    assert!(stats.unmeshed.is_empty(), "{:?}", stats.unmeshed.iter().map(|u| &u.reason).collect::<Vec<_>>());
    assert_watertight(&m, "block with a sphere void");
    assert_eq!(hollow.unmeshed_faces(), 0);
}

/// A disc with a boss standing on it tangent inside its rim: the disc's top is a ring whose inner
/// circle touches the outer one, one loop through the touching vertex. There both circles leave
/// along one tangent, and with the outer chord twice the inner (as their samplings fall) the inner
/// circle's first node lies on the outer's last chord: no triangulation keeps both. That chord is
/// halved, and the ring meshes strictly, to its area (300 pi), not the inner disc's.
#[test]
fn a_ring_touching_itself_at_a_vertex_meshes_strictly() {
    use solidcraft_values::{Loop2, Plane, Region2, Vec2};
    let prism = |c: Vec2, r: f64, z0: f64, z1: f64| {
        ok(crate::extrude(&Plane::XY, &[Region2 { outer: Loop2::circle(c, r), holes: vec![] }], z0, z1)).pop().unwrap()
    };
    let stepped =
        ok(crate::boolean(&prism(Vec2::ZERO, 20.0, 0.0, 5.0), &prism(Vec2::new(10.0, 0.0), 10.0, 5.0, 15.0), crate::BoolOp::Union)).unwrap();
    let (mesh, stats) = ok(plan(&stepped, 1e-4, None));
    assert!(stats.lenient.is_empty(), "{:?}", stats.lenient.iter().map(|r| &r.reason).collect::<Vec<_>>());
    let area: f64 = mesh
        .triangles
        .iter()
        .filter_map(|t| mesh.tri(t))
        .filter(|corners| corners.iter().all(|p| (p.z - 5.0).abs() < 1e-6))
        .map(|[a, b, c]| (b - a).cross(c - a).len() * 0.5)
        .sum();
    assert!((area - 300.0 * PI).abs() < 0.05, "ring area {area}");
}

/// `rod_doubled_edge` (tests/step-regressions): one of its edges runs twice round its loop, and
/// sampling it reaches the most nodes an edge may have. The face it bounds is left out of the
/// plan and named with the edge; the other four faces are meshed, at the display and the export
/// tolerance alike, where before the whole body was refused.
#[test]
fn a_face_whose_edge_cannot_be_sampled_is_left_out_and_the_rest_meshed() {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../tests/step-regressions/rod_doubled_edge.step")).unwrap();
    let import = ok(crate::step_import(&text));
    let body = &import.bodies[0].body;
    let faces = &body.ids().unwrap().faces;
    let slots = faces.iter().map(|f| f.index() + 1).max().unwrap_or(0);
    for t in [crate::MeshTolerance::display_of(body.size()), crate::MeshTolerance::export_of(body.size())] {
        let (plan, stats) = match display_plan(body, &t) {
            Ok(p) => p,
            Err(e) => panic!("{t:?}: {e}"),
        };
        let has = plan.faces_with_triangles(slots);
        assert_eq!(faces.iter().filter(|f| has[f.index()]).count(), faces.len() - 1, "{t:?}: {has:?}");
        let [left_out] = stats.unmeshed.as_slice() else { panic!("{t:?}: {:?}", stats.unmeshed) };
        assert!(!has[left_out.face.index()], "{t:?}");
        assert!(left_out.reason.to_string().contains("nodes"), "{t:?}: {}", left_out.reason);
    }
}

#[test]
fn public_exact_face_and_edge_adapters_preserve_boundaries_and_parameters() {
    for body in [crate::box_solid(Vec3::ZERO, Vec3::new(4.0, 6.0, 8.0)).unwrap(), crate::cylinder(Vec3::ZERO, Vec3::Z, 3.0, 5.0).unwrap()] {
        for index in 0..body.face_count() {
            let face = crate::face_geometry(&body, index).unwrap();
            let adjacency = crate::face_boundaries(&body, index).unwrap();
            assert_eq!(adjacency.len(), face.loops.len());
            for (edges, wire) in adjacency.iter().zip(&face.loops) {
                assert_eq!(edges.len(), wire.len());
                for (edge, curve) in edges.iter().zip(wire) {
                    assert!(edge.neighbor.is_none_or(|neighbor| neighbor != index && neighbor < body.face_count()));
                    if body.face_count() == 6 {
                        assert!(edge.neighbor.is_some());
                    }
                    let exact = crate::edge_geometry(&body, &[edge.edge]).unwrap().remove(0);
                    let point = curve.at(0.0).unwrap().0;
                    assert!(point.dist(exact.at(0.0).unwrap().0).min(point.dist(exact.at(1.0).unwrap().0)) < 1e-8);
                }
            }
            assert!(face.outer < face.loops.len());
            for wire in &face.loops {
                for (edge, next) in wire.iter().zip(wire.iter().cycle().skip(1)) {
                    assert!(edge.at(1.0).unwrap().0.dist(next.at(0.0).unwrap().0) < 1e-9);
                    for fraction in [0.0, 0.21, 0.67, 1.0] {
                        let (point, tangent) = edge.at(fraction).unwrap();
                        assert!(tangent.is_finite());
                        let uv = face.parameters(point, None, 1e-7).unwrap();
                        assert!(surface_point(&face.surface, uv).dist(point) < 1e-7);
                    }
                }
            }
            let at = face.loops[face.outer][0].at(0.37).unwrap().0;
            let uv = face.parameters(at, None, 1e-7).unwrap();
            let normal = face.surface.normal(scx_num::vector2d::Point2::new(uv[0], uv[1]), [scx_nurbs::Approach::Above; 2]).unwrap();
            assert!(face.parameters(at + Vec3::new(normal.x, normal.y, normal.z), Some(uv), 1e-7).is_err());
            assert!(face.parameters(Vec3::ZERO, None, f64::NAN).is_err());
        }
        let mesh = body.mesh(&crate::MeshTolerance::chord(0.01)).unwrap();
        let ids: Vec<_> = (0..mesh.edges.len()).collect();
        let curves = crate::edge_geometry(&body, &ids).unwrap();
        let brep = body.scx().unwrap();
        for ((curve, polyline), &id) in curves.iter().zip(&mesh.edges).zip(&body.ids().unwrap().edges) {
            let scx_brep::EdgeShape::Curve { curve: exact, interval } = brep.edge(id).unwrap().shape() else { panic!("edge {id:?} has no curve") };
            for fraction in [0.0, 0.21, 0.67, 1.0] {
                let [a, b] = [interval.min(), interval.max()];
                let parameter = a * (1.0 - fraction) + b * fraction;
                let j = exact.jet::<1>(parameter, scx_nurbs::Approach::Above);
                let (point, derivative) = (Vec3::new(j.point.x, j.point.y, j.point.z), Vec3::new(j.d[0].x, j.d[0].y, j.d[0].z));
                let actual = curve.at(fraction).unwrap();
                assert!(actual.0.dist(point) < 1e-10);
                assert!(actual.1.dist(derivative * (b - a)) < 1e-10);
            }
            assert!(curve.at(0.0).unwrap().0.dist(*polyline.first().unwrap()) < 1e-7);
            assert!(curve.at(1.0).unwrap().0.dist(*polyline.last().unwrap()) < 1e-7);
            assert!(curve.at(f64::NAN).is_none());
        }
        assert!(crate::face_geometry(&body, usize::MAX).is_err());
        assert!(crate::face_boundaries(&body, usize::MAX).is_err());
        assert!(crate::edge_geometry(&body, &[usize::MAX]).is_err());
    }
}
/// The point of `s` at `uv`.
fn surface_point(s: &scx_surface::Surface, uv: [f64; 2]) -> Vec3 {
    let p = s.jet::<0>(scx_num::vector2d::Point2::new(uv[0], uv[1]), [scx_nurbs::Approach::Above; 2]).point();
    Vec3::new(p.x, p.y, p.z)
}

#[test]
fn exact_face_adapter_keeps_a_curved_exterior_first() {
    use solidcraft_values::{Loop2, Plane, Region2, Vec2};
    let region = Region2 { outer: Loop2::circle(Vec2::ZERO, 3.0), holes: vec![Loop2::circle(Vec2::ZERO, 1.0)] };
    let body = crate::patch_region(&Plane::XY, &region).unwrap();
    let reordered = body;
    let face = crate::face_geometry(&reordered, 0).unwrap();
    assert_eq!(face.outer, 0);
    assert_eq!(face.loops.len(), 2);
    let spans = crate::face_parameter_span(&reordered, 0).unwrap();
    for span in spans {
        assert!((span[0] + 3.0).abs() < 1e-8 && (span[1] - 3.0).abs() < 1e-8);
    }
    let adjacency = crate::face_boundaries(&reordered, 0).unwrap();
    assert_eq!(adjacency[face.outer].len(), face.loops[face.outer].len());
}

#[test]
fn oblique_parameter_trims_stay_on_the_exact_surface_and_split_sewing_keeps_rim_history() {
    use solidcraft_geom::bspline::NurbsSurface;
    let points: Vec<_> = (0..3)
        .flat_map(|j| {
            (0..3).map(move |i| Vec3::new(i as f64 / 2.0, j as f64 / 2.0, (if i == 2 { 1.0 } else { 0.0 }) + (if j == 2 { 1.0 } else { 0.0 })))
        })
        .collect();
    let surface = NurbsSurface::new([2, 2], std::array::from_fn(|_| vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]), &points, &[1.0; 9]).unwrap();
    let diamond = vec![[0.5, 0.0], [1.0, 0.5], [0.5, 1.0], [0.0, 0.5]];
    let trimmed = crate::nurbs_region_sheet(&surface, &[diamond]).unwrap();
    assert!(trimmed.is_surface());
    for edge in crate::face_geometry(&trimmed, 0).unwrap().loops.into_iter().flatten() {
        for t in [0.0, 0.13, 0.57, 0.91, 1.0] {
            let p = edge.at(t).unwrap().0;
            assert!((p.z - p.x * p.x - p.y * p.y).abs() < 1e-10);
        }
    }
    assert!(!trimmed.mesh(&crate::MeshTolerance::chord(0.005)).unwrap().triangles.is_empty());
    let base = crate::box_solid(Vec3::ZERO, Vec3::new(2.0, 2.0, 2.0)).unwrap();
    let top = (0..base.face_count()).find(|&i| base.planar_face(i).is_some_and(|p| p.normal().z > 0.99)).unwrap();
    let open = crate::remove_faces(&base, &[top]).unwrap();
    let surface = NurbsSurface::new(
        [1, 1],
        std::array::from_fn(|_| vec![0.0, 0.0, 1.0, 1.0]),
        &[Vec3::new(0.0, 0.0, 2.0), Vec3::new(2.0, 0.0, 2.0), Vec3::new(0.0, 2.0, 2.0), Vec3::new(2.0, 2.0, 2.0)],
        &[1.0; 4],
    )
    .unwrap();
    let sheets: Vec<_> = (0..2)
        .flat_map(|j| (0..2).map(move |i| (i, j)))
        .map(|(i, j)| {
            let (u, v) = (i as f64 / 2.0, j as f64 / 2.0);
            crate::nurbs_region_sheet(&surface, &[vec![[u, v], [u + 0.5, v], [u + 0.5, v + 0.5], [u, v + 0.5]]]).unwrap()
        })
        .collect();
    let skin = crate::stitch(&sheets.iter().collect::<Vec<_>>(), 1e-6).unwrap();
    let result = crate::stitch_split(&[&open, &skin], 1e-6).unwrap();
    assert!(!result.is_surface() && result.validity().is_empty());
    assert_eq!(result.face_count(), 9);
    assert!((crate::measure(&result).unwrap().volume - 8.0).abs() < 1e-8);
    result.history().unwrap().check(&result, &[&open, &skin]).unwrap();
    assert!(crate::stitch_split(&[], 1e-6).is_err());
    assert!(crate::stitch_split(&[&skin], f64::NAN).is_err());
}
#[test]
#[ignore = "scx KS-40: replace_matched_face of a skin face coincident with a wall (was: scx gap: FormWallContacts — surface replace of a skin face coincident with a base wall)"]
fn matched_face_replacement_qualifies_half_spaces_and_keeps_history() {
    use solidcraft_geom::bspline::{HPoint, NurbsSurface};
    use solidcraft_values::{Loop2, Plane, Vec2};
    let base = crate::box_solid(Vec3::new(-1.0, -1.0, -2.0), Vec3::new(1.0, 1.0, 0.0)).unwrap();
    let top = (0..base.face_count()).find(|&i| base.planar_face(i).unwrap().normal().z > 0.99).unwrap();
    for cut in [false, true] {
        let ctrl = (0..4)
            .flat_map(|j| {
                (0..4).map(move |i| {
                    let z = if (1..3).contains(&i) && (1..3).contains(&j) { if cut { -1.0 } else { 1.0 } } else { 0.0 };
                    HPoint::weighted(Vec3::new(-1.0 + 2.0 * i as f64 / 3.0, -1.0 + 2.0 * j as f64 / 3.0, z), 1.0)
                })
            })
            .collect();
        let surface = NurbsSurface::from_homogeneous([3, 3], std::array::from_fn(|_| vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]), ctrl).unwrap();
        let skin = crate::nurbs_sheet(&surface).unwrap();
        let result = crate::replace_matched_face(&base, top, &skin, cut, 1e-6).unwrap().unwrap_or_else(|| panic!("qualified cut={cut}"));
        assert!(!result.is_surface() && result.validity().is_empty());
        // Mass properties are tessellated (about 3e-4 relative), rather than
        // the exact integral of this bicubic height field.
        let volume = crate::measure(&result).unwrap().volume;
        assert!((volume - if cut { 7.0 } else { 9.0 }).abs() < 0.003, "cut={cut}, volume={volume}");
        result.history().unwrap().check(&result, &[&base, &skin]).unwrap();
        assert!(crate::replace_matched_face(&base, top, &skin, !cut, 1e-6).unwrap().is_none());
        assert!(crate::replace_matched_face(&base, top, &skin, cut, f64::NAN).unwrap().is_none());
    }
    let tool = crate::box_solid(Vec3::new(-1.0, -1.0, -3.0), Vec3::new(1.0, 1.0, 0.0)).unwrap();
    let cap = (0..tool.face_count()).find(|&i| tool.planar_face(i).unwrap().normal().z > 0.99).unwrap();
    let skin = crate::remove_faces(&tool, &[cap]).unwrap();
    assert!(crate::replace_matched_face(&base, top, &skin, true, 1e-6).unwrap().is_none());
    let tool = crate::box_solid(Vec3::new(-1.0, -1.0, -1.0), Vec3::new(1.0, 1.0, 0.0)).unwrap();
    let cap = (0..tool.face_count()).find(|&i| tool.planar_face(i).unwrap().normal().z > 0.99).unwrap();
    let skin = crate::remove_faces(&tool, &[cap]).unwrap();
    let result = crate::replace_matched_face(&base, top, &skin, true, 1e-6).unwrap().expect("coincident walls trimmed");
    assert!(!result.is_surface() && result.validity().is_empty());
    assert_eq!(result.face_count(), 6);
    assert!((crate::measure(&result).unwrap().volume - 4.0).abs() < 1e-8);
    result.history().unwrap().check(&result, &[&base, &skin]).unwrap();

    let square = |r: f64| Loop2::polygon(&[Vec2::new(-r, -r), Vec2::new(r, -r), Vec2::new(r, r), Vec2::new(-r, r)]);
    let frustum = crate::loft(&[(Plane::XY.offset(-2.0), square(0.5)), (Plane::XY, square(1.0))]).unwrap();
    let cap = (0..frustum.face_count()).find(|&i| frustum.planar_face(i).is_some_and(|p| p.normal().z > 0.99)).unwrap();
    let skin = crate::remove_faces(&frustum, &[cap]).unwrap();
    let result = crate::replace_matched_face(&base, top, &skin, true, 1e-6).unwrap().expect("coincident bottom trimmed");
    assert!(!result.is_surface() && result.validity().is_empty());
    let bottom = (0..result.face_count()).find(|&i| result.planar_face(i).is_some_and(|p| p.normal().z < -0.99)).unwrap();
    assert_eq!(crate::face_geometry(&result, bottom).unwrap().loops.len(), 2);
    assert!((crate::measure(&result).unwrap().volume - 10.0 / 3.0).abs() < 1e-8);
    let history = result.history().unwrap();
    history.check(&result, &[&base, &skin]).unwrap();
    let old_bottom = (0..base.face_count()).find(|&i| base.planar_face(i).is_some_and(|p| p.normal().z < -0.99)).unwrap();
    assert!(history.faces[bottom].origins.contains(&crate::history::FaceOrigin::Face { operand: 0, face: old_bottom }));
    assert!(history.faces.iter().all(|face| !face.origins.is_empty()), "every face comes from the exact input surfaces");
    assert!(
        history.edges.iter().any(|edge| edge.origins.iter().any(|origin| matches!(origin, crate::history::EdgeOrigin::Edge { operand: 1, .. }))),
        "the trimmed inner rim keeps the original skin curves' lineage"
    );
    // With no interior skin left, the fast path must decline without
    // manufacturing a sheet or disturbing the support. The normal Boolean
    // path decides the complete-removal result.
    let all_on_walls = crate::remove_faces(&base, &[top]).unwrap();
    assert!(crate::replace_matched_face(&base, top, &all_on_walls, true, 1e-6).unwrap().is_none());
    assert!((crate::measure(&base).unwrap().volume - 8.0).abs() < 1e-10);
}
#[test]
fn matched_face_join_accepts_separated_curved_and_concave_supports() {
    use solidcraft_values::{Loop2, Plane, Region2, Vec2};
    let outline = [(0., 0.), (2., 0.), (2., 1.), (1., 1.), (1., 2.), (0., 2.)].map(|(x, y)| Vec2::new(x, y));
    let region = Region2 { outer: Loop2::polygon(&outline), holes: vec![] };
    let prism = |a, b| crate::extrude(&Plane::XY, std::slice::from_ref(&region), a, b).unwrap().pop().unwrap();
    let cylinder = |z, height| crate::cylinder(Vec3::new(0., 0., z), Vec3::Z, 1., height).unwrap();
    let cap =
        |body: &crate::Body, normal| (0..body.face_count()).find(|&i| body.planar_face(i).is_some_and(|p| p.normal().dot(normal) > 0.99)).unwrap();
    for (base, upper, intruding, expected) in
        [(prism(-2., 0.), prism(0., 1.), prism(-1., 0.), 9.), (cylinder(-2., 2.), cylinder(0., 1.), cylinder(-1., 1.), 3. * std::f64::consts::PI)]
    {
        let top = cap(&base, Vec3::Z);
        let skin = crate::remove_faces(&upper, &[cap(&upper, -Vec3::Z)]).unwrap();
        let joined = crate::replace_matched_face(&base, top, &skin, false, 1e-6).unwrap().expect("separated skin joins at the rim");
        assert!(!joined.is_surface() && joined.validity().is_empty());
        let volume = crate::measure(&joined).unwrap().volume;
        assert!((volume - expected).abs() < 0.005, "expected {expected}, got {volume}");
        joined.history().unwrap().check(&joined, &[&base, &skin]).unwrap();

        let skin = crate::remove_faces(&intruding, &[cap(&intruding, Vec3::Z)]).unwrap();
        assert!(crate::replace_matched_face(&base, top, &skin, false, 1e-6).unwrap().is_none());
    }
}

/// #18783: the oblique clevis from the report, about 6 m from the origin. STEP joins the
/// cylinder patches into whole faces; their oblique trim chords must be parted on the curves
/// before either the display or the strict export triangulation can use them.
#[test]
fn an_oblique_clevis_meshes_after_a_step_round_trip() {
    let x = Vec3::new(0.657964, 0.376525, 0.65216);
    let y = Vec3::new(-0.753049, 0.328982, 0.569814);
    let block = |origin, lo: Vec2, hi: Vec2, depth| {
        let plane = Plane::new(origin, x, y).expect("the report's sketch plane");
        let region = Region2 { outer: Loop2::polygon(&[lo, Vec2::new(hi.x, lo.y), hi, Vec2::new(lo.x, hi.y)]), holes: vec![] };
        ok(crate::extrude(&plane, &[region], 0.0, depth)).pop().expect("one prism")
    };
    let body = block(Vec3::new(120.0, -5973.590675, 323.515737), Vec2::new(-22.0, -22.0), Vec2::new(82.0, 22.0), 42.0);
    let slot = block(Vec3::new(120.0, -5984.415993, 329.765737), Vec2::new(-23.0, -23.0), Vec2::new(32.0, 23.0), 17.0);
    let body = cut(&body, &slot);
    let cross_hole = ok(crate::cylinder(Vec3::new(120.0, -5972.72465, 323.015737), Vec3::new(0.0, -0.866025, 0.5), 8.5, 44.0));
    let body = cut(&body, &cross_hole);
    let bore = ok(crate::cylinder(Vec3::new(174.611031, -5960.525667, 388.144994), -x, 8.0, 22.0));
    let body = cut(&body, &bore);
    let step = ok(crate::step_export(&[&body], "SolidCraft"));
    let imported = ok(crate::step_import(&step)).bodies.into_iter().next().expect("the clevis").body;
    for (name, body) in [("constructed clevis", &body), ("STEP clevis", &imported)] {
        let tolerance = crate::MeshTolerance::export_of(body.size());
        let display = ok(body.mesh(&tolerance));
        assert!(!display.triangles.is_empty(), "{name}");
        assert_watertight(&display, name);
        let (export, stats) = ok(body.export_mesh(&crate::MeshSpec::chord(tolerance.chord)));
        assert!(!export.triangles.is_empty(), "{name}");
        assert!(stats.lenient.is_empty(), "{name}: {:?}", stats.lenient);
        assert_watertight(&export, name);
    }
}

/// A plan with a face left out (built by hand: the box's own plan less face 2's share) is noted
/// as a hole naming the face, with scx's cause where the stats give one, and each edge left out
/// is noted too. A whole plan has no notes, and an export with a hole is refused naming it.
///
/// Test change (port, behaviour decision 98, APP-1): the notes name faces and edges by their
/// numbers counted from 1: face index 2 and edge index 3 are "face 3" and "edge 4" (main: "face 2", "edge 3").
#[test]
fn a_plan_with_a_face_left_out_is_noted_as_a_hole() {
    let body = ok(crate::box_solid(Vec3::ZERO, Vec3::new(2.0, 3.0, 4.0)));
    let whole = ok(body.mesh_plan(&crate::display_tolerance(body.size())));
    assert!(crate::mesh_cache::display_notes(&body, &whole, &[], &[]).is_empty());
    let two = ok(body.plan_face_index(2));
    let mut holed = whole.clone();
    holed.faces.retain(|f| f.face != two);
    assert_eq!(holed.faces.len(), 5);
    assert_eq!(crate::mesh_cache::display_notes(&body, &holed, &[], &[]), ["face 3: no triangles"]);
    let refused = scx_tess::RefusedFace { face: two, reason: scx_tess::TessError::Cancelled };
    let edge = scx_tess::RefusedEdge { edge: ok(body.plan_edge_index(3)), reason: scx_tess::TessError::Cancelled };
    let notes = crate::mesh_cache::display_notes(&body, &holed, &[refused], &[edge]);
    assert_eq!(notes.len(), 2, "{notes:?}");
    assert!(notes[0].starts_with("face 3: no triangles (") && notes[0].len() > "face 3: no triangles ()".len(), "{}", notes[0]);
    assert!(notes[1].starts_with("edge 4: not sampled ("), "{}", notes[1]);
}

/// Face and edge ids are slots, and a cut leaves dead ones: a box with a hole has more face
/// slots than faces. Every face of its plan is numbered as the body numbers it, a dead slot is
/// numbered by none, the mesh has every face's triangles and every edge, and nothing is noted
/// as a hole.
#[test]
fn a_body_with_dead_face_slots_numbers_its_plan_by_live_face() {
    let block = ok(crate::box_solid(Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0)));
    let pin = ok(crate::cylinder(Vec3::new(5.0, 5.0, -1.0), Vec3::Z, 2.0, 12.0));
    let body = cut(&block, &pin);
    let ids = body.ids().unwrap();
    let slots = ids.faces.iter().map(|f| f.index() + 1).max().unwrap_or(0);
    assert!(slots > body.face_count(), "the cut leaves a dead face slot: {slots} slots, {} faces", body.face_count());
    let plan = ok(body.mesh_plan(&crate::display_tolerance(body.size())));
    let faces = body.plan_face_numbers();
    assert_eq!(faces.iter().filter(|&&n| n == crate::mesh_cache::NO_NUMBER).count(), slots - body.face_count());
    let mut seen = vec![false; body.face_count()];
    for f in &plan.faces {
        let n = faces[f.face.index()];
        assert_eq!(Some(n as usize), body.face_of_plan(f.face));
        seen[n as usize] = true;
    }
    assert!(seen.iter().all(|s| *s), "{seen:?}");
    let edges = body.plan_edge_numbers();
    for (slot, line) in plan.edges().iter().enumerate() {
        if !line.is_empty() {
            assert!((edges[slot] as usize) < body.edge_count(), "edge slot {slot}");
        }
    }
    let m = ok(body.mesh_of(&plan));
    let mut on: Vec<u32> = m.tri_face.clone();
    on.sort_unstable();
    on.dedup();
    assert_eq!(on, (0..body.face_count() as u32).collect::<Vec<_>>());
    assert_eq!(m.edges.len(), body.edge_count());
    assert!(crate::mesh_cache::display_notes(&body, &plan, &[], &[]).is_empty());
}

#[test]
fn a_sphere_meeting_a_plate_at_a_shallow_angle_exports_without_needles_or_folds() {
    let plate = ok(crate::box_solid(Vec3::new(-30.0, -30.0, -10.0), Vec3::new(30.0, 30.0, 0.0)));
    let center = Vec3::new(0.0, 0.0, 19.9);
    let ball = ok(crate::sphere(center, 20.0));
    let Some(part) = ok(crate::boolean(&plate, &ball, BoolOp::Union)) else { panic!("join") };
    let volume = 36_000.0 + 4.0 / 3.0 * PI * 8000.0 - PI * 0.01 * 59.9 / 3.0;
    assert!((ok(crate::measure(&part)).volume - volume).abs() < 0.01);
    for chord in [0.085, 0.098, 0.110] {
        let name = format!("chord {chord}");
        let (m, stats) = ok(part.export_mesh(&crate::MeshSpec::chord(chord)));
        assert!(stats.lenient.is_empty(), "{name}: {:?}", stats.lenient);
        assert_watertight(&m, &name);
        let measured = m.measure();
        assert!((measured.volume - volume).abs() <= measured.area * chord, "{name}: volume {} vs {volume}", measured.volume);
        let mut smallest = 180f64;
        for t in &m.triangles {
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            let corner = |p: Vec3, q: Vec3, r: Vec3| ((q - p).dot(r - p) / ((q - p).len() * (r - p).len())).clamp(-1.0, 1.0).det_acos().to_degrees();
            smallest = smallest.min(corner(a, b, c)).min(corner(b, c, a)).min(corner(c, a, b));
            let n = (b - a).cross(c - a);
            let mid = (a + b + c) * (1.0 / 3.0);
            // The side each triangle must face: up on the plate's top, down on its bottom, out
            // of the sphere above the plate and out of the box on its sides.
            let out = if [a, b, c].iter().all(|p| p.z.abs() < 1e-6) {
                Vec3::Z
            } else if [a, b, c].iter().all(|p| (p.z + 10.0).abs() < 1e-6) {
                -Vec3::Z
            } else if mid.z > 0.05 {
                mid - center
            } else {
                Vec3::new(mid.x, mid.y, 0.0)
            };
            assert!(n.dot(out) > 0.0, "{name}: folded facet {a:?} {b:?} {c:?}");
        }
        assert!(smallest > 20.0, "{name}: a needle of {smallest:.3}°");
    }
}

/// Two pipes of one diameter in a T, the cross pipe's seam through a corner of the hole the
/// other pipe makes in it, an end rounded (T-7752): the hole's loop and the seam's other side
/// pass that corner twice, once from each of the hole's edges, their pcurves a hair apart there.
/// Both passes are one point of the face's (u, v), not two whose constraints cross (the face was
/// filled leniently, with holes, and refused on export).
#[test]
fn hole_touching_a_seam_twice_is_watertight() {
    let pipe = |from: Vec3, to: Vec3, x: Vec3, y: Vec3| {
        let plane = Plane { origin: from, x, y };
        let region = Region2 { outer: Loop2::circle(Vec2::ZERO, 12.5), holes: Vec::new() };
        ok(crate::sweep(&plane, &region, &[crate::PathSeg::Line { a: from, b: to }]))
    };
    // The cross pipe's seam (its circle's start) at +Y, through the T's corner at (0, 12.5, 0).
    let cross = pipe(Vec3::new(-50.0, 0.0, 0.0), Vec3::new(50.0, 0.0, 0.0), Vec3::Y, Vec3::Z);
    let stem = pipe(Vec3::ZERO, Vec3::new(0.0, 0.0, 50.0), Vec3::X, Vec3::Y);
    let tee = match crate::boolean(&cross, &stem, BoolOp::Union) {
        Ok(Some(b)) => b,
        other => panic!("union: {other:?}"),
    };
    // The cross pipe's end at x = -50 rounded, alone and with one of the T's edges.
    for (name, edges) in
        [("end", vec![Vec3::new(-50.0, 0.0, 12.5)]), ("end and T edge", vec![Vec3::new(-50.0, 0.0, 12.5), Vec3::new(-12.5, 0.0, 12.5)])]
    {
        let body = ok(crate::fillet(&tee, &edges, 5.0));
        let size = body.size();
        let (m, _) = plan_body(&body, size * 1e-3);
        assert_watertight(&m, name);
        let exported = body.export_mesh(&crate::MeshSpec::chord(size * 2e-4));
        let Ok((e, _)) = exported else { panic!("{name}: export: {exported:?}") };
        assert_watertight(&e, name);
        // Short of the body's volume by at most about its area times the chord.
        let (volume, chord) = (ok(crate::measure(&body)).volume, size * 2e-4);
        let (got, area) = (e.measure().volume, e.measure().area);
        assert!((got - volume).abs() <= area * chord * 1.5, "{name}: {got} vs {volume}");
    }
}

/// An S-shaped spline edge whose middle lies on its chord stays within the chord asked for
/// (solidcore's #37225, #37274): y = 3h t(1 - t)(1 - 2t), zero at the middle and largest at
/// t = 0.21 and 0.79.
#[test]
fn an_s_shaped_edge_stays_within_the_chord() {
    let h = 0.043;
    let row = |z: f64| [Vec3::new(0.0, 0.0, z), Vec3::new(1.3, h, z), Vec3::new(2.6, -h, z), Vec3::new(3.9, 0.0, z)];
    let points = [row(0.0), row(1.0)].concat();
    let knots = [vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], vec![0.0, 0.0, 1.0, 1.0]];
    let net = solidcraft_geom::bspline::NurbsSurface::new([3, 1], knots, &points, &[1.0; 8]).unwrap();
    let sheet = crate::surfaces::tensor_sheet(&net).unwrap();
    for chord in [0.002, 0.001] {
        let (_, lines) = sheet.edge_faces_and_lines(chord);
        let long: Vec<_> = lines.iter().filter(|l| l.first().zip(l.last()).is_some_and(|(a, b)| a.dist(*b) > 3.0)).collect();
        assert_eq!(long.len(), 2);
        for line in long {
            let z = line[0].z;
            for k in 0..=1000 {
                let t = f64::from(k) / 1000.0;
                // 3t(1-t)^2 h - 3t^2(1-t) h
                let p = Vec3::new(3.9 * t, 3.0 * h * t * (1.0 - t) * (1.0 - 2.0 * t), z);
                let off = line
                    .windows(2)
                    .map(|w| {
                        let d = w[1] - w[0];
                        let s = ((p - w[0]).dot(d) / d.dot(d)).clamp(0.0, 1.0);
                        p.dist(w[0] + d * s)
                    })
                    .fold(f64::INFINITY, f64::min);
                assert!(off <= chord * (1.0 + 1e-9), "{off} at chord {chord}, {} points", line.len());
            }
        }
    }
}
