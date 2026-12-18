//! Hidden lines of bodies the kernel makes, through scx's hidden lines, against closed forms.

use solidcraft_math::det::DetMath as _;
use std::f64::consts::{FRAC_PI_3, PI};

use scx_brep::{Brep, EdgeShape};
use scx_num::frame::Frame;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use solidcraft_geom::prelude::*;
use solidcraft_kernel::hlr::{DrawnLine, Source, View, Visibility, hidden_lines};
use solidcraft_kernel::*;
use solidcraft_values::{Vec2, Vec3};

const TOLERANCE: f64 = 1e-3;

/// Steps each piece is sampled at: fine enough that a whole circle's chords fall short of its
/// length by well under `TOLERANCE` (scx draws a hole's rim as one closed edge, not halves).
const STEPS: u32 = 512;

/// One drawn piece on the screen: its points (`STEPS` steps of its parameter) and its visibility.
struct Piece {
    points: Vec<Vec2>,
    visible: bool,
}

impl Piece {
    fn length(&self) -> f64 {
        self.points.windows(2).map(|w| (w[1] - w[0]).len()).sum()
    }
}

/// The screen point of `p` under `view`, from the origin.
fn screen(view: &View, p: Point3) -> Vec2 {
    let q = view.screen(p, Point3::new(0., 0., 0.));
    Vec2::new(q.x, q.y)
}

/// Each line's pieces, with whether its source is an edge on a circle.
fn pieces(brep: &Brep, view: &View, l: &DrawnLine) -> Vec<Piece> {
    l.spans
        .iter()
        .map(|s| {
            let (t0, t1) = (s.t.min(), s.t.max());
            let at = |t: f64| match &l.source {
                Source::Edge(e) => match brep.edge(*e).map(|e| e.shape().clone()) {
                    Some(EdgeShape::Curve { curve, .. }) => curve.point(t),
                    _ => Point3::new(f64::NAN, f64::NAN, f64::NAN),
                },
                Source::Silhouette { curve, .. } => curve.point(t),
            };
            let points = (0..=STEPS).map(|i| screen(view, at(t0 + (t1 - t0) * f64::from(i) / f64::from(STEPS)))).collect();
            Piece { points, visible: s.visibility == Visibility::Visible }
        })
        .collect()
}

/// Whether a line is an edge on a circle (`want`), or another edge.
fn is_circle(brep: &Brep, l: &DrawnLine, want: bool) -> bool {
    match &l.source {
        Source::Edge(e) => {
            let circle = matches!(brep.edge(*e).map(|e| e.shape().clone()), Some(EdgeShape::Curve { curve: scx_curve::Curve::Circle(_), .. }));
            circle == want
        }
        _ => false,
    }
}

/// The lines of `body`, drawn looking along `d`, with the view.
fn draw(body: &Body, d: Vec3, up: Vec3) -> (Vec<DrawnLine>, View) {
    let brep = body.scx().unwrap();
    let view = View::new(XVec3::new(d.x, d.y, d.z), XVec3::new(up.x, up.y, up.z)).unwrap();
    let drawing = hidden_lines(&[(brep, Frame::WORLD)], &view).unwrap();
    (drawing.lines, view)
}

/// Total drawn length of `lines`' pieces of a visibility.
fn total(brep: &Brep, view: &View, lines: &[&DrawnLine], visible: bool) -> f64 {
    lines.iter().flat_map(|l| pieces(brep, view, l)).filter(|p| p.visible == visible).map(|p| p.length()).sum()
}

fn near(got: f64, want: f64, what: &str) {
    assert!((got - want).abs() <= TOLERANCE, "{what}: {got} against {want}");
}

/// A cylinder of radius 10 cut by the plane x = 5: rims from -60 to 60 degrees. Seen along z each
/// rim is one arc of a third of a turn on the side x >= 5, the near one visible, the far one
/// behind it; a rim on the wrong angles would leave that side.
#[test]
fn a_cut_cylinders_rims_are_drawn_on_their_own_arc() {
    let round = cylinder(Vec3::ZERO, Vec3::new(0., 0., 1.), 10., 20.).unwrap();
    let keep = box_solid(Vec3::new(5., -20., -5.), Vec3::new(25., 20., 25.)).unwrap();
    let body = boolean(&round, &keep, BoolOp::Intersect).unwrap().unwrap();
    let brep = body.scx().unwrap();
    let (lines, view) = draw(&body, Vec3::new(0., 0., -1.), Vec3::new(0., 1., 0.));
    let rim = 10. * 2. * FRAC_PI_3;
    let rims: Vec<&DrawnLine> = lines.iter().filter(|l| is_circle(brep, l, true)).collect();
    near(total(brep, &view, &rims, true), rim, "near rim");
    near(total(brep, &view, &rims, false), rim, "far rim");
    let drawn: Vec<Vec2> = rims.iter().flat_map(|l| pieces(brep, &view, l)).flat_map(|p| p.points).collect();
    assert!(drawn.len() > 8);
    // Whichever way the view's x runs, the rims keep to one side of the axis, at the radius.
    let side = drawn.iter().map(|p| p.x).fold(0., |a: f64, x| if x.abs() > a.abs() { x } else { a }).signum();
    for p in &drawn {
        assert!((p.x.det_hypot(p.y) - 10.).abs() <= TOLERANCE && p.x * side >= 5. - TOLERANCE, "{p:?}");
    }
    // The chord closes them: 2 * 10 * sin 60 on each end of the flat.
    let flats: Vec<&DrawnLine> = lines.iter().filter(|l| is_circle(brep, l, false)).collect();
    let chord = 20. * FRAC_PI_3.det_sin();
    assert!(total(brep, &view, &flats, true) >= chord - TOLERANCE, "near chord");
    // From the flat side, along x, the rims are level lines as wide as the chord.
    let (lines, view) = draw(&body, Vec3::new(1., 0., 0.), Vec3::new(0., 0., 1.));
    let wide: Vec<Vec2> = lines.iter().filter(|l| is_circle(brep, l, true)).flat_map(|l| pieces(brep, &view, l)).flat_map(|p| p.points).collect();
    let reach = wide.iter().map(|p| p.x.abs()).fold(0., f64::max);
    near(reach, chord / 2., "rims from the flat side");
}

/// A hole of radius 5 through a 40 by 40 by 10 plate. Along z its near rim is a whole circle in
/// sight, the far one under it; from the side, its outline is two hidden lines the
/// plate's thickness long and 5 either side of the axis, and nothing of it shows.
#[test]
fn a_holes_rims_and_outline_are_drawn_where_they_are() {
    let plate = box_solid(Vec3::new(-20., -20., 0.), Vec3::new(20., 20., 10.)).unwrap();
    let bore = cylinder(Vec3::new(0., 0., -5.), Vec3::new(0., 0., 1.), 5., 20.).unwrap();
    let body = boolean(&plate, &bore, BoolOp::Cut).unwrap().unwrap();
    let brep = body.scx().unwrap();
    let (lines, view) = draw(&body, Vec3::new(0., 0., -1.), Vec3::new(0., 1., 0.));
    let rims: Vec<&DrawnLine> = lines.iter().filter(|l| is_circle(brep, l, true)).collect();
    near(total(brep, &view, &rims, true), 2. * PI * 5., "near rim");
    near(total(brep, &view, &rims, false), 2. * PI * 5., "far rim");
    let (lines, view) = draw(&body, Vec3::new(0., 1., 0.), Vec3::new(0., 0., 1.));
    let outline: Vec<&DrawnLine> = lines.iter().filter(|l| matches!(l.source, Source::Silhouette { .. })).collect();
    near(total(brep, &view, &outline, false), 2. * 10., "the outline's hidden length");
    near(total(brep, &view, &outline, true), 0., "the outline in sight");
    for p in outline.iter().flat_map(|l| pieces(brep, &view, l)).flat_map(|p| p.points) {
        assert!((p.x.abs() - 5.).abs() <= TOLERANCE, "{p:?}");
    }
}

/// The same hole seen at a slant, so the far rim is really part in sight and part behind the
/// plate: a point of it shows exactly where the near rim, an ellipse on screen, has it inside.
#[test]
fn a_holes_far_rim_shows_only_through_its_near_rim() {
    let plate = box_solid(Vec3::new(-20., -20., 0.), Vec3::new(20., 20., 10.)).unwrap();
    let bore = cylinder(Vec3::new(0., 0., -5.), Vec3::new(0., 0., 1.), 5., 20.).unwrap();
    let body = boolean(&plate, &bore, BoolOp::Cut).unwrap().unwrap();
    let brep = body.scx().unwrap();
    let (lines, view) = draw(&body, Vec3::new(0., 0.25, -1.), Vec3::new(0., 1., 0.));
    let at = |x: f64, y: f64, z: f64| screen(&view, Point3::new(x, y, z));
    let (o, ax, by) = (at(0., 0., 0.), at(5., 0., 0.), at(0., 5., 0.));
    let (ax, by) = (ax - o, by - o);
    // Radius in the rim's own circle, of a screen point against that rim's centre.
    let radial = |p: Vec2, z: f64| {
        let c = at(0., 0., z);
        let (x, y) = (p.x - c.x, p.y - c.y);
        let det = ax.x * by.y - ax.y * by.x;
        ((x * by.y - y * by.x) / det).det_hypot((ax.x * y - ax.y * x) / det)
    };
    let (mut near_rim, mut far_shown, mut far_hidden) = (0., 0., 0.);
    for l in lines.iter().filter(|l| is_circle(brep, l, true)) {
        for p in pieces(brep, &view, l) {
            let len = p.length();
            if p.points.iter().all(|q| (radial(*q, 10.) - 1.).abs() <= 1e-3) {
                assert!(p.visible);
                near_rim += len;
                continue;
            }
            assert!(p.points.iter().all(|q| (radial(*q, 0.) - 1.).abs() <= 1e-3), "not on a rim");
            for q in &p.points {
                let inside = radial(*q, 10.);
                if p.visible {
                    assert!(inside <= 1. + 1e-3, "{q:?} shows, {inside} out of the near rim");
                } else {
                    assert!(inside >= 1. - 1e-3, "{q:?} hidden, {inside} in the near rim");
                }
            }
            if p.visible { far_shown += len } else { far_hidden += len }
        }
    }
    let ellipse: f64 = (0..4096)
        .map(|i| {
            let at = |k: f64| {
                let t = k * std::f64::consts::TAU / 4096.;
                Vec2::new(ax.x * t.det_cos() + by.x * t.det_sin(), ax.y * t.det_cos() + by.y * t.det_sin())
            };
            (at(f64::from(i) + 1.) - at(f64::from(i))).len()
        })
        .sum();
    assert!((near_rim - ellipse).abs() <= 0.05, "near rim {near_rim} against {ellipse}");
    assert!((far_shown + far_hidden - ellipse).abs() <= 0.05, "far rim {far_shown} + {far_hidden} against {ellipse}");
    assert!(far_shown > 1. && far_hidden > 1., "{far_shown} {far_hidden}");
}
