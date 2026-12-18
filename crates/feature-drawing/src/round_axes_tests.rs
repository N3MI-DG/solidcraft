//! Test change: main built these bodies as solidcore records by hand; the scan now reads a
//! [`RoundBody`], so the same bodies are built in a small stand-in for the record (faces on a
//! cylinder frame, circle and straight edges, vertices) that answers it as the kernel does: a
//! circle's semi-axes from its frame, its inside points at the quarters of its interval or, when it
//! is held on a NURBS form, that form's control points. The bodies and expectations are main's.
use super::*;
use solidcraft_math::det::DetMath;

const L: f64 = 80.0;
const R: f64 = 10.0;

/// A frame at `origin` whose axis is X.
#[derive(Clone, Copy)]
struct Frame {
    origin: [f64; 3],
    x_axis: [f64; 3],
    y_axis: [f64; 3],
}

fn frame(origin: [f64; 3]) -> Frame {
    Frame { origin, x_axis: [0.0, 1.0, 0.0], y_axis: [0.0, 0.0, 1.0] }
}

#[derive(Clone)]
enum Curve {
    Circle { frame: Frame, radius: f64 },
    Line,
}

#[derive(Clone)]
struct Edge {
    curve: Curve,
    nurbs: Option<Vec<[f64; 3]>>,
    interval: [f64; 2],
    vertices: [u32; 2],
}

#[derive(Clone)]
struct Face {
    frame: Frame,
    radius: f64,
    loop_edges: Vec<u32>,
}

#[derive(Clone)]
struct Brep {
    tolerance: f64,
    faces: Vec<Face>,
    edges: Vec<Edge>,
    vertices: Vec<[f64; 3]>,
}

impl RoundBody for Brep {
    fn face_count(&self) -> usize {
        self.faces.len()
    }
    fn tolerance(&self) -> f64 {
        self.tolerance
    }
    fn round_axis(&self, face: usize) -> Option<(Vec3, Vec3)> {
        let f = self.faces.get(face)?;
        (f.radius.is_finite() && f.radius > 0.0).then(|| (Vec3::from(f.frame.origin), Vec3::from(f.frame.x_axis).cross(Vec3::from(f.frame.y_axis))))
    }
    fn edge_uses(&self, face: usize) -> Vec<(usize, usize)> {
        let mut uses: BTreeMap<usize, usize> = BTreeMap::new();
        for e in self.faces.get(face).map(|f| f.loop_edges.as_slice()).unwrap_or_default() {
            *uses.entry(*e as usize).or_insert(0) += 1;
        }
        uses.into_iter().collect()
    }
    fn edge(&self, edge: usize) -> Option<RoundEdge> {
        let e = self.edges.get(edge)?;
        let ends = e.vertices.iter().filter_map(|v| self.vertices.get(*v as usize)).map(|p| Vec3::from(*p)).collect();
        let curve = match e.curve {
            Curve::Circle { frame, radius } => {
                let (c, x, y) = (Vec3::from(frame.origin), Vec3::from(frame.x_axis) * radius, Vec3::from(frame.y_axis) * radius);
                let [t0, t1] = e.interval;
                let inside = match &e.nurbs {
                    Some(points) => points.iter().map(|p| Vec3::from(*p)).collect(),
                    None if t0.is_finite() && t1.is_finite() => {
                        (1..4).map(|k| t0 + (t1 - t0) * f64::from(k) / 4.0).map(|t| c + x * t.det_cos() + y * t.det_sin()).collect()
                    }
                    None => Vec::new(),
                };
                RimCurve::Conic { centre: c, semi: [x, y], circle: true, inside }
            }
            Curve::Line => RimCurve::Line,
        };
        Some(RoundEdge { ends, curve })
    }
}

fn edge(curve: Curve, interval: [f64; 2], vertices: [u32; 2]) -> Edge {
    Edge { curve, nurbs: None, interval, vertices }
}

/// A cylinder face of radius `r` on the X axis from `x0` to `x1`, `sweep` radians round from +Y,
/// appended to `b`: closed by a seam for a whole turn, else with two straight sides.
fn add_round(b: &mut Brep, x0: f64, x1: f64, r: f64, sweep: f64) {
    let v = b.vertices.len() as u32;
    let e = b.edges.len() as u32;
    let at = |x: f64, t: f64| [x, r * t.det_cos(), r * t.det_sin()];
    let whole = sweep >= TAU;
    b.vertices.extend([at(x0, 0.0), at(x0, sweep), at(x1, 0.0), at(x1, sweep)]);
    let rim = |x: f64| Curve::Circle { frame: frame([x, 0.0, 0.0]), radius: r };
    let (low, high) = if whole { ([v, v], [v + 2, v + 2]) } else { ([v, v + 1], [v + 2, v + 3]) };
    let mut edges =
        vec![edge(rim(x0), [0.0, sweep.min(TAU)], low), edge(rim(x1), [0.0, sweep.min(TAU)], high), edge(Curve::Line, [0.0, 1.0], [v, v + 2])];
    let loop_edges = if whole {
        vec![e, e + 2, e + 1, e + 2]
    } else {
        edges.push(edge(Curve::Line, [0.0, 1.0], [v + 1, v + 3]));
        vec![e, e + 3, e + 1, e + 2]
    };
    b.edges.append(&mut edges);
    b.faces.push(Face { frame: frame([x0, 0.0, 0.0]), radius: r, loop_edges });
}

fn round(sweep: f64) -> Brep {
    let mut b = Brep { tolerance: 1e-7, faces: Vec::new(), edges: Vec::new(), vertices: Vec::new() };
    add_round(&mut b, 0.0, L, R, sweep);
    b
}

const FRONT: Vec3 = Vec3::new(0.0, 1.0, 0.0);

fn near(a: Vec3, b: Vec3) -> bool {
    a.dist(b) < 1e-9
}

#[test]
fn a_whole_cylinder_seen_from_the_side_has_one_axis_its_length() {
    let found = side_on_axes(&round(TAU), FRONT).unwrap();
    assert_eq!(found.len(), 1, "{found:?}");
    assert!(near(found[0].ends[0], Vec3::new(0.0, 0.0, 0.0)) && near(found[0].ends[1], Vec3::new(L, 0.0, 0.0)), "{found:?}");
    assert_eq!((found[0].faces.as_slice(), found[0].rims.as_slice()), (&[0][..], &[0, 1][..]));
}

/// Seen from any side square to the axis it has its line; seen along it, none (it has a mark).
#[test]
fn only_a_view_square_to_the_axis_sees_it_from_the_side() {
    let b = round(TAU);
    for n in [Vec3::new(0.0, 0.0, -1.0), Vec3::new(0.0, 0.6, 0.8), FRONT * 1e-3] {
        assert_eq!(side_on_axes(&b, n).unwrap().len(), 1, "{n:?}");
    }
    for n in [Vec3::new(1.0, 0.0, 0.0), Vec3::new(-1.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.0), Vec3::new(1e-5, 1.0, 0.0)] {
        assert!(side_on_axes(&b, n).unwrap().is_empty(), "{n:?}");
    }
}

/// A fillet's quarter round, a bend's half and a slot's end have no centre line; a keyed shaft that
/// goes most of the way round has one.
#[test]
fn only_more_than_half_a_turn_is_a_round_feature() {
    for sweep in [PI / 2.0, PI, PI - 0.1] {
        assert!(side_on_axes(&round(sweep), FRONT).unwrap().is_empty(), "{sweep}");
    }
    for sweep in [PI + 0.01, 1.5 * PI, TAU - 0.3] {
        assert_eq!(side_on_axes(&round(sweep), FRONT).unwrap().len(), 1, "{sweep}");
    }
}

/// A step and a coaxial bore share one axis over their whole length; a round on another axis has
/// its own.
#[test]
fn coaxial_faces_share_one_axis() {
    let mut b = round(TAU);
    add_round(&mut b, L, L + 30.0, 6.0, TAU);
    add_round(&mut b, -5.0, 20.0, 3.0, TAU);
    let found = side_on_axes(&b, FRONT).unwrap();
    assert_eq!(found.len(), 1, "{found:?}");
    assert!(near(found[0].ends[0], Vec3::new(-5.0, 0.0, 0.0)) && near(found[0].ends[1], Vec3::new(L + 30.0, 0.0, 0.0)), "{found:?}");
    assert_eq!(found[0].faces, vec![0, 1, 2]);
    let mut apart = round(TAU);
    add_round(&mut apart, 0.0, L, R, TAU);
    for v in apart.vertices.iter_mut().skip(4) {
        v[2] += 40.0;
    }
    if let Some(f) = apart.faces.get_mut(1) {
        f.frame.origin[2] += 40.0;
    }
    assert_eq!(side_on_axes(&apart, FRONT).unwrap().len(), 2);
}

/// A rim held on its NURBS form is read by its control points, which lie inside its arc.
#[test]
fn a_rim_on_its_nurbs_form_is_read_by_its_control_points() {
    let mut b = round(1.5 * PI);
    let points = (0..=6).map(|k| f64::from(k) * 0.25 * PI).map(|t| [0.0, R * t.det_cos(), R * t.det_sin()]).collect();
    if let Some(e) = b.edges.get_mut(0) {
        e.nurbs = Some(points);
        e.interval = [f64::NAN, f64::NAN];
    }
    if let Some(e) = b.edges.get_mut(1) {
        e.interval = [f64::NAN, f64::NAN];
    }
    assert_eq!(side_on_axes(&b, FRONT).unwrap().len(), 1);
}

/// Hostile numbers never panic: a face that isn't finite is left out, a view direction that isn't
/// one and a body past the bounds are refused.
#[test]
fn hostile_records_never_panic() {
    let mut b = round(TAU);
    if let Some(f) = b.faces.get_mut(0) {
        f.frame.origin[0] = f64::NAN;
    }
    assert!(side_on_axes(&b, FRONT).unwrap().is_empty());
    for n in [Vec3::new(0.0, 0.0, 0.0), Vec3::new(f64::NAN, 1.0, 0.0), Vec3::new(f64::INFINITY, 0.0, 0.0)] {
        assert!(side_on_axes(&round(TAU), n).is_err(), "{n:?}");
    }
    let mut huge = round(TAU);
    for v in &mut huge.vertices {
        *v = v.map(|c| c * 1e300);
    }
    huge.edges.iter_mut().for_each(|e| e.vertices = [99, 99]);
    let _ = side_on_axes(&huge, FRONT).unwrap();
    let mut many = round(TAU);
    many.faces = vec![many.faces[0].clone(); MAX_ROUND_FACES + 1];
    assert!(side_on_axes(&many, FRONT).is_err());
    many.faces = vec![many.faces[0].clone(); MAX_FACES + 1];
    assert!(side_on_axes(&many, FRONT).is_err());
    many.faces.truncate(1);
    many.tolerance = f64::NAN;
    assert_eq!(side_on_axes(&many, FRONT).unwrap().len(), 1);
}
