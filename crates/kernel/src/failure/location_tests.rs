use super::*;
use solidcraft_values::Vec3;

/// An error with its place keeps its words, its kind (as [`crate::KernelError::peeled`] reads
/// it) and its code's words, and gives its place back; words alone give none.
#[test]
fn an_error_carries_its_place_in_its_value() {
    use crate::KernelError as E;
    let plain = E::TooLarge("the fillet is larger than the faces beside its edges allow".into());
    let placed = plain.clone().at(Site::point(Vec3::new(1.0, 2.0, 3.0)));
    assert_eq!(placed.to_string(), plain.to_string());
    assert_eq!(placed.peeled(), &plain);
    assert_eq!(placed.location().and_then(|l| l.point), Some([1.0, 2.0, 3.0]));
    assert_eq!(E::Refused("refused at (9, 9, 9)".into()).location(), None, "words are never read for a place");
    // More said after it keeps its kind and its place.
    let said = placed.clone().failed_and(" (more)");
    assert_eq!((said.peeled().clone(), said.location()), (plain.clone(), placed.location()));
    let refused = E::Refused("no".into()).at(Site::point(Vec3::new(4.0, 5.0, 6.0))).failed_and(" (more)");
    assert_eq!((refused.to_string(), refused.location().and_then(|l| l.point)), ("refused: no (more)".to_string(), Some([4.0, 5.0, 6.0])));
    // A second place fills what the first lacks, never replaces it.
    let twice = placed.clone().at(FailureLocation { point: Some([7.0, 7.0, 7.0]), parameter: Some(0.5), ..FailureLocation::default() });
    assert_eq!(twice.location().map(|l| (l.point, l.parameter)), Some((Some([1.0, 2.0, 3.0]), Some(0.5))));
    // A panic and a stop have no place.
    assert!(matches!(E::Internal("x".into()).at(Site::point(Vec3::ZERO)), E::Internal(_)));
}

/// The place travels with the error across threads: made on a worker, read on the caller.
#[test]
fn an_errors_place_crosses_threads() {
    let body = crate::box_solid(Vec3::ZERO, Vec3::new(10.0, 20.0, 30.0)).unwrap();
    let e = std::thread::spawn(move || crate::pick_edges(&body, &[crate::EdgePick::Point(Vec3::new(5.0, 10.0, 15.0))]).unwrap_err()).join().unwrap();
    assert_eq!(e.location().and_then(|l| l.point), Some([5.0, 10.0, 15.0]));
}

/// A fold's point is the kernel's data (its `at`), not read from its words.
#[test]
fn a_fold_is_located_at_its_point() {
    let fold = crate::KernelError::WallFolds { op: "shell".into(), largest: Some(2.0), at: Some([4.0, -5.0, 6.5]) };
    assert_eq!(fold.location().and_then(|l| l.point), Some([4.0, -5.0, 6.5]));
}

/// An edge-only location: the box 10 x 20 x 30 from the origin, its edge along x at y = z = 0.
/// Its shape lies on that edge and reaches both its ends, x = 0 and x = 10; no point or face.
#[test]
fn an_edge_only_location_carries_the_edges_shape() {
    let body = crate::box_solid(Vec3::ZERO, Vec3::new(10.0, 20.0, 30.0)).unwrap();
    let (edge, d) = body.nearest_edge(Vec3::new(5.0, 0.0, 0.0), 1e-6).unwrap().unwrap();
    assert!(d < 1e-9);
    let found = Site { edge: Some(edge), body: Some(body), ..Site::default() }.located();
    assert_eq!((found.point, found.face.is_none()), (None, true));
    let e = found.edge.clone().expect("an edge");
    assert_eq!(e.index, Some(edge));
    let points: Vec<&[f64; 3]> = e.lines.iter().flatten().collect();
    assert!(
        points.len() >= 2 && points.iter().all(|p| p[1].abs() < 1e-9 && p[2].abs() < 1e-9 && (-1e-9..=10.0 + 1e-9).contains(&p[0])),
        "{points:?}"
    );
    let xs = |f: fn(f64, f64) -> f64, start: f64| points.iter().map(|p| p[0]).fold(start, f);
    assert!(xs(f64::min, f64::INFINITY).abs() < 1e-9 && (xs(f64::max, f64::NEG_INFINITY) - 10.0).abs() < 1e-9);
    assert_eq!(found.bounds().map(|(lo, hi)| (lo[0].round(), hi[0].round())), Some((0.0, 10.0)));
}

/// A face-only location: the same box's top face, z = 30. Its shape is its outline, its four
/// edges, all on it, round the 10 x 20 rectangle: 2 (10 + 20) = 60 mm long in all; no point or
/// edge.
#[test]
fn a_face_only_location_carries_the_faces_shape() {
    let body = crate::box_solid(Vec3::ZERO, Vec3::new(10.0, 20.0, 30.0)).unwrap();
    let face = body.face_at(Vec3::new(5.0, 10.0, 30.0), 1e-6).expect("the top face");
    let found = Site { face: Some(face), body: Some(body), ..Site::default() }.located();
    assert_eq!((found.point, found.edge.is_none()), (None, true));
    let f = found.face.expect("a face");
    assert_eq!((f.index, f.lines.len()), (Some(face), 4));
    assert!(f.lines.iter().flatten().all(|p| (p[2] - 30.0).abs() < 1e-9));
    // Each line's length, the sum of its steps: each runs along x or along y, so a step's length
    // is the sum of its moves along the two.
    let step = |a: &[f64; 3], b: &[f64; 3]| (b[0] - a[0]).abs() + (b[1] - a[1]).abs();
    let length: f64 = f.lines.iter().map(|l| l.windows(2).map(|w| step(&w[0], &w[1])).sum::<f64>()).sum();
    assert!((length - 60.0).abs() < 1e-9, "{length}");
}

/// Moved into the world by a placement, every point of the location moves with it.
#[test]
fn a_location_moves_with_its_placement() {
    let body = crate::box_solid(Vec3::ZERO, Vec3::new(10.0, 20.0, 30.0)).unwrap();
    let (edge, _) = body.nearest_edge(Vec3::new(5.0, 0.0, 0.0), 1e-6).unwrap().unwrap();
    let local = Site { point: Some(Vec3::new(5.0, 0.0, 0.0)), edge: Some(edge), body: Some(body), ..Site::default() }.located();
    let world = local.mapped(|[x, y, z]| [x + 100.0, y, z - 7.0]);
    assert_eq!(world.point, Some([105.0, 0.0, -7.0]));
    let (lo, hi) = world.bounds().expect("bounds");
    assert_eq!((lo.map(f64::round), hi.map(f64::round)), ([100.0, 0.0, -7.0], [110.0, 0.0, -7.0]));
}

/// A converted SolidCraft site: a continuity pick that finds no edge says the pick's point, and
/// keeps it as data. The pick is the box 10 x 20 x 30's centre, (5, 10, 15), 11.2 mm from its
/// nearest edge, past the pick's reach (a twentieth of the body's 37.4 mm diagonal).
#[test]
fn a_pick_that_finds_no_edge_keeps_its_point() {
    let body = crate::box_solid(Vec3::ZERO, Vec3::new(10.0, 20.0, 30.0)).unwrap();
    let e = crate::pick_edges(&body, &[crate::EdgePick::Point(Vec3::new(5.0, 10.0, 15.0))]).unwrap_err();
    assert!(e.to_string().contains("of (5, 10, 15)"), "{e}");
    assert_eq!(e.location().and_then(|l| l.point), Some([5.0, 10.0, 15.0]));
}
