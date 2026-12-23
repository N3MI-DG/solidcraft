//! #12760: a round tube measures the same after a STEP export and import.
//!
//! The tube's cylinders have their seams on their frames' x axes; read back, each seam's angle
//! came a rounding short of a whole turn, the cylinder's NURBS form started a quarter early and
//! its last quarter was off the form: the tube measured 14 % over.

use solidcraft_kernel::{
    Body, BoolOp, boolean, box_solid, copy_faces, cylinder, edge_middle, face_min_radius, faces_closest, measure_mass, step_export, step_import,
};
use solidcraft_math::det::DetMath;
use solidcraft_values::Vec3;

#[test]
fn a_tube_measures_the_same_after_a_step_round_trip() {
    // The report's handrail: a round tube 42.4 x 2.6 along (4274.44, 0, 2730.16).
    let d: [f64; 3] = [9079.496433 - 4805.058271, 0.0, 6471.008415 - 3740.849768];
    let len = (d[0] * d[0] + d[2] * d[2]).sqrt();
    let axis = Vec3::new(d[0] / len, 0.0, d[2] / len);
    for base in [Vec3::new(0.0, 447.0, 0.0), Vec3::new(4805.058271, 447.0, 3740.849768)] {
        let outer = cylinder(base, axis, 21.2, len).unwrap();
        let inner = cylinder(Vec3::new(base.x - axis.x, base.y, base.z - axis.z), axis, 18.6, len + 2.0).unwrap();
        let tube = boolean(&outer, &inner, BoolOp::Cut).unwrap().unwrap();
        let built = measure_mass(&tube).unwrap();
        let read = step_import(&step_export(&[&tube], "test").unwrap()).unwrap();
        let back = measure_mass(&read.bodies[0].body).unwrap();
        let exact = std::f64::consts::PI * (21.2_f64.det_powi(2) - 18.6_f64.det_powi(2)) * len;
        assert!((built.volume - exact).abs() < 1e-6 * exact, "built at {base:?}: {} against {exact}", built.volume);
        assert!((back.volume - exact).abs() < 1e-6 * exact, "read back at {base:?}: {} against {exact}", back.volume);
        assert!((back.area - built.area).abs() < 1e-6 * built.area, "read back at {base:?}: area {} against {}", back.area, built.area);
        let (c, b) = (back.centroid, built.centroid);
        let off = ((c.x - b.x).det_powi(2) + (c.y - b.y).det_powi(2) + (c.z - b.z).det_powi(2)).sqrt();
        // At the measure's accuracy (1e-6 of the tube's length); unfixed, thousands of mm off.
        assert!(off < 1e-6 * len, "read back at {base:?}: centre {:?} against {:?}", back.centroid, built.centroid);
    }
}

#[test]
fn tiny_ellipsoid_step_round_trip_far_from_origin() {
    use solidcraft_kernel::{sphere, transform_matrix};
    let expected = 4.0 / 3.0 * std::f64::consts::PI * 0.001 * 1.25;
    // The issue's own turn and move (#29923: its `solid.move` rows, here as columns), the same
    // turn kept at the origin, and a second turn 100 m out along every axis.
    let issue = [[0.6, 0.8, 0.0, 0.0], [-0.224, 0.168, 0.96, 0.0], [0.768, -0.576, 0.28, 0.0], [100_000.0, -200_000.0, 50_000.0, 1.0]];
    let at_origin = [issue[0], issue[1], issue[2], [0.0, 0.0, 0.0, 1.0]];
    let other = [[0.6, 0.8, 0.0, 0.0], [-0.48, 0.36, 0.8, 0.0], [0.64, -0.48, 0.6, 0.0], [100_000.0, 100_000.0, 100_000.0, 1.0]];
    for placed in [issue, at_origin, other] {
        let ball = sphere(Vec3::new(0.0, 0.0, 0.0), 0.1).unwrap();
        let scaled = transform_matrix(&ball, [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.25, 0.0], [0.0, 0.0, 0.0, 1.0]]).unwrap();
        let body = transform_matrix(&scaled, placed).unwrap();
        let read = step_import(&step_export(&[&body], "ellipsoid").unwrap()).unwrap();
        assert_eq!(read.bodies.len(), 1);
        let mass = measure_mass(&read.bodies[0].body).unwrap();
        eprintln!("at {:?}: volume={}, expected={expected}", placed[3], mass.volume);
        assert!((mass.volume - expected).abs() <= expected * 1e-9);
    }
}

#[test]
fn touches_within_finds_a_shared_box_face_and_rejects_a_one_mm_gap() {
    let a = box_solid(Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0)).unwrap();
    let touching = box_solid(Vec3::new(10.0, 0.0, 0.0), Vec3::new(20.0, 10.0, 10.0)).unwrap();
    let apart = box_solid(Vec3::new(11.0, 0.0, 0.0), Vec3::new(21.0, 10.0, 10.0)).unwrap();
    let tol = a.tolerance().max(touching.tolerance());
    assert_eq!(a.touches_within(&touching, tol).unwrap(), Some(true));
    assert_eq!(a.touches_within(&apart, tol).unwrap(), Some(false));
}

/// The wall alone of a cylinder of `radius` and length 4 on the z axis.
fn wall(radius: f64) -> Body {
    let post = cylinder(Vec3::ZERO, Vec3::Z, radius, 4.0).unwrap();
    let sheet = copy_faces(&post, &[Vec3::new(0.0, radius, 2.0)]).unwrap();
    assert_eq!(sheet.face_count(), 1);
    sheet
}

/// Imported edges lie 0.0005 outside the wall's surface, inside the file's 0.001 tolerance. A box
/// that touches the edge, and not the surface, touches the body: the edge counts where it lies.
#[test]
fn touches_within_keeps_tolerant_cylinder_boundary_contact() {
    let (radius, offset) = (2.0, 5e-4);
    let tol = 1e-5;
    // The wall written with its edges at radius 2.0005, its surface then put back to 2.
    let text = step_export(&[&wall(radius + offset)], "wall").unwrap();
    let at = text.find("CYLINDRICAL_SURFACE(").expect("the wall's surface");
    let end = at + text[at..].find(");").expect("the end of the surface");
    let comma = at + text[at..end].rfind(',').expect("the radius");
    assert!((text[comma + 1..end].trim().parse::<f64>().unwrap() - (radius + offset)).abs() < 1e-9, "{}", &text[at..end]);
    let text = format!("{}{radius:?}{}", &text[..=comma], &text[end..]);
    let unit = text.find("UNCERTAINTY_MEASURE_WITH_UNIT(").expect("the file's uncertainty");
    let measure = unit + text[unit..].find("LENGTH_MEASURE(").expect("its length") + "LENGTH_MEASURE(".len();
    let close = measure + text[measure..].find(')').expect("the end of the uncertainty");
    let text = format!("{}1.E-3{}", &text[..measure], &text[close..]);
    let read = step_import(&text).unwrap();
    assert_eq!(read.bodies.len(), 1, "{:?}", read.warnings);
    let sheet = &read.bodies[0].body;
    // The edges stay where the file has them, off the surface.
    let (surface, _) = face_min_radius(sheet, 0).unwrap().expect("a curved wall");
    assert!((surface - radius).abs() < 1e-9, "the surface's radius {surface}");
    for e in 0..sheet.edge_count() {
        let p = edge_middle(sheet, e).unwrap().expect("the edge's middle");
        assert!(((p.x * p.x + p.y * p.y).sqrt() - (radius + offset)).abs() < 1e-6, "edge {e} at {p:?}");
    }
    let corner = |x: f64| box_solid(Vec3::new(x, -0.1, 3.9), Vec3::new(x + 0.1, 0.1, 4.1)).unwrap();
    let other = corner(radius + offset);
    assert_eq!(sheet.touches_within(&other, tol).unwrap(), Some(true));
    assert_eq!(other.touches_within(sheet, tol).unwrap(), Some(true));
}

/// A small box on the axis of a radius 2 wall: their boxes overlap, and the bodies are far from
/// touching. The box's corners are at most 0.1 √2 from the axis, so the gap is 2 − 0.1 √2.
#[test]
fn touches_within_rules_out_a_box_inside_the_walls_own_box() {
    let sheet = wall(2.0);
    let other = box_solid(Vec3::new(-0.1, -0.1, 1.9), Vec3::new(0.1, 0.1, 2.1)).unwrap();
    let around = sheet.face_boxes().unwrap()[0];
    for b in other.face_boxes().unwrap() {
        assert!(!around.intersection(&b).is_empty(), "the box test alone keeps {b:?}");
    }
    let faces: Vec<usize> = (0..other.face_count()).collect();
    let exact = faces_closest(&sheet, &[0], &other, &faces).unwrap().unwrap();
    assert!((exact.distance - (2.0 - 0.1 * 2f64.sqrt())).abs() < 1e-5, "{exact:?}");
    assert_eq!(sheet.touches_within(&other, 1e-5).unwrap(), Some(false));
    assert_eq!(other.touches_within(&sheet, 1e-5).unwrap(), Some(false));
}
