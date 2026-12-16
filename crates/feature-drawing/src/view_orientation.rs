//! Base-view orientation maths: turning a [`NamedView`] in the paper plane and reading back
//! which named view and in-plane turn a view basis represents.

use solidcraft_geom::drawing_view::NamedView;
use solidcraft_math::det;
use solidcraft_math::prelude::*;
use solidcraft_values::Vec3;

/// Direction and `up` vectors for `view` turned anticlockwise on paper by an angle whose sine
/// and cosine are `sin` and `cos`.
pub fn rotated_looking(view: NamedView, sin: f64, cos: f64) -> ([f64; 3], [f64; 3]) {
    let basis = view.basis();
    let (direction, up) = turned_looking(basis.x, basis.y, sin, cos);
    (vec3_array(direction), vec3_array(up))
}

/// Which [`NamedView`] a view basis `(x, y)` looks along and its anticlockwise in-plane turn
/// in degrees, when its line of sight matches one of [`NamedView::ALL`].
pub fn match_named_view(x: Vec3, y: Vec3) -> Option<(NamedView, f64)> {
    let dir = paper_sight(x, y);
    for named in NamedView::ALL {
        let base = named.basis();
        if same_sight(dir, paper_sight(base.x, base.y)) {
            return Some((named, in_plane_degrees(y, base.x, base.y)));
        }
    }
    None
}

fn vec3_array(v: Vec3) -> [f64; 3] {
    let clean = |c: f64| if c == 0.0 { 0.0 } else { c };
    [clean(v.x), clean(v.y), clean(v.z)]
}

// The sight maths below is main's cad-geom `view_orientation`, plain maths kept here as the port
// has no cad-geom (a candidate for `solidcraft_math`). A view's basis is paper x and paper y; the
// view looks along `y × x`.

/// Two unit sight directions closer than this (one minus their dot product) are the same view.
const SAME_SIGHT: f64 = 1e-6;

/// The direction a paper basis `(x, y)` looks along: `y × x`.
fn paper_sight(x: Vec3, y: Vec3) -> Vec3 {
    y.cross(x)
}

/// Sight direction and `up` for paper basis `(x, y)` turned anticlockwise by an angle whose sine
/// and cosine are `sin` and `cos`. `up` is `x sin + y cos`, which is paper y at a turn of zero.
fn turned_looking(x: Vec3, y: Vec3, sin: f64, cos: f64) -> (Vec3, Vec3) {
    (paper_sight(x, y), x * sin + y * cos)
}

/// Whether `a` and `b` are the same sight direction.
fn same_sight(a: Vec3, b: Vec3) -> bool {
    a.dot(b) > 1.0 - SAME_SIGHT
}

/// Anticlockwise degrees of paper `y` measured in the basis `(base_x, base_y)`.
fn in_plane_degrees(y: Vec3, base_x: Vec3, base_y: Vec3) -> f64 {
    det::atan2(y.dot(base_x), y.dot(base_y)).to_degrees()
}

#[cfg(test)]
mod tests {
    use super::{in_plane_degrees, paper_sight, same_sight, turned_looking};
    use solidcraft_values::Vec3;

    #[test]
    fn a_quarter_turn_of_the_front_basis_looks_along_y_with_x_up() {
        let (direction, up) = turned_looking(Vec3::X, Vec3::Z, 1.0, 0.0);
        assert_eq!(direction, Vec3::Y);
        assert_eq!(up, Vec3::X);
        assert!(same_sight(paper_sight(Vec3::X, Vec3::Z), direction));
        assert!(!same_sight(direction, Vec3::Z));
        assert_eq!(in_plane_degrees(up, Vec3::X, Vec3::Z), 90.0);

        let (direction, up) = turned_looking(Vec3::X, Vec3::Z, 0.0, 1.0);
        assert_eq!(direction, Vec3::Y);
        assert_eq!(up, Vec3::Z);
        assert_eq!(in_plane_degrees(up, Vec3::X, Vec3::Z), 0.0);
    }
}
