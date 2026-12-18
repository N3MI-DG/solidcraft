//! Certified uniform prisms: whether two bodies are the same prism, and the section a body
//! is a prism of along a plane's normal. Both are scx_bodyq's recognition.

use scx_bodyq::{BodyqError, Equivalence, Piece, Recognition};
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2};

fn failed(e: BodyqError) -> crate::KernelError {
    crate::KernelError::Failed(format!("certified prism: {e}"))
}

/// Independently prove equality of two uniform prisms.
/// `None` means unproved, including budget exhaustion; it never grants a copy.
pub fn certified_prism_equivalent(a: &crate::Body, b: &crate::Body) -> crate::Result<Option<bool>> {
    crate::guard("certified prism comparison", || {
        let (Ok(ra), Ok(rb)) = (a.scx(), b.scx()) else { return Ok(None) };
        match crate::scx::with_cx(|cx| scx_bodyq::prism_equivalent(ra, rb, cx)) {
            Ok(Equivalence::Same) => Ok(Some(true)),
            Ok(Equivalence::Different) => Ok(Some(false)),
            Ok(_) => Ok(None),
            Err(BodyqError::Cancelled) => Err(failed(BodyqError::Cancelled)),
            Err(_) => Ok(None),
        }
    })
}

/// A uniform prism along a plane's normal: its levels above the plane and its section in the
/// plane's coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct PrismSection {
    /// The levels of its bottom and its top cap above the plane (`lo < hi`).
    pub lo: f64,
    pub hi: f64,
    /// Its section, exact: lines and arcs, the outer loop counter-clockwise, the holes clockwise.
    pub region: Region2,
    /// How far the levels and section may be off the body's caps, including frame conversion.
    pub tolerance: f64,
}

fn seg(p: &Piece) -> Option<Seg2> {
    match *p {
        Piece::Line { a, b } => Some(Seg2::Line { a: Vec2::new(a.x, a.y), b: Vec2::new(b.x, b.y) }),
        Piece::Arc { center, radius, start, sweep } => Some(Seg2::Arc { center: Vec2::new(center.x, center.y), radius, start, sweep }),
        _ => None,
    }
}

fn loop2(pieces: &[Piece]) -> Option<Loop2> {
    Some(Loop2 { segs: pieces.iter().map(seg).collect::<Option<_>>()? })
}

/// The uniform prism `body` is along `plane`'s normal, when its faces prove it one: two caps
/// square to the normal, every other face a wall running straight between them. The body's
/// current geometry, not how it was made: a tool trimmed by a boolean that left it a prism is
/// one. `None` when that is not proved.
pub fn certified_prism_section(body: &crate::Body, plane: &Plane) -> crate::Result<Option<PrismSection>> {
    crate::guard("certified prism section", || {
        let Ok(brep) = body.scx() else { return Ok(None) };
        let (o, x, y) = (plane.origin, plane.x, plane.y);
        let z = solidcraft_values::Vec3::new(x.y * y.z - x.z * y.y, x.z * y.x - x.x * y.z, x.x * y.y - x.y * y.x);
        let Ok(frame) = scx_num::frame::Frame::from_axes(
            crate::scx::point([o.x, o.y, o.z]),
            crate::scx::vector([x.x, x.y, x.z]),
            crate::scx::vector([z.x, z.y, z.z]),
        ) else {
            return Err(crate::KernelError::Invalid("certified prism section: the plane is not orthonormal".into()));
        };
        let s = match crate::scx::with_cx(|cx| scx_bodyq::prism_section(brep, &frame, cx)) {
            Ok(Recognition::Prism(s)) => s,
            Ok(_) | Err(BodyqError::Unsupported(_) | BodyqError::Exhausted { .. }) => return Ok(None),
            Err(e) => return Err(failed(e)),
        };
        let (Some(outer), Some(holes)) = (loop2(&s.outer), s.holes.iter().map(|h| loop2(h)).collect::<Option<Vec<_>>>()) else {
            return Ok(None);
        };
        Ok(Some(PrismSection { lo: s.lo, hi: s.hi, region: Region2 { outer, holes }, tolerance: s.tolerance.mm() }))
    })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use solidcraft_geom::prelude::*;
    use solidcraft_values::Vec3;

    fn drilled(radius: f64, shift: f64) -> crate::Body {
        let region = Region2 {
            outer: Loop2::polygon(&[Vec2::ZERO, Vec2::new(20., 0.), Vec2::new(20., 20.), Vec2::new(0., 20.)]),
            holes: vec![Loop2::circle(Vec2::new(10. + shift, 10.), radius)],
        };
        crate::extrude(&Plane::XY, &[region], 0., 10.).unwrap().remove(0)
    }

    /// A 10 x 10 tool from z = 0 cut by a pin of radius 2 standing through it, joined to a plate
    /// at z 1 ... 2 (a To Object tool trimmed by its curved target): the lump under the plate is
    /// a prism from 0 to 1 whose section is the square less the pin's circle, 100 - 4π; the lump
    /// above it steps (the pin stands up through it) and is no prism.
    #[test]
    fn a_trimmed_tool_reads_as_the_prism_of_its_current_section() {
        let pin = crate::cylinder(Vec3::new(25., 25., 0.), Vec3::Z, 2., 20.).unwrap();
        let stop = crate::box_solid(Vec3::new(19., 19., 1.), Vec3::new(31., 31., 2.)).unwrap();
        let roof = crate::boolean(&pin, &stop, crate::BoolOp::Union).unwrap().unwrap();
        let square =
            Region2 { outer: Loop2::polygon(&[Vec2::new(20., 20.), Vec2::new(30., 20.), Vec2::new(30., 30.), Vec2::new(20., 30.)]), holes: vec![] };
        let tool = crate::extrude(&Plane::XY, &[square], 0., 25.).unwrap().remove(0);
        let lumps = crate::boolean(&tool, &roof, crate::BoolOp::Cut).unwrap().unwrap().lumps().unwrap();
        assert_eq!(lumps.len(), 2);
        let sections: Vec<Option<PrismSection>> = lumps.iter().map(|l| certified_prism_section(l, &Plane::XY).unwrap()).collect();
        let lower = sections.iter().flatten().collect::<Vec<_>>();
        assert_eq!(lower.len(), 1, "only the lump under the plate is a prism");
        let lower = lower[0];
        assert!(lower.lo.abs() <= lower.tolerance && (lower.hi - 1.).abs() <= lower.tolerance, "{} … {}", lower.lo, lower.hi);
        assert_eq!(lower.region.holes.len(), 1);
        assert!(lower.region.outer.signed_area() > 0. && lower.region.holes[0].signed_area() < 0.);
        assert!((lower.region.area() - (100. - 4. * std::f64::consts::PI)).abs() < 1e-8, "{}", lower.region.area());
    }

    #[test]
    fn a_drilled_prism_and_its_step_reopen_are_the_same_prism() {
        let source = drilled(6., 0.);
        let before = crate::step_export(&[&source], "source").unwrap();
        let imported = crate::step_import(&before).unwrap();
        let copy = &imported.bodies[0].body;
        assert_eq!(certified_prism_equivalent(&source, copy).unwrap(), Some(true));
        assert_eq!(certified_prism_equivalent(&source, &drilled(6.0001, 0.)).unwrap(), Some(false));
        assert_eq!(certified_prism_equivalent(&source, &drilled(6., 0.0001)).unwrap(), Some(false));
    }

    #[test]
    fn a_moved_boolean_prism_matches_its_step_reopen() {
        let stock = crate::box_solid(Vec3::ZERO, Vec3::new(20., 20., 10.)).unwrap();
        let cutter = crate::cylinder(Vec3::new(10., 10., 0.), Vec3::Z, 6., 10.).unwrap();
        let source = crate::boolean(&stock, &cutter, crate::BoolOp::Cut).unwrap().unwrap();
        let moved = crate::transform(&source, Vec3::new(30., 20., 10.), Vec3::ZERO, Vec3::new(1., 2., 3.), 0.7).unwrap();
        let saved = crate::step_export(&[&moved], "actual boolean").unwrap();
        let imported = crate::step_import(&saved).unwrap();
        assert_eq!(certified_prism_equivalent(&moved, &imported.bodies[0].body).unwrap(), Some(true));
    }

    #[test]
    fn a_body_without_brep_is_unproved() {
        let bare = crate::Body::bare(None, None);
        assert_eq!(certified_prism_equivalent(&bare, &drilled(6., 0.)).unwrap(), None);
        assert_eq!(certified_prism_section(&bare, &Plane::XY).unwrap(), None);
    }
}
