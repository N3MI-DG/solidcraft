//! Raising a band of a planar face (a plastic part's lip): the band along one of the face's
//! boundary loops, a set width into the face, is pushed out along the face's normal. Built
//! face by face on the body (the band's walls continue the walls below, which a boolean union
//! can't join: their faces would coincide).

use scx_curve::Curve;
use solidcraft_geom::Ring;
use solidcraft_kernel::affine::loop_crosses_itself;
pub use solidcraft_kernel::lip_refusal::LipRefusal;
use solidcraft_math::prelude::*;
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec3};

use solidcraft_kernel::affine::{LoopPlacement, loop_placement};
use solidcraft_kernel::assemble::{AFace, AUse, Assembly};
use solidcraft_kernel::body::Body;
use solidcraft_kernel::history::{Change, FaceOrigin, FaceProv};
use solidcraft_kernel::offset::{Surf, surf_of};
use solidcraft_kernel::{KernelError, Result, guard};

use crate::sx;

fn fail(m: &str) -> KernelError {
    KernelError::Failed(format!("raising a band: {m}"))
}

/// A boundary edge of the face, as its ends and, for an arc, its circle: the centre and the
/// angle it turns through about the face's normal from `a` to `b` (positive counter-clockwise;
/// ±2π for a whole circle, whose ends are one point).
#[derive(Clone, Copy)]
struct Piece {
    a: Vec3,
    b: Vec3,
    arc: Option<Arc>,
}

#[derive(Clone, Copy)]
struct Arc {
    centre: Vec3,
    sweep: f64,
}

impl Piece {
    /// The point a fraction `f` of the way along the piece (an arc turning about `n`).
    fn at(&self, n: Vec3, f: f64) -> Vec3 {
        match self.arc {
            None => self.a + (self.b - self.a) * f,
            Some(Arc { centre, sweep }) => {
                let x = self.a - centre;
                let (s, c) = (f * sweep).det_sin_cos();
                centre + x * c + n.cross(x) * s
            }
        }
    }

    /// The piece moved by `d`.
    fn moved(&self, d: Vec3) -> Piece {
        Piece { a: self.a + d, b: self.b + d, arc: self.arc.map(|x| Arc { centre: x.centre + d, ..x }) }
    }
}

/// The planar face of `body` at `at`: its index and outward normal.
fn face_at(body: &Body, at: Vec3) -> Result<(usize, Vec3)> {
    let f = body.face_within(at, (body.size() * 1e-3).max(1e-3))?.ok_or_else(|| fail("no face there"))?;
    match surf_of(body, f) {
        Some(Surf::Plane { n, .. }) => Ok((f, n)),
        _ => {
            // Beside a hole, the rim and wall share the closest boundary. Round-off in
            // their distance queries must not turn that planar pick into a wall pick.
            let faces = body.faces_within(at, (body.size() * 1e-3).max(1e-3))?;
            if let Some((_, nearest)) = faces.iter().find(|(face, _)| *face == f) {
                for (face, distance) in &faces {
                    if *distance <= *nearest + body.tolerance()
                        && let Some(Surf::Plane { n, .. }) = surf_of(body, *face)
                    {
                        return Ok((*face, n));
                    }
                }
            }
            Err(fail("the face must be planar"))
        }
    }
}

/// The face's loop moved `w` into the face (to the left of its edges, as a face's boundary has
/// its inside on the left), as the kernel moves a closed profile in the face's plane
/// ([`solidcraft_feature_sheet_metal::ops::offset_closed_contour`]): each line shifted and each arc's radius
/// changed, the moved pieces meeting again at every corner (at a sharp one beside an arc, where
/// the moved curves cross).
fn offset_loop(pieces: &[Piece], n: Vec3, w: f64, tol: f64) -> Result<Vec<Piece>> {
    use solidcraft_feature_sheet_metal::ops::{ContourRefusal, offset_closed_contour};
    let origin = pieces.first().map(|p| p.a).ok_or_else(|| fail("piece"))?;
    let plane = Plane::from_normal(origin, n).ok_or_else(|| fail("rim plane"))?;
    // A corner turning through an angle parts the moved ends by about `w` times it: where that
    // stays within the model's tolerance the corner is smooth, and the moved pieces meet on the
    // common normal.
    let smooth = tol / w.abs();
    let segs = offset_closed_contour(&profile(pieces, &plane)?.segs, w, 0.0, false, smooth).map_err(|e| {
        fail(match e {
            ContourRefusal::ZeroLength => "zero edge",
            ContourRefusal::TurnsBack => "parallel edges at a corner",
            ContourRefusal::CornersMiss => "an arc meeting another edge at a corner the band's edge can't go round",
            ContourRefusal::LineTooShort => "the offset swallows an edge",
            ContourRefusal::RadiusTooSmall => "the offset closes an arc",
            ContourRefusal::ArcTooShort => "the offset swallows an arc",
        })
    })?;
    // Back on the face: each piece from where it starts to where the next one does.
    let starts: Vec<Vec3> = segs.iter().map(|s| plane.to_world(s.start())).collect();
    segs.iter()
        .enumerate()
        .map(|(i, s)| {
            let (Some(&a), Some(&b)) = (starts.get(i), starts.get((i + 1) % segs.len())) else { return Err(fail("piece")) };
            let arc = match *s {
                Seg2::Line { .. } => None,
                // An arc left no wider than the model's tolerance has closed, as at a radius of 0.
                Seg2::Arc { radius, .. } if radius <= tol => return Err(fail("the offset closes an arc")),
                Seg2::Arc { center, sweep, .. } => Some(Arc { centre: plane.to_world(center), sweep }),
                _ => return Err(fail("piece")),
            };
            Ok(Piece { a, b, arc })
        })
        .collect()
}

/// The pieces of a loop (seen from outside the body, whose normal is `n`), from its record edges:
/// lines, and arcs with their circle.
fn pieces(asm: &Assembly, lp: &[AUse], n: Vec3) -> Result<Vec<Piece>> {
    lp.iter()
        .map(|u| {
            let e = asm.edges.get(u.edge as usize).ok_or_else(|| fail("edge"))?;
            let (s, t) = asm.ends(u).ok_or_else(|| fail("edge"))?;
            let (a, b) = (asm.point(s).ok_or_else(|| fail("vertex"))?, asm.point(t).ok_or_else(|| fail("vertex"))?);
            // The arc's angles, on the circle itself.
            let [t0, t1] = e.interval;
            match &e.curve {
                Curve::Line(_) => Ok(Piece { a, b, arc: None }),
                Curve::Circle(c) => {
                    // The parameter is the angle about the circle's axis (its sense taken in),
                    // which lies along ±n.
                    let (centre, x, y, _) = sx::circle_axes(c);
                    let z = x.cross(y);
                    if z.cross(n).len() > 1e-9 {
                        return Err(fail("an arc not in the face's plane"));
                    }
                    let along = if u.forward { 1.0 } else { -1.0 };
                    let sweep = (t1 - t0) * along * z.dot(n).signum();
                    Ok(Piece { a, b, arc: Some(Arc { centre, sweep }) })
                }
                Curve::Ellipse(_) => Err(LipRefusal::RimCurve("an ellipse").into()),
                Curve::Nurbs(_) => Err(LipRefusal::RimCurve("a spline").into()),
                _ => Err(LipRefusal::RimCurve("a conic other than a circle or an ellipse").into()),
            }
        })
        .collect()
}

/// Signed area ordering, through points along the arcs: a whole circle has one vertex, two
/// semicircles two, whose polygon has no area.
fn turn(pieces: &[Piece], n: Vec3) -> f64 {
    let ring: Ring<Vec3> =
        pieces.iter().flat_map(|p| if p.arc.is_some() { vec![p.a, p.at(n, 1.0 / 3.0), p.at(n, 2.0 / 3.0)] } else { vec![p.a] }).collect();
    ring.area_vector().dot(n)
}

/// The face's two loops, outer then inner (a rim), as uses seen from outside.
fn rim_loops(asm: &Assembly, fi: usize, n: Vec3) -> Result<(Vec<AUse>, Vec<AUse>)> {
    let f = asm.faces.get(fi).and_then(Option::as_ref).ok_or_else(|| fail("face"))?;
    let [a, b] = f.loops.as_slice() else { return Err(fail("the face must have an outer and one inner loop (a rim)")) };
    let (ta, tb) = (turn(&pieces(asm, a, n)?, n), turn(&pieces(asm, b, n)?, n));
    Ok(if ta >= tb { (a.clone(), b.clone()) } else { (b.clone(), a.clone()) })
}

fn profile(pieces: &[Piece], plane: &Plane) -> Result<Loop2> {
    let mut pieces = pieces.to_vec();
    // A source edge's vertex may be within its own tolerance of the circle rather than on it.
    // An extruded tool has fresh, tighter tolerances, so join the following piece to the
    // circle's evaluated end instead of carrying that source vertex into the tool profile.
    for i in 0..pieces.len() {
        let j = (i + 1) % pieces.len();
        let Some(piece) = pieces.get(i).copied() else { return Err(fail("piece")) };
        if piece.arc.is_some() {
            let end = piece.at(plane.normal(), 1.0);
            if let Some(current) = pieces.get_mut(i) {
                current.b = end;
            }
            if i != j
                && let Some(next) = pieces.get_mut(j)
            {
                next.a = end;
            }
        }
    }
    let segs = pieces
        .iter()
        .map(|p| {
            let (a, b) = (plane.to_local(p.a), plane.to_local(p.b));
            Ok(match p.arc {
                None => Seg2::Line { a, b },
                // The plane's normal is the face's: the arc turns the same way in it.
                Some(arc) => {
                    let center = plane.to_local(arc.centre);
                    Seg2::Arc { center, radius: a.dist(center), start: (a - center).angle(), sweep: arc.sweep }
                }
            })
        })
        .collect::<Result<_>>()?;
    Ok(Loop2 { segs })
}

/// Exact profile of a band along a planar rim's chosen edge. `width` reaches into
/// the rim; `free` reaches into its free side so a groove cutter crosses the wall.
/// Lines and circular arcs stay analytic, independent of display tessellation.
pub fn rim_band(body: &Body, at: Vec3, width: f64, free: f64, outside: bool) -> Result<(Plane, Region2)> {
    body.require_brep("a rim band")?;
    if !(width.is_finite() && width > 0.0 && free.is_finite() && free >= 0.0) {
        return Err(KernelError::Invalid("invalid rim band width".into()));
    }
    let (fi, n) = face_at(body, at)?;
    guard("rim band", || {
        let asm = Assembly::from_body(body.scx()?)?;
        let (outer, inner) = rim_loops(&asm, fi, n)?;
        let along = if outside { outer } else { inner };
        let p = pieces(&asm, &along, n)?;
        let tol = (body.size() * 1e-5).max(1e-7);
        let plane = Plane::from_normal(at, n).ok_or_else(|| fail("rim plane"))?;
        let into = profile(&offset_loop(&p, n, width, tol)?, &plane)?;
        let away = profile(&offset_loop(&p, n, -free, tol)?, &plane)?;
        let (outer, inner) = if outside { (away, into) } else { (into, away) };
        Ok((plane, Region2 { outer: outer.ccw(), holes: vec![inner.ccw().reversed()] }))
    })
}

/// An edge from vertex `a` to vertex `b` along `p` (a line, or an arc of its circle about `n`):
/// the use that runs from `a` to `b`.
fn piece_edge(asm: &mut Assembly, a: u32, b: u32, p: &Piece, n: Vec3) -> Result<AUse> {
    let Some(arc) = p.arc else { return Ok(AUse { edge: asm.line(a, b)?, forward: true }) };
    let r = arc.centre.dist(p.a);
    let x = (p.a - arc.centre).normalized().ok_or_else(|| fail("arc"))?;
    let circle = sx::circle(arc.centre, n, x, r).ok_or_else(|| fail("arc"))?;
    // Counter-clockwise about n from a (angle 0) to b, or clockwise: then from b to a.
    let tau = std::f64::consts::TAU;
    let (interval, ends, forward) = if arc.sweep > 0.0 { ([0.0, arc.sweep], (a, b), true) } else { ([tau + arc.sweep, tau], (b, a), false) };
    Ok(AUse { edge: asm.edge(circle, interval, ends.0, ends.1)?, forward })
}

/// The wall raised along `p` (from `bottom` to `top`, joined by `up_a` and `up_b` from its
/// ends), its outside on the right of `p` seen from `n` (`right`) or on its left.
fn wall(p: &Piece, n: Vec3, bottom: &AUse, top: &AUse, up_a: u32, up_b: u32, right: bool, shell: usize) -> Result<AFace> {
    let mut lp = vec![
        bottom.clone(),
        AUse { edge: up_b, forward: true },
        AUse { edge: top.edge, forward: !top.forward },
        AUse { edge: up_a, forward: false },
    ];
    let (surface, natural_out) = match p.arc {
        None => {
            let d = (p.b - p.a).normalized().ok_or_else(|| fail("zero edge"))?;
            // Natural normal d × n: the right of the piece.
            (sx::plane(p.a, d.cross(n), d).ok_or_else(|| fail("wall plane"))?, right)
        }
        Some(arc) => {
            let x = (p.a - arc.centre).normalized().ok_or_else(|| fail("arc"))?;
            let surface = sx::cylinder(arc.centre, n, x, arc.centre.dist(p.a)).ok_or_else(|| fail("wall cylinder"))?;
            // Right of an arc turning counter-clockwise about n is away from its axis.
            (surface, (arc.sweep > 0.0) == right)
        }
    };
    // The loop runs up the piece's right: the outside there. On its left it runs the other way.
    if !right {
        lp.reverse();
        for u in &mut lp {
            u.forward = !u.forward;
        }
    }
    Ok(AFace { surface, natural_out, loops: vec![lp], shell })
}

/// Raise the band of the planar face at `at` that runs `width` wide along its outer loop
/// (`outside`) or its inner loop, by `height` along the face's normal.
pub fn raise_band(body: &Body, at: Vec3, width: f64, height: f64, outside: bool) -> Result<Body> {
    body.require_brep("a lip")?;
    if !(width > 1e-6 && height > 1e-6 && width.is_finite() && height.is_finite()) {
        return Err(KernelError::Invalid("the band's width and height must be positive".into()));
    }
    let brep = body.scx()?;
    if body.shell_count() != 1 {
        return Err(fail("a body in one piece"));
    }
    let size = body.size();
    let tol = (size * 1e-7).max(1e-9) * 100.0;
    let (fi, n) = face_at(body, at)?;
    guard("lip", || {
        let mut asm = Assembly::from_body(brep)?;
        let (outer, inner) = rim_loops(&asm, fi, n)?;
        let (along, other) = if outside { (outer, inner) } else { (inner, outer) };
        let face = asm.faces.get_mut(fi).and_then(Option::take).ok_or_else(|| fail("face"))?;
        let below = pieces(&asm, &along, n)?;
        let moved = offset_loop(&below, n, width, tol)?;
        // Where the band's far edge lies against the face's other loop, decided by the kernel from
        // the two loops' exact lines and arcs, loops within `tol` (from the body's size) meeting.
        let plane = Plane::from_normal(at, n).ok_or_else(|| fail("rim plane"))?;
        let (far, other_loop) = (profile(&moved, &plane)?, profile(&pieces(&asm, &other, n)?, &plane)?);
        // The kernel's offset meets only neighbouring pieces: moved past a neck narrower than
        // twice the band, the far edge crosses itself, and bounds no face.
        if loop_crosses_itself(&far, tol).ok_or_else(|| fail("whether the band's far edge crosses itself"))? {
            return Err(LipRefusal::BandCrossesItself.into());
        }
        let placed = loop_placement(&far, &other_loop, tol).ok_or_else(|| fail("where the band's far edge lies"))?;
        // The band's edge follows the outer loop (the other is the hole) or the hole (the other is
        // the outer loop): it clears the other loop on the face's side, or reaches past it.
        let past = match placed {
            LoopPlacement::Coincident => return Err(LipRefusal::BandFillsRim.into()),
            LoopPlacement::Crossing => return Err(LipRefusal::BandCrossesRim.into()),
            LoopPlacement::Inside => outside,
            LoopPlacement::Outside => !outside,
        };
        let k = moved.len();
        let up = n * height;
        // The band's other edge, on the face, and the band's top edges above both.
        let cverts: Vec<u32> = moved.iter().map(|p| asm.vertex(p.a)).collect::<Result<_>>()?;
        let averts: Vec<u32> = along.iter().map(|u| asm.ends(u).map(|e| e.0).ok_or_else(|| fail("edge"))).collect::<Result<_>>()?;
        let atop: Vec<u32> = below.iter().map(|p| asm.vertex(p.a + up)).collect::<Result<_>>()?;
        let ctop: Vec<u32> = moved.iter().map(|p| asm.vertex(p.a + up)).collect::<Result<_>>()?;
        let lift = |p: &Piece| p.moved(up);
        let (mut cedges, mut aup, mut cup, mut atops, mut ctops) = (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for i in 0..k {
            let j = (i + 1) % k;
            let (Some(&ca), Some(&cb), Some(&ta), Some(&tb), Some(&da), Some(&db), Some(&va)) =
                (cverts.get(i), cverts.get(j), atop.get(i), atop.get(j), ctop.get(i), ctop.get(j), averts.get(i))
            else {
                return Err(fail("vertex"));
            };
            let (Some(pb), Some(pc)) = (below.get(i), moved.get(i)) else { return Err(fail("piece")) };
            cedges.push(piece_edge(&mut asm, ca, cb, pc, n)?);
            atops.push(piece_edge(&mut asm, ta, tb, &lift(pb), n)?);
            ctops.push(piece_edge(&mut asm, da, db, &lift(pc), n)?);
            aup.push(asm.line(va, ta)?);
            cup.push(asm.line(ca, da)?);
        }
        // The rest of the face: its other loop, and the band's edge as a loop of its own.
        // (The band's edge runs the face's way round: a hole when the band follows the inner
        // loop, the outer loop when it follows the outer.) A band that reaches past the other
        // loop leaves the underside of its overhang: facing the other way, the other loop outside.
        let rest_loops = if outside != past { vec![cedges.clone(), other] } else { vec![other, cedges.clone()] };
        let rest = AFace { surface: face.surface.clone(), natural_out: face.natural_out != past, loops: rest_loops, shell: face.shell };
        // Walls: along the face's loop (the band's outside continues the walls below, on the
        // loop's right) and along the band's edge (its outside on that edge's left).
        let mut walls = Vec::with_capacity(2 * k);
        for (right, (pieces, (bottoms, (tops, ups)))) in [(true, (&below, (&along, (&atops, &aup)))), (false, (&moved, (&cedges, (&ctops, &cup))))] {
            for i in 0..k {
                let j = (i + 1) % k;
                let (Some(p), Some(bottom), Some(top), Some(&ua), Some(&ub)) = (pieces.get(i), bottoms.get(i), tops.get(i), ups.get(i), ups.get(j))
                else {
                    return Err(fail("wall"));
                };
                walls.push(wall(p, n, bottom, top, ua, ub, right, face.shell)?);
            }
        }
        // The band's top: above the face's loop as it runs, above the band's edge the other way.
        let reversed = |l: &[AUse]| -> Vec<AUse> { l.iter().rev().map(|u| AUse { edge: u.edge, forward: !u.forward }).collect() };
        let top_loops = if outside { vec![atops.clone(), reversed(&ctops)] } else { vec![reversed(&ctops), atops.clone()] };
        let origin = below.first().map(|p| p.a + up).ok_or_else(|| fail("piece"))?;
        let u = n.any_perp();
        let top = AFace { surface: sx::plane(origin, n, u).ok_or_else(|| fail("top plane"))?, natural_out: true, loops: top_loops, shell: face.shell };
        // History (one operand, the body), face by face as gathered below: the other faces
        // kept, the face trimmed to what the band leaves, each wall made along the loop edge it
        // rises from (the band's inner wall along the edge it runs beside), and the band's top
        // an offset of the face.
        let loop_edges: Vec<Option<usize>> = along.iter().map(|u| asm.edges.get(u.edge as usize).and_then(|e| e.source)).collect();
        let mut history: Vec<FaceProv> = solidcraft_kernel::record::kept_except(brep.faces().len(), fi).collect();
        history.push(solidcraft_kernel::record::from_face(0, fi, Change::Modified));
        for _ in 0..2 {
            for e in &loop_edges {
                let e = e.ok_or_else(|| fail("a loop edge the body doesn't have"))?;
                history.push(solidcraft_kernel::record::generated(vec![FaceOrigin::Edge { operand: 0, edge: e }]));
            }
        }
        history.push(solidcraft_kernel::record::generated(vec![FaceOrigin::Offset { operand: 0, face: fi }]));
        asm.face(rest);
        for w in walls {
            asm.face(w);
        }
        asm.face(top);
        let finished = asm.finish()?;
        let b = solidcraft_kernel::assemble::body_with_history(finished, &asm, body, history)?;
        let problems = b.validity();
        if !problems.is_empty() {
            return Err(fail(&problems.join("; ")));
        }
        Ok(b)
    })
}
