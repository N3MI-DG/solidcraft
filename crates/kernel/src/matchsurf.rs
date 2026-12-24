//! Surface matching: rebuild a surface body's face so that one boundary of it meets a picked
//! edge chain of another body up to a requested continuity (G1, G2 or G3), while the boundary
//! opposite it does not move.
//!
//! A match is the bridge core ([`crate::bridge`]) pointed at a different pair of boundaries. One
//! end reads its position, tangent, curvature and change of curvature from the *target's* face
//! along the picked chain — that is the end that moves. The other end reads them from the body's
//! own surface along the boundary opposite it, built through the original boundary's own points:
//! a match may shape the middle, never that seam. In between the cross-sections are the bridge's
//! cubic Hermites, whose crown is free, so the crown whose surface stays closest to the original
//! one — sampled on a grid and measured against it — is the one kept: a match moves the seam and
//! as little else as the conditions allow.
//!
//! Which boundary of the face moves is read off the geometry: the one nearest the picked chain.
//! The order a match may ask for is read off the target the same way: a chain that several faces
//! of the target meet, with shapes that part company, is a seam the target itself does not hold
//! beyond that order, and no surface can be told to carry a condition the target has not got.
//!
//! The face's holes are kept: the rebuilt surface is cut along each inner loop of the face,
//! dropped square onto it ([`keep_holes`]). A hole that would not come out a hole of the rebuilt
//! face is refused with the reason, never left out. So is a trim of a side the match rebuilds
//! between its two ends (a notch cut into it, [`keep_side_trims`]): it is cut again where it was
//! when the rebuilt side still runs through its ends, and refused otherwise.

mod side;

use scx_boolean::{BooleanError, BooleanRefusal, Cut, DroppedRefusal};
use scx_num::extent1d::Extent1d;
use scx_num::frame::Sense;
use solidcraft_geom::prelude::*;
use solidcraft_kernel_api::HeldHistory;
use solidcraft_kernel_api::history::{Change, FaceOrigin, FaceProv};
use solidcraft_math::det::DetMath;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::bridge::{self, Continuity, Frame, SurfaceEval, curve_point, edge_curve, edge_ends, edge_faces};
use crate::surfaces::Chain;
use crate::{KernelError, Result};

/// Stations a match reads along the seam and along the boundary it keeps.
const STATIONS: usize = 33;

/// Samples each way of the grid the rebuilt surface is compared with the original on.
const GRID: usize = 7;

/// The crowns the match tries at each end: [`crate::bridge::bridge`]'s free knob, which shapes
/// the middle without touching either end's conditions.
const CROWNS: [f64; 5] = [-0.5, 0.0, 0.5, 1.0, 2.0];

/// Points a caller may pick one face with.
const MAX_PICKS: usize = 64;

/// Samples per edge of a chain, for lengths and distances.
const PER_EDGE: usize = 32;

/// A seam is credited with G1 when its normals agree this closely (degrees), with G2 when the
/// two curvature vectors agree within this fraction of the larger of them, and with G3 when the
/// change of curvature agrees within this fraction of the curvature over the body's size.
const G1_DEG: f64 = 0.05;
const G2_REL: f64 = 5e-3;
const G3_REL: f64 = 5e-2;

/// Two faces of the target count as meeting each other at the picked chain when their normals
/// agree this closely, their curvature within this fraction of the larger, and their change of
/// curvature within this fraction of the curvature over the body's size.
const SUPPLY_DEG: f64 = 0.05;
const SUPPLY_REL: f64 = 2e-2;
const SUPPLY_BEND_REL: f64 = 1e-1;

/// Rebuild the face of `body` picked by `faces` (points on it) so that its boundary nearest the
/// chain of `target`'s edges picked by `target_pick` takes that chain's place and repeats the
/// target's own shape along it up to `order` — position, tangent, curvature vector, and the
/// change of that curvature vector along the direction the match leaves in. The boundary
/// opposite keeps its place and the original surface's own frame, and the middle is shaped to
/// stay as close to the original surface as the conditions allow, and the face's holes and the
/// trims of its two other sides are cut in it where they were ([`keep_holes`],
/// [`keep_side_trims`]). Its history is over `[body, target]`: the face is the body's face,
/// modified; its edges are new.
pub fn match_surface(body: &Body, faces: &[Vec3], target: &Body, target_pick: &[Vec3], order: Continuity) -> Result<Body> {
    body.require_brep("match")?;
    target.require_brep("match")?;
    if !body.is_surface() {
        return Err(KernelError::Invalid("match rebuilds a surface body: this one is closed".into()));
    }
    let face = face_near(body, faces, body.size() * 0.05 + 1e-6)?;
    let original = Patch::of(body, face)?;
    let chain = bridge::chain(target, target_pick)?;
    let line = chain_polyline(target, &chain)?;
    let near = nearest_side(&original, &line)?;
    let far = near.opposite();
    let far_edges = side_edges(body, face, &original, far, body.size() * 1e-6 + 1e-9)?;
    let (mid_near, mid_far) = (chain_mid(&line)?, original.at(far, 0.5)?);
    let leave = (mid_far - mid_near)
        .normalized()
        .filter(|l| l.is_finite())
        .ok_or_else(|| KernelError::Invalid("the far boundary sits on the picked chain: there is nothing to match".into()))?;
    // Which face of the target the match continues from, and how much of the requested order the
    // target itself holds along that chain.
    let candidates = support_faces(target, &chain, &line, leave)?;
    let supply = supply_order(target, &candidates, &chain, leave)?;
    if order.conditions() > supply.conditions() {
        return Err(KernelError::Invalid(format!(
            "the target's own surfaces part company at the picked edges: they hold only {} there, so a seam cannot hold {}",
            supply.as_str(),
            order.as_str()
        )));
    }
    let Some(&(target_face, _)) = candidates.first() else {
        return Err(KernelError::Invalid("no face of the target holds the picked edges".into()));
    };
    // The stations of the seam: what the target does there along the direction the match leaves
    // in, and what the far boundary does coming back the other way.
    let mut near_frames = bridge::frames(target, target_face, &chain, leave, STATIONS)?;
    let far_frames = bridge::frames(body, face, &far_edges, leave * -1.0, STATIONS)?;
    // The two chains are sampled from their own starts: turn one round when that pairs the
    // stations better (a match is built station to station).
    let direct: f64 = near_frames.iter().zip(&far_frames).map(|(a, b)| a.p.dist(b.p)).sum();
    let reversed: f64 = near_frames.iter().zip(far_frames.iter().rev()).map(|(a, b)| a.p.dist(b.p)).sum();
    if reversed < direct {
        near_frames.reverse();
    }
    // The crown is the free knob: keep the one whose surface stays closest to the original.
    let mut best: Option<(f64, Body)> = None;
    for crown_near in CROWNS {
        for crown_far in CROWNS {
            let made = bridge::bridge(&near_frames, &far_frames, [order, Continuity::G1], [crown_near, crown_far])?;
            let stray = deviation(&Patch::of(&made, 0)?, &original)?;
            if best.as_ref().is_none_or(|(b, _)| stray < *b) {
                best = Some((stray, made));
            }
        }
    }
    let Some((_, made)) = best else {
        return Err(KernelError::Failed("match: no crown built a surface".into()));
    };
    // The rebuilt face takes the target's own sense at the seam: the two surfaces then meet the
    // same way round, which is what a stitch, a thicken or a display of the result reads.
    let seam = chain_mid(&line)?;
    let turn = match (Patch::of(&made, 0)?.normal_near(seam), Patch::of(target, target_face)?.normal_near(seam)) {
        (Some((m, _)), Some((t, _))) => m.dot(t) < 0.0,
        _ => false,
    };
    let sheet = if turn {
        let mut draft = made.scx()?.edit();
        crate::scx::with_cx(|cx| -> Result<scx_brep::Brep> {
            draft.reverse_sheet(cx.doc).map_err(|e| KernelError::Failed(format!("match: turning the face over: {e}")))?;
            draft.finish(cx.doc).map(|(b, _)| b).map_err(|e| KernelError::Failed(format!("match: turning the face over: {e}")))
        })?
    } else {
        made.scx()?.clone()
    };
    let sheet = Body::of_brep(sheet);
    // The face's holes are part of the design, not of the boundary a match rebuilds: each is
    // carried onto the rebuilt surface, cut where it was (#34058). So is a notch cut into a side
    // the match rebuilds between its two ends (#34302), its ends read against the rebuilt surface
    // over its whole box, before anything is cut from it.
    let trims = side_trims(body, face, &original, near, &far_edges, body.size() * 1e-6 + 1e-9);
    let rebuilt = if trims.is_empty() { None } else { Some(Patch::of(&sheet, 0)?) };
    let sheet = keep_holes(body, face, &far_edges, sheet, mid_far)?;
    let sheet = match rebuilt {
        Some(rebuilt) => keep_side_trims(body, &trims, &rebuilt, sheet, mid_far)?,
        None => sheet,
    };
    // The face is the body's face, modified; its edges are new.
    let brep = sheet.scx()?;
    let history = HeldHistory {
        operands: 2,
        faces: vec![(0, FaceProv { origins: vec![FaceOrigin::Face { operand: 0, face }], change: Change::Modified })],
        edges: (0..crate::scx::edges_of(brep).count()).map(|j| (j as u64, Vec::new())).collect(),
    };
    let mut out = Body::of_scx(crate::scx::ScxBody::hold_with(brep.clone(), Some(history)));
    // The cut lines stay an authored boundary, as the cut marked them.
    out.regularization_protected = sheet.regularization_protected;
    Ok(out)
}

/// The edge loops of face `face` of `body`, each its edges (by index) in loop order with whether
/// the loop runs along the edge. A collapsed edge is no part of a boundary and is left out.
fn edge_loops(body: &Body, face: usize) -> Result<Vec<Chain>> {
    let ids = body.ids().ok_or_else(|| KernelError::Invalid("a mesh body has no faces".into()))?;
    let f = body.scx()?.face(body.face_id(face)?).ok_or_else(|| KernelError::Invalid(format!("no face {face}")))?;
    Ok(f.loops()
        .map(|l| {
            l.uses()
                .filter(|u| !matches!(u.edge().shape(), scx_brep::EdgeShape::Collapsed))
                .filter_map(|u| ids.edge_index(u.edge().id()).map(|e| (e, u.sense() == Sense::Forward)))
                .collect::<Chain>()
        })
        .filter(|l| !l.is_empty())
        .collect())
}

/// How many edge loops the one face of `sheet` has; `None` unless it is one face.
fn one_face_loops(sheet: &Body) -> Result<Option<usize>> {
    if face_count(sheet) != 1 {
        return Ok(None);
    }
    edge_loops(sheet, 0).map(|l| Some(l.len()))
}

/// Whether `edges` holds an edge of `far_edges`.
fn holds(edges: &Chain, far_edges: &Chain) -> bool {
    edges.iter().any(|(e, _)| far_edges.iter().any(|(f, _)| e == f))
}

/// `sheet`, the rebuilt face, with the holes of face `face` of `body` carried onto it: every
/// edge loop of the face but its outer one (the loop that holds `far_edges`, the boundary a match
/// keeps) is dropped square onto the rebuilt surface, each point to its foot there, and the
/// surface is cut along those loops, keeping the region at `outside` (a point of the kept far
/// boundary, which no hole touches: a loop that touched the outer boundary would be part of it).
/// A hole is a feature placed in space, and a match moves the surface as little as its
/// conditions allow, so a hole stays where it was and keeps its size where the surface stays
/// near the original — what cutting it again after the match gives.
///
/// A face without holes gives `sheet` back as it is. A hole that does not come out a hole of the
/// rebuilt face — it crosses the rebuilt boundary (the moved side pulled in over it), lands off
/// the surface, or runs into another hole — is refused with that reason, never dropped.
fn keep_holes(body: &Body, face: usize, far_edges: &Chain, sheet: Body, outside: Vec3) -> Result<Body> {
    let holes = edge_loops(body, face)?
        .iter()
        .filter(|l| !holds(l, far_edges))
        .map(|edges| loop_curves(body, edges, "the face's holes"))
        .collect::<Result<Vec<_>>>()?;
    if holes.is_empty() {
        return Ok(sheet);
    }
    let cut = crate::surface_trim::trim_dropped_curves(&sheet, &holes, &[outside], hole_refusal)?;
    if one_face_loops(&cut)? == Some(holes.len() + 1) { Ok(cut) } else { Err(holes_do_not_fit()) }
}

/// The refusal of a hole a match cannot keep, with the reason: every such refusal reads "a hole
/// of the face does not fit on the matched surface", then why.
fn hole_does_not_fit(why: &str) -> KernelError {
    does_not_fit("a hole of the face", why)
}

/// The refusal of a part of the face a match cannot keep (`what`: a hole, a trim along a side),
/// with the reason: "… does not fit on the matched surface", then why, then what to do.
fn does_not_fit(what: &str, why: &str) -> KernelError {
    KernelError::Invalid(format!(
        "{what} does not fit on the matched surface: {why}. Remove it with Untrim before the match, or cut it again after it"
    ))
}

/// The runs of the outer loop of face `face` of `body` that trim a side the match rebuilds
/// between its two ends: `patch` is the face read as a tensor patch, `near` the side that moves
/// (so its opposite is the side kept, `far_edges` that side's edges, the two others the sides
/// rebuilt between them).
///
/// The outer loop (the one that holds `far_edges`) is split into runs: maximal chains of edges
/// whose middle lies on no side of the face's parameter rectangle, at modelling tolerance
/// ([`sides_at`]: the middle's foot on the surface within `reach` of a side, `reach` twice the
/// larger of the edge's own tolerance and `tol`, the body's accuracy; an edge is held within its
/// tolerance of the face's boundary, so its middle is within that of a side and its foot within
/// twice that; a notch shallower than that is no notch at that tolerance). A run starts and ends on that
/// rectangle's boundary, and is read by the sides its two ends lie on alone. Both ends on the
/// same lateral side and neither at a corner (on the moved or the kept side too): the run cuts
/// into that side between the two ends (a notch, a bite), the region it cuts off lies along that
/// side alone, and the run is returned, its edges as the loop runs them. Any other run belongs
/// to the boundary the match replaces or rebuilds, as before: an end on the moved side (a notch
/// in the moved side, a slanted or curved moved side, a corner cut at its end: the target takes
/// its place), the two ends on different sides, or an end on the kept side (where a lateral side
/// the match rebuilds starts: a tapered sheet's slanted side, a corner cut there). An edge that
/// cannot be read is read as along a side, so it starts no run (main's path: [`side_edges`]
/// skips it the same way).
fn side_trims(body: &Body, face: usize, patch: &Patch, near: Side, far_edges: &Chain, tol: f64) -> Vec<Chain> {
    let Ok(loops) = edge_loops(body, face) else { return Vec::new() };
    let Some(outer) = loops.into_iter().find(|l| holds(l, far_edges)) else { return Vec::new() };
    // The sides a point of edge `e` drops onto: those within twice the edge's own tolerance (or
    // the body's accuracy).
    let sides_of = |p: Vec3, e: usize| match patch.parameters(p) {
        Some(uv) => sides_at(patch, uv, 2.0 * body.edge_tolerance(e).map_or(tol, |t| t.max(tol))),
        None => Vec::new(),
    };
    // Whether an edge runs along a side: its middle on one.
    let along_a_side = |e: usize| {
        let Ok((c, [t0, t1])) = edge_curve(body, e) else { return true };
        let Some(mid) = curve_point(&c, 0.5 * (t0 + t1)) else { return true };
        !sides_of(mid, e).is_empty()
    };
    let along: Vec<bool> = outer.iter().map(|(e, _)| along_a_side(*e)).collect();
    // Start just after an edge along a side (the loop holds the kept side's), so no run is split
    // where the loop closes.
    let Some(first) = along.iter().position(|a| *a) else {
        return Vec::new();
    };
    let ends = [near, near.opposite()];
    let lateral: Vec<Side> = Side::ALL.into_iter().filter(|s| !ends.contains(s)).collect();
    // A point of edge `e` on lateral side `s`, between its corners.
    let inside_on = |p: Vec3, e: usize, s: Side| {
        let sides = sides_of(p, e);
        sides.contains(&s) && !ends.iter().any(|o| sides.contains(o))
    };
    let mut out = Vec::new();
    let mut run: Chain = Vec::new();
    for k in 1..=outer.len() {
        let i = (first + k) % outer.len();
        let (Some(u), Some(&is_side)) = (outer.get(i), along.get(i)) else { continue };
        if !is_side {
            run.push(*u);
            continue;
        }
        let done = std::mem::take(&mut run);
        let cuts_a_lateral_side = match (run_ends(body, &done), done.first(), done.last()) {
            (Ok(Some([a, z])), Some((head, _)), Some((tail, _))) => lateral.iter().any(|s| inside_on(a, *head, *s) && inside_on(z, *tail, *s)),
            _ => false,
        };
        if cuts_a_lateral_side {
            out.push(done);
        }
    }
    out
}

/// The two ends of a run of edges of `body`: where its first starts and its last ends, as the
/// run runs them.
fn run_ends(body: &Body, run: &Chain) -> Result<Option<[Vec3; 2]>> {
    let (Some(head), Some(tail)) = (run.first(), run.last()) else { return Ok(None) };
    let ([a, _], [_, z]) = (use_ends(body, head)?, use_ends(body, tail)?);
    Ok(Some([a, z]))
}

/// The two ends of edge `e` of `body`, in the order a loop runs it (`forward`: along the edge).
fn use_ends(body: &Body, &(e, forward): &(usize, bool)) -> Result<[Vec3; 2]> {
    let (c, [t0, t1]) = edge_curve(body, e)?;
    let (a, z) = if forward { (t0, t1) } else { (t1, t0) };
    match (curve_point(&c, a), curve_point(&c, z)) {
        (Some(a), Some(z)) => Ok([a, z]),
        _ => Err(KernelError::Failed("match: an edge has no point at its end".into())),
    }
}

/// `sheet`, the rebuilt face with its holes (`rebuilt`: its surface over the whole box, before
/// any cut), cut again along each of `trims` (runs of edges of `body`, [`side_trims`]): each
/// run dropped square onto the rebuilt surface, each point to its foot there, as a hole is
/// ([`keep_holes`]), and the surface cut along it, keeping the region at `outside` (a point of
/// the kept far boundary, which no such run touches). A trim is a feature placed in space beside
/// the side it is cut into, so it is kept where that side still runs through both its ends: each
/// end's foot on the rebuilt surface is a true foot (the end lies off it along its normal, not
/// beyond its boundary) and lies on the same lateral side of the rebuilt surface (one that holds
/// neither the kept boundary nor the target's), between its corners, all within the cut's
/// tolerance.
/// Where the rebuilt side has moved at an end, the trim has no place on the matched surface and
/// is refused with that reason, never dropped; so is one that runs into a hole or another trim
/// once dropped (the face would not keep its loops). No trims gives `sheet` back as it is.
fn keep_side_trims(body: &Body, trims: &[Chain], rebuilt: &Patch, sheet: Body, outside: Vec3) -> Result<Body> {
    if trims.is_empty() {
        return Ok(sheet);
    }
    let tol = cut_tolerance(&sheet);
    // The rebuilt surface's own sides: the kept one is the side through `outside`, the moved one
    // opposite it, and the two others are the lateral sides the trims must land on.
    let mut kept: Option<(f64, Side)> = None;
    for s in Side::ALL {
        let d = rebuilt.at(s, 0.5)?.dist(outside);
        if kept.is_none_or(|(b, _)| d < b) {
            kept = Some((d, s));
        }
    }
    let Some((_, kept)) = kept else {
        return Err(KernelError::Failed("match: the rebuilt surface has no sides".into()));
    };
    let ends = [kept, kept.opposite()];
    for run in trims {
        let Some([a, z]) = run_ends(body, run)? else { continue };
        let (at_a, at_z) = (foot_sides(rebuilt, a, tol), foot_sides(rebuilt, z, tol));
        let between = |sides: &[Side], s: Side| sides.contains(&s) && !ends.iter().any(|o| sides.contains(o));
        if !Side::ALL.into_iter().filter(|s| !ends.contains(s)).any(|s| between(&at_a, s) && between(&at_z, s)) {
            return Err(side_trim_does_not_fit("the rebuilt side no longer runs through its ends"));
        }
    }
    let chains = trims.iter().map(|run| loop_curves(body, run, "the trims along the face's sides")).collect::<Result<Vec<_>>>()?;
    let loops = one_face_loops(&sheet)?.ok_or_else(|| KernelError::Failed("match: the rebuilt surface is not one face".into()))?;
    let cut = crate::surface_trim::trim_dropped_curves(&sheet, &chains, &[outside], side_trim_refusal)?;
    if one_face_loops(&cut)? == Some(loops) { Ok(cut) } else { Err(side_trims_run_into()) }
}

/// How near a rebuilt side a trim's end must drop to be on it: a millionth of the body's size,
/// as main's cut keeps its curves to the true ones.
fn cut_tolerance(body: &Body) -> f64 {
    (body.size() * 1e-6).max(1e-6)
}

/// The sides of `made` (a surface over its whole parameter box) that `p` drops onto: none
/// unless the point its projection lands on is a true foot (`p` off the surface along the normal
/// there, on either side of it, within `tol`; a point beyond the box projects onto its boundary
/// with a sideways offset), else [`sides_at`] that point within `tol` (two at a corner, none
/// inside).
fn foot_sides(made: &Patch, p: Vec3, tol: f64) -> Vec<Side> {
    let Some(uv) = made.parameters(p) else { return Vec::new() };
    let (Some(q), Some((n, d))) = (made.surface.point(uv), made.normal_near(p)) else { return Vec::new() };
    if p.dist(q + n * d).min(p.dist(q - n * d)) > tol {
        return Vec::new();
    }
    sides_at(made, uv, tol)
}

/// The sides of `patch`'s parameter rectangle the surface point at `uv` lies on, in space: each
/// side whose point at `uv`'s own parameter along it is within `reach` of it.
fn sides_at(patch: &Patch, uv: [f64; 2], reach: f64) -> Vec<Side> {
    let Some(q) = patch.surface.point(uv) else { return Vec::new() };
    Side::ALL
        .into_iter()
        .filter(|s| {
            let (fixed, _) = s.fixed_and_along(patch.ranges[0], patch.ranges[1]);
            let on = if s.is_u() { [fixed, uv[1]] } else { [uv[0], fixed] };
            patch.surface.point(on).is_some_and(|e| e.dist(q) <= reach)
        })
        .collect()
}

/// The refusal of a trim along a side that a match cannot keep, with the reason.
fn side_trim_does_not_fit(why: &str) -> KernelError {
    does_not_fit("a trim along a side of the face", why)
}

/// The refusal of trims along the sides that do not come out trims of the rebuilt face: once
/// dropped, one runs into a hole of the face or into another.
fn side_trims_run_into() -> KernelError {
    side_trim_does_not_fit("dropped onto it, it runs into a hole of the face or another trim")
}

/// A refusal of the cut that carries the trims along the sides, in the match's words (as
/// [`hole_refusal`] words the holes').
fn side_trim_refusal(e: BooleanError) -> KernelError {
    match &e {
        BooleanError::Refused(BooleanRefusal::Dropped(DroppedRefusal::DoesNotCut(_))) => {
            side_trim_does_not_fit("dropped onto it, it no longer runs from the surface's boundary back to it")
        }
        BooleanError::Refused(BooleanRefusal::Dropped(DroppedRefusal::Overlap(_))) => side_trims_run_into(),
        BooleanError::Refused(BooleanRefusal::Dropped(why)) => side_trim_does_not_fit(&dropped_why(*why, &e)),
        _ => crate::surface_trim::trim_error("match: keeping the trims along the face's sides", &e),
    }
}

/// Why a curve of the old face has no drop on the rebuilt one: main's words for one that lands
/// beyond it, else scx's.
fn dropped_why(why: DroppedRefusal, e: &BooleanError) -> String {
    match why {
        DroppedRefusal::LandsNowhere(_) => "a curve drops onto no face of the body".into(),
        _ => e.to_string(),
    }
}

/// The refusal of a hole that does not come out a hole of the rebuilt face: it crosses the
/// rebuilt boundary or runs into another hole.
fn holes_do_not_fit() -> KernelError {
    hole_does_not_fit("dropped onto it, it crosses the surface's boundary or another hole")
}

/// A refusal of the cut that carries the holes, in the match's words: a hole that does not cut
/// the rebuilt surface into a region of its own, one that shares a stretch with another, and one
/// that lies, in part or whole, beyond the rebuilt face.
fn hole_refusal(e: BooleanError) -> KernelError {
    match &e {
        BooleanError::Refused(BooleanRefusal::Dropped(DroppedRefusal::DoesNotCut(_) | DroppedRefusal::Overlap(_))) => holes_do_not_fit(),
        BooleanError::Refused(BooleanRefusal::Dropped(why)) => hole_does_not_fit(&dropped_why(*why, &e)),
        _ => crate::surface_trim::trim_error("match: keeping the face's holes", &e),
    }
}

/// An edge loop (or a run of one) of `body` as scx's cuts, one curve for each edge in the loop's
/// order (`what` names them in the refusal of too many), each the edge's own curve over its
/// interval, so the cut gives the hole back with the edges it had. scx takes the curves of a
/// chain in any direction, so none is turned round.
fn loop_curves(body: &Body, edges: &Chain, what: &str) -> Result<Vec<Cut>> {
    if edges.len() > crate::splitface::MAX_SEGMENTS {
        return Err(KernelError::Invalid(format!(
            "not supported yet: {what} have more than {} edges for a match to cut again",
            crate::splitface::MAX_SEGMENTS
        )));
    }
    edges
        .iter()
        .map(|(e, _)| {
            let (c, [t0, t1]) = edge_curve(body, *e)?;
            let over = Extent1d::new(t0, t1).ok_or_else(|| KernelError::Failed("match: an edge has no interval".into()))?;
            Ok(Cut::over(c, over))
        })
        .collect()
}

/// How well the rebuilt surface `made` meets `target` along the chain picked by `target_pick`:
/// the worst distance from the seam to that chain, the worst angle between the two surfaces'
/// normals across it (degrees), and the highest continuity the seam holds
/// ([`Continuity::G0`] when even the normals disagree).
pub fn seam_continuity(made: &Body, target: &Body, target_pick: &[Vec3]) -> Result<(f64, f64, Continuity)> {
    made.require_brep("match")?;
    target.require_brep("match")?;
    let chain = bridge::chain(target, target_pick)?;
    let poly = chain_polyline(target, &chain)?;
    // The face whose boundary runs along the chain: the one nearest it, so that a body that has
    // not been matched yet — where the seam is still some way off — can be measured too.
    let mid = chain_mid(&poly)?;
    let face = (0..face_count(made))
        .filter_map(|f| Patch::of(made, f).ok().and_then(|p| p.normal_near(mid).map(|(_, d)| (d, p))))
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, p)| p)
        .ok_or_else(|| KernelError::Failed("match: the body has no faces".into()))?;
    let near = nearest_side(&face, &poly)?;
    let far = near.opposite();
    let leave = (face.at(far, 0.5)? - mid)
        .normalized()
        .ok_or_else(|| KernelError::Invalid("the seam and the far boundary coincide: there is nothing to measure".into()))?;
    let candidates = support_faces(target, &chain, &poly, leave)?;
    let Some(&(target_face, _)) = candidates.first() else {
        return Err(KernelError::Invalid("no face of the target holds the picked edges".into()));
    };
    let target_patch = Patch::of(target, target_face)?;
    let frames = bridge::frames(target, target_face, &chain, leave, STATIONS)?;
    let size = target.size();
    let (mut gap, mut deg, mut curv, mut bend) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
    for i in 0..STATIONS {
        let t = i as f64 / (STATIONS - 1) as f64;
        let p = face.at(near, t)?;
        gap = gap.max(chain_distance(&poly, p));
        // What the target says there, and what the rebuilt surface actually does there.
        let Some(frame) = frames.iter().min_by(|a, b| a.p.dist(p).total_cmp(&b.p.dist(p))) else {
            return Err(KernelError::Failed("match: the target has no frames".into()));
        };
        let (_, t_made, bend_made, change_made) = face.seam_shape(near, t)?;
        if let (Some((n_made, _)), Some((n_target, _))) = (face.normal_near(p), target_patch.normal_near(p)) {
            deg = deg.max(angle_deg(n_made, n_target));
        }
        let scale = frame.bend.len().max(bend_made.len()).max(1.0 / size);
        curv = curv.max((bend_made - frame.bend).len() / scale);
        // The change of curvature is what a surface can hold: only its normal part counts, and it
        // turns round with the direction of travel.
        let change = if t_made.dot(frame.leave) < 0.0 { change_made * -1.0 } else { change_made };
        let scale3 = frame.bend_change.len().max(change.len()).max(scale / size);
        bend = bend.max((change - frame.bend_change).len() / scale3);
    }
    let mut order = Continuity::G0;
    if deg <= G1_DEG {
        order = Continuity::G1;
        if curv <= G2_REL {
            order = Continuity::G2;
            if bend <= G3_REL {
                order = Continuity::G3;
            }
        }
    }
    Ok((gap, deg, order))
}

/// Which side of a face's parameter rectangle a boundary runs along: the match reads its face as
/// a tensor patch, so its four sides are its own parameter lines.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Side {
    /// The `u = u0` side (its points run along `v`).
    U0,
    /// The `u = u1` side.
    U1,
    /// The `v = v0` side (its points run along `u`).
    V0,
    /// The `v = v1` side.
    V1,
}

impl Side {
    /// The four sides, in a fixed order.
    const ALL: [Side; 4] = [Side::U0, Side::U1, Side::V0, Side::V1];

    /// The side opposite this one: what a match keeps when this one moves.
    fn opposite(self) -> Side {
        match self {
            Side::U0 => Side::U1,
            Side::U1 => Side::U0,
            Side::V0 => Side::V1,
            Side::V1 => Side::V0,
        }
    }

    /// Whether this side pins `u` (its points run along `v`).
    fn is_u(self) -> bool {
        matches!(self, Side::U0 | Side::U1)
    }

    /// The value this side pins, and the range the side runs over.
    fn fixed_and_along(self, u: (f64, f64), v: (f64, f64)) -> (f64, (f64, f64)) {
        match self {
            Side::U0 => (u.0, v),
            Side::U1 => (u.1, v),
            Side::V0 => (v.0, u),
            Side::V1 => (v.1, u),
        }
    }

    /// The point at the normalized station `t` along the side.
    fn at(surf: &SurfaceEval, ranges: &[(f64, f64); 2], side: Side, t: f64) -> Result<Vec3> {
        let (u, v) = (ranges[0], ranges[1]);
        let (fixed, along) = side.fixed_and_along(u, v);
        let t = along.0 + (along.1 - along.0) * t.clamp(0.0, 1.0);
        surf.point(if side.is_u() { [fixed, t] } else { [t, fixed] }).ok_or_else(|| KernelError::Failed("match: a side has no point there".into()))
    }
}

/// A face read as a tensor patch: its surface and its parameter box.
struct Patch {
    surface: SurfaceEval,
    ranges: [(f64, f64); 2],
}

/// How many faces `body` has.
fn face_count(body: &Body) -> usize {
    body.ids().map_or(0, |ids| ids.faces.len())
}

impl Patch {
    fn of(body: &Body, face: usize) -> Result<Patch> {
        let (surface, [[u0, u1], [v0, v1]]) = SurfaceEval::of(body, face).map_err(|e| KernelError::Failed(format!("match: face {face}: {e}")))?;
        Ok(Patch { surface, ranges: [(u0, u1), (v0, v1)] })
    }

    fn at(&self, side: Side, t: f64) -> Result<Vec3> {
        Side::at(&self.surface, &self.ranges, side, t)
    }

    /// The surface's unit normal at the point nearest `p`, and how far `p` is from that point.
    fn normal_near(&self, p: Vec3) -> Option<(Vec3, f64)> {
        let uv = self.surface.project(p, None, f64::INFINITY)?;
        let (q, su, sv) = self.surface.derivs(uv[0], uv[1])?;
        Some((su.cross(sv).normalized()?, q.dist(p)))
    }

    /// The parameters of the point nearest `p`.
    fn parameters(&self, p: Vec3) -> Option<[f64; 2]> {
        self.surface.project(p, None, f64::INFINITY)
    }

    /// The shape of the surface along its cross direction at the station `t`, read inwards from
    /// the boundary `near` over five one-sided samples: the point, the unit tangent, the
    /// curvature vector and the change of that curvature. The same finite difference
    /// [`crate::bridge::frames`] reads a support surface with, so that a rebuilt seam can be
    /// compared with what it matched.
    fn seam_shape(&self, near: Side, t: f64) -> Result<(Vec3, Vec3, Vec3, Vec3)> {
        let ranges = self.ranges;
        let (station, cross, at_start) = if near.is_u() {
            (ranges[1].0 + (ranges[1].1 - ranges[1].0) * t, ranges[0], near == Side::U0)
        } else {
            (ranges[0].0 + (ranges[0].1 - ranges[0].0) * t, ranges[1], near == Side::V0)
        };
        let span = (cross.1 - cross.0).abs().max(1e-12);
        let h = span * 1e-3;
        let c0 = if at_start { cross.0 } else { cross.1 };
        let sgn = if at_start { 1.0 } else { -1.0 };
        let at = |x: f64| self.surface.point(if near.is_u() { [x, station] } else { [station, x] });
        let q: Vec<Vec3> =
            (0..5).map(|k| at(c0 + sgn * k as f64 * h)).collect::<Option<_>>().ok_or_else(|| KernelError::Failed("match: seam samples".into()))?;
        let (Some(&q0), Some(&q1), Some(&q2), Some(&q3), Some(&q4)) = (q.first(), q.get(1), q.get(2), q.get(3), q.get(4)) else {
            return Err(KernelError::Failed("match: seam samples".into()));
        };
        let d1 = (q0 * -25.0 + q1 * 48.0 + q2 * -36.0 + q3 * 16.0 + q4 * -3.0) * (sgn / (12.0 * h));
        let d2 = (q0 * 35.0 + q1 * -104.0 + q2 * 114.0 + q3 * -56.0 + q4 * 11.0) * (1.0 / (12.0 * h * h));
        let d3 = (q0 * -5.0 + q1 * 18.0 + q2 * -24.0 + q3 * 14.0 + q4 * -3.0) * (sgn / (2.0 * h * h * h));
        let (t, bend, change) = shape(d1, d2, d3)?;
        Ok((q0, t, bend, change))
    }
}

/// The face of the body the picks lie on: they must all pick the same one, each within `reach`
/// of its surface (a pick is a point the caller clicked).
fn face_near(body: &Body, picks: &[Vec3], reach: f64) -> Result<usize> {
    if picks.is_empty() || picks.len() > MAX_PICKS || picks.iter().any(|p| !p.is_finite()) {
        return Err(KernelError::Invalid(format!("pick 1 to {MAX_PICKS} points on the face to match")));
    }
    let mut found: Option<usize> = None;
    for p in picks {
        let hit = (0..face_count(body))
            .filter_map(|f| Patch::of(body, f).ok().and_then(|x| x.normal_near(*p)).map(|(_, d)| (d, f)))
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .filter(|(d, _)| *d <= reach)
            .map(|(_, f)| f)
            .ok_or_else(|| KernelError::Invalid(format!("no face of the body passes through {p}")))?;
        if found.is_some_and(|f| f != hit) {
            return Err(KernelError::Invalid("the picks are on different faces: match one face".into()));
        }
        found = Some(hit);
    }
    found.ok_or_else(|| KernelError::Invalid("pick a point on the face to match".into()))
}

/// A chain of the body's edges as a polyline (each edge sampled the chain's way), for lengths
/// and distances.
fn chain_polyline(body: &Body, chain: &Chain) -> Result<Vec<Vec3>> {
    if chain.is_empty() {
        return Err(KernelError::Invalid("the chain has no edges".into()));
    }
    let mut out = Vec::with_capacity(chain.len() * (PER_EDGE + 1));
    for &(e, forward) in chain {
        let (c, [t0, t1]) = edge_curve(body, e)?;
        let (a, z) = if forward { (t0, t1) } else { (t1, t0) };
        for k in 0..=PER_EDGE {
            out.push(
                curve_point(&c, a + (z - a) * k as f64 / PER_EDGE as f64).ok_or_else(|| KernelError::Failed("match: an edge has no point".into()))?,
            );
        }
    }
    Ok(out)
}

/// The point at the middle of a polyline, by length.
fn chain_mid(poly: &[Vec3]) -> Result<Vec3> {
    let mut cum = Vec::with_capacity(poly.len());
    cum.push(0.0);
    for w in poly.windows(2) {
        let (Some(a), Some(b)) = (w.first(), w.get(1)) else { continue };
        let Some(last) = cum.last().copied() else { break };
        cum.push(last + a.dist(*b));
    }
    let total = cum.last().copied().unwrap_or(0.0);
    if !(total > 1e-9) || !total.is_finite() {
        return Err(KernelError::Invalid("the picked chain has no length".into()));
    }
    let half = total * 0.5;
    let hi = cum.partition_point(|x| *x < half).clamp(1, poly.len().saturating_sub(1));
    let (Some(a), Some(b), Some(&lo), Some(&up)) = (poly.get(hi - 1), poly.get(hi), cum.get(hi - 1), cum.get(hi)) else {
        return Err(KernelError::Failed("match: chain".into()));
    };
    let span = up - lo;
    let t = if span > 1e-12 { (half - lo) / span } else { 0.0 };
    Ok(*a + (*b - *a) * t)
}

/// How far `p` is from a polyline.
fn chain_distance(poly: &[Vec3], p: Vec3) -> f64 {
    let mut best = f64::INFINITY;
    for w in poly.windows(2) {
        let (Some(a), Some(b)) = (w.first(), w.get(1)) else { continue };
        let d = b.dist(*a);
        let t = if d > 1e-12 { ((p - *a).dot(*b - *a) / (d * d)).clamp(0.0, 1.0) } else { 0.0 };
        best = best.min(p.dist(*a + (*b - *a) * t));
    }
    best
}

/// The side of the face's own parameter rectangle the picked chain (as a polyline) sits nearest
/// and runs along (#34799).
fn nearest_side(face: &Patch, poly: &[Vec3]) -> Result<Side> {
    use side::{MatchSide, MatchSideError};

    match side::match_side(|u, v| face.surface.derivs(u, v), face.ranges, poly) {
        Ok(MatchSide::U0) => Ok(Side::U0),
        Ok(MatchSide::U1) => Ok(Side::U1),
        Ok(MatchSide::V0) => Ok(Side::V0),
        Ok(MatchSide::V1) => Ok(Side::V1),
        Err(MatchSideError::DegenerateTarget) => Err(KernelError::Invalid("the picked chain has no length".into())),
        Err(MatchSideError::NoAlignedSide) => Err(KernelError::Invalid(
            "no side of the face runs along the picked target edges: pick target edges aligned with the side to move".into(),
        )),
        Err(MatchSideError::Ambiguous) => Err(KernelError::Invalid(
            "the picked target edges sit equally close to more than one side of the face: pick edges nearer the side to move".into(),
        )),
        Err(MatchSideError::Eval) => Err(KernelError::Failed("match: a side has no point there".into())),
    }
}

/// The face's own edges that run along a side of its parameter rectangle, chained head to tail.
/// A match keeps the far side's own edges, so they must be a chain that runs on.
fn side_edges(body: &Body, face: usize, patch: &Patch, side: Side, tol: f64) -> Result<Chain> {
    let (fixed, along) = side.fixed_and_along(patch.ranges[0], patch.ranges[1]);
    let band = (along.1 - along.0).abs().max(1e-12) * 1e-3;
    let ids = body.ids().ok_or_else(|| KernelError::Invalid("a mesh body has no faces".into()))?;
    let f = body.scx()?.face(body.face_id(face)?).ok_or_else(|| KernelError::Invalid(format!("no face {face}")))?;
    let mut pool: Vec<usize> = Vec::new();
    for u in f.uses() {
        let Some(e) = ids.edge_index(u.edge().id()) else { continue };
        let Ok((c, [t0, t1])) = edge_curve(body, e) else { continue };
        let Some(p) = curve_point(&c, 0.5 * (t0 + t1)) else { continue };
        let Some(uv) = patch.parameters(p) else { continue };
        if patch.surface.point(uv).is_none_or(|q| q.dist(p) > tol) {
            continue;
        }
        let got = if side.is_u() { uv[0] } else { uv[1] };
        if (got - fixed).abs() <= band && !pool.contains(&e) {
            pool.push(e);
        }
    }
    if pool.is_empty() {
        return Err(KernelError::Invalid("the face has no edges along the boundary a match would keep".into()));
    }
    let ends = |e: usize| edge_ends(body, e).ok().map(|[a, z]| [Some(a), Some(z)]).unwrap_or([None; 2]);
    let first = pool.remove(0);
    let mut chain: Chain = vec![(first, true)];
    let [mut start, mut end] = ends(first);
    while let Some(k) = pool.iter().position(|e| end.is_some() && ends(*e).contains(&end)) {
        let e = pool.remove(k);
        let [a, z] = ends(e);
        let forward = a == end;
        end = if forward { z } else { a };
        chain.push((e, forward));
    }
    while let Some(k) = pool.iter().position(|e| start.is_some() && ends(*e).contains(&start)) {
        let e = pool.remove(k);
        let [a, z] = ends(e);
        let forward = z == start;
        start = if forward { a } else { z };
        chain.insert(0, (e, forward));
    }
    if !pool.is_empty() {
        return Err(KernelError::Invalid("the face's edges along that boundary do not run on from one another".into()));
    }
    Ok(chain)
}

/// The faces of `target` that bound every edge of the chain and whose tangent plane holds the
/// leave direction, best first: the face a match continues from, and the ones it might have been
/// read from.
fn support_faces(target: &Body, chain: &Chain, poly: &[Vec3], leave: Vec3) -> Result<Vec<(usize, f64)>> {
    let mid = chain_mid(poly)?;
    let tol = target.size() * 1e-6 + 1e-9;
    let bounds = |f: usize, e: usize| edge_faces(target, e).is_ok_and(|faces| faces.contains(&f));
    let mut out: Vec<(usize, f64)> = Vec::new();
    for f in 0..face_count(target) {
        if !chain.iter().all(|(e, _)| bounds(f, *e)) {
            continue;
        }
        let Some((n, d)) = Patch::of(target, f).ok().and_then(|p| p.normal_near(mid)) else { continue };
        if d > tol {
            continue;
        }
        let score = (leave - n * leave.dot(n)).len();
        if score.is_finite() && score >= 0.2 {
            out.push((f, score));
        }
    }
    if out.is_empty() {
        return Err(KernelError::Invalid(
            "no face of the target holds the picked edges in the direction the match leaves in: pick the chain of a face the surface can continue"
                .into(),
        ));
    }
    out.sort_by(|a, b| b.1.total_cmp(&a.1));
    Ok(out)
}

/// The highest order the target itself holds along the chain: every face that meets those edges
/// and whose tangent plane holds the leave direction reads the chain's shape from its own
/// surface, and where two of them part company the target's own geometry jumps at the seam.
fn supply_order(target: &Body, candidates: &[(usize, f64)], chain: &Chain, leave: Vec3) -> Result<Continuity> {
    let Some(&(first, best)) = candidates.first() else {
        return Err(KernelError::Invalid("no face of the target holds the picked edges".into()));
    };
    let keep: Vec<usize> = candidates.iter().filter(|(_, s)| *s >= 0.5 * best).map(|(f, _)| *f).collect();
    let mut order = Continuity::G3;
    if keep.len() < 2 {
        return Ok(order);
    }
    let size = target.size();
    let first_patch = Patch::of(target, first)?;
    let primary: Vec<Frame> = bridge::frames(target, first, chain, leave, STATIONS)?;
    for &other in keep.iter().skip(1) {
        // A face that cannot be read along the whole chain says nothing here: the face the match
        // is built on is the one that must be able to supply it.
        let Ok(other_frames) = bridge::frames(target, other, chain, leave, STATIONS) else { continue };
        let other_patch = Patch::of(target, other)?;
        let mut worst_deg = 0.0f64;
        let mut worst = 0.0f64;
        let mut worst_change = 0.0f64;
        for (a, b) in primary.iter().zip(&other_frames) {
            if let (Some((na, _)), Some((nb, _))) = (first_patch.normal_near(a.p), other_patch.normal_near(b.p)) {
                worst_deg = worst_deg.max(angle_deg(na, nb));
            }
            let scale = a.bend.len().max(b.bend.len()).max(1.0 / size);
            worst = worst.max((a.bend - b.bend).len() / scale);
            let scale3 = a.bend_change.len().max(b.bend_change.len()).max(scale / size);
            worst_change = worst_change.max((a.bend_change - b.bend_change).len() / scale3);
        }
        if worst_deg > SUPPLY_DEG {
            order = Continuity::G0;
        }
        if worst > SUPPLY_REL && order.conditions() > 1 {
            order = Continuity::G1;
        }
        if worst_change > SUPPLY_BEND_REL && order.conditions() > 2 {
            order = Continuity::G2;
        }
    }
    Ok(order)
}

/// The acute angle between two directions, in degrees. For two surfaces' normals this is the
/// angle between their tangent planes: a sheet has no inside, so which way a normal points says
/// nothing about whether the surfaces meet smoothly.
fn angle_deg(a: Vec3, b: Vec3) -> f64 {
    let d = a.dot(b) / (a.len() * b.len());
    if !d.is_finite() {
        return f64::NAN;
    }
    d.abs().clamp(0.0, 1.0).det_acos().to_degrees()
}

/// The geometric shape of a surface curve at a point from its first three derivatives along the
/// curve: the same statement [`crate::bridge`] makes of a support surface — the unit tangent, the
/// curvature vector, and the arclength derivative of that curvature vector.
fn shape(d1: Vec3, d2: Vec3, d3: Vec3) -> Result<(Vec3, Vec3, Vec3)> {
    let sigma = d1.len();
    if !(sigma > 1e-12) || !sigma.is_finite() {
        return Err(KernelError::Failed("match: the seam's cross-section does not move".into()));
    }
    let t = d1 * (1.0 / sigma);
    let tp = d2 * (1.0 / sigma) - d1 * (d1.dot(d2) / (sigma * sigma * sigma));
    let nn = d2 - t * d2.dot(t);
    let np = d3 - t * d3.dot(t) - tp * d2.dot(t) - t * d2.dot(tp);
    let kappa = np * (sigma * sigma) - nn * (2.0 * d1.dot(d2));
    let change = kappa * (1.0 / (sigma.det_powi(5)));
    if ![t, nn, change].into_iter().all(Vec3::is_finite) {
        return Err(KernelError::Failed("match: the seam's shape is not finite".into()));
    }
    Ok((t, nn * (1.0 / (sigma * sigma)), change))
}

/// How far the rebuilt surface strays from the original one: the root mean square of the
/// distances from a grid of its samples to the original surface.
fn deviation(made: &Patch, original: &Patch) -> Result<f64> {
    let ranges = made.ranges;
    let mut sum = 0.0f64;
    let mut n = 0usize;
    for i in 0..GRID {
        for j in 0..GRID {
            let u = ranges[0].0 + (ranges[0].1 - ranges[0].0) * i as f64 / (GRID - 1) as f64;
            let v = ranges[1].0 + (ranges[1].1 - ranges[1].0) * j as f64 / (GRID - 1) as f64;
            let Some(q) = made.surface.point([u, v]) else { continue };
            let Some((_, d)) = original.normal_near(q) else { continue };
            if d.is_finite() {
                sum += d * d;
                n += 1;
            }
        }
    }
    if n == 0 {
        return Err(KernelError::Failed("match: the original surface cannot be sampled".into()));
    }
    Ok((sum / n as f64).sqrt())
}

#[cfg(test)]
#[path = "matchsurf_tests.rs"]
mod tests;
