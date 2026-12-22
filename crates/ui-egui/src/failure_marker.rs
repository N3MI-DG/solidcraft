//! Where an operation failed, marked in the view (decision 86, #34569): the point a refusal
//! names, the edge it names drawn over the model, and the face it names outlined (and tinted, on
//! the body it is shown on, by the view's ring of a refused face, `refused_part::ring`),
//! in the error colour (the warning colour, lighter, for a warning). Shown for a dialog's preview
//! that fails, and for a failed feature, or one that built with a located warning, that is
//! hovered or selected in the History (APP-7: a warning hovered in the timeline is shown in the
//! warning colour, every place it names together, its faces tinted in the warning colour on the
//! body shown). Drawn on top of the model, never hidden by it; clicking the marker, or the
//! dialog's "Show where it failed", frames the place.
//!
//! The place comes in the world already ([`solidcraft_engine::doc::failure_location::in_world`]):
//! the view only projects its points.

use std::cell::RefCell;
use std::rc::Rc;

use egui::{Color32, Pos2, Rect, Sense, Shape, Stroke, vec2};
use solidcraft_engine::Sel;
use solidcraft_engine::kernel::FailureLocation;
use solidcraft_values::Vec3;

use crate::SolveApp;
use crate::ui_kit::BackingTooltipExt as _;
use crate::viewport::Proj;
use solidcraft_theme::Tokens;

/// What the view marks: the place, whether it is a warning's (drawn softer), and the faces it
/// names as they are shown, to tint.
#[derive(Clone, Debug)]
pub(crate) struct Marked {
    /// The place and its [`FailureLocation::more`] places, in the world.
    pub location: Rc<FailureLocation>,
    pub warning: bool,
    /// Each face a place names that the view shows, by its body's name and its index there
    /// ([`solidcraft_engine::doc::failure_location::face_shown`]), each once: a face not found
    /// on the body shown is outlined alone.
    pub faces: Rc<Vec<(String, usize)>>,
}

/// What a marked place was made from, so it is worked out once.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Key {
    /// The preview's refusal: the address of its place and a digest of its words.
    Preview(usize, u64),
    /// A feature's result: its id and the design's revision.
    Feature(u64, u64),
}

thread_local! {
    static SHOWN: RefCell<Option<(Key, Marked)>> = const { RefCell::new(None) };
}

/// The marker's size on screen (points): the cross's half length.
const CROSS: f32 = 9.0;

/// How near the pointer must come to the marker to take it (points).
const REACH: f32 = 12.0;

/// The feature of the History whose failure or warning is marked: the one hovered there, else the
/// first one selected that has an error or a warning. None while a dialog is open (its preview's
/// refusal is marked then).
fn feature(app: &SolveApp) -> Option<u64> {
    let marked = |id: &u64| crate::timeline::feature_status(app, *id).is_some();
    app.viewport.hover_feature.filter(marked).or_else(|| {
        app.session.selection.iter().find_map(|s| match s {
            Sel::Feature { id } if marked(id) => Some(*id),
            _ => None,
        })
    })
}

/// What the view marks now, if anything.
pub(crate) fn shown(app: &SolveApp) -> Option<Marked> {
    let (key, make): (Key, Box<dyn Fn() -> Option<Marked> + '_>) = if app.dialog.is_some() {
        let error = app.preview.error.as_ref()?;
        let location = app.preview.error_location.as_deref()?;
        let words = {
            use std::hash::{Hash, Hasher};
            let mut h = std::collections::hash_map::DefaultHasher::new();
            error.hash(&mut h);
            h.finish()
        };
        // The preview's faces are on the bodies it shows, by the index it names.
        let faces = || {
            let mut faces = Vec::new();
            for f in location.places().filter_map(|p| p.face.as_ref()) {
                if let (Some(body), Some(index)) = (&f.body, f.index) {
                    push_once(&mut faces, (body.clone(), index));
                }
            }
            faces
        };
        (
            Key::Preview(std::ptr::from_ref(location) as usize, words),
            Box::new(move || Some(Marked { location: Rc::new(location.clone()), warning: false, faces: Rc::new(faces()) })),
        )
    } else {
        let id = feature(app)?;
        let make = move || {
            use solidcraft_engine::doc::failure_location::{face_shown, in_world};
            let model = &app.session.model;
            let r = model.result(id)?;
            let st = model.state();
            let location = in_world(&app.session.doc, &st, r)?;
            let mut faces = Vec::new();
            for place in r.location.iter().flat_map(|l| l.places()) {
                if let Some(face) = face_shown(model, &st, r, place) {
                    push_once(&mut faces, face);
                }
            }
            Some(Marked { location: Rc::new(location), warning: r.error.is_none(), faces: Rc::new(faces) })
        };
        (Key::Feature(id, app.session.revision), Box::new(make))
    };
    if let Some(m) = SHOWN.with(|s| s.borrow().as_ref().filter(|(k, _)| *k == key).map(|(_, m)| m.clone())) {
        return Some(m);
    }
    let m = make()?;
    SHOWN.with(|s| *s.borrow_mut() = Some((key, m.clone())));
    Some(m)
}

/// `face` added to `faces` unless it is there.
fn push_once(faces: &mut Vec<(String, usize)>, face: (String, usize)) {
    if !faces.contains(&face) {
        faces.push(face);
    }
}

fn v3([x, y, z]: [f64; 3]) -> Vec3 {
    Vec3::new(x, y, z)
}

/// Where the marker stands on screen: the point, else the middle point of the edge's line, else
/// of the face's first boundary line.
fn anchor(location: &FailureLocation, proj: &Proj) -> Option<Pos2> {
    let middle = |lines: &[Vec<[f64; 3]>]| lines.iter().find(|l| !l.is_empty()).and_then(|l| l.get(l.len() / 2).copied());
    let at = location
        .point
        .or_else(|| location.edge.as_ref().and_then(|e| middle(&e.lines)))
        .or_else(|| location.face.as_ref().and_then(|f| middle(&f.lines)))?;
    proj.to_screen(v3(at))
}

/// The place framed in the view: its box, grown so that a point alone shows its surroundings.
pub(crate) fn zoom(app: &mut SolveApp, location: &FailureLocation) {
    let Some((lo, hi)) = location.bounds() else { return };
    let grow = (crate::viewport::scene_radius(app) * 0.05).max(1.0);
    let bounds: solidcraft_engine::geom::Aabb3 = [v3(lo) - Vec3::new(grow, grow, grow), v3(hi) + Vec3::new(grow, grow, grow)].into_iter().collect();
    app.frame_bounds(bounds);
}

/// Frames what the view marks now.
pub(crate) fn zoom_to_shown(app: &mut SolveApp) {
    if let Some(m) = shown(app) {
        zoom(app, &m.location);
    }
}

/// Draws the marked place over the model, and frames it when its marker is clicked.
pub(crate) fn show(app: &mut SolveApp, ui: &egui::Ui, painter: &egui::Painter, proj: &Proj) {
    let Some(m) = shown(app) else { return };
    let t = Tokens::view();
    let colour = if m.warning { t.warning } else { t.error };
    // A face on a body in view is tinted and outlined by the view's ring of a refused face, in
    // the same colour.
    let ink = if m.warning { crate::refused_part::Ink::Warning } else { crate::refused_part::Ink::Error };
    for (body, index) in m.faces.iter() {
        if crate::viewport::body_shown(app, body) {
            crate::refused_part::ring_in(app, body, *index, ink);
        }
    }
    // Every place named, together.
    for place in m.location.places() {
        paint(painter, proj, place, colour, m.warning);
    }
    let Some(at) = anchor(&m.location, proj).filter(|p| proj.rect.contains(*p)) else { return };
    crate::scenario::publish_handle("failure_marker", at);
    let response = ui
        .interact(Rect::from_center_size(at, vec2(REACH * 2.0, REACH * 2.0)), ui.scope_id().with("failure_marker"), Sense::click())
        .on_hover_cursor(egui::CursorIcon::PointingHand)
        .backing_on_hover_text(tr!(app, "ui.failure_marker_tip"));
    if response.clicked() {
        zoom(app, &m.location);
    }
}

/// The face tinted and outlined, the edge drawn thick, and the point's cross in its ring.
fn paint(painter: &egui::Painter, proj: &Proj, location: &FailureLocation, colour: Color32, warning: bool) {
    let soft = if warning { 0.6 } else { 1.0 };
    let line = |points: &[[f64; 3]], width: f32| {
        let screen: Vec<Pos2> = points.iter().filter_map(|p| proj.to_screen(v3(*p))).collect();
        if screen.len() >= 2 {
            painter.add(Shape::line(screen, Stroke::new(width, colour.gamma_multiply(soft))));
        }
    };
    if let Some(face) = &location.face {
        for l in &face.lines {
            line(l, 2.0);
        }
    }
    if let Some(edge) = &location.edge {
        for l in &edge.lines {
            line(l, 4.0);
        }
    }
    if let Some(p) = location.point.and_then(|p| proj.to_screen(v3(p))) {
        let stroke = Stroke::new(if warning { 1.5 } else { 2.0 }, colour);
        painter.circle_filled(p, 3.0, colour);
        painter.circle_stroke(p, CROSS * 0.8, stroke);
        painter.line_segment([p - vec2(CROSS, 0.0), p + vec2(CROSS, 0.0)], stroke);
        painter.line_segment([p - vec2(0.0, CROSS), p + vec2(0.0, CROSS)], stroke);
    }
}

#[cfg(test)]
#[path = "failure_marker_tests.rs"]
mod tests;
