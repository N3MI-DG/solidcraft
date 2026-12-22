//! Bringing saved references up to date when a change to how names are numbered makes the names
//! an older build saved mean other edges or face pieces (`format/pending/exact-piece-numbers.rs`,
//! `format/pending/pole-edge-numbers.rs`).
//!
//! A design does not always say which build numbered a reference: a design saved on solidcore and
//! saved again by a build on scx holds names of both. So a step gives every numbering the design
//! may hold ([`Numbering`]), and each reference is read by all of them, where it stands: on its
//! owner's body (every body when it names none), in the model just before its feature, or in the
//! finished model for a joint, a drawing dimension and the rest of the design. A name that means
//! one thing takes that thing's name today. One that could mean several is decided by the point
//! saved with it, when exactly one of them is there; otherwise it takes the mark of a name that
//! finds nothing ([`LEGACY_MARK`]), so it can never come to mean another edge later, and the
//! design says as it opens that it must be picked again. It is never guessed.
//!
//! Only fields that hold references are read ([`visit`]), so a label spelled like a name stays.

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::Arc;

use serde_json::{Map, Value};
use solidcraft_geom::prelude::*;
use solidcraft_values::Vec3;

use crate::name_lookup::{LEGACY_MARK, pick_reach};
use crate::naming::{Former, Numbering, edge_names, names_identity};
use crate::persistent_name::{Base, EdgeName, FaceName, Qualifier, Rounds, Suffix};
use crate::{Document, Model, ModelBody, ModelState};

/// What the format steps of one read of a design share beside its JSON.
#[derive(Default)]
struct Reading {
    /// The design's drawings, records of a family of their own.
    drawings: Vec<crate::drawing::Drawing>,
    /// What to say of references that must be picked again.
    warnings: Vec<String>,
    /// A step has already brought every reference to today's numbers.
    followed: bool,
}

thread_local! {
    static READING: RefCell<Reading> = RefCell::default();
}

/// Run `upgrade` with `drawings` in reach of its steps, which rewrite the references they hold in
/// the same step as the design's own. Gives the drawings back, and what to say of references to
/// pick again.
pub(crate) fn with_drawings<T>(
    drawings: Vec<crate::drawing::Drawing>,
    upgrade: impl FnOnce() -> crate::Result<T>,
) -> crate::Result<(T, Vec<crate::drawing::Drawing>, Vec<String>)> {
    READING.with(|r| *r.borrow_mut() = Reading { drawings, ..Reading::default() });
    let done = upgrade();
    let reading = READING.with(RefCell::take);
    done.map(|done| (done, reading.drawings, reading.warnings))
}

/// Whether the design `v` was last saved by a build on scx: its kernel stamp names scx.
pub(crate) fn saved_on_scx(v: &Value) -> bool {
    v.pointer("/kernel/route").and_then(Value::as_object).is_some_and(|r| r.values().any(|k| k == "scx"))
}

/// Whether a step of this read has already brought the references to today's numbers.
pub(crate) fn followed() -> bool {
    READING.with(|r| r.borrow().followed)
}

/// Whether `name` holds a number: `~2` of an edge, `#2` of a face piece. No other name can have
/// been renumbered.
fn numbered(name: &str) -> bool {
    !name.starts_with(LEGACY_MARK) && name.as_bytes().windows(2).any(|w| matches!(w, [b'#' | b'~', d] if d.is_ascii_digit()))
}

/// One saved reference: its name, the body it says it is on, and the point saved with it.
struct Saved<'a> {
    name: &'a mut String,
    body: Option<&'a str>,
    at: Option<Vec3>,
}

fn point(v: &Value) -> Option<Vec3> {
    match v {
        Value::Array(a) => match a.as_slice() {
            [x, y, z] => Some(Vec3::new(x.as_f64()?, y.as_f64()?, z.as_f64()?)),
            _ => None,
        },
        Value::Object(o) => o.get("point").or_else(|| o.get("edge")).filter(|v| v.is_array()).and_then(point),
        _ => None,
    }
}

/// Visit every reference by name in `v`, by the fields that hold one.
fn visit(v: &mut Value, f: &mut dyn FnMut(Saved<'_>)) {
    match v {
        Value::Object(o) => visit_object(o, "", None, false, f),
        Value::Array(a) => a.iter_mut().for_each(|v| visit(v, f)),
        _ => {}
    }
}

/// [`visit`] an object held under `key` of its parent, which has `near` for its point and is
/// `feature`, a record of the timeline, whose own `name` and `type` are not a reference's.
fn visit_object(o: &mut Map<String, Value>, key: &str, near: Option<Vec3>, feature: bool, f: &mut dyn FnMut(Saved<'_>)) {
    let body = o.get("body").or_else(|| o.get("source").and_then(|s| s.get("body"))).and_then(Value::as_str).map(str::to_string);
    // A reference through an occurrence, or a link read from another placement, has its point in
    // a frame this pass does not work out: its name alone is read.
    let placed = o.get("path").and_then(Value::as_array).is_some_and(|p| !p.is_empty()) || o.contains_key("placement");
    let at = (!placed)
        .then(|| {
            let own = ["at", "pick", "near"].iter().find_map(|k| o.get(*k).and_then(point));
            own.or_else(|| o.get("source").and_then(|s| s.get("at")).and_then(point)).or(near)
        })
        .flatten();
    let kind = o.get("type").and_then(Value::as_str).unwrap_or_default();
    let circle = key == "reference" && kind == "circle_center";
    let reference = !feature
        && (matches!(kind, "face" | "edge" | "placed_edge")
            || circle
            || (key == "reference" && kind == "cylinder")
            || o.contains_key("origin_feature")
            || (kind.is_empty() && o.contains_key("pick")));
    for (k, v) in o.iter_mut() {
        let one = match k.as_str() {
            "name" => reference,
            "edge" | "face" | "edge_name" | "face_name" | "vertex_name" | "corner" | "planar_face" => true,
            "end" => circle,
            _ => false,
        };
        let many = matches!(
            k.as_str(),
            "edges" | "edge_names" | "face_names" | "whole_faces" | "curve_edges" | "omit_edges" | "endpoint_vertices" | "start" | "end"
        );
        match v {
            Value::String(name) if one => {
                // The point is on the edge or face picked, not on the edge the corner is shared with.
                let at = at.filter(|_| !matches!(k.as_str(), "corner" | "vertex_name" | "end"));
                f(Saved { name, body: body.as_deref(), at });
            }
            Value::Array(names) => {
                for v in names {
                    match v {
                        Value::String(name) if many => f(Saved { name, body: body.as_deref(), at: at.filter(|_| k == "edges") }),
                        Value::Object(o) => visit_object(o, k, None, false, f),
                        other => visit(other, f),
                    }
                }
            }
            Value::Object(o) => visit_object(o, k, at.filter(|_| matches!(k.as_str(), "edge" | "face")), false, f),
            _ => {}
        }
    }
}

/// Visit the references of `slot`, a feature's record: the picks of its lists are those of `kind`.
fn visit_feature(slot: &mut Value, face_points: &[Vec3], f: &mut dyn FnMut(Saved<'_>)) {
    let Value::Object(o) = slot else { return };
    let body = o.get("body").and_then(Value::as_str).map(str::to_string);
    let picks: Vec<Option<Vec3>> = o.get("edges").and_then(Value::as_array).map(|a| a.iter().map(point).collect()).unwrap_or_default();
    let mut lists: Vec<(&str, Value)> = Vec::new();
    for key in ["edge_names", "face_names", "whole_faces"] {
        if let Some(v) = o.remove(key) {
            lists.push((key, v));
        }
    }
    let mut faces: BTreeMap<String, String> = BTreeMap::new();
    for (key, list) in &mut lists {
        let Value::Array(names) = list else { continue };
        let paired = names.len();
        for (i, name) in names.iter_mut().enumerate() {
            let Value::String(name) = name else { continue };
            let at = match *key {
                "edge_names" => picks.get(i).copied().flatten().filter(|_| picks.len() == paired),
                "face_names" => face_points.get(i).copied().filter(|_| face_points.len() == paired),
                // One of the faces above, whose name it keeps.
                _ => match faces.get(name.as_str()) {
                    Some(now) => {
                        *name = now.clone();
                        continue;
                    }
                    None => None,
                },
            };
            let was = name.clone();
            f(Saved { name, body: body.as_deref(), at });
            if *key == "face_names" {
                faces.insert(was, name.clone());
            }
        }
    }
    visit_object(o, "", None, true, f);
    for (key, list) in lists {
        o.insert(key.into(), list);
    }
}

fn holds_numbered(v: &Value) -> bool {
    // Most of a design holds no number at all, which its text says without a copy to visit.
    fn any(v: &Value) -> bool {
        match v {
            Value::String(s) => numbered(s),
            Value::Array(a) => a.iter().any(any),
            Value::Object(o) => o.values().any(any),
            _ => false,
        }
    }
    if !any(v) {
        return false;
    }
    let (mut copy, mut found) = (v.clone(), false);
    // As a feature first: its lists are visited either way.
    visit_feature(&mut copy, &[], &mut |s| found |= numbered(s.name));
    found
}

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Entity {
    Edge(usize),
    Face(usize),
}

/// What a body's names were under one numbering: each numbered name, with what had it and that
/// thing's name today, and the names its poles had.
#[derive(Default)]
struct Index {
    named: HashMap<String, Vec<(Entity, String)>>,
    poles: BTreeSet<String>,
}

/// A numbering a design may hold, with what is worked out of it.
struct Numbers {
    former: Former,
    indexes: RefCell<HashMap<usize, Arc<Index>>>,
}

impl Numbers {
    fn index(&self, b: &ModelBody) -> Arc<Index> {
        let key = names_identity(b);
        if let Some(known) = self.indexes.borrow().get(&key) {
            return known.clone();
        }
        let mut index = Index::default();
        let mut add = |then: &[String], now: &[String], of: fn(usize) -> Entity| {
            for (i, (then, now)) in then.iter().zip(now).enumerate().filter(|(_, (then, _))| numbered(then)) {
                index.named.entry(then.clone()).or_default().push((of(i), now.clone()));
            }
        };
        if !b.body.is_mesh() {
            add(&self.former.faces(b).faces, &crate::naming::names(b).faces, Entity::Face);
        }
        add(&self.former.edges(b), &edge_names(b), Entity::Edge);
        index.poles = self.former.pole_names(b).into_iter().collect();
        let index = Arc::new(index);
        self.indexes.borrow_mut().insert(key, index.clone());
        index
    }
}

/// What a saved name comes to.
enum Now {
    /// It is not one of these numberings', or it still means the same.
    Kept,
    Named(String),
    /// It may mean several things, or names a pole, which no reference can mean.
    Unresolved,
}

/// The models a reference may have been saved in: the one it is read in as the design stands,
/// and the others the design has been in since (a feature suppressed after, the history rolled
/// back before), worked out only for a name the first does not have.
struct States<'a> {
    own: &'a ModelState,
    others: &'a dyn Fn() -> Vec<Arc<ModelState>>,
    before: &'a dyn Fn(u64) -> Option<Arc<ModelState>>,
}

fn on(b: &ModelBody, e: Entity, p: Vec3) -> bool {
    match e {
        Entity::Edge(i) => solidcraft_kernel::edge_closest_point(&b.body, i, p).ok().flatten().is_some_and(|q| q.dist(p) <= pick_reach(b)),
        Entity::Face(i) => crate::name_lookup::on_face(b, i, p).is_some(),
    }
}

/// `name`, saved with point `at` on a body that is its `owner` in `states`, as it is today. `frame` takes the
/// point into a body's own coordinates.
fn follow_name(
    numbers: &[Numbers],
    states: &States<'_>,
    owner: &dyn Fn(&ModelBody) -> bool,
    name: &str,
    at: Option<Vec3>,
    frame: &dyn Fn(&ModelBody, Vec3) -> Option<Vec3>,
    depth: usize,
) -> Now {
    if !numbered(name) || depth > 32 {
        return Now::Kept;
    }
    let mut found: Vec<(ModelBody, Entity, String)> = Vec::new();
    let mut pole = false;
    for numbers in numbers {
        let mut read = |st: &ModelState| {
            let before = found.len();
            for b in st.bodies.iter().filter(|b| owner(b)) {
                let index = numbers.index(b);
                pole |= index.poles.contains(name);
                found.extend(index.named.get(name).into_iter().flatten().map(|(e, now)| (b.clone(), *e, now.clone())));
            }
            found.len() > before
        };
        // A build that had this name in the design as it stands meant it so.
        if !read(states.own) {
            for st in (states.others)() {
                read(&st);
            }
        }
    }
    let one = |found: &[(ModelBody, Entity, String)]| {
        let names: BTreeSet<&String> = found.iter().map(|(_, _, n)| n).collect();
        match names.iter().collect::<Vec<_>>().as_slice() {
            [only] => Some((**only).clone()),
            _ => None,
        }
    };
    if found.is_empty() {
        return if pole { Now::Unresolved } else { follow_parts(numbers, states, name, depth) };
    }
    let now = one(&found).or_else(|| {
        let p = at?;
        found.retain(|(b, e, _)| frame(b, p).is_some_and(|p| on(b, *e, p)));
        one(&found)
    });
    match now {
        Some(now) if now == name => Now::Kept,
        Some(now) => Now::Named(now),
        None => Now::Unresolved,
    }
}

/// A name no body has whole (a face split since, say): each edge a face in it was made on is
/// brought up to date in the model that face's feature was given.
fn follow_parts(numbers: &[Numbers], states: &States<'_>, name: &str, depth: usize) -> Now {
    struct Parts<'a> {
        numbers: &'a [Numbers],
        states: &'a States<'a>,
        depth: usize,
        changed: bool,
        lost: bool,
    }
    impl Parts<'_> {
        fn face(&mut self, face: &mut FaceName, level: usize) {
            if level > 32 {
                return;
            }
            match &mut face.base {
                Base::Blend { feature, rounds: Rounds::Edge(edge) } => {
                    let text = edge.to_string();
                    let Some(before) = (self.states.before)(feature.0).filter(|_| numbered(&text)) else { return };
                    let states = States { own: &before, others: &Vec::new, before: self.states.before };
                    match follow_name(self.numbers, &states, &|_| true, &text, None, &|_, _| None, self.depth + 1) {
                        Now::Kept => {}
                        Now::Named(now) => match EdgeName::parse(&now) {
                            Ok(now) => {
                                **edge = now;
                                self.changed = true;
                            }
                            Err(_) => self.lost = true,
                        },
                        Now::Unresolved => self.lost = true,
                    }
                }
                Base::Inner { offsets, .. } => self.face(offsets, level + 1),
                _ => {}
            }
            for suffix in &mut face.suffixes {
                let Suffix::Piece(q) = suffix else { continue };
                let mut around = q.around().to_vec();
                around.iter_mut().for_each(|f| self.face(f, level + 1));
                around.sort_by_cached_key(ToString::to_string);
                if let Some(now) = Qualifier::new(around, q.tie) {
                    *q = now;
                }
            }
        }
    }
    let Ok(mut edge) = EdgeName::parse(name) else { return Now::Kept };
    let mut parts = Parts { numbers, states, depth, changed: false, lost: false };
    edge.faces.iter_mut().for_each(|f| parts.face(f, 0));
    if parts.lost {
        return Now::Unresolved;
    }
    if !parts.changed {
        return Now::Kept;
    }
    edge.faces.sort_by_cached_key(ToString::to_string);
    Now::Named(edge.to_string())
}

/// A design's timeline, evaluated as far as it is asked for, whatever its history marker: a
/// reference after the marker was saved in the model just before its own feature all the same.
struct Timeline {
    doc: Document,
    model: Model,
    reached: Option<usize>,
}

impl Timeline {
    fn new(doc: Document) -> Timeline {
        Timeline { doc, model: Model::new(), reached: None }
    }

    /// The model just before feature `index` (at the end past the last).
    fn before(&mut self, index: usize) -> Arc<ModelState> {
        if self.reached != Some(index) {
            self.doc.marker = (index < self.doc.features.len()).then_some(index);
            self.model.evaluate(&self.doc);
            self.reached = Some(index);
        }
        match self.doc.features.get(index) {
            Some(f) => self.model.state_before(f.id),
            None => self.model.state(),
        }
    }

    fn known(&self, id: u64) -> Option<Arc<ModelState>> {
        self.model.result(id).map(|_| self.model.state_before(id))
    }
}

/// Bring every numbered reference in the design `v`, and in its drawings, to today's names, `v`
/// having been saved by a build that numbered as one of `numberings` says.
pub(crate) fn follow(v: &mut Value, numberings: &[Numbering]) -> crate::Result<()> {
    READING.with(|r| r.borrow_mut().followed = true);
    let holding: Vec<usize> = match v.get("features").and_then(Value::as_array) {
        Some(a) => a.iter().enumerate().filter(|(_, f)| holds_numbered(f)).map(|(i, _)| i).collect(),
        None => return Ok(()),
    };
    // Everything beside the timeline is on the finished model.
    let sections: Vec<String> = v
        .as_object()
        .map(|o| o.iter().filter(|(k, v)| !matches!(k.as_str(), "features" | "params") && holds_numbered(v)).map(|(k, _)| k.clone()).collect())
        .unwrap_or_default();
    // The drawings that hold a numbered name, by their place among the design's.
    let mut drawings: Vec<(usize, Value)> = READING.with(|r| {
        let held = &r.borrow().drawings;
        held.iter().enumerate().filter_map(|(i, d)| Some((i, serde_json::to_value(d).ok().filter(holds_numbered)?))).collect()
    });
    let drawn = !drawings.is_empty();
    if holding.is_empty() && sections.is_empty() && !drawn {
        return Ok(());
    }
    // Deserialize directly: calling the public reader here would reenter upgrades.
    let Ok(doc) = serde_json::from_value::<Document>(v.clone()) else { return Ok(()) };
    let first_suppressed = doc.features.iter().position(|f| f.suppressed);
    let rolled_back = doc.marker;
    let end = doc.features.len();
    let numbers: Vec<Numbers> = numberings.iter().map(|&n| Numbers { former: Former::of(n), indexes: RefCell::default() }).collect();
    let lifted: RefCell<Option<Timeline>> = RefCell::default();
    let mut own = Timeline::new(doc);
    let mut warnings: Vec<String> = Vec::new();
    let mut learnt = 0;
    let mut stops = holding;
    if !sections.is_empty() || drawn {
        stops.push(end);
    }
    for index in stops {
        let state = own.before(index);
        // Named in history order, so a body's operands are named before it, never deep in a
        // recursion back through the history.
        for r in own.model.results.iter().take(index).skip(learnt) {
            for b in &r.state.bodies {
                numbers.iter().for_each(|n| n.former.learn(b));
            }
        }
        learnt = index;
        let others = || {
            let mut out = Vec::new();
            if first_suppressed.is_some_and(|i| i < index) {
                let mut lifted = lifted.borrow_mut();
                let all = lifted.get_or_insert_with(|| {
                    let mut doc = own.doc.clone();
                    doc.features.iter_mut().for_each(|f| f.suppressed = false);
                    Timeline::new(doc)
                });
                out.push(all.before(index));
                all.model.results.iter().flat_map(|r| &r.state.bodies).for_each(|b| numbers.iter().for_each(|n| n.former.learn(b)));
            }
            if index == end
                && let Some(last) = rolled_back.and_then(|m| m.checked_sub(1)).and_then(|m| own.model.results.get(m))
            {
                out.push(last.state.clone());
            }
            out
        };
        let known = |id: u64| own.known(id);
        let states = States { own: &state, others: &others, before: &known };
        let mut changed = false;
        let mut one = |what: &str, component: Option<u64>, frame: &dyn Fn(&ModelBody, Vec3) -> Option<Vec3>, s: Saved<'_>| {
            let owner = |b: &ModelBody| s.body.is_none_or(|o| b.name == o) && component.is_none_or(|c| own.doc.model_body_component(b) == c);
            let now = follow_name(&numbers, &states, &owner, s.name, s.at, frame, 0);
            match now {
                Now::Kept => {}
                Now::Named(now) => {
                    *s.name = now;
                    changed = true;
                }
                Now::Unresolved => {
                    warnings.push(format!(
                        "{what}: the saved name `{}` no longer says which edge or face it is, as builds numbered them differently: pick it again",
                        s.name
                    ));
                    s.name.insert(0, LEGACY_MARK);
                    changed = true;
                }
            }
        };
        if index < end {
            let Some(slot) = v.get_mut("features").and_then(Value::as_array_mut).and_then(|a| a.get_mut(index)) else { continue };
            let (what, points) = own.doc.features.get(index).map(|f| (f.name.clone(), f.kind.face_points())).unwrap_or_default();
            visit_feature(slot, &points, &mut |s| one(&what, None, &|_, p| Some(p), s));
            if changed && let Ok(feature) = serde_json::from_value::<crate::Feature>(slot.clone()) {
                if let Some(place) = lifted.borrow_mut().as_mut().and_then(|l| l.doc.features.get_mut(index)) {
                    *place = crate::Feature { suppressed: false, ..feature.clone() };
                }
                if let Some(place) = own.doc.features.get_mut(index) {
                    *place = feature;
                }
            }
            continue;
        }
        let doc = &own.doc;
        // A pick outside the timeline is in the component's coordinates.
        let frame = |b: &ModelBody, p: Vec3| match doc.model_body_offset(b) {
            Some(m) => crate::mat_inverse(m).map(|m| crate::apply_point(&m, p)),
            None => Some(p),
        };
        for key in &sections {
            if let Some(section) = v.get_mut(key.as_str()) {
                if key == "assembly" {
                    for joint in section.get_mut("joints").and_then(Value::as_array_mut).into_iter().flatten() {
                        let what = joint.get("name").and_then(Value::as_str).unwrap_or("joint").to_string();
                        // Each side's names are of the component its occurrence places.
                        for side in ["a", "b"] {
                            let Some(origin) = joint.get_mut(side) else { continue };
                            let inner = origin.get("inside").and_then(Value::as_array).and_then(|a| a.last());
                            let part = inner.or_else(|| origin.get("occurrence")).and_then(Value::as_u64).unwrap_or(0);
                            let component = doc.occurrences.iter().find(|o| o.id == part).map_or(0, |o| o.component);
                            visit(origin, &mut |s| one(&what, Some(component), &frame, s));
                        }
                    }
                }
                visit(section, &mut |s| one(key, None, &frame, s));
            }
        }
        for (_, drawing) in &mut drawings {
            let what = drawing.get("name").and_then(Value::as_str).unwrap_or("drawing").to_string();
            visit(drawing, &mut |s| one(&what, None, &frame, s));
        }
    }
    READING.with(|r| -> crate::Result<()> {
        let mut r = r.borrow_mut();
        for (i, value) in drawings {
            let now = serde_json::from_value(value).map_err(|e| crate::DocError::Invalid(format!("drawing {}: {e}", i + 1)))?;
            if let Some(slot) = r.drawings.get_mut(i) {
                *slot = now;
            }
        }
        r.warnings.append(&mut warnings);
        Ok(())
    })?;
    crate::UpgradeEvaluation::hand_on(own.model);
    Ok(())
}

#[cfg(test)]
#[path = "former_names_tests.rs"]
mod tests;
