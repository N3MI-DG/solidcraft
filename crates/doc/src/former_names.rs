//! Bringing saved references up to date when a change to how names are numbered makes the names
//! an older build saved mean other edges or face pieces (`format/pending/exact-piece-numbers.rs`,
//! `format/pending/pole-edge-numbers.rs`).
//!
//! A design does not always say which build numbered a reference: a design saved on solidcore and
//! saved again by a build on scx holds names of both. So a step gives every numbering the design
//! may hold ([`Numbering`]), and each reference is read by all of them, once, where it stands: on
//! its owner's body (every body when it names none), in the model just before its feature, or in
//! the finished model for a joint, a drawing dimension and the rest of the design. Then:
//! - A name that means one thing takes that thing's name today.
//! - One that could mean several, or a pole, is decided by the point saved with it, when exactly
//!   one of them is there. Otherwise it is marked [`Marked::Renumbered`]: it finds nothing, so it
//!   can never come to mean another edge later, and the design says as it opens that it must be
//!   picked again. It is never guessed.
//! - A name no numbering has is found by its faces and its point as a lookup finds it; one nothing
//!   answers to is marked the same.
//! - When what a name is on cannot be read (a feature before it fails, its body is not there, a
//!   distance cannot be measured) and nothing else decides, it is marked [`Marked::Waiting`] with
//!   the numberings it may have: it finds nothing until then, and every time the design opens it
//!   is looked for again ([`look_again`]).
//!
//! Only fields that hold references are read ([`visit`]), so a label spelled like a name stays. A
//! drawing's are rewritten where they stand ([`Drawing::each_reference`]), so nothing a newer build
//! saved in it is lost.

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::Arc;

use serde_json::{Map, Value};
use solidcraft_geom::prelude::*;
use solidcraft_values::Vec3;

use crate::drawing::Drawing;
use crate::name_lookup::{LEGACY_MARK, Marked, legacy_name, pick_reach};
use crate::naming::{Former, Numbering, edge_names, names_identity};
use crate::persistent_name::{Base, EdgeName, FaceName, Qualifier, Rounds, Suffix};
use crate::{Document, Model, ModelBody, ModelState};

/// What the format steps of one read of a design share beside its JSON.
#[derive(Default)]
struct Reading {
    /// The design's drawings, records of a family of their own.
    drawings: Vec<Drawing>,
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
pub(crate) fn with_drawings<T>(drawings: Vec<Drawing>, upgrade: impl FnOnce() -> crate::Result<T>) -> crate::Result<(T, Vec<Drawing>, Vec<String>)> {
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

/// The numberings a design may hold, by the step that brings it up to date. A saved name waiting
/// to be looked for again says which by its place here ([`Marked::Waiting`]): only add at the end.
const NUMBERINGS: [&[Numbering]; 3] =
    [&[Numbering::Sampled], &[Numbering::Sampled, Numbering::SampledWithPoles], &[Numbering::Today, Numbering::ExactWithPoles]];

/// Whether `name` holds a number: `~2` of an edge, `#2` of a face piece. No other name can have
/// been renumbered.
fn numbered(name: &str) -> bool {
    !name.starts_with(LEGACY_MARK) && name.as_bytes().windows(2).any(|w| matches!(w, [b'#' | b'~', d] if d.is_ascii_digit()))
}

/// Which names one pass over a design brings up to date.
#[derive(Clone, Copy, PartialEq)]
enum Pass {
    /// Every numbered name, numbered as [`NUMBERINGS`] says at this place.
    All(usize),
    /// Those left waiting when the design opened before.
    Waiting,
}

impl Pass {
    /// The numberings `name` may have, and the name without its marks; `None` when this pass
    /// leaves it.
    fn takes(self, name: &str) -> Option<(usize, &str)> {
        match self {
            Pass::All(set) => numbered(name).then_some((set, name)),
            Pass::Waiting => match Marked::of(name)? {
                Marked::Waiting(set) if set < NUMBERINGS.len() => legacy_name(name).map(|bare| (set, bare)),
                _ => None,
            },
        }
    }
}

/// Whether the text of a design may hold a name to look for again ([`look_again`]).
pub(crate) fn may_wait(text: &str) -> bool {
    text.contains("\"???")
}

/// One saved reference: its name, the body it says it is on, and the point saved with it.
struct Saved<'a> {
    name: &'a mut String,
    body: Option<&'a str>,
    at: Option<Vec3>,
    /// The occurrence whose component its geometry is of, for a reference that says; `at` is in
    /// that component's coordinates.
    part: Option<u64>,
    /// Looked up by rules of its own (a corner, sheet metal's edges): not finding it on a body as
    /// an edge or a face says nothing.
    own_rules: bool,
}

/// What a reference takes from the records around it.
#[derive(Clone, Copy, Default)]
struct Around {
    near: Option<Vec3>,
    /// Under a reference through an occurrence, or a link read from another placement: its points
    /// are in a frame this pass does not work out, and only names are read.
    placed: bool,
    part: Option<u64>,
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
fn visit(v: &mut Value, around: Around, f: &mut dyn FnMut(Saved<'_>)) {
    match v {
        Value::Object(o) => visit_object(o, "", around, false, f),
        Value::Array(a) => a.iter_mut().for_each(|v| visit(v, around, f)),
        _ => {}
    }
}

/// The occurrences a reference is placed through, from the top.
fn occurrences(path: Option<&Value>) -> Vec<u64> {
    path.and_then(Value::as_array).map(|p| p.iter().map_while(Value::as_u64).collect()).unwrap_or_default()
}

/// The walls of a between-faces origin `o`, in the order its frame is built from.
fn walls(o: &Map<String, Value>) -> Option<[crate::joints::FacePick; 2]> {
    let wall = |key: &str| serde_json::from_value::<crate::joints::FacePick>(o.get(key)?.clone()).ok();
    Some([wall("a")?, wall("b")?])
}

/// [`visit`] an object held under `key` of its parent, which gives it `around`, and is `feature`,
/// a record of the timeline, whose own `name` and `type` are not a reference's.
fn visit_object(o: &mut Map<String, Value>, key: &str, mut around: Around, feature: bool, f: &mut dyn FnMut(Saved<'_>)) {
    let body = o.get("body").or_else(|| o.get("source").and_then(|s| s.get("body"))).and_then(Value::as_str).map(str::to_string);
    if o.contains_key("occurrence") && o.contains_key("snap") {
        // A joint origin ([`crate::joints::JointOrigin::part`]): the snap is on that part, in its
        // coordinates, however many placements the part has.
        around.part = occurrences(o.get("inside")).last().copied().or_else(|| o.get("occurrence").and_then(Value::as_u64));
    }
    let path = if feature { Vec::new() } else { occurrences(o.get("path")) };
    around.placed |= !path.is_empty() || o.contains_key("placement");
    let at = (!around.placed)
        .then(|| {
            let own = ["at", "pick", "near"].iter().find_map(|k| o.get(*k).and_then(point));
            own.or_else(|| o.get("source").and_then(|s| s.get("at")).and_then(point)).or(around.near)
        })
        .flatten();
    let kind = o.get("type").and_then(Value::as_str).unwrap_or_default().to_string();
    let circle = kind == "circle_center";
    let reference = !feature
        && (matches!(kind.as_str(), "face" | "edge" | "placed_edge")
            || (key == "reference" && (circle || kind == "cylinder"))
            || o.contains_key("origin_feature")
            || (kind.is_empty() && o.contains_key("pick")));
    let ordered = (kind == "between_faces").then(|| walls(o)).flatten();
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
        let part = around.part;
        match v {
            Value::String(name) if one => {
                // The point is on the edge or face picked, not on the edge a corner is shared with
                // or the face across a round face's end.
                let at = at.filter(|_| !matches!(k.as_str(), "corner" | "vertex_name" | "end"));
                f(Saved { name, body: body.as_deref(), at, part, own_rules: k == "vertex_name" });
            }
            Value::Array(names) => {
                let own_rules = !matches!(k.as_str(), "edges" | "face_names" | "curve_edges");
                for v in names {
                    match v {
                        Value::String(name) if many => {
                            f(Saved { name, body: body.as_deref(), at: at.filter(|_| k == "edges"), part, own_rules });
                        }
                        Value::Object(o) => visit_object(o, k, Around { near: None, ..around }, false, f),
                        other => visit(other, Around { near: None, ..around }, f),
                    }
                }
            }
            Value::Object(o) => {
                let near = at.filter(|_| matches!(k.as_str(), "edge" | "face"));
                visit_object(o, k, Around { near, ..around }, false, f);
            }
            _ => {}
        }
    }
    // The walls' names order them, and the second gives the frame's z: the same wall as before.
    let Some([a, b]) = ordered else { return };
    let Some([mut now_a, mut now_b]) = walls(o) else { return };
    if (&now_a.face, &now_b.face) == (&a.face, &b.face) {
        return;
    }
    let a_was_last = std::ptr::eq(crate::joints::walls_in_order(&a, &b).1, &raw const a);
    (now_a.last, now_b.last) = (false, false);
    let a_is_last = std::ptr::eq(crate::joints::walls_in_order(&now_a, &now_b).1, &raw const now_a);
    let turned = a_was_last != a_is_last;
    for (key, last) in [("a", a_was_last), ("b", !a_was_last)] {
        if let Some(wall) = o.get_mut(key).and_then(Value::as_object_mut) {
            wall.remove("last");
            if turned && last {
                wall.insert("last".into(), true.into());
            }
        }
    }
}

/// Visit the references of `slot`, a feature's record: the picks of its lists are those of `kind`.
fn visit_feature(slot: &mut Value, face_points: &[Vec3], f: &mut dyn FnMut(Saved<'_>)) {
    let Value::Object(o) = slot else { return };
    // Other features' edge names are sheet metal's own.
    let blend = o.get("type").and_then(Value::as_str).is_some_and(|t| matches!(t, "fillet" | "chamfer"));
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
            f(Saved { name, body: body.as_deref(), at, part: None, own_rules: *key == "whole_faces" || (*key == "edge_names" && !blend) });
            if *key == "face_names" {
                faces.insert(was, name.clone());
            }
        }
    }
    visit_object(o, "", Around::default(), true, f);
    for (key, list) in lists {
        o.insert(key.into(), list);
    }
}

fn holds(v: &Value, pass: Pass) -> bool {
    // Most of a design holds no such name at all, which its text says without a copy to visit.
    fn any(v: &Value, pass: Pass) -> bool {
        match v {
            Value::String(s) => pass.takes(s).is_some(),
            Value::Array(a) => a.iter().any(|v| any(v, pass)),
            Value::Object(o) => o.values().any(|v| any(v, pass)),
            _ => false,
        }
    }
    if !any(v, pass) {
        return false;
    }
    let (mut copy, mut found) = (v.clone(), false);
    // As a feature first: its lists are visited either way.
    visit_feature(&mut copy, &[], &mut |s| found |= pass.takes(s.name).is_some());
    found
}

/// [`visit`] a drawing's references, where they stand.
fn visit_drawing(d: &mut Drawing, f: &mut dyn FnMut(Saved<'_>)) {
    d.each_reference(&mut |r| {
        for name in r.names {
            let at = r.near.filter(|_| r.path.is_empty());
            f(Saved { name, body: Some(r.body.as_str()), at, part: None, own_rules: false });
        }
    });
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
    /// The names its poles had as edges, and where they are.
    poles: HashMap<String, Vec<Vec3>>,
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
        for (name, at) in self.former.pole_names(b) {
            index.poles.entry(name).or_default().push(at);
        }
        let index = Arc::new(index);
        self.indexes.borrow_mut().insert(key, index.clone());
        index
    }
}

/// What a saved name comes to.
#[derive(Clone, Debug, PartialEq)]
enum Now {
    /// It still means the same, or is a name this pass says nothing of.
    Kept,
    Named(String),
    /// It may mean several things, a pole one of them, or nothing answers to it.
    PickAgain,
    /// What it is on could not be read.
    Wait,
}

/// The models a reference may have been saved in: the one it is read in as the design stands,
/// and the others the design has been in since (a feature suppressed after, the history rolled
/// back before), worked out only for a name the first does not have.
struct States<'a> {
    own: &'a ModelState,
    others: &'a dyn Fn() -> Vec<Arc<ModelState>>,
    before: &'a dyn Fn(u64) -> Option<Arc<ModelState>>,
    /// A feature before the reference fails, so `own` may lack what it was made on.
    failing: bool,
}

/// Whether a saved point lies on what a name may mean.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Witness {
    On,
    Off,
    /// The point is there but it could not be measured.
    Unknown,
}

fn witness(b: &ModelBody, e: Entity, p: Vec3) -> Witness {
    let on = match e {
        Entity::Edge(i) => match solidcraft_kernel::edge_closest_point(&b.body, i, p) {
            Ok(Some(q)) => q.dist(p) <= pick_reach(b),
            _ => return Witness::Unknown,
        },
        Entity::Face(i) => match b.body.point_lies_on_face(i, p, (b.body.size() * 1e-3).max(1e-3)) {
            Ok(lies) => lies.is_some(),
            Err(_) => return Witness::Unknown,
        },
    };
    if on { Witness::On } else { Witness::Off }
}

/// What `name` comes to when it may mean each of `candidates`, by its name today and where the
/// saved point is to it (`None`: no point was saved), and a pole of the point's distance rule at
/// `poles`; `failing` as [`States::failing`].
fn choose(name: &str, candidates: &[(String, Option<Witness>)], poles: &[Option<Witness>], failing: bool) -> Now {
    let named = |now: &str| if now == name { Now::Kept } else { Now::Named(now.to_string()) };
    let is = |w: Witness| candidates.iter().filter(move |(_, at)| *at == Some(w)).map(|(n, _)| n.as_str()).collect::<BTreeSet<_>>();
    let (all, on) = (candidates.iter().map(|(n, _)| n.as_str()).collect::<BTreeSet<_>>(), is(Witness::On));
    if let (1, Some(only), true) = (all.len(), all.first(), poles.is_empty()) {
        // One meaning needs no point, but one read off a body a failing feature may have left
        // otherwise does.
        return if failing && *only != name && on.is_empty() { Now::Wait } else { named(only) };
    }
    // A candidate that could not be measured may be the one the point is on.
    let unread = is(Witness::Unknown).difference(&on).next().is_some() || poles.contains(&Some(Witness::Unknown));
    match (on.len(), on.first()) {
        (0 | 1, _) if unread => Now::Wait,
        // A point at a pole is on the edge that ends there too, and tells neither.
        (1, Some(only)) if !poles.contains(&Some(Witness::On)) => named(only),
        (0, _) if failing => Now::Wait,
        _ => Now::PickAgain,
    }
}

/// One reference to follow: its `name`, saved with point `at` on a body that is its `owner`.
/// `frame` takes the point into a body's own coordinates.
struct Follow<'a> {
    owner: &'a dyn Fn(&ModelBody) -> bool,
    name: &'a str,
    at: Option<Vec3>,
    frame: &'a dyn Fn(&ModelBody, Vec3) -> Option<Vec3>,
    own_rules: bool,
}

/// What the name of `r` is today.
fn follow_name(numbers: &[&Numbers], states: &States<'_>, r: &Follow<'_>, depth: usize) -> Now {
    if !numbered(r.name) || depth > 32 {
        return Now::Kept;
    }
    let at = |b: &ModelBody| r.at.map(|p| (r.frame)(b, p));
    let mut found: Vec<(String, Option<Witness>)> = Vec::new();
    let mut poles: Vec<Option<Witness>> = Vec::new();
    for numbers in numbers {
        let mut read = |st: &ModelState| {
            let before = found.len();
            for b in st.bodies.iter().filter(|b| (r.owner)(b)) {
                let index = numbers.index(b);
                let at = at(b);
                poles.extend(
                    index
                        .poles
                        .get(r.name)
                        .into_iter()
                        .flatten()
                        .map(|q| at.map(|p| p.map_or(Witness::Unknown, |p| if q.dist(p) <= pick_reach(b) { Witness::On } else { Witness::Off }))),
                );
                found.extend(
                    index
                        .named
                        .get(r.name)
                        .into_iter()
                        .flatten()
                        .map(|(e, now)| (now.clone(), at.map(|p| p.map_or(Witness::Unknown, |p| witness(b, *e, p))))),
                );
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
    if !found.is_empty() || !poles.is_empty() {
        return choose(r.name, &found, &poles, states.failing);
    }
    match follow_parts(numbers, states, r.name, depth) {
        Now::Kept if depth == 0 && !r.own_rules => find_again(states, r),
        now => now,
    }
}

/// A name no numbering has, looked for as a lookup finds a name whose number is gone: by its
/// faces and its point ([`crate::name_lookup::locate_edge`]).
fn find_again(states: &States<'_>, r: &Follow<'_>) -> Now {
    use crate::history_names::{Match, matches_read};
    use crate::name_lookup::{BodyEdges, EdgeMatch, locate_edge};
    // Text of no known form names nothing this pass knows.
    let Ok(read) = EdgeName::parse(r.name) else { return Now::Kept };
    if read.faces.iter().any(|f| matches!(f.base, Base::Other(_))) || crate::sheet::split_sheet_face_name(r.name).is_some() {
        return Now::Kept;
    }
    let edge = read.tie.is_some() || read.faces.len() > 1;
    let face = FaceName::parse(r.name).ok();
    let (mut hits, mut answers, mut taken): (BTreeSet<String>, bool, bool) = (BTreeSet::new(), false, false);
    // How many things on its owner answer to it.
    let mut pieces = 0;
    // Only on its owner: another part's body answering to the name says nothing of this one.
    let owners: Vec<&ModelBody> = states.own.bodies.iter().filter(|b| (r.owner)(b)).collect();
    if owners.is_empty() {
        return Now::Wait;
    }
    for b in owners {
        if b.body.is_mesh() {
            // The names of a mesh body did not change.
            return Now::Kept;
        }
        let p = r.at.and_then(|p| (r.frame)(b, p));
        if edge {
            let edges = BodyEdges::new(b);
            let matched = edges.matching(r.name);
            answers |= matched.is_some();
            // Found by its text alone it is another edge: no numbering the design may hold gave
            // that one this name.
            taken |= edge_names(b).iter().any(|n| n == r.name);
            pieces += match &matched {
                Some(EdgeMatch::Pieces(several)) => several.len(),
                Some(EdgeMatch::Edge(_)) => 1,
                None => 0,
            };
            let hit = match (p, matched) {
                (Some(p), _) => locate_edge(b, r.name, p).ok().map(|hit| (hit.edge, hit.on_point)),
                (None, Some(EdgeMatch::Edge(i))) => Some((i, false)),
                (None, _) => None,
            };
            hits.extend(hit.and_then(|(i, on)| edges.name(i).filter(|now| on || *now != r.name)).map(str::to_string));
        } else {
            let faces = crate::naming::names(b);
            let like: Vec<(usize, Match)> =
                (0..faces.faces.len()).filter_map(|f| Some((f, matches_read(&faces, f, r.name, face.as_ref())?))).collect();
            answers |= !like.is_empty();
            taken |= faces.faces.iter().any(|n| n == r.name);
            pieces += like.len();
            match (p, like.as_slice()) {
                (Some(p), _) => {
                    let on = like.iter().filter(|(f, _)| witness(b, Entity::Face(*f), p) == Witness::On);
                    hits.extend(on.filter_map(|(f, _)| faces.faces.get(*f).cloned()));
                }
                (None, [(f, Match::Exact | Match::Piece)]) => hits.extend(faces.faces.get(*f).filter(|now| *now != r.name).cloned()),
                (None, _) => {}
            }
        }
    }
    let unproved = states.failing && r.at.is_none();
    match (hits.len(), hits.pop_first()) {
        (1, Some(now)) if now == r.name => Now::Kept,
        (1, Some(now)) if !unproved => Now::Named(now),
        // Its pieces, say, among which a lookup chooses by its point and rules of its feature's
        // own; with no point saved, nothing chooses.
        _ if answers && !taken && !unproved && (r.at.is_some() || pieces < 2) => Now::Kept,
        _ if states.failing => Now::Wait,
        _ => Now::PickAgain,
    }
}

/// A name no body has whole (a face split since, say): each edge a face in it was made on is
/// brought up to date in the model that face's feature was given.
fn follow_parts(numbers: &[&Numbers], states: &States<'_>, name: &str, depth: usize) -> Now {
    struct Parts<'a> {
        numbers: &'a [&'a Numbers],
        states: &'a States<'a>,
        depth: usize,
        changed: bool,
        lost: Option<Now>,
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
                    let states = States { own: &before, others: &Vec::new, before: self.states.before, failing: self.states.failing };
                    let r = Follow { owner: &|_| true, name: &text, at: None, frame: &|_, _| None, own_rules: true };
                    match follow_name(self.numbers, &states, &r, self.depth + 1) {
                        Now::Kept => {}
                        Now::Named(now) => match EdgeName::parse(&now) {
                            Ok(now) => {
                                **edge = now;
                                self.changed = true;
                            }
                            Err(_) => self.lost = Some(Now::PickAgain),
                        },
                        lost => self.lost = Some(lost),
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
    let mut parts = Parts { numbers, states, depth, changed: false, lost: None };
    edge.faces.iter_mut().for_each(|f| parts.face(f, 0));
    if let Some(lost) = parts.lost {
        return lost;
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

    /// Whether a feature before `index` fails, as evaluated so far.
    fn failing(&self, index: usize) -> bool {
        self.model.results.iter().take(index).any(|r| r.error.is_some())
    }

    fn known(&self, id: u64) -> Option<Arc<ModelState>> {
        self.model.result(id).map(|_| self.model.state_before(id))
    }
}

/// Bring every numbered reference in the design `v`, and in its drawings, to today's names, `v`
/// having been saved by a build that numbered as one of `numberings` says (one of [`NUMBERINGS`]).
pub(crate) fn follow(v: &mut Value, numberings: &[Numbering]) -> crate::Result<()> {
    let set = NUMBERINGS.iter().position(|set| *set == numberings);
    let set = set.ok_or_else(|| crate::DocError::Invalid("a format step gives numberings that are not listed".into()))?;
    READING.with(|r| r.borrow_mut().followed = true);
    bring_up_to_date(v, Pass::All(set));
    Ok(())
}

/// Look again for the names in the design `v`, and in its drawings, that were left waiting when
/// it opened before ([`Marked::Waiting`]).
pub(crate) fn look_again(v: &mut Value) {
    if !followed() {
        bring_up_to_date(v, Pass::Waiting);
    }
}

fn bring_up_to_date(v: &mut Value, pass: Pass) {
    let mut drawings = READING.with(|r| std::mem::take(&mut r.borrow_mut().drawings));
    let mut warnings = Vec::new();
    let evaluated = rewrite(v, &mut drawings, pass, &mut warnings);
    READING.with(|r| {
        let mut r = r.borrow_mut();
        r.drawings = drawings;
        r.warnings.append(&mut warnings);
    });
    if let Some(model) = evaluated {
        crate::UpgradeEvaluation::hand_on(model);
    }
}

/// The names of `v` and `drawings` that `pass` takes, brought to today's. Gives the evaluation it
/// made, if any.
fn rewrite(v: &mut Value, drawings: &mut [Drawing], pass: Pass, warnings: &mut Vec<String>) -> Option<Model> {
    let holding: Vec<usize> = match v.get("features").and_then(Value::as_array) {
        Some(a) => a.iter().enumerate().filter(|(_, f)| holds(f, pass)).map(|(i, _)| i).collect(),
        None => Vec::new(),
    };
    // Everything beside the timeline is on the finished model.
    let sections: Vec<String> = v
        .as_object()
        .map(|o| o.iter().filter(|(k, v)| !matches!(k.as_str(), "features" | "params") && holds(v, pass)).map(|(k, _)| k.clone()).collect())
        .unwrap_or_default();
    // The drawings that hold such a name, by their place among the design's.
    let mut drawn: Vec<usize> = Vec::new();
    for (i, d) in drawings.iter_mut().enumerate() {
        let mut found = false;
        visit_drawing(d, &mut |s| found |= pass.takes(s.name).is_some());
        if found {
            drawn.push(i);
        }
        if let (Pass::All(_), Some(newer)) = (pass, &d.newer_file)
            && newer.unread_holds(numbered)
        {
            warnings.push(format!(
                "{}: what a newer SolidCraft saved in it may name edges or faces by the numbers another build gave them, and is kept as it was",
                d.name
            ));
        }
    }
    if holding.is_empty() && sections.is_empty() && drawn.is_empty() {
        return None;
    }
    // Deserialize directly: calling the public reader here would reenter upgrades.
    let Ok(doc) = serde_json::from_value::<Document>(v.clone()) else {
        wait_all(v, drawings, pass, warnings);
        return None;
    };
    let first_suppressed = doc.features.iter().position(|f| f.suppressed);
    let rolled_back = doc.marker;
    let end = doc.features.len();
    let numbers: HashMap<Numbering, Numbers> = NUMBERINGS
        .iter()
        .enumerate()
        .filter(|(set, _)| !matches!(pass, Pass::All(only) if only != *set))
        .flat_map(|(_, set)| set.iter())
        .map(|&n| (n, Numbers { former: Former::of(n), indexes: RefCell::default() }))
        .collect();
    let lifted: RefCell<Option<Timeline>> = RefCell::default();
    let mut own = Timeline::new(doc);
    let mut learnt = 0;
    let mut stops = holding;
    if !sections.is_empty() || !drawn.is_empty() {
        stops.push(end);
    }
    for index in stops {
        let state = own.before(index);
        // Named in history order, so a body's operands are named before it, never deep in a
        // recursion back through the history.
        for r in own.model.results.iter().take(index).skip(learnt) {
            for b in &r.state.bodies {
                numbers.values().for_each(|n| n.former.learn(b));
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
                all.model.results.iter().flat_map(|r| &r.state.bodies).for_each(|b| numbers.values().for_each(|n| n.former.learn(b)));
            }
            if index == end
                && let Some(last) = rolled_back.and_then(|m| m.checked_sub(1)).and_then(|m| own.model.results.get(m))
            {
                out.push(last.state.clone());
            }
            out
        };
        let known = |id: u64| own.known(id);
        let states = States { own: &state, others: &others, before: &known, failing: own.failing(index) };
        let mut changed = false;
        let doc = &own.doc;
        let mut one = |what: &str, s: Saved<'_>| {
            let Some((set, bare)) = pass.takes(s.name) else { return };
            let bare = bare.to_string();
            // The component its part is of; a part that is gone owns no body.
            let component = s.part.map(|part| if part == 0 { Some(0) } else { doc.occurrences.iter().find(|o| o.id == part).map(|o| o.component) });
            let owner = |b: &ModelBody| s.body.is_none_or(|o| b.name == o) && component.is_none_or(|c| c == Some(doc.model_body_component(b)));
            // A pick outside the timeline, or on a joint origin, is in the component's coordinates.
            let placed = index == end || s.part.is_some();
            let frame = |b: &ModelBody, p: Vec3| match doc.model_body_offset(b).filter(|_| placed) {
                Some(m) => crate::mat_inverse(m).map(|m| crate::apply_point(&m, p)),
                None => Some(p),
            };
            let held: Vec<&Numbers> = NUMBERINGS.get(set).into_iter().flat_map(|set| set.iter()).filter_map(|n| numbers.get(n)).collect();
            let now = follow_name(&held, &states, &Follow { owner: &owner, name: &bare, at: s.at, frame: &frame, own_rules: s.own_rules }, 0);
            let now = match now {
                Now::Kept => bare,
                Now::Named(now) => now,
                Now::PickAgain => {
                    warnings.push(format!(
                        "{what}: the saved name `{bare}` no longer says which edge or face it is, as builds numbered them differently: pick it again"
                    ));
                    Marked::Renumbered.mark(&bare)
                }
                Now::Wait => {
                    warnings.push(format!(
                        "{what}: the saved name `{bare}` was numbered by another build, and the part of the design it is on could not be read: \
                         it finds nothing now, and is looked for again when the saved design next opens. Repair what fails before it, or pick it again"
                    ));
                    Marked::Waiting(set).mark(&bare)
                }
            };
            changed |= *s.name != now;
            *s.name = now;
        };
        if index < end {
            let Some(slot) = v.get_mut("features").and_then(Value::as_array_mut).and_then(|a| a.get_mut(index)) else { continue };
            let (what, points) = own.doc.features.get(index).map(|f| (f.name.clone(), f.kind.face_points())).unwrap_or_default();
            visit_feature(slot, &points, &mut |s| one(&what, s));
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
        for key in &sections {
            if let Some(section) = v.get_mut(key.as_str()) {
                visit_section(section, key, &mut one);
            }
        }
        for (i, d) in drawings.iter_mut().enumerate() {
            if drawn.contains(&i) {
                let what = d.name.clone();
                visit_drawing(d, &mut |s| one(&what, s));
            }
        }
    }
    Some(own.model)
}

/// Visit the references of a part of the design beside its timeline, held under `key`, each once,
/// with what to call the record that holds it: a joint or a named origin by its name.
fn visit_section(section: &mut Value, key: &str, f: &mut dyn FnMut(&str, Saved<'_>)) {
    let Value::Object(o) = section else { return visit(section, Around::default(), &mut |s| f(key, s)) };
    if key != "assembly" {
        return visit_object(o, "", Around::default(), false, &mut |s| f(key, s));
    }
    for part in o.values_mut() {
        let records = match part {
            Value::Array(records) => records.as_mut_slice(),
            other => std::slice::from_mut(other),
        };
        for record in records {
            let what = record.get("name").and_then(Value::as_str).unwrap_or(key).to_string();
            visit(record, Around::default(), &mut |s| f(&what, s));
        }
    }
}

/// The names `pass` takes, left waiting: the design's record does not read as it stands, so
/// nothing says what they are on, and unread numbers must not be taken for today's.
fn wait_all(v: &mut Value, drawings: &mut [Drawing], pass: Pass, warnings: &mut Vec<String>) {
    let mut waiting = 0;
    let mut one = |s: Saved<'_>| {
        if let Some((set, bare)) = pass.takes(s.name) {
            *s.name = Marked::Waiting(set).mark(bare);
            waiting += 1;
        }
    };
    v.get_mut("features").and_then(Value::as_array_mut).into_iter().flatten().for_each(|f| visit_feature(f, &[], &mut one));
    for (key, section) in v.as_object_mut().into_iter().flatten() {
        if !matches!(key.as_str(), "features" | "params") {
            visit_section(section, key, &mut |_, s| one(s));
        }
    }
    drawings.iter_mut().for_each(|d| visit_drawing(d, &mut one));
    if waiting > 0 {
        warnings.push(format!(
            "{waiting} saved edge or face names were numbered by another build, and the design could not be read to look them up: \
             they find nothing now, and are looked for again when the saved design next opens"
        ));
    }
}

#[cfg(test)]
#[path = "former_names_tests.rs"]
mod tests;
