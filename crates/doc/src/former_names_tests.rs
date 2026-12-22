use super::*;
use serde_json::json;

fn kind(v: Value) -> crate::FeatureKind {
    serde_json::from_value(v).unwrap()
}

fn ball() -> Value {
    json!({"type": "sphere", "center": [0.0, 0.0, 0.0], "radius": "50", "operation": "new_body"})
}

/// A cut that leaves the ball's seam in two pieces, south and north.
fn side_cut() -> Value {
    json!({"type": "box", "corner": [20.0, -100.0, -100.0], "length": "50", "width": "200", "height": "200", "operation": "cut"})
}

const NORTH: [f64; 3] = [10.0, 0.0, 48.989_794_855_663_56];
const SOUTH: [f64; 3] = [10.0, 0.0, -48.989_794_855_663_56];
const NOWHERE: [f64; 3] = [-50.0, 0.0, 0.0];

fn design(features: Vec<Value>) -> Document {
    let mut doc = Document::new("poles");
    for f in features {
        doc.add_feature(kind(f), None).unwrap();
    }
    doc
}

/// A round of the edge `name` picked at `at`, the last feature of `doc`.
fn round(doc: &mut Document, name: &str, at: [f64; 3]) {
    doc.add_feature(kind(json!({"type": "fillet", "edges": [at], "radius": "1"})), None).unwrap();
    doc.features.last_mut().unwrap().edge_names = vec![name.into()];
}

#[derive(Clone, Copy, PartialEq)]
enum By {
    /// A build on scx while poles were edges.
    Poles,
    /// A build on scx before exact numbers.
    EarlyScx,
    Solidcore,
    ThisBuild,
}

/// `doc` as `by` saved it.
fn saved(doc: &Document, by: By) -> Value {
    let mut file: Value = serde_json::from_str(&doc.to_json()).unwrap();
    let lacks: &[&str] = match by {
        By::Poles | By::Solidcore => &["pole-edge-numbers"],
        By::EarlyScx => &["pole-edge-numbers", "exact-piece-numbers"],
        By::ThisBuild => &[],
    };
    let pending: Vec<String> = crate::format::pending_names().into_iter().filter(|n| !lacks.contains(&n.as_str())).collect();
    file["format_pending"] = json!(pending);
    file.as_object_mut().unwrap().remove("kernel");
    if by != By::Solidcore {
        file["kernel"] = json!({"route": {"*": "scx"}});
    }
    file
}

fn open(file: &Value) -> Document {
    Document::from_json(&file.to_string()).unwrap()
}

fn last_name(doc: &Document) -> String {
    doc.features.last().unwrap().edge_names[0].clone()
}

/// The height of the middle of the edge `name` finds on `body` for a pick at `at`.
fn height(doc: &Document, name: &str, at: Vec3) -> f64 {
    let mut model = Model::new();
    model.evaluate(doc);
    let body = model.state().bodies[0].clone();
    let hit = crate::name_lookup::locate_edge(&body, name, at).unwrap();
    solidcraft_kernel::edge_middle(&body.body, hit.edge).unwrap().unwrap().z
}

/// Builds on scx that counted a pole as an edge (decision 57) numbered a ball's seam after its
/// south pole, so `F1:side~2` on a side-cut ball was the southern piece there and the northern
/// one on solidcore, as it is today. A design opened there keeps names of both. The pick saved
/// with a reference tells them apart; without one that does, the reference must be picked again.
#[test]
fn edge_names_saved_while_poles_were_edges_follow_their_edges() {
    let whole = || vec![ball()];
    let cut = || vec![ball(), side_cut()];
    let cases: Vec<(&str, Vec<Value>, &str, [f64; 3], &str)> = vec![
        ("the seam", whole(), "F1:side~2", NORTH, "F1:side"),
        ("a pole", whole(), "F1:side~1", NORTH, "?F1:side~1"),
        ("only then", cut(), "F1:side~3", NOWHERE, "F1:side~2"),
        ("only today", cut(), "F1:side~1", SOUTH, "F1:side~1"),
        ("picked south", cut(), "F1:side~2", SOUTH, "F1:side~1"),
        ("picked north on solidcore", cut(), "F1:side~2", NORTH, "F1:side~2"),
        ("no telling", cut(), "F1:side~2", NOWHERE, "?F1:side~2"),
        ("a pole's number no edge has", cut(), "F1:side~4", NORTH, "?F1:side~4"),
        ("no pole's group", cut(), "F1:side|F2:-x~2", NOWHERE, "F1:side|F2:-x~2"),
    ];
    for (what, features, name, at, want) in cases {
        let mut doc = design(features);
        round(&mut doc, name, at);
        let opened = open(&saved(&doc, By::Poles));
        assert_eq!(last_name(&opened), want, "{what}");
        let label = &opened.features.last().unwrap().name;
        assert_eq!(opened.load_warnings.iter().any(|w| w.starts_with(label.as_str()) && w.contains(name)), want.starts_with('?'), "{what}");
        for by in [By::Solidcore, By::ThisBuild] {
            assert_eq!(last_name(&open(&saved(&doc, by))), name, "{what}: left alone");
        }
        // Saved again by this build, it opens as it is.
        let again = open(&serde_json::from_str(&opened.to_json()).unwrap());
        assert_eq!(last_name(&again), want, "{what}: again");
    }
}

/// A design saved on scx before edges were numbered by exact points lacks both changes: its
/// names are read once, by the numbers with poles and without, and not a second time.
#[test]
fn an_early_scx_design_is_read_once_for_both_numberings() {
    for (at, want) in [(SOUTH, "F1:side~1"), (NORTH, "F1:side~2"), (NOWHERE, "?F1:side~2")] {
        let mut doc = design(vec![ball(), side_cut()]);
        round(&mut doc, "F1:side~2", at);
        assert_eq!(last_name(&open(&saved(&doc, By::EarlyScx))), want, "{at:?}");
    }
}

/// A reference stands in the model just before its feature, whatever the history marker, and one
/// saved before an earlier feature was suppressed in the model with that feature.
#[test]
fn names_follow_past_the_marker_and_suppressed_features() {
    let mut doc = design(vec![ball(), side_cut()]);
    round(&mut doc, "F1:side~3", NORTH);
    for marker in [1, 2] {
        doc.marker = Some(marker);
        let opened = open(&saved(&doc, By::Poles));
        assert_eq!((last_name(&opened).as_str(), opened.marker), ("F1:side~2", Some(marker)));
    }
    doc.marker = None;
    doc.features[1].suppressed = true;
    let opened = open(&saved(&doc, By::Poles));
    assert_eq!(last_name(&opened), "F1:side~2");
    assert!(opened.features[1].suppressed);
    // The round itself suppressed.
    doc.features[1].suppressed = false;
    doc.features[2].suppressed = true;
    assert_eq!(last_name(&open(&saved(&doc, By::Poles))), "F1:side~2");
}

/// Joints and drawing dimensions move in the same step as the features, each to the piece it was
/// on, and stay there saved and opened again; a feature, a joint or a design labelled like an
/// edge keeps its label.
#[test]
fn joints_and_dimensions_follow_their_edges_and_labels_stay() {
    use crate::drawing::view::{View, ViewKind, ViewPlace};
    use crate::drawing::{
        self, Drawing,
        dimension::{Dimension, DimensionKind, TextPlace},
    };
    use crate::drawing_view::{ViewDirection, ViewOverrides};
    use solidcraft_geom::drawing_sheet::{Orientation, PaperSize, Sheet};
    let mut doc = design(vec![ball(), side_cut()]);
    doc.features[1].name = "F1:side~2".into();
    let body = {
        let mut model = Model::new();
        model.evaluate(&doc);
        model.state().bodies[0].clone()
    };
    let mut ids = crate::ids::IdSource::seeded(4896);
    let a3 = Sheet::standard(PaperSize::A3, Orientation::Landscape);
    let mut d = Drawing::new("F1:side~2", "en", "Sheet 1", a3, None, &BTreeSet::new(), &mut ids).unwrap();
    let source = d.allocate_id(&mut ids).unwrap();
    d.sources.push(drawing::Source { id: source, path: None });
    let (view, sheet) = (d.allocate_id(&mut ids).unwrap(), d.sheets[0].id);
    d.add_views([Arc::new(View {
        id: view,
        sheet,
        kind: ViewKind::Base { source, view: ViewDirection::Named(solidcraft_geom::drawing_view::NamedView::Front) },
        place: ViewPlace::At([150.0, 150.0]),
        settings: ViewOverrides { scale: Some("1:2".parse().unwrap()), ..ViewOverrides::default() },
        reference_shown_percent: 0.0,
        centre_marks: None,
        breaks: None,
        label: None,
        rotation: 0.0,
        name: String::new(),
    })]);
    for name in ["F1:side~3", "F1:side~2"] {
        let edge = crate::model_ref::ModelEdge { body: body.name.clone(), origin_feature: body.feature, name: name.into(), path: Vec::new() };
        let id = d.allocate_id(&mut ids).unwrap();
        d.add_dimensions([Arc::new(Dimension {
            id,
            view,
            kind: DimensionKind::Radial { edge, diameter: false },
            offset_mm: -10.0,
            text: TextPlace::Centred,
            decimals: 2,
            override_text: None,
            tolerance: None,
            role: Default::default(),
            last_good: None,
            from_model: None,
            text_height: None,
            length_format: None,
            first_end: None,
            second_end: None,
            extension_from_point: false,
        })]);
    }
    doc.drawings.push(Arc::new(d));
    let mut design = saved(&doc, By::Poles);
    let origin = |name: &str, pick: [f64; 3]| json!({"occurrence": 0, "snap": {"type": "edge", "pick": pick, "edge": name}});
    design["assembly"] =
        json!({"joints": [{"id": 900, "name": "F1:side~2", "kind": "rigid", "a": origin("F1:side~2", SOUTH), "b": origin("F1:side~3", NORTH)}]});
    let opened = open(&design);
    let again = open(&serde_json::from_str(&opened.to_json()).unwrap());
    for doc in [&opened, &again] {
        let v: Value = serde_json::from_str(&doc.to_json()).unwrap();
        let joint = &v["assembly"]["joints"][0];
        assert_eq!(
            (&joint["name"], &v["features"][1]["name"], &v["drawings"][0]["name"]),
            (&json!("F1:side~2"), &json!("F1:side~2"), &json!("F1:side~2"))
        );
        for (side, pick, north) in [("a", SOUTH, false), ("b", NORTH, true)] {
            let name = joint[side]["snap"]["edge"].as_str().unwrap();
            assert_eq!(height(doc, name, Vec3::new(pick[0], pick[1], pick[2])) > 0.0, north, "{side}: {name}");
        }
        // Nothing but its name says which piece a dimension measures: the one name both builds
        // gave is marked, the other is the northern piece.
        let names: Vec<&str> = doc.drawings[0]
            .dimensions
            .iter()
            .map(|d| match &d.kind {
                DimensionKind::Radial { edge, .. } => edge.name.as_str(),
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(names, ["F1:side~2", "?F1:side~2"]);
        assert!(height(doc, names[0], Vec3::new(NOWHERE[0], NOWHERE[1], NOWHERE[2])) > 0.0);
    }
    assert_eq!(opened.load_warnings.iter().filter(|w| w.contains("pick it again")).count(), 1, "{:?}", opened.load_warnings);
}

/// The side-cut ball with `n` pockets in its flat face, each with a rounded corner whose edge name
/// holds a number: two features a pocket, every second one asking for the model before it.
fn long_history(n: usize) -> Document {
    let mut doc = design(vec![ball(), side_cut()]);
    for k in 0..n {
        let (y, z) = (-28.0 + 5.0 * (k % 12) as f64, -28.0 + 5.0 * (k / 12) as f64);
        doc.add_feature(kind(json!({"type": "box", "corner": [17.0, y, z], "length": "10", "width": "3", "height": "3", "operation": "cut"})), None)
            .unwrap();
        let id = doc.features.last().unwrap().id;
        round(&mut doc, &format!("F{id}:+y|F{id}:+z~2"), [18.5, y + 3.0, z + 3.0]);
        if let crate::FeatureKind::Fillet { radius, .. } = &mut doc.features.last_mut().unwrap().kind {
            *radius = "0.5".into();
        }
    }
    doc
}

/// Opening a long history that holds a number in every second feature builds each feature once,
/// the design's own evaluation included.
#[test]
fn a_long_history_is_built_once_as_it_opens() {
    let doc = long_history(12);
    let built = crate::features_built_here();
    let opened = open(&saved(&doc, By::Poles));
    let mut model = Model::new();
    model.evaluate(&opened);
    assert!(model.results.iter().all(|r| r.error.is_none()));
    assert_eq!(crate::features_built_here() - built, doc.features.len());
}
