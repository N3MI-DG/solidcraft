//! scx's neutral model (`scx_cadir_model::Model`, a base crate's types) read into bodies and
//! written from them (`scx_cadir::read`, `scx_cadir::write`). A caller restates its own neutral
//! model (cadmpeg's CADIR) as this one field by field; the reading, checking and building are
//! scx's. Each region read comes back as scx's text record ([`crate::scx_record_text`]'s form),
//! with the model face each of its faces came from.

pub mod json;

use scx_brep::Document;
use scx_brep::op::PlainCx;
use scx_cadir_model as x;

/// One region of a body read.
#[derive(Clone, Debug, PartialEq)]
pub struct RegionRead {
    /// The region as scx's text record, in the body's own coordinates.
    pub record: String,
    /// Each of its faces' index in the model's faces, in the body's face order.
    pub face_origin: Vec<u64>,
    /// Built as a sheet (no closed shell) or with an edge open on one side, so no solid.
    pub sheet: bool,
    /// The faces refused, each `face <id>: <cause>`, in the shells' order: the region came in
    /// without them.
    pub refused: Vec<String>,
}

/// One body read: its placement (the rows of `[R | t]`, checked rigid, mm), and each region, or
/// why it was refused, in the body's order.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyRead {
    /// The body's id in the model.
    pub id: String,
    /// Its regions, or why the body is refused as a whole, in scx's words.
    pub outcome: Result<(Option<[[f64; 4]; 3]>, Vec<Result<RegionRead, String>>), String>,
}

/// Every body of `model` read (gaps closed where scx can certify them), each region finished as
/// scx's STEP reader finishes a solid; `Err` in scx's words where the model is refused whole.
///
/// # Errors
/// scx's refusal of the whole model.
pub fn read(model: &x::Model) -> Result<Vec<BodyRead>, String> {
    let doc = Document::default();
    let mut plain = PlainCx::new();
    let mut cx = plain.cx(&doc);
    let read = scx_cadir::read(model, scx_cadir::Gaps::Closing, &mut cx).map_err(|e| e.to_string())?;
    Ok(read
        .bodies
        .into_iter()
        .map(|body| BodyRead {
            id: body.id,
            outcome: body.outcome.map_err(|cause| cause.to_string()).map(|read| {
                let regions = read
                    .regions
                    .into_iter()
                    .map(|region| {
                        let loaded = region.outcome.map_err(|cause| cause.to_string())?;
                        let (record, face_origin) = kept(&loaded)?;
                        Ok(RegionRead {
                            record,
                            face_origin,
                            // A solid that lost faces can still hold a closed region beside its
                            // open ones: no solid either.
                            sheet: matches!(loaded.kind, scx_step::SolidOrSheet::Sheet) || !crate::step_in::part::closed(&loaded.body),
                            refused: region.refused.iter().map(|r| format!("face {}: {}", r.face, r.cause)).collect(),
                        })
                    })
                    .collect();
                (read.placement, regions)
            }),
        })
        .collect())
}

/// A region built, as its text record and the model face of each of its faces in face id order.
fn kept(loaded: &scx_cadir::Loaded) -> Result<(String, Vec<u64>), String> {
    let text = scx_record::write_text(&loaded.body).map_err(|e| format!("keeping it as a record: {e}"))?;
    let mut faces = loaded.faces.clone();
    faces.sort_by_key(|(_, f)| *f);
    let face_origin: Vec<u64> = faces
        .iter()
        .map(|(key, _)| match x::key::entity(*key) {
            Some((x::Kind::Face, i)) => Some(i as u64),
            _ => None,
        })
        .collect::<Option<_>>()
        .ok_or_else(|| "a face of the body read names no face of the file".to_string())?;
    if face_origin.len() != loaded.body.faces().len() {
        return Err(format!("{} faces named for a body of {}", face_origin.len(), loaded.body.faces().len()));
    }
    Ok((text, face_origin))
}

/// A body written as scx's neutral model.
#[derive(Clone, Debug)]
pub struct Written {
    /// The model, in millimetres.
    pub model: x::Model,
    /// Each face written: its index in the body's face order and its id in the model.
    pub faces: Vec<(usize, String)>,
}

/// `body` written as scx's neutral model (`scx_cadir::write`).
///
/// # Errors
/// A body with no B-rep (a mesh body), or scx's writer's refusal, in its words.
pub fn write(body: &crate::Body) -> Result<Written, String> {
    let held = body.scx_held().map_err(|e| e.to_string())?;
    let doc = Document::default();
    let mut plain = PlainCx::new();
    let mut cx = plain.cx(&doc);
    let written = scx_cadir::write(held.brep(), &mut cx).map_err(|e| refused(&e))?;
    let faces = written.faces.iter().filter_map(|(f, id)| Some((held.ids().face_index(*f)?, id.clone()))).collect();
    // A sampled or deferred body is written as built; its model's description says so.
    let (model, provenance) = written.into_parts();
    crate::validation::note_export_provenance(provenance.lines());
    Ok(Written { model, faces })
}

/// scx's refusal to write a body in the neutral model, in the user's words where the body itself is
/// the cause: a closed surface holds no material, and the model has no form for its faces (PF7473).
fn refused(e: &scx_cadir::WriteError) -> String {
    match e {
        scx_cadir::WriteError::FaceLeftOut { .. } => {
            "the body has a closed surface with no material inside, which this format can't hold: make it a solid with Stitch, or export STEP or IGES"
                .into()
        }
        e => format!("scx's CADIR writer: {e}"),
    }
}

/// `body` written as scx's neutral model in its JSON form ([`json::to_json`]), the model's faces
/// listed in the body's face order (each face still named by its id, so nothing else moves).
///
/// # Errors
/// As [`write`], or a face the writer did not name, or a number that is not finite.
pub fn write_json(body: &crate::Body) -> Result<serde_json::Value, String> {
    let Written { mut model, faces } = write(body)?;
    let place: std::collections::HashMap<&str, usize> = faces.iter().map(|(i, id)| (id.as_str(), *i)).collect();
    if model.faces.iter().any(|f| !place.contains_key(f.id.as_str())) {
        return Err("a face of the model names no face of the body".into());
    }
    model.faces.sort_by_key(|f| place.get(f.id.as_str()).copied().unwrap_or(usize::MAX));
    json::to_json(&model)
}
