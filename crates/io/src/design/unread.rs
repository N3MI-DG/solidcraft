//! The saved shapes a design carries that this version could not read
//! ([`solidcraft_doc::unread_body`]), as two optional parts beside the model cache:
//! `cache/unread.json` says whose they are, `cache/unread.bin` holds their bytes one after another.
//! Every release opens a file with them and takes no notice of parts it does not know there.

use super::*;
use solidcraft_doc::unread_body::UnreadBody;

const MANIFEST: &str = "cache/unread.json";
const PAYLOAD: &str = "cache/unread.bin";
const FORMAT: &str = "solidcraft-unread-bodies/1";
const MAX_MANIFEST: usize = 4 << 20;
const MAX_BODIES: usize = 10_000;

/// Write those `doc` carries. Never a failed save: ones the file has no room for are left out.
pub(super) fn write(writer: &mut PackageWriter, doc: &Document, budget: usize) -> Result<()> {
    if doc.unread_bodies.is_empty() {
        return Ok(());
    }
    let mut data = Vec::new();
    let mut bodies = Vec::new();
    for body in &doc.unread_bodies {
        bodies.push(json!({"name": body.name, "features": body.features, "app": body.app, "kernel": body.kernel, "length": body.bytes.len()}));
        data.extend_from_slice(&body.bytes);
    }
    let manifest = serde_json::to_vec(&json!({"format": FORMAT, "bodies": bodies, "payload": digest(&data)})).map_err(invalid)?;
    if bodies.len() > MAX_BODIES || manifest.len() > MAX_MANIFEST || !writer.room(2, manifest.len().saturating_add(data.len()), budget) {
        log::warn!("the design file has no room for the saved shapes of {} bodies this version could not read: they are left out", bodies.len());
        return Ok(());
    }
    writer.part(MANIFEST, &manifest, true)?;
    writer.part(PAYLOAD, &data, true)?;
    Ok(())
}

/// Read those the container holds into `doc`. Parts that do not read are left out: the design
/// opens all the same.
pub(super) fn hydrate<R: Read + Seek>(doc: &mut Document, reader: &mut PackageReader<R>) {
    if !reader.has_part(MANIFEST) {
        return;
    }
    match read(reader) {
        Some(bodies) => solidcraft_doc::unread_body::add(&mut doc.unread_bodies, &bodies),
        None => log::warn!("the saved shapes an earlier version could not read, kept in this file, are damaged: they are left out"),
    }
}

fn read<R: Read + Seek>(reader: &mut PackageReader<R>) -> Option<Vec<UnreadBody>> {
    let manifest: Value = serde_json::from_slice(&reader.limited_part(MANIFEST, MAX_MANIFEST).ok()?).ok()?;
    if manifest.get("format").and_then(Value::as_str) != Some(FORMAT) {
        return None;
    }
    let list = manifest.get("bodies")?.as_array().filter(|l| l.len() <= MAX_BODIES)?;
    let data = reader.limited_part(PAYLOAD, max_design()).ok()?;
    if manifest.get("payload").and_then(Value::as_str) != Some(digest(&data).as_str()) {
        return None;
    }
    let mut at = 0usize;
    let mut out = Vec::with_capacity(list.len());
    for body in list {
        let text = |key: &str| body.get(key).and_then(Value::as_str).map(str::to_string);
        let end = at.checked_add(usize::try_from(body.get("length")?.as_u64()?).ok()?)?;
        out.push(UnreadBody {
            name: text("name")?,
            features: body.get("features")?.as_array()?.iter().map(Value::as_u64).collect::<Option<_>>()?,
            app: text("app")?,
            kernel: text("kernel")?,
            bytes: data.get(at..end)?.into(),
        });
        at = end;
    }
    (at == data.len()).then_some(out)
}
