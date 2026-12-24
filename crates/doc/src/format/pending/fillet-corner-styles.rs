//! A fillet's `corner` names a corner style: `auto` (as each kind of corner builds it: a ball's
//! sphere where three equal rounds meet, a mitre where two rounds turn about a sharp edge),
//! `setback` (the rounds stopped short and one smooth patch between them), `rolling_ball` (the
//! rolling ball's surface, refused with its reason named where no single ball rounds the corner)
//! or `g2`; and `corner_styles` gives single corners a style of their own. A fillet saved before
//! has no `corner` or `corner: "rolling"`, its corners built as `auto` builds them: this step drops
//! `rolling`, so it opens as `auto` and rebuilds as it did. Auto is not saved, and stays the
//! default for new fillets. The last release opens a design with this change with a warning
//! about the newer format, and keeps the fillets it cannot read.
use serde_json::Value;

pub const EACH_FEATURE: &[&str] = &["rolling"];

pub fn step(v: &mut Value) -> crate::Result<()> {
    for feature in v.get_mut("features").and_then(Value::as_array_mut).into_iter().flatten() {
        if feature.get("type").and_then(Value::as_str) != Some("fillet") {
            continue;
        }
        if feature.get("corner").and_then(Value::as_str) == Some("rolling")
            && let Some(fields) = feature.as_object_mut()
        {
            fields.remove("corner");
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    #[test]
    fn older_rolling_and_absent_corners_open_as_auto() {
        let mut v = json!({"features": [
            {"type": "fillet", "edges": [[1, 0, 0]], "radius": "2", "corner": "rolling"},
            {"type": "fillet", "edges": [[1, 0, 0]], "radius": "2"},
            {"type": "fillet", "edges": [[1, 0, 0]], "radius": "2", "corner": "g2"},
            {"type": "chamfer", "edges": [[1, 0, 0]], "distance": "1", "corner": "rolling"}
        ]});
        super::step(&mut v).unwrap();
        let corners: Vec<_> = v["features"].as_array().unwrap().iter().map(|f| f.get("corner").cloned()).collect();
        assert_eq!(corners, [None, None, Some(json!("g2")), Some(json!("rolling"))]);
        let once = v.clone();
        super::step(&mut v).unwrap();
        assert_eq!(v, once);
        let mut empty = json!({"name": "Untitled"});
        super::step(&mut empty).unwrap();
        assert_eq!(empty, json!({"name": "Untitled"}));
    }
}
