//! A Chamfer saves `one_plane`: what its chamfers on both edges of a flat leave of it where
//! together they are wider than it (scx PF8849, behaviour decision 168). `false`, what a new chamfer
//! gets, keeps each as asked, the two meeting in a ridge; `true` puts one plane in the flat's place
//! where the walls beside it lean together. Every save writes it. An older design has none, and
//! each kernel built such a pair its own way, so a chamfer without it keeps the shape it had: a
//! design last saved by a build on scx (its kernel stamp names scx) gets `true` here as it opens,
//! and one last saved on solidcore reads as `false`. The last release warns about the newer format
//! number, opens what it can read and keeps the rest: it ignores `one_plane` and builds the ridge.
use crate::design_text::DesignText;
use serde_json::Value;

/// Every chamfer says it is one.
pub const TEXT_WORDS: &[&str] = &["chamfer"];

pub fn text_step(text: &str, _applied: Option<&[String]>) -> crate::Result<Option<String>> {
    if !crate::former_names::saved_on_scx(text) {
        return Ok(None);
    }
    let Some(mut design) = DesignText::read(text) else { return Ok(None) };
    let chamfers: Vec<usize> =
        design.features.iter().enumerate().filter(|(_, part)| part.contains("chamfer") || part.contains("\\u")).map(|(i, _)| i).collect();
    for index in chamfers {
        design.edit(index, |feature| {
            if let Value::Object(feature) = feature
                && feature.get("type").and_then(Value::as_str) == Some("chamfer")
            {
                feature.entry("one_plane").or_insert(Value::Bool(true));
            }
        })?;
    }
    if design.changed { design.text("").map(Some) } else { Ok(None) }
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};

    /// The `one_plane` of each chamfer of a design saved without it, on scx or on solidcore, and of
    /// one that says it itself: solidcore's chamfers keep the ridge it built, scx's the one plane, and
    /// what a chamfer says stands. A save writes each choice, and it opens again the same.
    #[test]
    fn a_chamfer_saved_before_the_choice_keeps_the_shape_its_kernel_built() {
        let chamfer = |id: u64, says: Option<bool>| {
            let mut f = json!({"id": id, "name": format!("Chamfer{id}"), "suppressed": false, "type": "chamfer",
                "edges": [[1, 0, 0], [2, 0, 0]], "distance": "1", "param_names": []});
            if let Some(says) = says {
                f["one_plane"] = json!(says);
            }
            f
        };
        let choices = |d: &crate::Document| -> Vec<bool> {
            d.features
                .iter()
                .filter_map(|f| if let crate::FeatureKind::Chamfer { one_plane, .. } = f.kind { Some(one_plane) } else { None })
                .collect()
        };
        for (kernel, want) in [(Some(json!({"route": {"*": "scx"}})), true), (Some(json!({"route": {"*": "solidcore"}})), false), (None, false)] {
            let mut file: Value = serde_json::from_str(&crate::Document::new("A").to_json()).unwrap();
            file["features"] = json!([chamfer(1, None), chamfer(2, Some(false)), chamfer(3, Some(true))]);
            let pending: Vec<String> = crate::format::pending_names().into_iter().filter(|n| n != "chamfer-one-plane").collect();
            file["format_pending"] = json!(pending);
            file.as_object_mut().unwrap().remove("kernel");
            if let Some(kernel) = &kernel {
                file["kernel"] = kernel.clone();
            }
            let opened = crate::format::read(&file.to_string()).unwrap();
            assert_eq!(choices(&opened), [want, false, true], "{kernel:?}");
            let saved = opened.to_json();
            assert_eq!(saved.matches("\"one_plane\"").count(), 3, "{saved}");
            assert_eq!(choices(&crate::format::read(&saved).unwrap()), [want, false, true], "{kernel:?}, saved again");
        }
    }
}
