//! A design's text in parts, for an upgrade step that needs several of them at once
//! ([`solidcraft_format::Part::text_step`]): each part is read as a `Value` only while it is looked
//! at or rewritten, so a design of any size opens.

use serde_json::{Value, value::RawValue};
use std::borrow::Cow;

/// More fields than any design has beside its features: a file made to hold millions of them is not listed.
const MOST_FIELDS: usize = 10_000;

/// See the module's text.
pub(crate) struct DesignText<'a> {
    /// Its fields but `features`, as they come in the text.
    pub(crate) fields: Vec<(String, Cow<'a, str>)>,
    pub(crate) features: Vec<Cow<'a, str>>,
    /// Whether something was rewritten.
    pub(crate) changed: bool,
}

impl<'a> DesignText<'a> {
    /// `None` for text that is no design with a timeline: its reader says so.
    pub(crate) fn read(text: &'a str) -> Option<Self> {
        struct Fields;
        impl<'de> serde::de::Visitor<'de> for Fields {
            type Value = Vec<(String, &'de RawValue)>;
            fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                f.write_str("a design")
            }
            fn visit_map<A: serde::de::MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
                let mut out = Vec::new();
                while let Some(field) = map.next_entry()? {
                    if out.len() == MOST_FIELDS {
                        return Err(serde::de::Error::custom("too many fields"));
                    }
                    out.push(field);
                }
                Ok(out)
            }
        }
        let mut de = serde_json::Deserializer::from_str(text);
        let mut fields = serde::Deserializer::deserialize_map(&mut de, Fields).ok()?;
        let at = fields.iter().position(|(key, _)| key == "features")?;
        let (_, timeline) = fields.remove(at);
        let features: Vec<&RawValue> = serde_json::from_str(timeline.get()).ok()?;
        Some(DesignText {
            fields: fields.into_iter().map(|(key, value)| (key, value.get().into())).collect(),
            features: features.into_iter().map(|f| f.get().into()).collect(),
            changed: false,
        })
    }

    /// The part of the text `part` is, as a `Value`.
    pub(crate) fn value(part: &str) -> crate::Result<Value> {
        crate::format::value_to_upgrade(part, crate::format::feature_budget(part.len()))
    }

    /// The field `key` beside the features, as a `Value`.
    pub(crate) fn field(&self, key: &str) -> Option<Value> {
        self.fields.iter().find(|(k, _)| k == key).and_then(|(_, part)| Self::value(part).ok())
    }

    /// Run `f` on feature `index`, and write it back when `f` changed it.
    pub(crate) fn edit(&mut self, index: usize, f: impl FnOnce(&mut Value)) -> crate::Result<()> {
        if let Some(part) = self.features.get_mut(index) {
            self.changed |= edit(part, f)?;
        }
        Ok(())
    }

    /// Run `f` on every field beside the features that `which` takes by its name and its text, and write back
    /// those `f` changed. Whether it changed one.
    pub(crate) fn edit_fields(&mut self, which: impl Fn(&str, &str) -> bool, f: &mut dyn FnMut(&str, &mut Value)) -> crate::Result<bool> {
        let mut changed = false;
        for (key, part) in &mut self.fields {
            if which(key, part) {
                changed |= edit(part, |v| f(key, v))?;
            }
        }
        self.changed |= changed;
        Ok(changed)
    }

    /// The design's text again, with `mark` as its first fields (each with its comma).
    pub(crate) fn text(&self, mark: &str) -> crate::Result<String> {
        let mut out = String::from("{");
        out.push_str(mark);
        for (key, value) in &self.fields {
            let key = serde_json::to_string(key).map_err(|e| crate::DocError::Invalid(format!("design file: {e}")))?;
            out.extend([key.as_str(), ":", value, ","]);
        }
        out.push_str("\"features\":[");
        for (i, feature) in self.features.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push_str(feature);
        }
        out.push_str("]}");
        Ok(out)
    }
}

/// Run `f` on a part of a design's text, and write it back when `f` changed it: whether it did.
fn edit(part: &mut Cow<'_, str>, f: impl FnOnce(&mut Value)) -> crate::Result<bool> {
    let written = |v: &Value| serde_json::to_string(v).map_err(|e| crate::DocError::Invalid(format!("design file: {e}")));
    let mut value = DesignText::value(part)?;
    let before = written(&value)?;
    f(&mut value);
    let after = written(&value)?;
    let changed = before != after;
    if changed {
        *part = after.into();
    }
    Ok(changed)
}
