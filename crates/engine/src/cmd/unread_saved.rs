//! What an open says of a body whose saved shape this version cannot read: the design shows what
//! its timeline rebuilds, which may differ, and the saved shape stays in the file
//! ([`solidcraft_doc::unread_body`]).

use std::sync::Arc;

use solidcraft_doc::unread_body::UnreadBody;

use crate::Session;

/// One line for each of `unread`, the bodies of the design just opened in `s` whose saved shape
/// could not be read.
pub(super) fn notices(s: &Session, unread: &[UnreadBody]) -> Vec<String> {
    let state = s.model.state();
    let mut said: Vec<String> = Vec::new();
    for body in unread {
        let name = &body.name;
        let failing = failing(s, body);
        let line = if !failing.is_empty() {
            format!(
                "{name}: its shape was saved, but this version of SolidCraft could not read it, and rebuilding it failed at {}. The file still holds the saved shape, and saving the design keeps it there",
                failing.join(", ")
            )
        } else if state.body(name).is_none() {
            format!(
                "{name}: its shape was saved, but this version of SolidCraft could not read it, and the design no longer builds this body. The file still holds the saved shape, and saving the design keeps it there"
            )
        } else {
            format!("{name}: its saved shape could not be read, so what is shown is rebuilt and may differ from it")
        };
        if !said.contains(&line) {
            said.push(line);
        }
    }
    said
}

/// The names of the features that fail on `body`: those that made and changed it when it was
/// saved, and those that name it.
fn failing(s: &Session, body: &UnreadBody) -> Vec<String> {
    let fails = |id: u64| s.model.result(id).is_some_and(|r| !r.skipped && r.error.is_some());
    s.doc
        .features
        .iter()
        .filter(|f| fails(f.id) && (body.features.contains(&f.id) || f.kind.input_bodies().contains(&body.name)))
        .map(|f| f.name.clone())
        .collect()
}

impl Session {
    /// Have the design just opened carry `unread` ([`solidcraft_doc::Document::unread_bodies`]).
    /// Nothing it is changes, so it stays as saved.
    pub(super) fn keep_unread_bodies(&mut self, unread: &[UnreadBody]) {
        if unread.is_empty() {
            return;
        }
        let as_saved = Arc::ptr_eq(&self.doc, &self.saved);
        let mut doc = (*self.doc).clone();
        solidcraft_doc::unread_body::add(&mut doc.unread_bodies, unread);
        self.set_doc(doc);
        if as_saved {
            self.saved = self.doc.clone();
            self.forget_dirty_answer();
        }
    }
}
