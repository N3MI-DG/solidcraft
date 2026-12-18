//! A body or component whose geometry came in from an import with flaws: the warning mark at
//! the end of its Browser row and what its tooltip says (`solidcraft_doc::import_defects`).
use std::collections::{BTreeMap, BTreeSet};

use solidcraft_engine::doc::import_defects;
use solidcraft_engine::doc::kernel::ImportIssue;
use solidcraft_engine::doc::{Document, Model, ModelBody};

use crate::ui_kit::StatusTip;

/// What a body's row says about the flaws its import or partial repair noted in the part, and
/// the faces its display leaves out (scx PF2907: a display plan can come back with faces it
/// could not mesh, drawn as holes). `None` when neither has anything to say.
/// `shown`: how the view's published scene shows the body ([`crate::viewport::shown_as`]).
pub(crate) fn body_tip(model: &Model, body: &ModelBody, shown: crate::viewport::Shown) -> Option<StatusTip> {
    let issues = import_defects::body_issues(model, body);
    let holes = body.display_holes();
    // PF5448: drawing never makes the proved display, so a body the view shows with no display
    // of its own now is drawn as it was, or not at all; its row says which.
    let last_picture = shown == crate::viewport::Shown::LastPicture;
    let not_drawn = shown != crate::viewport::Shown::Current;
    if issues.is_empty() && holes.is_empty() && !not_drawn {
        return None;
    }
    let warning = if !issues.is_empty() {
        tr!("browser.defect_body")
    } else if not_drawn && last_picture {
        tr!("browser.last_picture")
    } else if not_drawn {
        tr!("browser.not_drawn")
    } else {
        tr!("browser.display_holes")
    };
    let mut tip = tip(&body.name, warning.to_string(), &issues);
    with_holes(&mut tip, &holes);
    Some(tip)
}

/// `tip` with a line for each face the body's display leaves out, after the import's notes,
/// each as the kernel words it (as the import's notes are).
fn with_holes(tip: &mut StatusTip, holes: &[String]) {
    for hole in holes {
        tip.tail.push('\n');
        tip.tail.push_str(hole);
    }
}

/// What each component's row says about the parts of it its import could not bring in, by
/// component id.
pub(crate) fn component_tips(doc: &Document, model: &Model) -> BTreeMap<u64, StatusTip> {
    import_defects::component_import_issues(doc, model)
        .into_iter()
        .filter_map(|(id, issues)| {
            let name = &doc.components.iter().find(|c| c.id == id)?.name;
            let parts = issues.iter().map(|i| i.item).collect::<BTreeSet<_>>().len();
            let key = if parts == 1 { "browser.defect_lost_one" } else { "browser.defect_lost_other" };
            let warning = solidcraft_ui_text::format(key, &[("count", &parts.to_string())]);
            Some((id, tip(name, warning, &issues)))
        })
        .collect()
}

/// The row's name, the sentence, then each note as the import words it.
fn tip(head: &str, warning: String, issues: &[&ImportIssue]) -> StatusTip {
    let mut tail = tr!("import_report.details").to_string();
    for issue in issues {
        tail.push('\n');
        tail.push_str(&issue.detail);
    }
    StatusTip { head: head.to_string(), error: None, warning: Some(warning), tail }
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_engine::doc::kernel::IssueKind;

    /// A body whose display plan left a face out says so on its row, naming the face, as an
    /// import's flaw does (scx PF2907). The plan is scx's, returned with its last face refused.
    #[test]
    fn a_body_drawn_with_a_face_left_out_says_so_on_its_row() {
        use solidcraft_engine::doc::{FeatureKind, Operation, point_expr};
        let mut doc = Document::new("Block");
        let corner = point_expr(solidcraft_values::Vec3::ZERO);
        let kind = FeatureKind::Box { corner, length: "2".into(), width: "3".into(), height: "4".into(), operation: Operation::NewBody, centred: false, turn: None };
        doc.add_feature(kind, None).expect("a box feature is added");
        let mut model = Model::default();
        model.evaluate(&doc);
        let body = model.state().bodies[0].clone();
        assert!(body_tip(&model, &body, crate::viewport::Shown::Current).is_none(), "a whole body says nothing");
        let tolerance = solidcraft_engine::doc::kernel::display_tolerance(body.body.size());
        let drawn = solidcraft_engine::doc::kernel::with_last_display_face_refused_for_test(|| body.body.mesh(&tolerance));
        let last = body.body.face_count() - 1;
        assert!(drawn.is_ok_and(|m| !m.tri_face.contains(&(last as u32))), "the refused face is not drawn");
        let tip = body_tip(&model, &body, crate::viewport::Shown::Current).expect("a body drawn with a hole says so");
        assert_eq!(tip.head, body.name);
        assert_eq!(tip.warning.as_deref(), Some(&*tr!("browser.display_holes")));
        assert!(tip.tail.contains(&format!("face {last}: no triangles (")), "{}", tip.tail);
    }

    #[test]
    fn a_tip_names_the_row_then_says_what_the_import_found() {
        let issue = ImportIssue {
            kind: IssueKind::OpenBody,
            item: Some(7),
            part: "Bracket".into(),
            paths: Vec::new(),
            faces: 0,
            times: 1,
            detail: "solid 'Bracket': imported as an open body (the shell is not closed)".into(),
        };
        let tip = tip("Bracket", "flawed".into(), &[&issue]);
        assert_eq!(tip.head, "Bracket");
        assert_eq!(tip.warning.as_deref(), Some("flawed"));
        assert!(tip.tail.ends_with("\nsolid 'Bracket': imported as an open body (the shell is not closed)"), "{}", tip.tail);
    }
}
