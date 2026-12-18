//! PF5448: drawing never makes the proved mesh, which is only for certified export and picks.
//! The functions that draw bodies (the viewport's, the preview's, the open meshing's) never call
//! [`ModelBody::mesh`], [`ModelBody::mesh_in_place`] or [`ModelBody::mesh_bounds`], save where
//! the body draws its own triangles (`draws_own_triangles()`: a mesh body's triangles are the
//! data), where the box is read only once made (`mesh_bounds_made()`), or on a line marked
//! `PF5448 reference:` with why (the Render workspace's product image input, as an export's).
//!
//! [`ModelBody::mesh`]: solidcraft_engine::doc::ModelBody::mesh
//! [`ModelBody::mesh_in_place`]: solidcraft_engine::doc::ModelBody::mesh_in_place
//! [`ModelBody::mesh_bounds`]: solidcraft_engine::doc::ModelBody::mesh_bounds

/// The drawing functions, by source file.
const DRAWING: &[(&str, &str, &[&str])] = &[
    (
        "viewport.rs",
        include_str!("viewport.rs"),
        &[
            "drawn_mesh",
            "drawn_mesh_shown",
            "picture_of",
            "shared_mesh",
            "shared_mesh_made",
            "drawn_plan",
            "shown_mesh",
            "wire_ghost",
            "section_outlines",
            "thin_edges",
            "build_highlight_with_projection",
            "preview_drawn_mesh",
            "product_mesh",
        ],
    ),
    ("preview.rs", include_str!("preview.rs"), &["drawn_mesh", "drawn_bounds", "drawn_bounds_made", "step_align"]),
    ("open_meshing.rs", include_str!("open_meshing.rs"), &["warm_display", "warm_part"]),
    ("extrude_preview.rs", include_str!("extrude_preview.rs"), &["prepare"]),
    ("move_preview.rs", include_str!("move_preview.rs"), &["compute"]),
];

const PROVED: &[&str] = &[".mesh()", ".mesh_in_place()", ".mesh_bounds()"];

/// What may stand beside a call to the proved mesh, on its line or the line before.
const ALLOWED_BY: &[&str] = &["draws_own_triangles()", "mesh_bounds_made()"];

/// The text of the first `fn name` in `src` (its signature through its closing brace), counting
/// braces; `None` if there is none.
fn function<'a>(src: &'a str, name: &str) -> Option<(usize, &'a str)> {
    let at = [format!("fn {name}("), format!("fn {name}<")].iter().filter_map(|head| src.find(head.as_str())).min()?;
    let open = at + src.get(at..)?.find('{')?;
    let mut depth = 0usize;
    for (i, c) in src.get(open..)?.char_indices() {
        match c {
            '{' => depth += 1,
            '}' => {
                depth -= 1;
                if depth == 0 {
                    let line = src.get(..at)?.matches('\n').count() + 1;
                    return Some((line, src.get(at..=open + i)?));
                }
            }
            _ => {}
        }
    }
    None
}

#[test]
fn drawing_never_calls_the_proved_mesh() {
    let mut found = Vec::new();
    for (file, src, names) in DRAWING {
        for name in *names {
            let Some((first, text)) = function(src, name) else {
                found.push(format!("{file}: no fn {name}: rename it here too"));
                continue;
            };
            let lines: Vec<&str> = text.lines().collect();
            for (i, line) in lines.iter().enumerate() {
                if !PROVED.iter().any(|call| line.contains(call)) {
                    continue;
                }
                let before = i.checked_sub(1).and_then(|j| lines.get(j)).copied().unwrap_or("");
                let allowed = line.contains("PF5448 reference:") || ALLOWED_BY.iter().any(|by| line.contains(by) || before.contains(by));
                if !allowed {
                    found.push(format!("{file}:{} in fn {name}: {}", first + i, line.trim()));
                }
            }
        }
    }
    assert!(found.is_empty(), "drawing calls the proved mesh (PF5448):\n{}", found.join("\n"));
}

/// The guard finds what it guards against: a call in a drawing function, not one marked.
#[test]
fn the_drawing_guard_sees_a_call_and_its_marks() {
    let src =
        "fn other() { b.mesh() }\nfn drawn(b: &B) -> M {\n    if b.mesh_bounds_made() {\n        return b.mesh_bounds();\n    }\n    b.mesh()\n}\n";
    let (line, text) = function(src, "drawn").unwrap();
    assert_eq!(line, 2);
    assert!(text.starts_with("fn drawn(") && text.ends_with("b.mesh()\n}"));
    assert!(function(src, "missing").is_none());
}
