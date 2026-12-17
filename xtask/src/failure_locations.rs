//! `cargo xtask failure-locations`: a message that says a point carries that point as data
//! (decision 86 in `docs/scx-behaviour-decisions.md`, #34569). The view shows where an operation
//! failed from the `FailureLocation` the error value carries, never by reading `(x, y, z)` out of
//! words, so every `format!` (or `write!`, ...) whose string says three coordinates in brackets,
//! `({}, {}, {})` with any formatting, must be made with its place:
//!
//! - inside the receiver or the arguments of a `.at(..)` call, the located error
//!   (`KernelError::at`, `DocError::at`, `BackendError::at`): `KernelError::Invalid(format!(..)).at(site)`;
//! - or an argument of `warned_at(..)` (a warning's place, `kernel::warned_at`, a notice's too)
//!   (a feature notice's) or `place(..)` (a fragment's words with their place, for the error they
//!   end in to take: `kernel::failure::location::place`).
//!
//! A message that calls a point helper (a function [`ALLOW`] marks `helper`: it formats a point
//! for its callers) counts as saying a point too, in the helper's file (`helper`) or crate
//! (`helper-crate`).
//!
//! It walks the non-test modules of every app crate (as `cargo xtask app-geometry` finds them) and
//! fails on a function with such a message made without its place, unless [`ALLOW`] lists the
//! function: what says a point that is no failure (a label, a readout, a report's datum), or a
//! failure not converted yet. A listed function that no longer has one fails too, so the list
//! only shrinks. Test code is skipped.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use syn::spanned::Spanned;
use syn::visit::{self, Visit};

use crate::app_geometry::app_crates;
use crate::mesh_decisions::{module_files, relative, test_only};

/// `<file>:<function> [helper|helper-crate] <why>` per line.
pub const ALLOW: &str = "xtask/failure-locations.txt";

/// The calls whose arguments make a message with its place.
const PLACING_CALLS: [&str; 2] = ["warned_at", "place"];

/// The macros whose string is a message.
const MESSAGE_MACROS: [&str; 5] = ["format", "write", "writeln", "format_args", "concat"];

/// Whether `text` says three coordinates in brackets: `(`, three `{..}` placeholders apart by
/// `, `, then `)`.
pub fn says_a_point(text: &str) -> bool {
    text.match_indices('(').any(|(i, _)| {
        let mut rest = text.get(i + 1..).unwrap_or_default();
        for k in 0..3 {
            let Some(after) = rest.strip_prefix('{') else { return false };
            let Some(close) = after.find('}') else { return false };
            rest = after.get(close + 1..).unwrap_or_default();
            let sep = if k < 2 { ", " } else { ")" };
            let Some(next) = rest.strip_prefix(sep) else { return false };
            rest = next;
        }
        true
    })
}

/// Whether the tokens of a macro hold a string literal that says a point, or a call of one of
/// `helpers` (not a method of that name), at any depth.
fn tokens_say_a_point(tokens: proc_macro2::TokenStream, helpers: &BTreeSet<String>) -> bool {
    let tokens: Vec<proc_macro2::TokenTree> = tokens.into_iter().collect();
    tokens.iter().enumerate().any(|(i, t)| match t {
        proc_macro2::TokenTree::Literal(l) => syn::parse_str::<syn::LitStr>(&l.to_string()).is_ok_and(|s| says_a_point(&s.value())),
        proc_macro2::TokenTree::Group(g) => tokens_say_a_point(g.stream(), helpers),
        proc_macro2::TokenTree::Ident(id) => {
            let called = matches!(tokens.get(i + 1), Some(proc_macro2::TokenTree::Group(g)) if g.delimiter() == proc_macro2::Delimiter::Parenthesis);
            let method = matches!(i.checked_sub(1).and_then(|k| tokens.get(k)), Some(proc_macro2::TokenTree::Punct(p)) if p.as_char() == '.');
            called && !method && helpers.contains(&id.to_string())
        }
        _ => false,
    })
}

/// The functions of a file with a message that says a point made without its place, each with the
/// line of its first such message.
#[derive(Default)]
struct Finder {
    function: Vec<String>,
    /// How deep the walk is inside what makes a message with its place: the receiver or the
    /// arguments of `.at(..)`, the arguments of a [`PLACING_CALLS`] call.
    placing: usize,
    helpers: BTreeSet<String>,
    found: BTreeMap<String, usize>,
}

impl Finder {
    fn within(&mut self, name: String, f: impl FnOnce(&mut Self)) {
        self.function.push(name);
        f(self);
        self.function.pop();
    }
}

impl<'ast> Visit<'ast> for Finder {
    fn visit_item_mod(&mut self, i: &'ast syn::ItemMod) {
        if !test_only(&i.attrs) {
            visit::visit_item_mod(self, i);
        }
    }
    fn visit_item_fn(&mut self, i: &'ast syn::ItemFn) {
        if !test_only(&i.attrs) {
            self.within(i.sig.ident.to_string(), |s| visit::visit_item_fn(s, i));
        }
    }
    fn visit_impl_item_fn(&mut self, i: &'ast syn::ImplItemFn) {
        if !test_only(&i.attrs) {
            self.within(i.sig.ident.to_string(), |s| visit::visit_impl_item_fn(s, i));
        }
    }
    fn visit_trait_item_fn(&mut self, i: &'ast syn::TraitItemFn) {
        self.within(i.sig.ident.to_string(), |s| visit::visit_trait_item_fn(s, i));
    }
    fn visit_expr_call(&mut self, i: &'ast syn::ExprCall) {
        let placing = matches!(&*i.func, syn::Expr::Path(p) if p.path.segments.last().is_some_and(|s| PLACING_CALLS.iter().any(|n| s.ident == n)));
        self.placing += usize::from(placing);
        visit::visit_expr_call(self, i);
        self.placing -= usize::from(placing);
    }
    fn visit_expr_method_call(&mut self, i: &'ast syn::ExprMethodCall) {
        let placing = i.method == "at";
        self.placing += usize::from(placing);
        visit::visit_expr_method_call(self, i);
        self.placing -= usize::from(placing);
    }
    fn visit_macro(&mut self, m: &'ast syn::Macro) {
        let message = m.path.segments.last().is_some_and(|s| MESSAGE_MACROS.iter().any(|n| s.ident == n));
        if message && self.placing == 0 && tokens_say_a_point(m.tokens.clone(), &self.helpers) {
            let name = self.function.last().cloned().unwrap_or_else(|| "<item>".into());
            self.found.entry(name).or_insert(m.span().start().line);
        }
        visit::visit_macro(self, m);
    }
}

/// The functions of `source` with a message that says a point (or calls one of `helpers`) made
/// without its place, with the line of the first.
pub fn unkept(source: &str, helpers: &BTreeSet<String>) -> Result<BTreeMap<String, usize>, String> {
    let ast = syn::parse_file(source).map_err(|e| format!("cannot parse Rust source: {e}"))?;
    let mut f = Finder { helpers: helpers.clone(), ..Finder::default() };
    f.visit_file(&ast);
    Ok(f.found)
}

/// A point helper the allow list marks: its name, and the file or crate directory its callers
/// are in.
struct Helper {
    name: String,
    scope: String,
}

/// The allow list's entries (`<file>:<function>`) and its point helpers.
fn allowed(text: &str) -> Result<(BTreeSet<String>, Vec<Helper>), String> {
    let mut out = BTreeSet::new();
    let mut helpers = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let bad = || format!("{ALLOW}:{}: expected `<file>:<function> [helper|helper-crate] <why>`", n + 1);
        let (site, why) = line.split_once(' ').ok_or_else(bad)?;
        let (file, function) = site.split_once(':').ok_or_else(bad)?;
        let (mark, why) = why.split_once(' ').unwrap_or((why, ""));
        let scope = match mark {
            "helper" => Some(file.to_string()),
            "helper-crate" => Some(file.split("/src/").next().unwrap_or(file).to_string()),
            _ => None,
        };
        let why = if scope.is_some() { why } else { line.split_once(' ').map_or("", |(_, w)| w) };
        if why.trim().is_empty() {
            return Err(bad());
        }
        if let Some(scope) = scope {
            helpers.push(Helper { name: function.to_string(), scope });
        }
        out.insert(site.to_string());
    }
    Ok((out, helpers))
}

/// What was found against the allow list.
fn grade(found: &BTreeMap<String, usize>, allow: &BTreeSet<String>) -> Result<String, String> {
    let mut errors = Vec::new();
    for (site, line) in found {
        if !allow.contains(site) {
            let file = site.rsplit_once(':').map_or(site.as_str(), |(f, _)| f);
            errors.push(format!(
                "UNLOCATED: {file}:{line}: a message says a point without its place: make the error with `.at(site)` (KernelError::at, DocError::at, BackendError::at), the warning with `warned_at(..)`, a fragment with `place(..)`; or list `{site}` in {ALLOW} if it is no failure's place"
            ));
        }
    }
    for site in allow {
        if !found.contains_key(site) {
            errors.push(format!("{ALLOW}: `{site}` says no point without its place now; remove its line"));
        }
    }
    if errors.is_empty() {
        Ok(format!(
            "failure-locations: every message that says a point carries its place; {} listed functions do not (no failure's place, or not converted yet)",
            allow.len()
        ))
    } else {
        errors.sort();
        Err(format!("{} problem(s):\n  {}", errors.len(), errors.join("\n  ")))
    }
}

pub fn run(root: &Path) -> Result<(), String> {
    println!("{}", check(root)?);
    Ok(())
}

/// The check's report, or what it fails on.
fn check(root: &Path) -> Result<String, String> {
    let mut files = Vec::new();
    for krate in app_crates(root)? {
        for r in &krate.roots {
            module_files(&root.join(r), true, &mut files)?;
        }
    }
    let allow_text = std::fs::read_to_string(root.join(ALLOW)).map_err(|e| format!("{ALLOW}: {e}"))?;
    let (allow, helpers) = allowed(&allow_text)?;
    let mut found = BTreeMap::new();
    for file in &files {
        let rel = relative(root, file);
        let here: BTreeSet<String> =
            helpers.iter().filter(|h| rel == h.scope || rel.starts_with(&format!("{}/", h.scope))).map(|h| h.name.clone()).collect();
        let source = std::fs::read_to_string(file).map_err(|e| format!("{}: {e}", file.display()))?;
        for (function, line) in unkept(&source, &here).map_err(|e| format!("{}: {e}", file.display()))? {
            found.insert(format!("{rel}:{function}"), line);
        }
    }
    grade(&found, &allow)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_point_is_three_placeholders_in_brackets() {
        for said in ["at ({}, {}, {})", "({:.3}, {:.3}, {:.3}) mm", "({x}, {y}, {z})", "a ({}) and ({:.1}, {p:.2}, {})"] {
            assert!(says_a_point(said), "{said}");
        }
        for not in ["({}, {})", "({}, {}, {}, {})", "{} ({}) {}", "(x, y, z)", "({}, {} {})"] {
            assert!(!says_a_point(not), "{not}");
        }
    }

    /// A message that says a point is made with its place only inside `.at(..)` or a placing
    /// call; a test is skipped; each function is named once, at its first such message; a call of
    /// a helper counts, a method of its name does not.
    #[test]
    fn a_point_is_placed_only_by_at_or_a_placing_call() {
        let source = r#"
            fn kept(p: V) -> E { E::Invalid(format!("at ({}, {}, {})", p.x, p.y, p.z)).at(Site::point(p)) }
            fn warned(p: V) -> String { warned_at(format!("at ({}, {}, {})", p.x, p.y, p.z), Site::point(p)) }
            fn part(p: V) -> (String, L) { place(format!(" at ({}, {}, {})", p.x, p.y, p.z), Site::point(p)) }
            fn bare(p: V) -> String { format!("at ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z) }
            fn nested(p: V) -> E { E::Invalid(other(format!("no face at ({}, {}, {})", p.x, p.y, p.z))) }
            fn twice(p: V) { let a = format!("({}, {}, {})", 1, 2, 3); let b = format!("({}, {}, {})", 4, 5, 6); }
            fn plain() -> String { format!("({}, {})", 1, 2) }
            fn helped(p: V) -> E { E::Invalid(format!("the face at {}", spot(p))) }
            fn method(p: V) -> String { format!("{}", p.spot(1)) }
            #[cfg(test)]
            mod tests { fn t() -> String { format!("({}, {}, {})", 1, 2, 3) } }
            #[test]
            fn also_a_test() { let _ = format!("({}, {}, {})", 1, 2, 3); }
        "#;
        let helpers: BTreeSet<String> = ["spot".to_string()].into();
        let found = unkept(source, &helpers).unwrap();
        assert_eq!(found.keys().map(String::as_str).collect::<Vec<_>>(), ["bare", "helped", "nested", "twice"]);
        assert_eq!(found["twice"], 7);
    }

    #[test]
    fn the_list_only_shrinks() {
        let found: BTreeMap<String, usize> = [("a.rs:label".to_string(), 3)].into();
        let allow = |t: &str| allowed(t).unwrap().0;
        assert!(grade(&found, &allow("a.rs:label a readout")).is_ok());
        assert!(grade(&found, &allow("")).unwrap_err().contains("UNLOCATED: a.rs:3"));
        assert!(grade(&BTreeMap::new(), &allow("a.rs:label a readout")).unwrap_err().contains("remove its line"));
        assert!(allowed("a.rs:label").is_err());
        assert!(allowed("a.rs:spot helper").is_err());
        let (_, helpers) = allowed("crates/k/src/t.rs:spot helper-crate formats a point").unwrap();
        assert_eq!((helpers[0].name.as_str(), helpers[0].scope.as_str()), ("spot", "crates/k"));
    }
}
