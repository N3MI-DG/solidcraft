//! `cargo xtask drawn-samplers [--print]`: one drawn sampler and one tolerance home (architecture
//! audit c13, 7.8; decision 42). The adapter (`crates/kernel`) hand-rolls curve sampling, `for i
//! in 0..=n { .. curve.point_at(t) .. }`, where `scx_tess::edge::sample_curve` / `sample_edge`
//! draws a curve, and the app crates keep their own tolerance constants. The check reads the
//! non-test Rust of every app crate and the adapter and finds:
//! - `sampling`: a function with a `for` loop over a range (`a..b`, `a..=b`), or a range iterator
//!   (`(0..=n).map(|i| ..)`), whose body evaluates a curve or surface by a method named in
//!   [`EVALUATORS`], outside the scx_tess wrappers ([`WRAPPERS`]);
//! - `tolerance`: an `f64` or `f32` `const` or `static` whose name holds `TOL` or `EPS`, outside
//!   the tolerance home ([`TOLERANCE_HOMES`]) and the engine's table of preference defaults
//!   ([`PREFERENCE_DEFAULTS`]).
//!
//! [`LIST`] holds today's (seeded 2026-12-18), `<path>:<scope> <kind>`, and only shrinks: a site it
//! does not list fails, and a listed site that is gone fails until its line goes.

use std::collections::BTreeMap;
use std::path::Path;

use syn::visit::{self, Visit};

use crate::app_geometry::app_crates;
use crate::mesh_decisions::{module_files, relative, test_only, type_name};

pub const LIST: &str = "xtask/drawn-samplers.txt";

/// Methods that evaluate a curve or surface at a parameter.
pub const EVALUATORS: &[&str] = &["point_at", "eval", "evaluate", "point_at_param", "eval_point", "position_at"];

/// Files that are the scx_tess wrappers (their loops are the one drawn sampler): none yet.
pub const WRAPPERS: &[&str] = &[];

/// The one module that may define tolerance constants: none yet.
pub const TOLERANCE_HOMES: &[&str] = &[];

/// The engine's table of user preference defaults (`solidcraft_engine::preference_defaults`), left
/// out as a whole: a default there is what the user's setting starts at (the Forms CAD tolerance a
/// Form is finished at), shared by the app's preferences and headless callers, not a tolerance the
/// code keeps of its own nor one scx's kernel tolerances should give (coordinator, c17).
pub const PREFERENCE_DEFAULTS: &[&str] = &["crates/engine/src/preference_defaults.rs"];

/// Whether `e` is a range (`a..b`, `a..=b`), possibly in parentheses or through `.rev()`/`.step_by()`.
fn is_range(e: &syn::Expr) -> bool {
    match e {
        syn::Expr::Range(_) => true,
        syn::Expr::Paren(p) => is_range(&p.expr),
        syn::Expr::MethodCall(m) => is_range(&m.receiver),
        _ => false,
    }
}

/// Whether `e` calls one of [`EVALUATORS`] at a parameter, `bound` the names the loop binds
/// (a closure's inputs).
fn evaluates_expr(e: &syn::Expr, bound: Vec<String>) -> bool {
    evaluates(&syn::Block { brace_token: Default::default(), stmts: vec![syn::Stmt::Expr(e.clone(), None)] }, bound)
}

/// The names `p` binds.
fn pattern_names(p: &syn::Pat) -> Vec<String> {
    struct N(Vec<String>);
    impl<'ast> Visit<'ast> for N {
        fn visit_pat_ident(&mut self, i: &'ast syn::PatIdent) {
            self.0.push(i.ident.to_string());
            visit::visit_pat_ident(self, i);
        }
    }
    let mut n = N(Vec::new());
    n.visit_pat(p);
    n.0
}

/// Whether `e` names one of `bound` (a single-segment path).
fn mentions(e: &syn::Expr, bound: &[String]) -> bool {
    struct M<'a>(&'a [String], bool);
    impl<'ast> Visit<'ast> for M<'_> {
        fn visit_expr_path(&mut self, p: &'ast syn::ExprPath) {
            if let Some(id) = p.path.get_ident()
                && self.0.iter().any(|b| id == b)
            {
                self.1 = true;
            }
            visit::visit_expr_path(self, p);
        }
    }
    let mut m = M(bound, false);
    m.visit_expr(e);
    m.1
}

/// Whether an evaluator call with `args` evaluates at a parameter. A curve or surface is evaluated
/// at a parameter passed by value (a number, a point of its domain), or at a borrow of one that
/// varies with the loop (`c.eval(&t)`, `t` the loop's index or made from it); a call whose every
/// argument borrows something the loop does not vary, such as `model.evaluate(&doc)`, evaluates a
/// document, not a geometry (engine `unsuppressed_but_lost`, main #34227; coordinator, c20). A
/// call with no argument still counts. `bound`: the loop's names and those made from them.
fn at_a_parameter(args: &syn::punctuated::Punctuated<syn::Expr, syn::Token![,]>, bound: &[String]) -> bool {
    args.is_empty()
        || args.iter().any(|a| match a {
            syn::Expr::Reference(r) => mentions(&r.expr, bound),
            _ => true,
        })
}

/// Whether `block` (a loop's body, the loop binding `bound`) calls one of [`EVALUATORS`] at a
/// parameter ([`at_a_parameter`]). A `let` whose value names a loop-varying name varies too.
fn evaluates(block: &syn::Block, bound: Vec<String>) -> bool {
    struct V(bool, Vec<String>);
    impl<'ast> Visit<'ast> for V {
        fn visit_local(&mut self, l: &'ast syn::Local) {
            visit::visit_local(self, l);
            if l.init.as_ref().is_some_and(|i| mentions(&i.expr, &self.1)) {
                let names = pattern_names(&l.pat);
                self.1.extend(names);
            }
        }
        fn visit_expr_method_call(&mut self, m: &'ast syn::ExprMethodCall) {
            if EVALUATORS.contains(&m.method.to_string().as_str()) && at_a_parameter(&m.args, &self.1) {
                self.0 = true;
            }
            visit::visit_expr_method_call(self, m);
        }
    }
    let mut v = V(false, bound);
    v.visit_block(block);
    v.0
}

/// The sites of `source`: `<scope>` with its kind (`sampling` or `tolerance`) and line.
pub fn sites(source: &str) -> Result<Vec<(String, &'static str, usize)>, String> {
    struct Finder {
        scope: Vec<String>,
        fns: usize,
        out: Vec<(String, &'static str, usize)>,
    }
    impl Finder {
        fn add(&mut self, name: Option<&syn::Ident>, kind: &'static str, line: usize) {
            let mut s = self.scope.clone();
            if let Some(n) = name {
                s.push(n.to_string());
            }
            let site = s.join("::");
            if !self.out.iter().any(|(o, k, _)| *o == site && *k == kind) {
                self.out.push((site, kind, line));
            }
        }
        fn constant(&mut self, attrs: &[syn::Attribute], ident: &syn::Ident, ty: &syn::Type) {
            let name = ident.to_string();
            let float = matches!(type_name(ty).as_str(), "f64" | "f32");
            if !test_only(attrs) && float && (name.contains("TOL") || name.contains("EPS")) {
                self.add(Some(ident), "tolerance", ident.span().start().line);
            }
        }
    }
    impl<'ast> Visit<'ast> for Finder {
        fn visit_item_mod(&mut self, i: &'ast syn::ItemMod) {
            if !test_only(&i.attrs) && i.content.is_some() {
                self.scope.push(i.ident.to_string());
                visit::visit_item_mod(self, i);
                self.scope.pop();
            }
        }
        fn visit_item_impl(&mut self, i: &'ast syn::ItemImpl) {
            if !test_only(&i.attrs) {
                self.scope.push(type_name(&i.self_ty));
                visit::visit_item_impl(self, i);
                self.scope.pop();
            }
        }
        fn visit_item_fn(&mut self, i: &'ast syn::ItemFn) {
            if !test_only(&i.attrs) {
                let top = self.fns == 0;
                if top {
                    self.scope.push(i.sig.ident.to_string());
                }
                self.fns += 1;
                visit::visit_item_fn(self, i);
                self.fns -= 1;
                if top {
                    self.scope.pop();
                }
            }
        }
        fn visit_impl_item_fn(&mut self, i: &'ast syn::ImplItemFn) {
            if !test_only(&i.attrs) {
                self.scope.push(i.sig.ident.to_string());
                self.fns += 1;
                visit::visit_impl_item_fn(self, i);
                self.fns -= 1;
                self.scope.pop();
            }
        }
        fn visit_item_const(&mut self, i: &'ast syn::ItemConst) {
            self.constant(&i.attrs, &i.ident, &i.ty);
            visit::visit_item_const(self, i);
        }
        fn visit_impl_item_const(&mut self, i: &'ast syn::ImplItemConst) {
            self.constant(&i.attrs, &i.ident, &i.ty);
        }
        fn visit_item_static(&mut self, i: &'ast syn::ItemStatic) {
            self.constant(&i.attrs, &i.ident, &i.ty);
        }
        fn visit_expr_method_call(&mut self, m: &'ast syn::ExprMethodCall) {
            // `(0..=n).map(|i| c.point_at(..))`: the same loop as an iterator.
            if is_range(&m.receiver)
                && m.args
                    .iter()
                    .any(|a| matches!(a, syn::Expr::Closure(c) if evaluates_expr(&c.body, c.inputs.iter().flat_map(pattern_names).collect())))
            {
                self.add(None, "sampling", m.method.span().start().line);
            }
            visit::visit_expr_method_call(self, m);
        }
        fn visit_expr_for_loop(&mut self, f: &'ast syn::ExprForLoop) {
            if is_range(&f.expr) && evaluates(&f.body, pattern_names(&f.pat)) {
                let line = f.for_token.span.start().line;
                self.add(None, "sampling", line);
            }
            visit::visit_expr_for_loop(self, f);
        }
    }
    let ast = syn::parse_file(source).map_err(|e| format!("cannot parse Rust source: {e}"))?;
    let mut f = Finder { scope: Vec::new(), fns: 0, out: Vec::new() };
    f.visit_file(&ast);
    Ok(f.out)
}

/// Every site of the app crates and the adapter: `<path>:<scope> <kind>` with its line.
fn scan(root: &Path) -> Result<BTreeMap<String, usize>, String> {
    let mut files = Vec::new();
    for c in app_crates(root)? {
        for r in &c.roots {
            module_files(&root.join(r), true, &mut files)?;
        }
    }
    files.sort();
    files.dedup();
    let mut out = BTreeMap::new();
    for path in files {
        let rel = relative(root, &path);
        let source = std::fs::read_to_string(&path).map_err(|e| format!("{rel}: {e}"))?;
        for (scope, kind, line) in sites(&source).map_err(|e| format!("{rel}: {e}"))? {
            let home = if kind == "sampling" { WRAPPERS } else { TOLERANCE_HOMES };
            if !home.contains(&rel.as_str()) && !(kind == "tolerance" && PREFERENCE_DEFAULTS.contains(&rel.as_str())) {
                out.entry(format!("{rel}:{scope} {kind}")).or_insert(line);
            }
        }
    }
    Ok(out)
}

fn grade(list: &str, found: &BTreeMap<String, usize>) -> Result<String, String> {
    let listed: Vec<&str> = list.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')).collect();
    let mut errors = Vec::new();
    if listed.windows(2).any(|w| w[0] >= w[1]) {
        errors.push(format!("{LIST}: keep the list sorted, each site once"));
    }
    for (site, line) in found {
        if !listed.contains(&site.as_str()) {
            let (place, kind) = site.rsplit_once(' ').unwrap_or((site, ""));
            let (file, scope) = place.split_once(':').unwrap_or((place, place));
            errors.push(if kind == "sampling" {
                format!("SAMPLING: {file}:{line} `{scope}` samples a curve in its own loop: draw it with scx_tess::edge::sample_curve / sample_edge (decision 42)")
            } else {
                format!("TOLERANCE: {file}:{line} `{scope}` is a tolerance of its own: take the tolerance from scx (MeshTolerance, the kernel's tolerances)")
            });
        }
    }
    for site in &listed {
        if !found.contains_key(*site) {
            errors.push(format!("{LIST}: `{site}` is gone; remove its line"));
        }
    }
    if errors.is_empty() {
        Ok(format!("drawn-samplers: {} known drawn sampling loops and tolerance constants; no new ones", listed.len()))
    } else {
        errors.sort();
        Err(format!("{} problem(s):\n  {}", errors.len(), errors.join("\n  ")))
    }
}

/// `cargo xtask drawn-samplers [--print]`: `--print` writes today's sites in [`LIST`]'s format.
pub fn run(root: &Path, args: &[&str]) -> Result<(), String> {
    let print = match args {
        [] => false,
        ["--print"] => true,
        _ => return Err("usage: cargo xtask drawn-samplers [--print]".into()),
    };
    let found = scan(root)?;
    if print {
        for site in found.keys() {
            println!("{site}");
        }
        return Ok(());
    }
    let list = std::fs::read_to_string(root.join(LIST)).map_err(|e| format!("{LIST}: {e}"))?;
    println!("{}", grade(&list, &found)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn found(src: &str) -> BTreeMap<String, usize> {
        sites(src).unwrap().into_iter().map(|(s, k, l)| (format!("crates/kernel/src/iso.rs:{s} {k}"), l)).collect()
    }

    /// Audit c13 1.9: `iso.rs::polyline` draws an iso curve by its own loop; `display_tolerance`
    /// keeps a tolerance of its own.
    #[test]
    fn a_drawn_sampling_loop_and_a_local_tolerance_are_found() {
        let src = "const CHORD_TOL: f64 = 1e-3;\nconst STEPS: usize = 8;\n\
                   pub fn polyline(c: &Curve, n: usize) -> Vec<P> { let mut v = Vec::new(); for i in 0..=n { v.push(c.point_at(i as f64 / n as f64)); } v }\n\
                   impl Body { const SEAM_EPS: f64 = 1e-9; fn names(&self) { for f in self.faces() { f.point_at(0.5); } } }\n\
                   fn pts(c: &Curve) -> Vec<P> { (0..=8).map(|i| c.eval(i as f64 / 8.0)).collect() }\n\
                   #[cfg(test)] mod tests { const TEST_TOL: f64 = 1.0; fn t(c: &Curve) { for i in 0..3 { c.eval(i as f64); } } }";
        let f = found(src);
        assert_eq!(
            f.keys().collect::<Vec<_>>(),
            [
                "crates/kernel/src/iso.rs:Body::SEAM_EPS tolerance",
                "crates/kernel/src/iso.rs:CHORD_TOL tolerance",
                "crates/kernel/src/iso.rs:polyline sampling",
                "crates/kernel/src/iso.rs:pts sampling"
            ]
        );
        let e = grade("", &f).unwrap_err();
        assert!(e.contains("SAMPLING: crates/kernel/src/iso.rs:3 `polyline` samples a curve"), "{e}");
        assert!(e.contains("TOLERANCE: crates/kernel/src/iso.rs:1 `CHORD_TOL`"), "{e}");
        let all: String = f.keys().map(|k| format!("{k}\n")).collect();
        assert!(grade(&all, &f).is_ok());
        assert!(grade(&all, &found("")).unwrap_err().contains("is gone; remove its line"));
    }

    /// A loop over a range evaluating a curve at a parameter samples, whatever its index is
    /// called, the parameter passed by value or borrowed from the loop (`c.eval(&t)`, `t` made
    /// from the index): still found. One evaluating a document by a borrow the loop does not vary
    /// (engine `unsuppressed_but_lost`, main #34227) samples nothing (c20).
    #[test]
    fn a_document_evaluated_in_a_loop_samples_nothing() {
        let src = "fn sampled(c: &Curve, n: usize) { for i in 0..=n { c.point_at(i as f64 / n as f64); } }\n\
                   fn stepped(c: &Curve, n: usize) { let mut t = 0.0; for k in 0..n { c.eval(t); t += 1.0 / n as f64; let _ = k; } }\n\
                   fn mapped(c: &Curve) -> Vec<P> { (0..4).map(|i| c.eval(i as f64)).collect() }\n\
                   fn rebuilt(model: &mut Model, doc: &Doc) { for _ in 0..=doc.features.len() { model.evaluate(&doc); } }\n\
                   fn newton(c: &Curve, mut t: f64) { for _ in 0..8 { let p = c.point_at(t); t -= p.x; } }\n\
                   fn retried(model: &mut Model, doc: &Doc) -> Vec<()> { (0..3).map(|_| model.evaluate(&doc)).collect() }\n\
                   fn borrowed(c: &Curve, n: usize) { for i in 0..=n { let t = i as f64 / n as f64; c.eval(&t); } }\n\
                   fn borrowed_index(c: &Curve) -> Vec<P> { (0..4).map(|i| c.point_at(&i)).collect() }";
        assert_eq!(
            found(src).keys().collect::<Vec<_>>(),
            [
                "crates/kernel/src/iso.rs:borrowed sampling",
                "crates/kernel/src/iso.rs:borrowed_index sampling",
                "crates/kernel/src/iso.rs:mapped sampling",
                "crates/kernel/src/iso.rs:newton sampling",
                "crates/kernel/src/iso.rs:sampled sampling",
                "crates/kernel/src/iso.rs:stepped sampling"
            ]
        );
    }

    /// The workspace has no drawn sampling loop or tolerance constant beyond the list.
    #[test]
    fn the_workspace_has_no_new_drawn_samplers() {
        run(Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap(), &[]).unwrap();
    }
}
