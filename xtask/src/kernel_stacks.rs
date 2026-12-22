//! `cargo xtask kernel-stacks`: a thread that may run kernel work gets the kernel's stack (APP-11).
//! Rust gives a thread it starts 2 MiB of stack unless asked for more, and scx's deepest evaluations
//! need more than that (about 2.6 MiB); a stack overflow is no panic that can be caught but the end
//! of the app, with the user's unsaved work. So a thread that evaluates, previews, checks, meshes,
//! measures, names, saves bodies or reads STEP starts with `kernel_thread(name)` (crates/kernel
//! `par.rs`, `KERNEL_STACK` of 8 MiB, re-exported as `solidcraft_engine::kernel::kernel_thread`),
//! or names a stack of its own (`.stack_size(..)`); ui-egui's `worker::spawn_with_main_stack` is
//! the same for the window's code.
//!
//! It walks the non-test modules of every app crate that can reach the kernel (the kernel itself, or
//! one with a normal dependency on [`REACHES`]) and fails on each start of a thread on the default
//! stack: `std::thread::spawn(..)`, a `thread::Builder::new()` or `rayon::ThreadPoolBuilder::new()`
//! with no `.stack_size(..)` in its chain, a `.spawn(..)` on the scope of `std::thread::scope(|s| ..)`,
//! and ui-egui's `worker::spawn`/`spawn_or_run` (the default stack too). Unless [`ALLOW`] lists the
//! function it is in (`<file>:<function>`), its whole file (`<file>`) or a folder (`<dir>/`), each
//! with why: a thread that does no kernel work (a socket, a child process, a font list, a file
//! read). A listed entry that no longer starts such a thread fails too, so the list only shrinks.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use syn::spanned::Spanned;
use syn::visit::{self, Visit};

use crate::app_geometry::app_crates;
use crate::mesh_decisions::{module_files, relative, test_only};

/// `<file>:<function>`, `<file>` or `<dir>/`, then why, per line.
pub const ALLOW: &str = "xtask/kernel-stacks.txt";

/// A crate with a normal dependency on one of these can run kernel work.
pub const REACHES: [&str; 6] =
    ["solidcraft-kernel", "solidcraft-doc", "solidcraft-io", "solidcraft-engine", "solidcraft-engine-app", "solidcraft-ui-egui"];

/// Whether the path `p` ends in `segments` (`["thread", "spawn"]` matches `std::thread::spawn`).
fn ends_with(p: &syn::Path, segments: &[&str]) -> bool {
    let names: Vec<String> = p.segments.iter().map(|s| s.ident.to_string()).collect();
    names.len().checked_sub(segments.len()).and_then(|from| names.get(from..)).is_some_and(|tail| tail.iter().zip(segments).all(|(a, b)| a == b))
}

/// The call at the bottom of a chain of method calls (`a().b().c()` is `a()`).
fn chain_root(mut e: &syn::Expr) -> &syn::Expr {
    while let syn::Expr::MethodCall(m) = e {
        e = &m.receiver;
    }
    e
}

/// Whether `e` is a call of a builder of threads: `thread::Builder::new()`, `ThreadPoolBuilder::new()`.
fn builder_call(e: &syn::Expr) -> bool {
    matches!(e, syn::Expr::Call(c) if builds_threads(c))
}

/// Whether `c` is `thread::Builder::new()` or `ThreadPoolBuilder::new()`.
fn builds_threads(c: &syn::ExprCall) -> bool {
    matches!(&*c.func, syn::Expr::Path(p) if ends_with(&p.path, &["thread", "Builder", "new"]) || ends_with(&p.path, &["ThreadPoolBuilder", "new"]))
}

/// The thread starts on the default stack in a file: each function's first, with its line.
#[derive(Default)]
struct Finder {
    function: Vec<String>,
    /// The names the closures given to `std::thread::scope` call their scope.
    scopes: Vec<String>,
    /// The builder calls a `.stack_size(..)` sizes, by where they start.
    sized: BTreeSet<(usize, usize)>,
    /// Every builder call, by where it starts, with the function it is in.
    builders: Vec<((usize, usize), String)>,
    found: BTreeMap<String, usize>,
}

impl Finder {
    fn within(&mut self, name: String, f: impl FnOnce(&mut Self)) {
        self.function.push(name);
        f(self);
        self.function.pop();
    }
    fn here(&self) -> String {
        self.function.last().cloned().unwrap_or_else(|| "<item>".into())
    }
    fn note(&mut self, line: usize) {
        let name = self.here();
        let first = self.found.entry(name).or_insert(line);
        *first = (*first).min(line);
    }
}

fn at(e: &impl Spanned) -> (usize, usize) {
    let s = e.span().start();
    (s.line, s.column)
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
        if let syn::Expr::Path(p) = &*i.func {
            let p = &p.path;
            if ends_with(p, &["thread", "spawn"]) || ends_with(p, &["worker", "spawn"]) || ends_with(p, &["worker", "spawn_or_run"]) {
                self.note(at(i).0);
            }
            if builds_threads(i) {
                let here = self.here();
                self.builders.push((at(i), here));
            }
            if ends_with(p, &["thread", "scope"]) {
                // The scope the closure names is what its `.spawn(..)` calls start threads on.
                let named = i.args.iter().find_map(|a| match a {
                    syn::Expr::Closure(c) => c.inputs.first().and_then(|p| match p {
                        syn::Pat::Ident(id) => Some(id.ident.to_string()),
                        _ => None,
                    }),
                    _ => None,
                });
                if let Some(name) = named {
                    self.scopes.push(name);
                    visit::visit_expr_call(self, i);
                    self.scopes.pop();
                    return;
                }
            }
        }
        visit::visit_expr_call(self, i);
    }
    fn visit_expr_method_call(&mut self, i: &'ast syn::ExprMethodCall) {
        if i.method == "stack_size" {
            let root = chain_root(&i.receiver);
            if builder_call(root) {
                self.sized.insert(at(root));
            }
        }
        if i.method == "spawn"
            && let syn::Expr::Path(p) = &*i.receiver
            && p.path.get_ident().is_some_and(|id| self.scopes.iter().any(|s| id == s))
        {
            self.note(at(i).0);
        }
        visit::visit_expr_method_call(self, i);
    }
}

/// The functions of `source` that start a thread on the default stack, with the line of the first.
pub fn unsized_starts(source: &str) -> Result<BTreeMap<String, usize>, String> {
    let ast = syn::parse_file(source).map_err(|e| format!("cannot parse Rust source: {e}"))?;
    let mut f = Finder::default();
    f.visit_file(&ast);
    let Finder { sized, builders, mut found, .. } = f;
    for (start, function) in builders {
        if !sized.contains(&start) {
            let first = found.entry(function).or_insert(start.0);
            *first = (*first).min(start.0);
        }
    }
    Ok(found)
}

/// The allow list's entries.
fn allowed(text: &str) -> Result<BTreeSet<String>, String> {
    let mut out = BTreeSet::new();
    for (n, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let bad = || format!("{ALLOW}:{}: expected `<file>[:<function>]` or `<dir>/`, then why", n + 1);
        let (site, why) = line.split_once(' ').ok_or_else(bad)?;
        if why.trim().is_empty() {
            return Err(bad());
        }
        out.insert(site.to_string());
    }
    Ok(out)
}

/// The entry of `allow` that covers `site` (`<file>:<function>`), if any.
fn covering<'a>(site: &str, allow: &'a BTreeSet<String>) -> Option<&'a String> {
    let file = site.rsplit_once(':').map_or(site, |(f, _)| f);
    allow.iter().find(|a| *a == site || *a == file || (a.ends_with('/') && file.starts_with(a.as_str())))
}

/// What was found against the allow list.
fn grade(found: &BTreeMap<String, usize>, allow: &BTreeSet<String>) -> Result<String, String> {
    let mut errors = Vec::new();
    let mut used = BTreeSet::new();
    for (site, line) in found {
        match covering(site, allow) {
            Some(entry) => {
                used.insert(entry.clone());
            }
            None => {
                let file = site.rsplit_once(':').map_or(site.as_str(), |(f, _)| f);
                errors.push(format!(
                    "DEFAULT STACK: {file}:{line} ({site}): a thread on Rust's 2 MiB stack; if it can run kernel work (evaluate, preview, check, mesh, measure, name, save bodies, STEP), start it with `kernel_thread(name)` (crates/kernel par.rs, `solidcraft_engine::kernel::kernel_thread`), else list `{site}` in {ALLOW} with why"
                ));
            }
        }
    }
    for entry in allow {
        if !used.contains(entry) {
            errors.push(format!("{ALLOW}: `{entry}` starts no thread on the default stack now; remove its line"));
        }
    }
    if errors.is_empty() {
        Ok(format!("kernel-stacks: every thread that can run kernel work has the kernel's stack; {} listed entries do no kernel work", allow.len()))
    } else {
        errors.sort();
        Err(format!("{} problem(s):\n  {}", errors.len(), errors.join("\n  ")))
    }
}

/// Whether the crate whose manifest is `manifest` can run kernel work: it is the kernel, or it
/// depends (normally) on a crate of [`REACHES`].
fn reaches_kernel(manifest: &str) -> Result<bool, String> {
    let doc: toml::Table = manifest.parse().map_err(|e| format!("Cargo.toml: {e}"))?;
    let name = doc.get("package").and_then(|p| p.get("name")).and_then(toml::Value::as_str).unwrap_or_default();
    if name == "solidcraft-kernel" {
        return Ok(true);
    }
    let named = |table: &toml::Table| {
        table.iter().any(|(key, v)| {
            let package = v.get("package").and_then(toml::Value::as_str).unwrap_or(key);
            REACHES.contains(&package)
        })
    };
    let mut reaches = doc.get("dependencies").and_then(toml::Value::as_table).is_some_and(named);
    // `[target.'cfg(..)'.dependencies]` too.
    if let Some(targets) = doc.get("target").and_then(toml::Value::as_table) {
        reaches |= targets.values().filter_map(|t| t.get("dependencies").and_then(toml::Value::as_table)).any(named);
    }
    Ok(reaches)
}

pub fn run(root: &Path) -> Result<(), String> {
    println!("{}", check(root)?);
    Ok(())
}

/// The check's report, or what it fails on.
fn check(root: &Path) -> Result<String, String> {
    let mut files = Vec::new();
    for krate in app_crates(root)? {
        let manifest = root.join(&krate.dir).join("Cargo.toml");
        let text = std::fs::read_to_string(&manifest).map_err(|e| format!("{}: {e}", manifest.display()))?;
        if !reaches_kernel(&text).map_err(|e| format!("{}: {e}", krate.dir))? {
            continue;
        }
        for r in &krate.roots {
            module_files(&root.join(r), true, &mut files)?;
        }
    }
    let allow_text = std::fs::read_to_string(root.join(ALLOW)).map_err(|e| format!("{ALLOW}: {e}"))?;
    let allow = allowed(&allow_text)?;
    let mut found = BTreeMap::new();
    for file in &files {
        let rel = relative(root, file);
        let source = std::fs::read_to_string(file).map_err(|e| format!("{}: {e}", file.display()))?;
        for (function, line) in unsized_starts(&source).map_err(|e| format!("{}: {e}", file.display()))? {
            found.insert(format!("{rel}:{function}"), line);
        }
    }
    grade(&found, &allow)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A thread on the default stack is found in the function it starts in; one with the kernel's
    /// stack, or a stack of its own, is not; a test is skipped.
    #[test]
    fn a_thread_without_its_stack_is_found() {
        let source = r#"
            fn spawned() { std::thread::spawn(|| {}); }
            fn built() { let _ = std::thread::Builder::new().name("a".into()).spawn(|| {}); }
            fn sized() { let _ = std::thread::Builder::new().name("b".into()).stack_size(1 << 23).spawn(|| {}); }
            fn kernel() { let _ = kernel_thread("c").spawn(|| {}); }
            fn scoped() { std::thread::scope(|s| { s.spawn(|| {}); }); }
            fn kernel_scoped() { std::thread::scope(|s| { let _ = kernel_thread("d").spawn_scoped(s, || {}); }); }
            fn pool() { let _ = rayon::ThreadPoolBuilder::new().num_threads(2).build(); }
            fn sized_pool() { let _ = rayon::ThreadPoolBuilder::new().stack_size(1 << 23).build(); }
            fn worker() { let _ = crate::worker::spawn("e", || {}); }
            fn other_spawn(c: Command) { let _ = c.spawn(); }
            #[cfg(test)]
            mod tests { fn t() { std::thread::spawn(|| {}); } }
            #[test]
            fn also_a_test() { std::thread::spawn(|| {}); }
        "#;
        let found = unsized_starts(source).unwrap();
        assert_eq!(found.keys().map(String::as_str).collect::<Vec<_>>(), ["built", "pool", "scoped", "spawned", "worker"]);
        assert_eq!(found["spawned"], 2);
    }

    #[test]
    fn the_list_only_shrinks() {
        let found: BTreeMap<String, usize> = [("a/b.rs:listen".to_string(), 3), ("c/d.rs:read".to_string(), 4)].into();
        let allow = |t: &str| allowed(t).unwrap();
        assert!(grade(&found, &allow("a/b.rs:listen a socket\nc/ a folder of readers")).is_ok());
        assert!(grade(&found, &allow("a/b.rs a file of sockets\nc/d.rs:read a file")).is_ok());
        assert!(grade(&found, &allow("c/d.rs:read a file")).unwrap_err().contains("DEFAULT STACK: a/b.rs:3"));
        assert!(grade(&found, &allow("a/b.rs:listen x\nc/d.rs:read y\ne.rs:gone z")).unwrap_err().contains("remove its line"));
        assert!(allowed("a.rs:listen").is_err());
    }

    #[test]
    fn a_crate_reaches_the_kernel_through_its_dependencies() {
        assert!(reaches_kernel("[package]\nname = \"solidcraft-kernel\"\n").unwrap());
        assert!(reaches_kernel("[package]\nname = \"x\"\n[dependencies]\nsolidcraft-engine = { workspace = true }\n").unwrap());
        assert!(reaches_kernel("[package]\nname = \"x\"\n[dependencies]\nk = { package = \"solidcraft-doc\" }\n").unwrap());
        assert!(!reaches_kernel("[package]\nname = \"x\"\n[dependencies]\nserde = \"1\"\n[dev-dependencies]\nsolidcraft-engine = \"0\"\n").unwrap());
    }
}
