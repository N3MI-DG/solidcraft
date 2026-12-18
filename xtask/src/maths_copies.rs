//! `cargo xtask maths-copies`: an app crate defines no copy of the maths of scx's base crates
//! (one maths library: scx's base crates, [`crate::layers::SCX_BASE`], which any SolidCraft crate
//! may use; `xtask/scx-base.txt`, `docs/layers.md`). It fails when a non-test function or type in
//! an app crate (every workspace crate outside `solidcore/`, `vendor/` and `xtask`, as `cargo xtask
//! app-geometry` finds them, but the scx adapter ([`crate::layers::SCX_ADAPTER_PACKAGES`]), which may use any
//! scx crate and wraps scx items under their own names) has a name [`NAMES`] lists, unless
//! [`ALLOW`] names that definition. [`ALLOW`] holds today's copies and only shrinks: a listed
//! copy that is gone fails until its line goes. A wrapper, a function whose body (or a type whose
//! definition) names a path into scx or the scx adapter, is not a copy and is not graded; a
//! same-name item that is other maths is listed in [`NOT_COPIES`] with its reason (architecture
//! audit c13, 7.4). Methods and copies under other names: `cargo xtask maths-signatures`.
//!
//! [`NAMES`] lines are `<name> <scx home>`: the name a copy goes by and the scx item it copies, as
//! `<path under ../scx/crates>:<item>`. Each home must be in a base crate and define that item, so
//! the list can't name maths scx's base crates don't have. A copy under another name (`det3` for
//! `triple_product`) gets its own line. It is by name: a copy renamed past the list is not caught,
//! and `cargo xtask app-geometry` still counts its maths.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use syn::visit::{self, Visit};

use crate::app_geometry::{AppCrate, app_crates};
use crate::mesh_decisions::{module_files, relative, test_only};

pub const NAMES: &str = "xtask/maths-names.txt";
pub const ALLOW: &str = "xtask/maths-copies.txt";
/// Where the homes in [`NAMES`] are, relative to the workspace root: scx's crates.
pub const SCX_CRATES: &str = "../scx/crates";
/// Definitions named or shaped like scx maths that are other maths (a same-name collision, a
/// command), one a line: `<path>:<scope> <reason>`. Both this check and `cargo xtask
/// maths-signatures` pass what it lists (architecture audit c13, 7.4).
pub const NOT_COPIES: &str = "xtask/maths-not-copies.txt";

/// The sites [`NOT_COPIES`] lists: sorted, each once, each with its reason.
pub(crate) fn not_copies(text: &str) -> Result<Vec<&str>, String> {
    Ok(crate::kernel_cases::known_failing(text).map_err(|e| format!("{NOT_COPIES}: {e}"))?.into_iter().map(|(s, _)| s).collect())
}

/// Whether a path's first segment reaches scx: an `scx_*` crate or the scx adapter's packages.
fn scx_root(first: &str) -> bool {
    first.starts_with("scx_") || first == "solidcraft_kernel" || first == "solidcraft_kernel_services"
}

/// The names a file's `use` items bring in from scx ([`scx_root`]): each leaf, or its rename, and
/// the rename of a crate root (`use solidcraft_kernel as kernel`).
pub(crate) fn scx_uses(file: &syn::File) -> BTreeSet<String> {
    fn walk(tree: &syn::UseTree, from_scx: bool, out: &mut BTreeSet<String>) {
        match tree {
            syn::UseTree::Path(p) => walk(&p.tree, from_scx || scx_root(&p.ident.to_string()), out),
            syn::UseTree::Name(n) if from_scx => {
                out.insert(n.ident.to_string());
            }
            syn::UseTree::Rename(r) if from_scx || scx_root(&r.ident.to_string()) => {
                out.insert(r.rename.to_string());
            }
            syn::UseTree::Group(g) => g.items.iter().for_each(|t| walk(t, from_scx, out)),
            _ => {}
        }
    }
    struct Uses(BTreeSet<String>);
    impl<'ast> Visit<'ast> for Uses {
        fn visit_item_use(&mut self, u: &'ast syn::ItemUse) {
            walk(&u.tree, false, &mut self.0);
        }
    }
    let mut u = Uses(BTreeSet::new());
    u.visit_file(file);
    u.0
}

/// Whether `node` names a path into scx ([`scx_root`]) or one of the file's scx `uses`: a wrapper
/// that calls its scx home, not a copy of it.
pub(crate) fn calls_scx<'ast, T: ScxVisitable<'ast>>(node: &'ast T, uses: &BTreeSet<String>) -> bool {
    struct V<'u> {
        uses: &'u BTreeSet<String>,
        hit: bool,
    }
    impl<'ast> Visit<'ast> for V<'_> {
        fn visit_path(&mut self, p: &'ast syn::Path) {
            if let Some(first) = p.segments.first() {
                let id = first.ident.to_string();
                if scx_root(&id) || self.uses.contains(&id) {
                    self.hit = true;
                }
            }
            visit::visit_path(self, p);
        }
        fn visit_macro(&mut self, m: &'ast syn::Macro) {
            // A macro's arguments are tokens: look for a path in them.
            let tokens = m.tokens.to_string();
            if tokens.split(|c: char| !(c.is_alphanumeric() || c == '_')).any(|w| scx_root(w) || self.uses.contains(w)) {
                self.hit = true;
            }
            visit::visit_macro(self, m);
        }
    }
    let mut v = V { uses, hit: false };
    node.visit_with(&mut v);
    v.hit
}

/// What [`calls_scx`] reads: a function body or a type definition.
pub(crate) trait ScxVisitable<'ast> {
    fn visit_with<V: Visit<'ast>>(&'ast self, v: &mut V);
}
impl<'ast> ScxVisitable<'ast> for syn::Block {
    fn visit_with<V: Visit<'ast>>(&'ast self, v: &mut V) {
        v.visit_block(self);
    }
}
impl<'ast> ScxVisitable<'ast> for syn::Item {
    fn visit_with<V: Visit<'ast>>(&'ast self, v: &mut V) {
        v.visit_item(self);
    }
}

/// `(name, home file, home item)` from the names list, and errors for malformed lines.
fn parse_names(text: &str) -> Result<Vec<(&str, &str, &str)>, String> {
    let mut out = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let mut it = line.split_whitespace();
        let (Some(name), Some(home), None) = (it.next(), it.next(), it.next()) else {
            return Err(format!("{NAMES}:{}: expected `<name> <file under {SCX_CRATES}>:<item>`", n + 1));
        };
        let Some((file, item)) = home.rsplit_once(':') else {
            return Err(format!("{NAMES}:{}: `{home}` is not `<file>:<item>`", n + 1));
        };
        out.push((name, file, item));
    }
    Ok(out)
}

/// The names of the functions and types `source` defines outside test code, with their lines. A
/// wrapper is left out: a function whose body, or a type whose definition, calls or holds its scx
/// home ([`calls_scx`]; architecture audit c13, 7.4).
fn defined(source: &str) -> Result<Vec<(String, usize)>, String> {
    struct Defs<'u> {
        uses: &'u BTreeSet<String>,
        out: Vec<(String, usize)>,
    }
    impl Defs<'_> {
        fn add(&mut self, ident: &syn::Ident) {
            self.out.push((ident.to_string(), ident.span().start().line));
        }
        fn add_unless_wrapper(&mut self, ident: &syn::Ident, item: syn::Item) {
            if !calls_scx(&item, self.uses) {
                self.add(ident);
            }
        }
    }
    impl<'ast> Visit<'ast> for Defs<'_> {
        fn visit_item_mod(&mut self, i: &'ast syn::ItemMod) {
            if !test_only(&i.attrs) {
                visit::visit_item_mod(self, i);
            }
        }
        fn visit_item_impl(&mut self, i: &'ast syn::ItemImpl) {
            // Methods are a type's own vocabulary (`dot`, `hull`); free functions and types are graded.
            let _ = i;
        }
        fn visit_item_fn(&mut self, i: &'ast syn::ItemFn) {
            if !test_only(&i.attrs) {
                if !calls_scx(&*i.block, self.uses) {
                    self.add(&i.sig.ident);
                }
                visit::visit_item_fn(self, i);
            }
        }
        fn visit_item_struct(&mut self, i: &'ast syn::ItemStruct) {
            if !test_only(&i.attrs) {
                self.add_unless_wrapper(&i.ident, syn::Item::Struct(i.clone()));
            }
        }
        fn visit_item_enum(&mut self, i: &'ast syn::ItemEnum) {
            if !test_only(&i.attrs) {
                self.add_unless_wrapper(&i.ident, syn::Item::Enum(i.clone()));
            }
        }
        fn visit_item_type(&mut self, i: &'ast syn::ItemType) {
            if !test_only(&i.attrs) {
                self.add_unless_wrapper(&i.ident, syn::Item::Type(i.clone()));
            }
        }
        fn visit_item_trait(&mut self, i: &'ast syn::ItemTrait) {
            if !test_only(&i.attrs) {
                self.add(&i.ident);
            }
        }
    }
    let ast = syn::parse_file(source).map_err(|e| format!("cannot parse Rust source: {e}"))?;
    let uses = scx_uses(&ast);
    let mut d = Defs { uses: &uses, out: Vec::new() };
    d.visit_file(&ast);
    Ok(d.out)
}

/// Every definition in the app crates whose name `names` holds: `<file>:<name>` with its line.
fn copies(root: &Path, crates: &[AppCrate], names: &BTreeSet<&str>) -> Result<BTreeMap<String, usize>, String> {
    let mut files = Vec::new();
    for c in crates {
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
        for (name, line) in defined(&source).map_err(|e| format!("{rel}: {e}"))? {
            if names.contains(name.as_str()) {
                out.entry(format!("{rel}:{name}")).or_insert(line);
            }
        }
    }
    Ok(out)
}

/// Whether `source` defines `item` as a function or type (any visibility, test code included, and
/// a method too: [`NAMES`] says which item is meant).
fn defines(source: &str, item: &str) -> bool {
    ["fn", "struct", "enum", "type", "trait"].iter().any(|kw| {
        let pat = format!("{kw} {item}");
        source.match_indices(&pat).any(|(i, _)| {
            let after = source[i + pat.len()..].chars().next();
            let before = source[..i].chars().next_back();
            !after.is_some_and(|c| c.is_alphanumeric() || c == '_') && !before.is_some_and(|c| c.is_alphanumeric() || c == '_')
        })
    })
}

/// The gate on what was found: every copy must be in `allow`, every line of `allow` must still be
/// a copy, and every home in `names` must be in one of scx's base crates and define its item
/// (`home` reads a file under [`SCX_CRATES`]).
fn grade(names: &str, allow: &str, found: &BTreeMap<String, usize>, home: impl Fn(&str) -> Option<String>) -> Result<String, String> {
    let names = parse_names(names)?;
    let mut errors = Vec::new();
    for (name, file, item) in &names {
        let krate = file.split('/').next().unwrap_or_default();
        if !crate::layers::SCX_BASE.contains(&krate) {
            errors.push(format!("{NAMES}: {name}: {SCX_CRATES}/{file} is not in one of scx's base crates (SCX_BASE)"));
            continue;
        }
        match home(file) {
            Some(src) if defines(&src, item) => {}
            Some(_) => errors.push(format!("{NAMES}: {name}: {SCX_CRATES}/{file} defines no `{item}`")),
            None => errors.push(format!("{NAMES}: {name}: {SCX_CRATES}/{file} does not exist")),
        }
    }
    let homes: BTreeMap<&str, String> = names.iter().map(|(n, f, i)| (*n, format!("{f}:{i}"))).collect();
    let listed = crate::kernel_cases::known_failing(allow).map_err(|e| format!("{ALLOW}: {e}"))?;
    for (site, line) in found {
        if !listed.iter().any(|(s, _)| s == site) {
            let name = site.rsplit(':').next().unwrap_or(site);
            let file = site.rsplit_once(':').map_or(site.as_str(), |(f, _)| f);
            errors.push(format!(
                "COPY: {file}:{line} defines `{name}`, a copy of scx's {}: call that instead (one maths library, scx's base crates)",
                homes.get(name).map_or("base maths", String::as_str)
            ));
        }
    }
    for (site, _) in &listed {
        if !found.contains_key(*site) {
            errors.push(format!("{ALLOW}: `{site}` is gone; remove its line"));
        }
    }
    if errors.is_empty() {
        Ok(format!("maths-copies: {} known copies of {} scx base names; no new ones", listed.len(), names.len()))
    } else {
        errors.sort();
        Err(format!("{} problem(s):\n  {}", errors.len(), errors.join("\n  ")))
    }
}

/// `cargo xtask maths-copies [--print]`: `--print` writes today's copies in [`ALLOW`]'s format.
pub fn run(root: &Path, args: &[&str]) -> Result<(), String> {
    let print = match args {
        [] => false,
        ["--print"] => true,
        _ => return Err("usage: cargo xtask maths-copies [--print]".into()),
    };
    let names_text = std::fs::read_to_string(root.join(NAMES)).map_err(|e| format!("{NAMES}: {e}"))?;
    let names = parse_names(&names_text)?;
    let set: BTreeSet<&str> = names.iter().map(|(n, _, _)| *n).collect();
    let crates: Vec<AppCrate> = app_crates(root)?.into_iter().filter(|c| !crate::layers::SCX_ADAPTER_PACKAGES.contains(&c.dir.as_str())).collect();
    let not_text = std::fs::read_to_string(root.join(NOT_COPIES)).map_err(|e| format!("{NOT_COPIES}: {e}"))?;
    let not = not_copies(&not_text)?;
    let found: BTreeMap<String, usize> = copies(root, &crates, &set)?.into_iter().filter(|(s, _)| !not.contains(&s.as_str())).collect();
    if print {
        for site in found.keys() {
            let name = site.rsplit(':').next().unwrap_or(site);
            let home = names.iter().find(|(n, _, _)| *n == name).map(|(_, f, i)| format!("{f}:{i}")).unwrap_or_default();
            println!("{site} named like {home}");
        }
        return Ok(());
    }
    let allow = std::fs::read_to_string(root.join(ALLOW)).map_err(|e| format!("{ALLOW}: {e}"))?;
    let home = |file: &str| std::fs::read_to_string(root.join(SCX_CRATES).join(file)).ok();
    println!("{}", grade(&names_text, &allow, &found, home)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const NAMES_TXT: &str = "# names\nIvl scx-num/src/interval.rs:Ivl\ndet3 scx-num/src/vector3d.rs:triple_product\n";

    fn home(file: &str) -> Option<String> {
        match file {
            "scx-num/src/interval.rs" => Some("pub struct Ivl { lo: f64 }".into()),
            "scx-num/src/vector3d.rs" => Some("impl Vec3 { pub fn triple_product(self, b: Self, c: Self) -> f64 }".into()),
            "scx-boolean/src/lib.rs" => Some("pub fn triple_product() {}".into()),
            _ => None,
        }
    }

    fn found(sites: &[&str]) -> BTreeMap<String, usize> {
        sites.iter().map(|s| (s.to_string(), 7)).collect()
    }

    #[test]
    fn definitions_outside_tests_and_impls_are_found() {
        let d = defined(
            "pub struct Ivl; fn det3() {} impl V { fn dot(&self) {} } mod m { pub type Rigid2 = (); } \
             #[cfg(test)] mod tests { fn circumcircle() {} } #[test] fn closest_on_triangle() {}",
        )
        .unwrap();
        let names: Vec<&str> = d.iter().map(|(n, _)| n.as_str()).collect();
        assert_eq!(names, ["Ivl", "det3", "Rigid2"]);
    }

    /// Audit c13 2.29 and 2.31: wrappers that call the scx adapter (through a `use` rename, or by
    /// path) are not copies; a copy beside them still is.
    #[test]
    fn a_wrapper_is_not_a_copy() {
        let d = defined(
            "use solidcraft_kernel as kernel;\n\
             pub fn rational_rim_gap(a: &[f64]) -> f64 { kernel::rational_rim_gap(a) }\n\
             pub fn coons(r: &Rims) -> Grid { solidcraft_kernel_services::form_fill::coons(r) }\n\
             pub struct Ivl(scx_num::interval::Ivl);\n\
             pub fn det3(a: V, b: V, c: V) -> f64 { a.x * (b.y * c.z - b.z * c.y) }",
        )
        .unwrap();
        let names: Vec<&str> = d.iter().map(|(n, _)| n.as_str()).collect();
        assert_eq!(names, ["det3"]);
    }

    #[test]
    fn not_copies_need_a_reason_and_order() {
        assert_eq!(not_copies("# c\na.rs:x other maths\nb.rs:y other\n").unwrap(), ["a.rs:x", "b.rs:y"]);
        assert!(not_copies("a.rs:x\n").is_err());
        assert!(not_copies("b.rs:y r\na.rs:x r\n").is_err());
    }

    #[test]
    fn a_new_copy_fails_and_a_listed_one_passes() {
        let e = grade(NAMES_TXT, "", &found(&["crates/math/src/interval.rs:Ivl"]), home).unwrap_err();
        assert!(e.contains("COPY: crates/math/src/interval.rs:7 defines `Ivl`") && e.contains("scx-num/src/interval.rs:Ivl"), "{e}");
        let allow = "crates/math/src/interval.rs:Ivl copies the kernel's Ivl\n";
        assert!(grade(NAMES_TXT, allow, &found(&["crates/math/src/interval.rs:Ivl"]), home).is_ok());
    }

    #[test]
    fn a_gone_copy_must_leave_the_list() {
        let allow = "crates/math/src/interval.rs:Ivl copies the kernel's Ivl\n";
        let e = grade(NAMES_TXT, allow, &found(&[]), home).unwrap_err();
        assert!(e.contains("is gone; remove its line"), "{e}");
    }

    /// Every home is in one of scx's base crates and defines its item.
    #[test]
    fn every_name_has_a_real_home() {
        let e = grade("x scx-num/src/vector3d.rs:nope\n", "", &found(&[]), home).unwrap_err();
        assert!(e.contains("defines no `nope`"), "{e}");
        let e = grade("x scx-num/src/missing.rs:y\n", "", &found(&[]), home).unwrap_err();
        assert!(e.contains("does not exist"), "{e}");
        let e = grade("x scx-boolean/src/lib.rs:triple_product\n", "", &found(&[]), home).unwrap_err();
        assert!(e.contains("not in one of scx's base crates"), "{e}");
        assert!(!defines("fn triple_products()", "triple_product"));
        assert!(parse_names("Ivl\n").is_err());
    }

    /// The workspace's app crates define no copy of scx's base maths beyond those listed.
    ///
    /// Test change: the gate's one maths library is scx's base crates (owner ruling 2026-12-09),
    /// not solidcore's, which is out of the record-free build; `xtask/maths-names.txt` names scx
    /// homes and `xtask/maths-copies.txt` lists today's copies of them.
    #[test]
    fn the_workspace_has_no_new_maths_copies() {
        run(Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap(), &[]).unwrap();
    }
}
