//! `cargo xtask maths-signatures [--print]`: an app crate defines no function or method with the
//! signature of one in scx's base crates (one maths library: scx's base crates,
//! [`crate::layers::SCX_BASE`]), under the name scx gives it. It closes the hole `cargo xtask
//! maths-copies` leaves (architecture audit c13, 7.3): that check matches a fixed list of names on
//! free functions and types, so a method (`MirrorPlane::reflect`) or a copy whose name is not on
//! the list went through.
//!
//! The index: every non-test function and method (inherent or trait impl, any visibility: scx's
//! own private copy of the maths is still the maths scx has) in the module trees of scx's base
//! crates under [`crate::maths_copies::SCX_CRATES`], keyed by its [`Sig`]: the name, the receiver
//! (`self` whatever its type), and the argument and return types normalised by [`norm`]
//! (`Vec3`, `Point3`, `[f64; 3]` and the like are `V3`; `Option` and `Result` are `Opt`; references
//! and lifetimes go). Only keys with a point or vector in them count ([`geometric`]), and not the
//! names every type has ([`VOCABULARY`]).
//!
//! An app function or method (the crates `cargo xtask maths-copies` grades: every app crate but
//! the scx adapter) is a copy when its key is in the index and its body
//! - computes something: a binary operator, a call or a method call (a getter or a struct literal
//!   is the type's vocabulary, not maths);
//! - does not call its scx home: a body that names a path into an `scx_*` crate,
//!   `solidcraft_kernel` or `solidcraft_kernel_services` (directly, or through a `use` of one) is a
//!   wrapper and passes ([`crate::maths_copies::calls_scx`]).
//!
//! [`ALLOW`] holds today's copies (seeded 2026-12-18) and only shrinks: a copy it does not list
//! fails, and a listed copy that is gone fails until its line goes. A same-signature function that
//! is not the same maths goes in [`crate::maths_copies::NOT_COPIES`] with its reason, the list
//! both checks read.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use syn::visit::{self, Visit};

use crate::app_geometry::{AppCrate, app_crates};
use crate::maths_copies::{SCX_CRATES, calls_scx, not_copies, scx_uses};
use crate::mesh_decisions::{module_files, relative, test_only};

pub const ALLOW: &str = "xtask/maths-signatures.txt";

/// Names that are every type's vocabulary (constructors, conversions, operators, std traits):
/// sharing one with scx says nothing about the maths behind it.
const VOCABULARY: &[&str] = &[
    "new",
    "default",
    "from",
    "into",
    "try_from",
    "fmt",
    "clone",
    "eq",
    "ne",
    "partial_cmp",
    "cmp",
    "hash",
    "deref",
    "deref_mut",
    "as_ref",
    "as_mut",
    "borrow",
    "drop",
    "index",
    "index_mut",
    "add",
    "sub",
    "mul",
    "div",
    "neg",
    "rem",
    "add_assign",
    "sub_assign",
    "mul_assign",
    "div_assign",
    "from_str",
    "to_string",
    "next",
    "len",
    "is_empty",
    "iter",
    "visit",
    "fold",
    "serialize",
    "deserialize",
    "zero",
    "one",
    "identity",
];

/// A normalised signature: `name(self,V3)->V3`.
pub type Sig = String;

/// A type with the spelling of the copy taken out: `&'a Point3`, `Vec3` and `[f64; 3]` are all
/// `V3`; `Option<T>` and `Result<T, E>` are `Opt<T>`; `Box`, `Rc`, `Arc` and `Cow` are what they
/// hold; `Vec<T>` and `[T]` are `[T]`.
pub fn norm(ty: &syn::Type) -> String {
    match ty {
        syn::Type::Reference(r) => norm(&r.elem),
        syn::Type::Paren(p) => norm(&p.elem),
        syn::Type::Group(g) => norm(&g.elem),
        syn::Type::Ptr(p) => norm(&p.elem),
        syn::Type::Slice(s) => format!("[{}]", norm(&s.elem)),
        syn::Type::Array(a) => {
            let elem = norm(&a.elem);
            let len = match &a.len {
                syn::Expr::Lit(syn::ExprLit { lit: syn::Lit::Int(n), .. }) => n.base10_digits().to_owned(),
                _ => "N".to_owned(),
            };
            match (elem.as_str(), len.as_str()) {
                ("f64", "3") => "V3".to_owned(),
                ("f64", "2") => "V2".to_owned(),
                _ => format!("[{elem};{len}]"),
            }
        }
        syn::Type::Tuple(t) => format!("({})", t.elems.iter().map(norm).collect::<Vec<_>>().join(",")),
        syn::Type::ImplTrait(_) | syn::Type::TraitObject(_) => "dyn".to_owned(),
        syn::Type::Path(p) => {
            let Some(last) = p.path.segments.last() else { return "_".to_owned() };
            let args: Vec<String> = match &last.arguments {
                syn::PathArguments::AngleBracketed(a) => a
                    .args
                    .iter()
                    .filter_map(|g| match g {
                        syn::GenericArgument::Type(t) => Some(norm(t)),
                        _ => None,
                    })
                    .collect(),
                _ => Vec::new(),
            };
            let id = last.ident.to_string();
            match id.as_str() {
                "Vec3" | "Point3" | "Vector3" | "DVec3" | "V3" | "Point3d" | "Vec3d" | "Dir3" | "UnitVec3" | "UnitVector3" => "V3".to_owned(),
                "Vec2" | "Point2" | "Vector2" | "DVec2" | "V2" | "Point2d" | "Vec2d" | "Dir2" | "UnitVec2" | "UnitVector2" => "V2".to_owned(),
                "f64" | "f32" => "f64".to_owned(),
                "Option" | "Result" => format!("Opt<{}>", args.first().map_or("_", String::as_str)),
                "Box" | "Rc" | "Arc" | "Cow" => args.into_iter().next().unwrap_or(id),
                "Vec" => format!("[{}]", args.first().map_or("_", String::as_str)),
                _ if args.is_empty() => id,
                _ => format!("{id}<{}>", args.join(",")),
            }
        }
        _ => "_".to_owned(),
    }
}

/// The key of a signature: its name, `self` for a receiver, the normalised argument types and
/// the normalised return type (`()` when there is none).
pub fn sig(s: &syn::Signature) -> Sig {
    let args: Vec<String> = s
        .inputs
        .iter()
        .map(|a| match a {
            syn::FnArg::Receiver(_) => "self".to_owned(),
            syn::FnArg::Typed(t) => norm(&t.ty),
        })
        .collect();
    let ret = match &s.output {
        syn::ReturnType::Default => "()".to_owned(),
        syn::ReturnType::Type(_, t) => norm(t),
    };
    format!("{}({})->{ret}", s.ident, args.join(","))
}

/// Whether a key takes or gives a point or vector (`V2`, `V3`): without one a shared signature
/// (`check(self)->bool`, `clear(self)->()`) is vocabulary, not geometry.
fn geometric(sig: &str) -> bool {
    sig.split(|c: char| !c.is_alphanumeric()).any(|w| w == "V2" || w == "V3")
}

/// Whether a body computes: it holds a binary operator, a call or a method call (not only a field
/// read or a struct literal).
fn computes(block: &syn::Block) -> bool {
    struct V(bool);
    impl<'ast> Visit<'ast> for V {
        fn visit_expr_binary(&mut self, _: &'ast syn::ExprBinary) {
            self.0 = true;
        }
        fn visit_expr_call(&mut self, _: &'ast syn::ExprCall) {
            self.0 = true;
        }
        fn visit_expr_method_call(&mut self, _: &'ast syn::ExprMethodCall) {
            self.0 = true;
        }
    }
    let mut v = V(false);
    v.visit_block(block);
    v.0
}

/// One function or method found in a file: its scope (`Type::name`, inline modules joined by
/// `::`), its line, its key, and whether its body computes without calling scx.
struct Item {
    scope: String,
    line: usize,
    sig: Sig,
    own_maths: bool,
}

/// The non-test functions and methods of `source`.
fn items(source: &str) -> Result<Vec<Item>, String> {
    struct Items<'u> {
        uses: &'u BTreeSet<String>,
        scope: Vec<String>,
        out: Vec<Item>,
    }
    impl Items<'_> {
        fn add(&mut self, s: &syn::Signature, block: &syn::Block) {
            let mut scope = self.scope.clone();
            scope.push(s.ident.to_string());
            let own_maths = computes(block) && !calls_scx(block, self.uses);
            self.out.push(Item { scope: scope.join("::"), line: s.ident.span().start().line, sig: sig(s), own_maths });
        }
    }
    impl<'ast> Visit<'ast> for Items<'_> {
        fn visit_item_mod(&mut self, i: &'ast syn::ItemMod) {
            if !test_only(&i.attrs) {
                self.scope.push(i.ident.to_string());
                visit::visit_item_mod(self, i);
                self.scope.pop();
            }
        }
        fn visit_item_fn(&mut self, i: &'ast syn::ItemFn) {
            if !test_only(&i.attrs) {
                self.add(&i.sig, &i.block);
            }
        }
        fn visit_item_impl(&mut self, i: &'ast syn::ItemImpl) {
            if test_only(&i.attrs) {
                return;
            }
            self.scope.push(crate::mesh_decisions::type_name(&i.self_ty));
            for item in &i.items {
                if let syn::ImplItem::Fn(f) = item
                    && !test_only(&f.attrs)
                {
                    self.add(&f.sig, &f.block);
                }
            }
            self.scope.pop();
        }
        fn visit_item_trait(&mut self, i: &'ast syn::ItemTrait) {
            if test_only(&i.attrs) {
                return;
            }
            self.scope.push(i.ident.to_string());
            for item in &i.items {
                if let syn::TraitItem::Fn(f) = item
                    && let Some(block) = &f.default
                    && !test_only(&f.attrs)
                {
                    self.add(&f.sig, block);
                }
            }
            self.scope.pop();
        }
    }
    let ast = syn::parse_file(source).map_err(|e| format!("cannot parse Rust source: {e}"))?;
    let uses = scx_uses(&ast);
    let mut v = Items { uses: &uses, scope: Vec::new(), out: Vec::new() };
    v.visit_file(&ast);
    Ok(v.out)
}

/// The index of scx's base crates under `scx`: each key with its homes, `<crate>/src/<file>:<scope>`.
fn index(scx: &Path) -> Result<BTreeMap<Sig, Vec<String>>, String> {
    let mut out: BTreeMap<Sig, Vec<String>> = BTreeMap::new();
    for krate in crate::layers::SCX_BASE {
        let lib = scx.join(krate).join("src/lib.rs");
        if !lib.exists() {
            return Err(format!("{}: missing (scx's base crate {krate}; is ../scx checked out?)", lib.display()));
        }
        let mut files = Vec::new();
        module_files(&lib, true, &mut files)?;
        files.sort();
        files.dedup();
        for path in files {
            let rel = relative(scx, &path);
            let source = std::fs::read_to_string(&path).map_err(|e| format!("{rel}: {e}"))?;
            for it in items(&source).map_err(|e| format!("{rel}: {e}"))? {
                let name = it.sig.split('(').next().unwrap_or_default();
                if !VOCABULARY.contains(&name) && geometric(&it.sig) {
                    out.entry(it.sig).or_default().push(format!("{rel}:{}", it.scope));
                }
            }
        }
    }
    Ok(out)
}

/// Every app function or method with a key in `index` whose body is its own maths: `<file>:<scope>`
/// with its line and the scx home it matches.
fn copies(root: &Path, crates: &[AppCrate], index: &BTreeMap<Sig, Vec<String>>) -> Result<BTreeMap<String, (usize, String)>, String> {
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
        for it in items(&source).map_err(|e| format!("{rel}: {e}"))? {
            if let (true, Some(homes)) = (it.own_maths, index.get(&it.sig)) {
                out.entry(format!("{rel}:{}", it.scope)).or_insert((it.line, homes[0].clone()));
            }
        }
    }
    Ok(out)
}

/// The gate: every copy found is in `allow` or `not_copies`, and every line of `allow` is still a
/// copy.
fn grade(allow: &str, not: &str, found: &BTreeMap<String, (usize, String)>) -> Result<String, String> {
    let listed = crate::kernel_cases::known_failing(allow).map_err(|e| format!("{ALLOW}: {e}"))?;
    let not = not_copies(not)?;
    let mut errors = Vec::new();
    let mut excused = 0;
    for (site, (line, home)) in found {
        if not.iter().any(|n| n == site) {
            excused += 1;
        } else if !listed.iter().any(|(s, _)| s == site) {
            let (file, scope) = site.split_once(':').unwrap_or((site, site));
            errors.push(format!(
                "COPY: {file}:{line} `{scope}` has the signature of scx's {home} and computes it itself: call scx \
                 (one maths library, scx's base crates), or, if it is other maths, list it in {} with the reason",
                crate::maths_copies::NOT_COPIES
            ));
        }
    }
    for (site, _) in &listed {
        if !found.contains_key(*site) || not.iter().any(|n| n == site) {
            errors.push(format!("{ALLOW}: `{site}` is gone (or not a copy); remove its line"));
        }
    }
    if errors.is_empty() {
        Ok(format!("maths-signatures: {} known copies by signature ({excused} listed as not copies); no new ones", listed.len()))
    } else {
        errors.sort();
        Err(format!("{} problem(s):\n  {}", errors.len(), errors.join("\n  ")))
    }
}

/// `cargo xtask maths-signatures [--print]`: `--print` writes today's copies in [`ALLOW`]'s format.
pub fn run(root: &Path, args: &[&str]) -> Result<(), String> {
    let print = match args {
        [] => false,
        ["--print"] => true,
        _ => return Err("usage: cargo xtask maths-signatures [--print]".into()),
    };
    let index = index(&root.join(SCX_CRATES))?;
    let crates: Vec<AppCrate> = app_crates(root)?.into_iter().filter(|c| !crate::layers::SCX_ADAPTER_PACKAGES.contains(&c.dir.as_str())).collect();
    let found = copies(root, &crates, &index)?;
    let not = std::fs::read_to_string(root.join(crate::maths_copies::NOT_COPIES)).map_err(|e| format!("{}: {e}", crate::maths_copies::NOT_COPIES))?;
    if print {
        let not = not_copies(&not)?;
        for (site, (_, home)) in found.iter().filter(|(s, _)| !not.contains(&s.as_str())) {
            println!("{site} signature of {home}");
        }
        return Ok(());
    }
    let allow = std::fs::read_to_string(root.join(ALLOW)).map_err(|e| format!("{ALLOW}: {e}"))?;
    println!("{}", grade(&allow, &not, &found)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// scx's `matching.rs` reflection and `cylinder_circle.rs` height, as the index reads them.
    const SCX: &str = "impl Mirror { fn reflect(&self, v: Vec3) -> Vec3 { v - self.n * (2.0 * self.n.dot(v)) } }\n\
                       impl CylinderCircle { pub fn height(&self, p: Point3) -> f64 { self.axis.dot(p - self.origin) } }";

    fn index_of(src: &str) -> BTreeMap<Sig, Vec<String>> {
        let mut out: BTreeMap<Sig, Vec<String>> = BTreeMap::new();
        for it in items(src).unwrap() {
            out.entry(it.sig).or_default().push(format!("scx-x/src/lib.rs:{}", it.scope));
        }
        out
    }

    fn found_in(src: &str) -> BTreeMap<String, (usize, String)> {
        let index = index_of(SCX);
        items(src)
            .unwrap()
            .into_iter()
            .filter(|it| it.own_maths)
            .filter_map(|it| index.get(&it.sig).map(|h| (format!("crates/math/src/symmetry.rs:{}", it.scope), (it.line, h[0].clone()))))
            .collect()
    }

    #[test]
    fn signatures_normalise_the_spelling_away() {
        let a: syn::Signature = syn::parse_str("fn reflect(&self, p: &'a Point3) -> Option<[f64; 3]>").unwrap();
        let b: syn::Signature = syn::parse_str("fn reflect(self, p: Vec3) -> Result<DVec3, Error>").unwrap();
        assert_eq!(sig(&a), "reflect(self,V3)->Opt<V3>");
        assert_eq!(sig(&a), sig(&b));
        let c: syn::Signature = syn::parse_str("fn reflect(p: Vec3) -> Vec3").unwrap();
        assert_ne!(sig(&a), sig(&c), "a free function is not a method");
    }

    /// c13's `crates/math/src/symmetry.rs`: `MirrorPlane::reflect` and `::height` passed
    /// maths-copies (methods were not graded); by signature both are caught.
    #[test]
    fn mirror_plane_reflect_is_caught() {
        let c13 = "pub struct MirrorPlane { normal: Vec3, offset: f64 }\n\
                   impl MirrorPlane {\n\
                       pub fn normal(&self) -> Vec3 { self.normal }\n\
                       pub fn height(&self, p: Vec3) -> f64 { self.normal.dot(p) - self.offset }\n\
                       pub fn reflect(&self, p: Vec3) -> Vec3 { p - self.normal * (2.0 * self.height(p)) }\n\
                   }";
        let found = found_in(c13);
        assert_eq!(
            found.keys().collect::<Vec<_>>(),
            ["crates/math/src/symmetry.rs:MirrorPlane::height", "crates/math/src/symmetry.rs:MirrorPlane::reflect"]
        );
        let e = grade("", "", &found).unwrap_err();
        assert!(
            e.contains("COPY: crates/math/src/symmetry.rs:5 `MirrorPlane::reflect` has the signature of scx's scx-x/src/lib.rs:Mirror::reflect"),
            "{e}"
        );
        let allow = "crates/math/src/symmetry.rs:MirrorPlane::height seeded\ncrates/math/src/symmetry.rs:MirrorPlane::reflect seeded\n";
        assert!(grade(allow, "", &found).is_ok());
        let e = grade(allow, "", &found_in("")).unwrap_err();
        assert!(e.contains("`crates/math/src/symmetry.rs:MirrorPlane::reflect` is gone"), "{e}");
    }

    /// The same method calling scx (through a `use`, or by path) is a wrapper and passes.
    #[test]
    fn a_wrapper_that_calls_scx_passes() {
        let wrapper = "use scx_num::math::Affine;\n\
                       impl MirrorPlane {\n\
                           pub fn reflect(&self, p: Vec3) -> Vec3 { Affine::reflection(self.origin, self.normal).unwrap().apply(p) }\n\
                           pub fn height(&self, p: Vec3) -> f64 { scx_algo::geom::plane::Plane::new(self.o, self.n).distance_to(p) }\n\
                       }";
        assert!(found_in(wrapper).is_empty());
        assert!(grade("", "", &found_in(wrapper)).is_ok());
    }

    #[test]
    fn a_listed_collision_is_not_a_copy() {
        let found = found_in("impl Cam { fn height(&self, p: Vec3) -> f64 { p.z - self.floor } }");
        assert_eq!(found.len(), 1);
        assert!(grade("", "crates/math/src/symmetry.rs:Cam::height a camera's height above the floor, not a plane's\n", &found).is_ok());
        assert!(grade("", "crates/math/src/symmetry.rs:Cam::height\n", &found).is_err(), "a line needs its reason");
    }

    /// Today's app crates have no copy by signature beyond those listed (needs `../scx`).
    #[test]
    fn the_workspace_has_no_new_signature_copies() {
        run(Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap(), &[]).unwrap();
    }
}
