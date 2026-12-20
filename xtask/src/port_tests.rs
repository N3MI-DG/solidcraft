//! `cargo xtask port-tests [--print | --since <old-main> <new-main>]`: the port's changed tests.
//!
//! The port (SolidCraft on scx) changes some of main's tests because scx is right where solidcore
//! was not, and says why in a `Test change` comment on the test (with the derivation). When main
//! later edits one of those tests, a catch-up merge can take main's version and silently lose the
//! port's change. So every such test is named in one checked-in list:
//!
//! - [`LIST`] (`xtask/port-test-changes.txt`): one line per test the port changed,
//!   `<path>::<test> <why> <short reason>`, where `<why>` is the behaviour decision (`D90`) or scx
//!   row (`PF5383`) behind the change, several joined by `+` (`D39+PF5383`), or `unknown`.
//! - [`MAIN_LIST`] (`xtask/main-test-changes.txt`): tests whose `Test change` note main wrote
//!   itself (the same note is in main's code), `<path>::<test>` and an optional remark. They are
//!   not the port's changes; listing them keeps the check below exact.
//!
//! `<test>` is the function the note sits in, or the item the note sits right above; `*` is a note
//! on the whole file (`//!`). Both lists are sorted, each test once.
//!
//! The check fails when a test carries a `Test change` note but neither list names it, when a list
//! names a test that no longer exists or no longer carries a note, and when a test is in both.
//! Files under `solidcore/` and `vendor/` (main's own trees) are not read.
//!
//! `--since <old-main> <new-main>` is for the agent merging main into the port: it lists the
//! listed tests main changed between the two commits (the clashes: take main's change, then apply
//! the port's again), main's new tests whose name or doc comment touches an area with a port
//! decision ([`AREAS`], `D<n> keyword ...`), and new `Test change` notes main wrote (for
//! [`MAIN_LIST`]). `--print` prints every note with the test it was found in.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;
use std::process::Command;

use syn::spanned::Spanned;

pub const LIST: &str = "xtask/port-test-changes.txt";
pub const MAIN_LIST: &str = "xtask/main-test-changes.txt";
pub const AREAS: &str = "xtask/port-test-areas.txt";

/// Main's own trees: the port does not change tests there.
const SKIPPED: &[&str] = &["solidcore/", "vendor/"];
/// This file: its examples and tests spell the note out.
const SELF: &str = "xtask/src/port_tests.rs";
const MARK: &str = "Test change";
/// Main's folders whose files the port keeps elsewhere (main's path prefix, the port's): main's
/// solidcore adapter is the port's scx adapter.
const MOVED: &[(&str, &str)] = &[("crates/kernel-solidcore/", "crates/kernel/")];

/// The port's path for a file at `path` in main.
fn port_path(path: &str) -> String {
    MOVED.iter().find_map(|(main, port)| path.strip_prefix(main).map(|rest| format!("{port}{rest}"))).unwrap_or_else(|| path.to_string())
}
const USAGE: &str = "usage: cargo xtask port-tests [--print | --since <old-main-sha> <new-main-sha>]";

pub fn run(root: &Path, args: &[&str]) -> Result<(), String> {
    match args {
        [] => check(root),
        ["--print"] => {
            for n in scan(root)? {
                println!("{}:{} {}", n.test, n.line, n.text);
            }
            Ok(())
        }
        ["--since", old, new] => since(root, old, new),
        _ => Err(USAGE.to_string()),
    }
}

/// A `Test change` note: the test it is on (`<path>::<name>`), its line and its text.
#[derive(Debug, Clone, PartialEq)]
pub struct Note {
    pub test: String,
    pub line: usize,
    pub text: String,
}

/// A named item of a file, by its lines (doc comments and attributes included).
#[derive(Debug, Clone)]
struct Item {
    name: String,
    start: usize,
    end: usize,
    /// A macro invocation: functions inside it are found by their text.
    is_macro: bool,
    /// An inline module: a note right above it is on the module; one inside is on its items.
    container: bool,
    is_test: bool,
    doc: String,
}

/// Whether `line` holds the note mark inside a `//` comment.
fn note_text(line: &str) -> Option<&str> {
    let comment = line.find("//")?;
    let rest = &line[comment..];
    let at = rest.find(MARK)?;
    let after = rest[at + MARK.len()..].chars().next();
    matches!(after, None | Some(':' | ' ' | ',' | ')' | '(')).then(|| rest[at..].trim())
}

fn attrs_start(attrs: &[syn::Attribute], item: usize) -> usize {
    attrs.iter().map(|a| a.span().start().line).chain([item]).min().unwrap_or(item)
}

fn is_test(attrs: &[syn::Attribute]) -> bool {
    attrs.iter().any(|a| a.path().segments.last().is_some_and(|s| s.ident.to_string().ends_with("test") || s.ident == "test_case"))
}

fn doc(attrs: &[syn::Attribute]) -> String {
    let mut out = String::new();
    for a in attrs {
        if let syn::Meta::NameValue(nv) = &a.meta
            && nv.path.is_ident("doc")
            && let syn::Expr::Lit(syn::ExprLit { lit: syn::Lit::Str(s), .. }) = &nv.value
        {
            out.push_str(&s.value());
            out.push(' ');
        }
    }
    out
}

/// The outermost named items of `items`, inside inline modules and impls.
fn collect(items: &[syn::Item], out: &mut Vec<Item>) {
    for item in items {
        let span = item.span();
        let (start, end) = (span.start().line, span.end().line);
        let mut push = |name: String, attrs: &[syn::Attribute], is_macro: bool| {
            out.push(Item { name, start: attrs_start(attrs, start), end, is_macro, container: false, is_test: is_test(attrs), doc: doc(attrs) });
        };
        match item {
            syn::Item::Fn(f) => push(f.sig.ident.to_string(), &f.attrs, false),
            syn::Item::Const(c) => push(c.ident.to_string(), &c.attrs, false),
            syn::Item::Static(s) => push(s.ident.to_string(), &s.attrs, false),
            syn::Item::Struct(s) => push(s.ident.to_string(), &s.attrs, false),
            syn::Item::Enum(e) => push(e.ident.to_string(), &e.attrs, false),
            syn::Item::Macro(m) => push(m.ident.as_ref().map_or_else(|| "macro".to_string(), ToString::to_string), &m.attrs, true),
            syn::Item::Mod(m) => {
                if let Some((_, inner)) = &m.content {
                    let (name, doc) = (m.ident.to_string(), doc(&m.attrs));
                    out.push(Item { name, start: attrs_start(&m.attrs, start), end, is_macro: false, container: true, is_test: false, doc });
                    collect(inner, out);
                }
            }
            syn::Item::Impl(i) => {
                for ii in &i.items {
                    if let syn::ImplItem::Fn(f) = ii {
                        let s = f.span();
                        out.push(Item {
                            name: f.sig.ident.to_string(),
                            start: attrs_start(&f.attrs, s.start().line),
                            end: s.end().line,
                            is_macro: false,
                            container: false,
                            is_test: is_test(&f.attrs),
                            doc: doc(&f.attrs),
                        });
                    }
                }
            }
            syn::Item::Trait(t) => {
                for ti in &t.items {
                    if let syn::TraitItem::Fn(f) = ti {
                        let s = f.span();
                        out.push(Item {
                            name: f.sig.ident.to_string(),
                            start: attrs_start(&f.attrs, s.start().line),
                            end: s.end().line,
                            is_macro: false,
                            container: false,
                            is_test: is_test(&f.attrs),
                            doc: doc(&f.attrs),
                        });
                    }
                }
            }
            _ => {}
        }
    }
}

/// The name in a `fn <name>` on `line`, if any.
fn fn_name(line: &str) -> Option<&str> {
    let at = line.find("fn ")?;
    if at > 0 && line.as_bytes()[at - 1].is_ascii_alphanumeric() {
        return None;
    }
    let rest = &line[at + 3..];
    let end = rest.find(|c: char| !(c.is_ascii_alphanumeric() || c == '_')).unwrap_or(rest.len());
    (end > 0).then(|| &rest[..end])
}

fn items_of(source: &str) -> Result<Vec<Item>, String> {
    let ast = syn::parse_file(source).map_err(|e| format!("cannot parse Rust source: {e}"))?;
    let mut items = Vec::new();
    collect(&ast.items, &mut items);
    Ok(items)
}

/// The notes of one file and the test each is on; a note on no test is an error.
pub fn notes_in(path: &str, source: &str) -> Result<Vec<Note>, String> {
    let lines: Vec<&str> = source.lines().collect();
    let marked: Vec<(usize, &str)> = lines.iter().enumerate().filter_map(|(i, l)| note_text(l).map(|t| (i + 1, t))).collect();
    if marked.is_empty() {
        return Ok(Vec::new());
    }
    let items = items_of(source).map_err(|e| format!("{path}: {e}"))?;
    let mut out = Vec::new();
    for (line, text) in marked {
        let name = owner(&items, &lines, line).ok_or_else(|| {
            format!("{path}:{line}: a `{MARK}` note that is not inside a test function nor right above one: move it into the test it explains")
        })?;
        out.push(Note { test: format!("{path}::{name}"), line, text: text.to_string() });
    }
    Ok(out)
}

/// The test a note on `line` (1-based) belongs to.
fn owner(items: &[Item], lines: &[&str], line: usize) -> Option<String> {
    if let Some(item) = items.iter().find(|i| !i.container && i.start <= line && line <= i.end) {
        if !item.is_macro {
            return Some(item.name.clone());
        }
        // A test written inside a macro: the `fn` the note's comment sits right above, else the
        // nearest `fn` above the note, else the macro itself (a macro that writes tests).
        let below = (line + 1..=item.end).map_while(|l| lines.get(l - 1)).find(|t| {
            let t = t.trim_start();
            !(t.is_empty() || t.starts_with("//") || t.starts_with("#["))
        });
        if let Some(name) = below.and_then(|t| fn_name(t)) {
            return Some(name.to_string());
        }
        let above = (item.start..=line).rev().find_map(|l| lines.get(l - 1).and_then(|t| fn_name(t)));
        return Some(above.map_or_else(|| item.name.clone(), str::to_string));
    }
    if lines.get(line - 1)?.trim_start().starts_with("//!") {
        return Some("*".to_string());
    }
    // A plain comment right above an item: only comments and blank lines in between.
    let next = items.iter().filter(|i| i.start > line).min_by_key(|i| i.start);
    if let Some(next) = next {
        let between = lines.get(line..next.start - 1).unwrap_or_default();
        if between.iter().all(|l| l.trim().is_empty() || l.trim_start().starts_with("//")) {
            return (!next.is_macro).then(|| next.name.clone());
        }
    }
    None
}

/// The tracked Rust files the check reads.
fn files(root: &Path) -> Result<Vec<String>, String> {
    let out = git(root, &["ls-files", "-z", "--", "*.rs"])?;
    Ok(out.split('\0').filter(|p| !p.is_empty() && *p != SELF && !SKIPPED.iter().any(|s| p.starts_with(s))).map(str::to_string).collect())
}

fn git(root: &Path, args: &[&str]) -> Result<String, String> {
    let out = Command::new("git").arg("-C").arg(root).args(args).output().map_err(|e| format!("git {}: {e}", args.join(" ")))?;
    if !out.status.success() {
        return Err(format!("git {} failed: {}", args.join(" "), String::from_utf8_lossy(&out.stderr).trim()));
    }
    String::from_utf8(out.stdout).map_err(|e| format!("git {}: {e}", args.join(" ")))
}

/// Every note in the working tree.
fn scan(root: &Path) -> Result<Vec<Note>, String> {
    let mut out = Vec::new();
    for path in files(root)? {
        let Ok(source) = std::fs::read_to_string(root.join(&path)) else { continue };
        if source.contains(MARK) {
            out.extend(notes_in(&path, &source)?);
        }
    }
    Ok(out)
}

/// A line of a list: the test, then the rest of the line.
#[derive(Debug, Clone, PartialEq)]
pub struct Entry {
    pub test: String,
    pub why: String,
    pub reason: String,
    pub line: usize,
}

/// Whether `why` names decisions and rows: `D<n>` / `PF<n>` joined by `+`, or `unknown`.
fn valid_why(why: &str) -> bool {
    why == "unknown"
        || why.split('+').all(|w| {
            let digits = w.strip_prefix("PF").or_else(|| w.strip_prefix('D'));
            digits.is_some_and(|d| !d.is_empty() && d.bytes().all(|b| b.is_ascii_digit()))
        })
}

/// The entries of a list; `port` lists need a `why` and a reason.
pub fn parse_list(name: &str, text: &str, port: bool, errors: &mut Vec<String>) -> Vec<Entry> {
    let mut out: Vec<Entry> = Vec::new();
    for (i, raw) in text.lines().enumerate() {
        let l = raw.trim();
        if l.is_empty() || l.starts_with('#') {
            continue;
        }
        let mut parts = l.splitn(3, ' ');
        let test = parts.next().unwrap_or_default().to_string();
        let why = parts.next().unwrap_or_default().to_string();
        let reason = parts.next().unwrap_or_default().trim().to_string();
        let at = format!("{name}:{}", i + 1);
        if !test.contains("::") {
            errors.push(format!("{at}: `{test}` is not `<path>::<test name>`"));
        }
        if port && !valid_why(&why) {
            errors.push(format!(
                "{at}: after the test comes the decision or scx row behind the change (`D90`, `PF5383`, several joined by `+`), or `unknown`; found `{why}`"
            ));
        }
        if port && reason.is_empty() {
            errors.push(format!("{at}: add a short reason after `{why}`"));
        }
        if let Some(prev) = out.last()
            && prev.test >= test
        {
            errors.push(format!("{at}: keep the list sorted, each test once (`{test}` comes after `{}`)", prev.test));
        }
        out.push(Entry { test, why, reason, line: i + 1 });
    }
    out
}

/// What a listed test's file holds: `None` when the file is gone, else the names of its items
/// (and of functions written inside macro calls).
pub type Present = BTreeMap<String, Option<BTreeSet<String>>>;

/// The check itself, on notes and lists already read.
pub fn problems(notes: &[Note], port: &[Entry], main: &[Entry], present: &Present) -> Vec<String> {
    let mut errors = Vec::new();
    let noted: BTreeMap<&str, &Note> = notes.iter().rev().map(|n| (n.test.as_str(), n)).collect();
    let in_port: BTreeSet<&str> = port.iter().map(|e| e.test.as_str()).collect();
    let in_main: BTreeSet<&str> = main.iter().map(|e| e.test.as_str()).collect();
    for (test, n) in &noted {
        if !in_port.contains(test) && !in_main.contains(test) {
            let (path, _) = test.rsplit_once("::").unwrap_or((test, ""));
            errors.push(format!(
                "{path}:{}: `{test}` has a `{MARK}` note but is not in {LIST}.\n    If the port changed this test because scx is right, add the line\n      {test} <D<n> or PF<n> or unknown> <short reason>\n    to {LIST} (sorted). If main wrote this note itself, add `{test}` to {MAIN_LIST} instead.",
                n.line
            ));
        }
    }
    for test in in_port.intersection(&in_main) {
        errors.push(format!("`{test}` is in both {LIST} and {MAIN_LIST}: keep it in {LIST} if the port changed it, else in {MAIN_LIST}"));
    }
    for (list, entries) in [(LIST, port), (MAIN_LIST, main)] {
        for e in entries {
            if noted.contains_key(e.test.as_str()) {
                continue;
            }
            let (path, name) = e.test.rsplit_once("::").unwrap_or((&e.test, ""));
            let at = format!("{list}:{}", e.line);
            match present.get(path) {
                None | Some(None) => errors.push(format!("{at}: `{}` names a file that no longer exists ({path}): remove the line, or fix the path if the test moved", e.test)),
                Some(Some(names)) if name != "*" && !names.contains(name) => errors.push(format!(
                    "{at}: `{}` no longer exists in {path} (renamed or deleted?): update the line to the test's new name, or remove it",
                    e.test
                )),
                Some(Some(_)) => errors.push(format!(
                    "{at}: `{}` no longer carries a `{MARK}` note: put the note (with its derivation) back on the test, or remove the line if the change is gone",
                    e.test
                )),
            }
        }
    }
    errors
}

/// The item names of `source`, functions inside macro calls included.
fn names(source: &str) -> BTreeSet<String> {
    let mut out: BTreeSet<String> = items_of(source).map(|items| items.into_iter().map(|i| i.name).collect()).unwrap_or_default();
    out.extend(source.lines().filter_map(fn_name).map(str::to_string));
    out
}

fn read_list(root: &Path, name: &str, port: bool, errors: &mut Vec<String>) -> Result<Vec<Entry>, String> {
    let text = std::fs::read_to_string(root.join(name)).map_err(|e| format!("{name}: {e}"))?;
    Ok(parse_list(name, &text, port, errors))
}

fn check(root: &Path) -> Result<(), String> {
    let notes = scan(root)?;
    let mut errors = Vec::new();
    let port = read_list(root, LIST, true, &mut errors)?;
    let main = read_list(root, MAIN_LIST, false, &mut errors)?;
    read_areas(root)?;
    let mut present = Present::new();
    for e in port.iter().chain(&main) {
        let (path, _) = e.test.rsplit_once("::").unwrap_or((&e.test, ""));
        present.entry(path.to_string()).or_insert_with(|| std::fs::read_to_string(root.join(path)).ok().map(|s| names(&s)));
    }
    errors.extend(problems(&notes, &port, &main, &present));
    if errors.is_empty() {
        let unknown = port.iter().filter(|e| e.why == "unknown").count();
        println!(
            "port-tests: {} notes on {} tests; {} tests the port changed ({unknown} with no decision or row found), {} with main's own note",
            notes.len(),
            notes.iter().map(|n| &n.test).collect::<BTreeSet<_>>().len(),
            port.len(),
            main.len()
        );
        return Ok(());
    }
    Err(format!(
        "{} problem(s) with the port's changed tests.\nEvery test carrying a `{MARK}` comment is listed in {LIST} (the port's changes) or {MAIN_LIST} (main's own notes), so a merge from main cannot drop a port change unseen; see the top of xtask/src/port_tests.rs.\n\n{}",
        errors.len(),
        errors.join("\n")
    ))
}

/// Each decision's area keywords, from [`AREAS`].
fn read_areas(root: &Path) -> Result<Vec<(String, Vec<String>)>, String> {
    let text = std::fs::read_to_string(root.join(AREAS)).map_err(|e| format!("{AREAS}: {e}"))?;
    parse_areas(&text)
}

pub fn parse_areas(text: &str) -> Result<Vec<(String, Vec<String>)>, String> {
    let mut out = Vec::new();
    for (i, raw) in text.lines().enumerate() {
        let l = raw.trim();
        if l.is_empty() || l.starts_with('#') {
            continue;
        }
        let mut words = l.split_whitespace();
        let id = words.next().unwrap_or_default().to_string();
        let keys: Vec<String> = words.map(|w| w.to_lowercase().replace('_', " ")).collect();
        if !valid_why(&id) || id == "unknown" || keys.is_empty() {
            return Err(format!("{AREAS}:{}: write `D<n> keyword keyword ...` (a keyword's `_` stands for a space)", i + 1));
        }
        out.push((id, keys));
    }
    Ok(out)
}

/// Whether `key` starts a word of `text` (both lower case, `_` read as a space).
fn mentions(text: &str, key: &str) -> bool {
    text.match_indices(key).any(|(at, _)| at == 0 || !text.as_bytes()[at - 1].is_ascii_alphanumeric())
}

/// The decisions whose keywords a test's name or doc comment mentions, with the keyword.
pub fn areas_of(name: &str, doc: &str, areas: &[(String, Vec<String>)]) -> Vec<String> {
    let text = format!("{name} {doc}").to_lowercase().replace('_', " ");
    areas.iter().filter_map(|(id, keys)| keys.iter().find(|k| mentions(&text, k)).map(|k| format!("{id} ({k})"))).collect()
}

fn show(root: &Path, rev: &str, path: &str) -> Option<String> {
    git(root, &["show", &format!("{rev}:{path}")]).ok()
}

/// Each item's text, by name (the first of a name).
fn item_texts(source: &str) -> BTreeMap<String, (String, Item)> {
    let lines: Vec<&str> = source.lines().collect();
    let mut out = BTreeMap::new();
    for item in items_of(source).unwrap_or_default() {
        let text = lines.get(item.start - 1..item.end).map(|l| l.join("\n")).unwrap_or_default();
        out.entry(item.name.clone()).or_insert((text, item));
    }
    out
}

/// Each test of the port's side of main's moved folders ([`MOVED`]), by name: the file it is in
/// and its text (the first of a name).
fn carried_tests(root: &Path) -> Result<BTreeMap<String, (String, String)>, String> {
    let mut out = BTreeMap::new();
    for path in files(root)? {
        if !MOVED.iter().any(|(_, port)| path.starts_with(port)) {
            continue;
        }
        let Ok(source) = std::fs::read_to_string(root.join(&path)) else { continue };
        for (name, (text, item)) in item_texts(&source) {
            if item.is_test {
                out.entry(name).or_insert_with(|| (path.clone(), text));
            }
        }
    }
    Ok(out)
}

/// Main's tests in a file of a moved folder that main added or changed, which the port carries
/// under the same name (`carried`, in that file's port copy or another) as other text than main's
/// now: each `(port file, name, what)`. The port keeps its own copies of main's solidcore-side
/// files (a file it deleted, or its own file at the same path), so the merge drops main's edit
/// and the port's test does not follow it unless someone looks.
fn deleted_file_changes(
    before: &BTreeMap<String, (String, Item)>,
    after: &BTreeMap<String, (String, Item)>,
    carried: &BTreeMap<String, (String, String)>,
) -> Vec<(String, String, &'static str)> {
    let mut out = Vec::new();
    for (name, (text, item)) in after {
        let what = match before.get(name) {
            None => "main added it",
            Some((old, _)) if old != text => "main changed it",
            Some(_) => continue,
        };
        if let (true, Some((file, ours))) = (item.is_test, carried.get(name))
            && ours != text
        {
            out.push((file.clone(), name.clone(), what));
        }
    }
    out
}

fn since(root: &Path, old: &str, new: &str) -> Result<(), String> {
    let mut errors = Vec::new();
    let port = read_list(root, LIST, true, &mut errors)?;
    let main = read_list(root, MAIN_LIST, false, &mut errors)?;
    if !errors.is_empty() {
        return Err(errors.join("\n"));
    }
    let areas = read_areas(root)?;
    let changed = git(root, &["diff", "--name-only", "--no-renames", old, new, "--", "*.rs"])?;
    let changed: Vec<&str> = changed.lines().filter(|p| !SKIPPED.iter().any(|s| p.starts_with(s))).collect();
    let listed: BTreeSet<&str> = port.iter().chain(&main).map(|e| e.test.as_str()).collect();
    let (mut clashes, mut shortlist, mut new_notes, mut deleted) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut carried: Option<BTreeMap<String, (String, String)>> = None;
    for path in &changed {
        let before = show(root, old, path);
        let after = show(root, new, path);
        let (b, a) = (before.as_deref().map(item_texts).unwrap_or_default(), after.as_deref().map(item_texts).unwrap_or_default());
        let ours = port_path(path);
        let from = if ours == *path { String::new() } else { format!(" (main's {path})") };
        for e in port.iter().filter(|e| e.test.rsplit_once("::").is_some_and(|(p, _)| p == ours)) {
            let name = e.test.rsplit_once("::").map_or("", |(_, n)| n);
            let what = match (b.get(name), a.get(name)) {
                _ if name == "*" => Some("main changed the file"),
                (Some((x, _)), Some((y, _))) if x != y => Some("main changed it"),
                (Some(_), None) => Some("main removed or renamed it"),
                _ => None,
            };
            if let Some(what) = what {
                clashes.push(format!("  {}{from}  [{what}]  {} {}", e.test, e.why, e.reason));
            }
        }
        if ours != *path {
            if carried.is_none() {
                carried = Some(carried_tests(root)?);
            }
            for (file, name, what) in deleted_file_changes(&b, &a, carried.as_ref().unwrap_or(&BTreeMap::new())) {
                deleted.push(format!("  {file}::{name}  (main's {path})  [{what}]"));
            }
        }
        for (name, (_, item)) in &a {
            if item.is_test && !b.contains_key(name) {
                let hits = areas_of(name, &item.doc, &areas);
                if !hits.is_empty() {
                    shortlist.push(format!("  {ours}::{name}{from}  {}", hits.join(", ")));
                }
            }
        }
        if let Some(after) = &after {
            let old_notes: BTreeSet<(String, String)> =
                before.as_deref().and_then(|s| notes_in(&ours, s).ok()).unwrap_or_default().into_iter().map(|n| (n.test, n.text)).collect();
            for n in notes_in(&ours, after).unwrap_or_default() {
                if !listed.contains(n.test.as_str()) && !old_notes.contains(&(n.test.clone(), n.text.clone())) {
                    new_notes.push(format!("  {}{from}  (line {})", n.test, n.line));
                }
            }
        }
    }
    new_notes.dedup();
    println!("port-tests --since {old} {new}: {} changed Rust files read\n", changed.len());
    println!("(a) Tests the port changed that main also changed: after taking main's side, apply the port's change again ({LIST}):");
    print_or_none(&clashes);
    println!(
        "\n(b) Main's new tests in an area with a port decision ({AREAS}): check each against the decision; if it asserts the pin's old behaviour, change it with a `{MARK}` note and list it:"
    );
    print_or_none(&shortlist);
    println!("\n(c) New `{MARK}` notes main wrote itself: add each test to {MAIN_LIST}:");
    print_or_none(&new_notes);
    println!(
        "\n(d) Tests main changed in its solidcore-side files that the port carries as other text (its own copy of the file, or a file it deleted): the merge drops main's edit; apply it to the port's test where it holds on scx:"
    );
    print_or_none(&deleted);
    Ok(())
}

fn print_or_none(lines: &[String]) {
    if lines.is_empty() {
        println!("  none");
    }
    for l in lines {
        println!("{l}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SOURCE: &str = "//! Test change: the whole file.\n\
        \n\
        /// Test change (D90): the knife is gone.\n\
        #[test]\n\
        fn chamfer_test() {\n\
            // Test change: inside.\n\
        }\n\
        \n\
        // Test change: right above, a plain comment.\n\
        #[test]\n\
        fn above() {}\n\
        \n\
        fn helper() {\n\
            let _ = 1; // the box test changes its mind (not a note)\n\
        }\n\
        \n\
        // Test change: on a whole module.\n\
        #[cfg(test)]\n\
        mod inner {\n\
            #[test]\n\
            fn t() {}\n\
        }\n";

    #[test]
    fn notes_are_found_on_their_tests() {
        let notes = notes_in("a.rs", SOURCE).unwrap();
        let tests: Vec<&str> = notes.iter().map(|n| n.test.as_str()).collect();
        assert_eq!(tests, ["a.rs::*", "a.rs::chamfer_test", "a.rs::chamfer_test", "a.rs::above", "a.rs::inner"]);
        assert_eq!(notes[1].line, 3);
    }

    #[test]
    fn a_note_on_no_test_is_refused() {
        let e = notes_in("a.rs", "fn a() {}\n\n// Test change: loose.\nuse std::fmt;\n").unwrap_err();
        assert!(e.contains("a.rs:3"), "{e}");
    }

    #[test]
    fn a_test_inside_a_macro_call_is_found_by_its_fn() {
        let src = "proptest! {\n    #[test]\n    fn inside(x in 0..3) {\n        // Test change: in a macro.\n    }\n}\n";
        assert_eq!(notes_in("m.rs", src).unwrap()[0].test, "m.rs::inside");
        let src = "macro_rules! shards {\n    ($n:ident) => {\n        /// Test change: a macro writing tests.\n        #[test]\n        fn $n() {}\n    };\n}\n";
        assert_eq!(notes_in("m.rs", src).unwrap()[0].test, "m.rs::shards");
    }

    fn entries(text: &str, port: bool) -> (Vec<Entry>, Vec<String>) {
        let mut errors = Vec::new();
        let e = parse_list("list", text, port, &mut errors);
        (e, errors)
    }

    fn present(path: &str, names: &[&str]) -> Present {
        Present::from([(path.to_string(), Some(names.iter().map(|n| n.to_string()).collect()))])
    }

    #[test]
    fn a_noted_test_missing_from_the_list_fails() {
        let notes = notes_in("a.rs", SOURCE).unwrap();
        let (port, errors) = entries("a.rs::* D1 the whole file\na.rs::chamfer_test D90 knife gone\na.rs::inner D2 module\n", true);
        assert!(errors.is_empty(), "{errors:?}");
        let p = problems(&notes, &port, &[], &present("a.rs", &["chamfer_test", "above", "helper"]));
        assert_eq!(p.len(), 1, "{p:?}");
        assert!(p[0].contains("`a.rs::above` has a `Test change` note but is not in xtask/port-test-changes.txt"), "{}", p[0]);
    }

    #[test]
    fn a_listed_test_that_is_gone_fails() {
        let notes = notes_in("a.rs", SOURCE).unwrap();
        let (port, _) =
            entries("a.rs::* D1 file\na.rs::above unknown x\na.rs::chamfer_test D90 knife\na.rs::inner D2 m\na.rs::renamed PF12 y\n", true);
        let p = problems(&notes, &port, &[], &present("a.rs", &["chamfer_test", "above", "helper"]));
        assert_eq!(p.len(), 1, "{p:?}");
        assert!(p[0].contains("port-test-changes.txt:5") && p[0].contains("no longer exists in a.rs"), "{}", p[0]);
        let (port, _) = entries("a.rs::* D1 file\na.rs::above unknown x\na.rs::chamfer_test D90 knife\na.rs::inner D2 m\nb.rs::t PF12 y\n", true);
        let p = problems(&notes, &port, &[], &present("a.rs", &["chamfer_test", "above"]));
        assert!(p.len() == 1 && p[0].contains("names a file that no longer exists (b.rs)"), "{p:?}");
        let (port, _) =
            entries("a.rs::* D1 file\na.rs::above unknown x\na.rs::chamfer_test D90 knife\na.rs::helper PF12 y\na.rs::inner D2 m\n", true);
        let p = problems(&notes, &port, &[], &present("a.rs", &["chamfer_test", "above", "helper"]));
        assert!(p.len() == 1 && p[0].contains("no longer carries"), "{p:?}");
    }

    #[test]
    fn main_notes_go_in_the_main_list_and_not_in_both() {
        let notes = notes_in("a.rs", SOURCE).unwrap();
        let (port, _) = entries("a.rs::* D1 file\na.rs::chamfer_test D90 knife\na.rs::inner D2 m\n", true);
        let (main, errors) = entries("a.rs::above #6455\n", false);
        assert!(errors.is_empty());
        assert!(problems(&notes, &port, &main, &present("a.rs", &[])).is_empty());
        let (main, _) = entries("a.rs::above\na.rs::chamfer_test\n", false);
        let p = problems(&notes, &port, &main, &present("a.rs", &[]));
        assert!(p.len() == 1 && p[0].contains("in both"), "{p:?}");
    }

    #[test]
    fn list_lines_are_checked() {
        let (_, errors) = entries("b.rs::x D2 r\na.rs::y D2+PF7 r\nc.rs::z rule-B r\nd.rs::w D3\n", true);
        assert_eq!(errors.len(), 3, "{errors:?}");
        assert!(errors[0].contains("sorted"));
        assert!(errors[1].contains("`rule-B`"));
        assert!(errors[2].contains("short reason"));
    }

    #[test]
    fn mains_adapter_files_are_read_as_the_ports() {
        assert_eq!(port_path("crates/kernel-solidcore/src/tests.rs"), "crates/kernel/src/tests.rs");
        assert_eq!(port_path("crates/doc/src/eval.rs"), "crates/doc/src/eval.rs");
    }

    #[test]
    fn areas_match_at_word_starts() {
        let areas = parse_areas("# c\nD90 chamfer knife\nD41 hole\n").unwrap();
        assert_eq!(areas_of("a_knife_edge_chamfers", "", &areas), ["D90 (chamfer)"]);
        assert!(areas_of("the_whole_part", "", &areas).is_empty());
        assert_eq!(areas_of("x", "Drills holes.", &areas), ["D41 (hole)"]);
        assert!(parse_areas("D90\n").is_err());
    }

    #[test]
    fn a_changed_test_main_moved_is_flagged_where_the_port_carries_other_text() {
        let before = item_texts("#[test]\nfn kept() { a(); }\n#[test]\nfn law() { assert!(x(90.0).is_err()); }\n");
        let after = item_texts(
            "#[test]\nfn kept() { a(); }\n#[test]\nfn law() { assert!(x(90.0).is_ok()); }\n#[test]\nfn fresh() {}\n#[test]\nfn same() {}\n#[test]\nfn elsewhere_not() {}\n",
        );
        let port = |file: &str, src: &str, name: &str| (name.to_string(), (file.to_string(), item_texts(src)[name].0.clone()));
        let carried: BTreeMap<String, (String, String)> = [
            port("crates/kernel/src/surface_extend.rs", "#[test]\nfn law() { assert!(x(90.0).is_err()); }\n", "law"),
            port("crates/kernel/src/b.rs", "#[test]\nfn fresh() { ours(); }\n", "fresh"),
            port("crates/kernel/src/c.rs", "#[test]\nfn kept() { a(); }\n", "kept"),
            port("crates/kernel/src/d.rs", "#[test]\nfn same() {}\n", "same"),
        ]
        .into_iter()
        .collect();
        let got = deleted_file_changes(&before, &after, &carried);
        assert_eq!(
            got,
            [
                ("crates/kernel/src/b.rs".to_string(), "fresh".to_string(), "main added it"),
                ("crates/kernel/src/surface_extend.rs".to_string(), "law".to_string(), "main changed it")
            ]
        );
    }
}
