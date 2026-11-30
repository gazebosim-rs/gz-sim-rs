// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Conservative Rust source ownership, independent of function symbol spelling.
use anyhow::{Context, Result, bail, ensure};
use std::{
    collections::{BTreeMap, BTreeSet, VecDeque},
    fs,
    path::{Path, PathBuf},
};
use syn::{Attribute, Item, spanned::Spanned, visit::Visit};

#[derive(Default)]
pub struct Scope {
    spans: BTreeMap<PathBuf, Vec<(u64, u64)>>,
    external: BTreeSet<PathBuf>,
}

// A positive conjunction requires `test` when at least one operand does.
// A disjunction only implies test ownership when every alternative requires it.
fn requires_test(condition: &syn::Meta) -> bool {
    if let syn::Meta::Path(path) = condition {
        return path.is_ident("test");
    }
    let syn::Meta::List(list) = condition else {
        return false;
    };
    if !list.path.is_ident("all") && !list.path.is_ident("any") {
        return false;
    }
    let Ok(terms) = list.parse_args_with(
        syn::punctuated::Punctuated::<syn::Meta, syn::Token![,]>::parse_terminated,
    ) else {
        return false;
    };
    if list.path.is_ident("all") {
        terms.iter().any(requires_test)
    } else {
        !terms.is_empty() && terms.iter().all(requires_test)
    }
}

fn only_test(attrs: &[Attribute]) -> bool {
    attrs.iter().any(|a| {
        a.path().is_ident("test")
            || a.path().is_ident("cfg")
                && a.parse_args::<syn::Meta>()
                    .is_ok_and(|condition| requires_test(&condition))
    })
}
fn module_dir(p: &Path) -> PathBuf {
    if matches!(
        p.file_stem().and_then(|s| s.to_str()),
        Some("lib" | "main" | "mod")
    ) {
        p.parent().unwrap().to_owned()
    } else {
        p.with_extension("")
    }
}
fn module_path(module: &syn::ItemMod, parent: &Path, dir: &Path) -> Result<PathBuf> {
    if let Some(attr) = module.attrs.iter().find(|a| a.path().is_ident("path")) {
        if let syn::Meta::NameValue(v) = &attr.meta
            && let syn::Expr::Lit(v) = &v.value
            && let syn::Lit::Str(path) = &v.lit
        {
            return Ok(parent.join(path.value()).canonicalize()?);
        }
        bail!("nonliteral module path for {}", module.ident);
    }
    let name = module.ident.to_string();
    let a = dir.join(format!("{name}.rs"));
    let b = dir.join(name).join("mod.rs");
    ensure!(
        a.is_file() != b.is_file(),
        "missing or ambiguous module {}",
        a.display()
    );
    Ok(if a.is_file() { a } else { b }.canonicalize()?)
}

struct Items<'a> {
    file: &'a Path,
    parent: PathBuf,
    dir: PathBuf,
    lines: &'a [&'a str],
    scope: &'a mut Scope,
}
impl Items<'_> {
    fn record(&mut self, item: impl Spanned) {
        let span = item.span();
        let (start, end) = (span.start(), span.end());
        // LCOV has no columns. A boundary line shared with other source stays in
        // production, including any function instance that crosses such a line.
        let first = start.line
            + usize::from(
                self.lines[start.line - 1]
                    .chars()
                    .take(start.column)
                    .any(|c| !c.is_whitespace()),
            );
        let after = self.lines[end.line - 1]
            .chars()
            .skip(end.column)
            .collect::<String>();
        let last = end.line
            - usize::from(!after.trim().is_empty() && !after.trim_start().starts_with("//"));
        self.scope
            .spans
            .entry(self.file.into())
            .or_default()
            .push((first as u64, last as u64));
    }
}
impl<'ast> Visit<'ast> for Items<'_> {
    fn visit_item_mod(&mut self, m: &'ast syn::ItemMod) {
        if only_test(&m.attrs) {
            if m.content.is_some() {
                self.record(m)
            } else if !m.attrs.iter().any(|a| a.path().is_ident("cfg_attr"))
                && let Ok(path) = module_path(m, &self.parent, &self.dir)
            {
                self.scope.external.insert(path);
            }
        } else if let Some((_, items)) = &m.content {
            let dir = self.dir.join(m.ident.to_string());
            let mut inner = Items {
                file: self.file,
                parent: dir.clone(),
                dir,
                scope: self.scope,
                lines: self.lines,
            };
            for item in items {
                inner.visit_item(item)
            }
        }
    }
    fn visit_item_fn(&mut self, f: &'ast syn::ItemFn) {
        if only_test(&f.attrs) {
            self.record(f)
        }
    }
    fn visit_impl_item_fn(&mut self, f: &'ast syn::ImplItemFn) {
        if only_test(&f.attrs) {
            self.record(f)
        }
    }
    fn visit_item_impl(&mut self, i: &'ast syn::ItemImpl) {
        if only_test(&i.attrs) {
            self.record(i)
        } else {
            syn::visit::visit_item_impl(self, i)
        }
    }
}

type Roots = VecDeque<(PathBuf, PathBuf)>;
fn follow(items: &[Item], parent: &Path, dir: &Path, queue: &mut Roots) -> Result<()> {
    for item in items {
        let Item::Mod(m) = item else { continue };
        if only_test(&m.attrs) {
            continue;
        }
        ensure!(
            !m.attrs.iter().any(|a| a.path().is_ident("cfg_attr")),
            "conditional module path or ownership requires review: {}",
            m.ident
        );
        if let Some((_, items)) = &m.content {
            let nested = dir.join(m.ident.to_string());
            follow(items, &nested, &nested, queue)?;
        } else {
            let path = module_path(m, parent, dir)?;
            queue.push_back((path.clone(), module_dir(&path)));
        }
    }
    Ok(())
}

#[derive(Default)]
struct Includes {
    literal: Vec<String>,
    dynamic: Vec<String>,
}
impl<'ast> Visit<'ast> for Includes {
    fn visit_macro(&mut self, m: &'ast syn::Macro) {
        if m.path.is_ident("include") {
            match m.parse_body::<syn::LitStr>() {
                Ok(p) => self.literal.push(p.value()),
                Err(_) => self.dynamic.push(m.tokens.to_string()),
            }
        }
    }
}

impl Scope {
    pub fn load(repo: &Path, owned: &[PathBuf], roots: &[PathBuf]) -> Result<Self> {
        let mut scope = Scope::default();
        // Target roots and all mapped files are examined even if a profile selects only
        // part of a crate. Reachable modules can declare test-only files elsewhere.
        let mut files: BTreeSet<PathBuf> = owned.iter().cloned().collect();
        let mut reached = BTreeSet::new();
        let mut queue: Roots = roots
            .iter()
            .map(|p| (p.clone(), p.parent().unwrap().to_owned()))
            .collect();
        let mut seen = BTreeSet::new();
        while let Some((p, dir)) = queue.pop_front() {
            if !seen.insert((p.clone(), dir.clone())) {
                continue;
            }
            ensure!(
                p.starts_with(repo),
                "module outside the audited source tree: {}",
                p.display()
            );
            reached.insert(p.clone());
            files.insert(p.clone());
            let ast = syn::parse_file(&fs::read_to_string(&p)?)
                .with_context(|| p.display().to_string())?;
            follow(&ast.items, p.parent().unwrap(), &dir, &mut queue)
                .with_context(|| p.display().to_string())?;
            let mut includes = Includes::default();
            includes.visit_file(&ast);
            for literal in includes.literal {
                let path = p.parent().unwrap().join(literal).canonicalize()?;
                queue.push_back((path.clone(), module_dir(&path)));
            }
            for dynamic in includes.dynamic {
                // Registered prost facade owns only Cargo OUT_DIR output.
                ensure!(
                    p == repo.join("crates/gz-sim-proto/src/lib.rs")
                        && dynamic.replace(' ', "") == r#"concat!(env!("OUT_DIR"),"/gz.msgs.rs")"#,
                    "unresolved include! in {}: {dynamic}",
                    p.display()
                );
            }
        }
        for p in files {
            let text = fs::read_to_string(&p)?;
            let lines = text.lines().collect::<Vec<_>>();
            let ast = syn::parse_file(&text).with_context(|| p.display().to_string())?;
            let mut scan = Items {
                file: &p,
                parent: p.parent().unwrap().into(),
                dir: module_dir(&p),
                scope: &mut scope,
                lines: &lines,
            };
            scan.visit_file(&ast);
        }
        // A source file can have both a production and a test-only module mount.
        scope.external.retain(|p| !reached.contains(p));
        Ok(scope)
    }

    pub fn test(&self, p: &Path, first: u64, last: u64) -> bool {
        self.external.contains(p)
            || self
                .spans
                .get(p)
                .is_some_and(|v| v.iter().any(|&(a, b)| a <= first && last <= b))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn compound_cfg_keeps_every_alternative_available_to_production() {
        for condition in [
            "any(test, feature = \"trace\")",
            "all(unix, not(test))",
            "any()",
            "all()",
        ] {
            assert!(
                !requires_test(&syn::parse_str(condition).unwrap()),
                "{condition}"
            );
        }
        for condition in [
            "all(unix, test)",
            "any(all(test, unix), test)",
            "all(unix, any(test, all(feature = \"trace\", test)))",
        ] {
            assert!(
                requires_test(&syn::parse_str(condition).unwrap()),
                "{condition}"
            );
        }
    }

    #[test]
    fn only_proven_items_and_exclusively_test_imported_files_are_removed() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().canonicalize().unwrap();
        let lib = root.join("lib.rs");
        fs::write(
            &lib,
            concat!(
                "mod shared;\n",
                "#[cfg(test)] #[path=\"shared.rs\"] mod shared_again;\n",
                "#[cfg(test)] mod harness;\n",
                "#[cfg(test)] fn helper() {}\n",
                "fn main_logic(){\n #[cfg(test)] let extra=1;\n}\n",
                "#[cfg(any(test, feature=\"normal\"))] fn conditional() {}\n",
                "struct T; impl T {\n #[cfg(test)] fn check(){}\n}\n"
            ),
        )
        .unwrap();
        let shared = root.join("shared.rs");
        fs::write(&shared, "fn normal(){}").unwrap();
        let harness = root.join("harness.rs");
        fs::write(&harness, "fn helper(){}").unwrap();
        let scope = Scope::load(
            &root,
            &[harness.clone(), shared.clone()],
            std::slice::from_ref(&lib),
        )
        .unwrap();
        assert!(scope.test(&lib, 4, 4));
        assert!(scope.test(&lib, 10, 10));
        assert!(!scope.test(&lib, 5, 7));
        assert!(!scope.test(&lib, 6, 6));
        assert!(!scope.test(&lib, 8, 8));
        assert!(scope.test(&harness, 1, 1));
        assert!(!scope.test(&shared, 1, 1));
    }
    #[test]
    fn shared_lines_literal_includes_and_unresolved_includes_remain_conservative() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().canonicalize().unwrap();
        let lib = root.join("lib.rs");
        let helper = root.join("helper.rs");
        fs::write(&helper, "pub fn included(){}").unwrap();
        fs::write(
            &lib,
            concat!(
                "include!(\"helper.rs\");\n",
                "#[cfg(test)] #[path=\"helper.rs\"] mod again;\n",
                "#[test] fn test_only(){} pub fn production(){}\n"
            ),
        )
        .unwrap();
        let scope = Scope::load(
            &root,
            std::slice::from_ref(&helper),
            std::slice::from_ref(&lib),
        )
        .unwrap();
        assert!(!scope.test(&helper, 1, 1));
        assert!(!scope.test(&lib, 3, 3));
        fs::write(&lib, "include!(env!(\"UNKNOWN_PATH\"));").unwrap();
        assert!(Scope::load(&root, &[], &[lib]).is_err());
    }
}
