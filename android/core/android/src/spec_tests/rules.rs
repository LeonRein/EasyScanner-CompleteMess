//! Every rule of docs/workflow.md has a test that names it (section 10),
//! and every open deviation of section 11 has a test that shows it.
//!
//! A test names the rules it checks in a comment `// spec: T-3-skip, P9`
//! (Rust and Kotlin alike) right above it. A test that fails because the
//! code still deviates from the specification is marked where it fails:
//!
//! - a Rust test with `#[ignore = "spec §11.3 …"]`;
//! - a cell of the matrix tests with a `// deviation: §11.3` comment above
//!   its entry in their table of deviating cells (checked and reported, not
//!   failed: a deviation can hide the cell's input);
//! - a Kotlin test with a `// deviation: §11.3` comment above its
//!   `@Category(KnownDeviation::class)`.
//!
//! The CI runs the marked tests as expected failures that only report: a
//! marked test that passes fails its step, so the mark goes once the code
//! is fixed.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

use super::workflow_doc;

/// What tags a test with the rules it checks: a line comment of its own.
const SPEC_TAG: &str = "// spec:";
/// How a test is marked as failing for a deviation of section 11: a Rust
/// test's ignore reason, or a Kotlin test's comment above its category.
const DEVIATION_MARKS: [&str; 2] = ["#[ignore = \"spec §11.", "// deviation: §11."];
const DEVIATION_ITEM: &str = "§11.";

/// Rule ids the tests cannot check automatically, and why (section 10,
/// "Not testable automatically"). Each one is reported to the
/// specification's owner.
const UNTESTABLE: &[(&str, &str)] = &[];

const JOURNEY: &str = "needs the app driven on its real screen with a simulated camera (the journey harness)";
const EXPOSURE: &str = "needs the app's per-step exposure control";
const SCAN_SIZE: &str = "needs the app's scan-size benchmark at Start";
const POSE_CHECKS: &str = "needs one pose-check function that both the panel and the overlay read";
const CORE_TODO: &str = "a core test is still to be written";

/// Rules whose test waits for a harness or a part of the app that is not
/// on this branch yet, and what it waits for. They are reported, not
/// failed; a rule listed here that has a test fails, so the list shrinks.
const AWAITING: &[(&str, &str)] = &[
    ("L-resume", JOURNEY),
    ("L-pause", JOURNEY),
    ("I-pause", JOURNEY),
    ("L-camera-lost", JOURNEY),
    ("L-camera-error", JOURNEY),
    ("L-permission", JOURNEY),
    ("L-process-killed", JOURNEY),
    ("I-camera-changed", JOURNEY),
    ("T-nav-step-sent", JOURNEY),
    ("T-5-back", JOURNEY),
    ("T-5-discard", JOURNEY),
    ("T-6-back", JOURNEY),
    ("T-6-copy-failed", JOURNEY),
    ("T-expert-enter", JOURNEY),
    ("T-expert-isolated", JOURNEY),
    ("T-4-dark", EXPOSURE),
    ("T-5-dark", EXPOSURE),
    ("T-4-shape-refined", CORE_TODO),
    ("T-5-placed-timeout", CORE_TODO),
];

/// Open items of section 11 whose test waits in the same way.
const AWAITING_DEVIATIONS: &[(usize, &str)] = &[
    (4, JOURNEY),
    (6, JOURNEY),
    (7, JOURNEY),
    (9, JOURNEY),
    (10, JOURNEY),
    (11, JOURNEY),
    (12, JOURNEY),
    (13, EXPOSURE),
    (14, JOURNEY),
    (16, JOURNEY),
    (17, JOURNEY),
    (18, SCAN_SIZE),
    (28, POSE_CHECKS),
];

/// Every rule id of `doc`: the `T-…`, `I-…`, `L-…` ids in backticks and
/// the principles `P1`…, in the order of first mention.
fn rule_ids(doc: &str) -> Vec<String> {
    let mut ids: Vec<String> = Vec::new();
    let mut push = |id: &str| {
        if !ids.iter().any(|i| i == id) {
            ids.push(id.to_string());
        }
    };
    for (i, chunk) in doc.split('`').enumerate() {
        if i % 2 == 1 && is_rule_id(chunk) {
            push(chunk);
        }
    }
    // principles are introduced in bold: `**P1 – Only this session counts.**`
    for heading in doc.split("**").skip(1).step_by(2) {
        if let Some(p) = heading.split_whitespace().next().filter(|p| is_principle(p)) {
            push(p);
        }
    }
    ids
}

fn is_principle(s: &str) -> bool {
    s.strip_prefix('P').is_some_and(|n| !n.is_empty() && n.chars().all(|c| c.is_ascii_digit()))
}

fn is_rule_id(s: &str) -> bool {
    if is_principle(s) {
        return true;
    }
    let Some((kind, rest)) = s.split_once('-') else { return false };
    matches!(kind, "T" | "I" | "L")
        && !rest.is_empty()
        && rest.chars().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-')
        && !rest.ends_with('-')
}

/// How section 11 marks an item the code no longer deviates from. The
/// item keeps its number, so the citations of the others stay right.
const FIXED_MARK: &str = "*(fixed)*";

/// One numbered item of section 11 ("Where the code differs today").
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct DeviationItem {
    number: usize,
    fixed: bool,
}

/// The numbered items of section 11, in order.
fn deviation_items(doc: &str) -> Vec<DeviationItem> {
    let section = doc.split("\n## 11.").nth(1).unwrap_or("");
    let section = section.split("\n## ").next().unwrap_or("");
    section
        .lines()
        .filter_map(|l| l.split_once(". "))
        .filter_map(|(n, text)| Some(DeviationItem { number: n.parse().ok()?, fixed: text.starts_with(FIXED_MARK) }))
        .collect()
}

/// The repository's test sources: the core's and the app's.
fn test_sources() -> Vec<PathBuf> {
    let android = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let roots = [
        android.join("core/android/src"),
        android.join("core/algo/src"),
        android.join("app/src/test"),
        android.join("app/src/testRelease"),
    ];
    let mut files = Vec::new();
    let mut todo: Vec<PathBuf> = roots.to_vec();
    while let Some(dir) = todo.pop() {
        let Ok(entries) = std::fs::read_dir(&dir) else { continue };
        for path in entries.flatten().map(|e| e.path()) {
            if path.is_dir() {
                todo.push(path);
            } else if path.extension().is_some_and(|e| e == "rs" || e == "kt") {
                files.push(path);
            }
        }
    }
    files.sort();
    files
}

/// The rule ids named by `// spec:` tags in `source`, with the line they
/// are on. Words of a tag that are no rule id (a trailing remark) are left out.
fn tagged(source: &str) -> impl Iterator<Item = (usize, &str)> {
    source
        .lines()
        .enumerate()
        .filter_map(|(n, line)| Some((n + 1, line.trim_start().strip_prefix(SPEC_TAG)?)))
        .flat_map(|(n, list)| list.split([',', ' ']).filter(|w| is_rule_id(w)).map(move |id| (n, id)))
}

/// The section 11 items that tests in `source` are marked as failing for.
fn deviations_cited(source: &str) -> impl Iterator<Item = usize> + '_ {
    source
        .lines()
        .map(str::trim_start)
        .filter(|l| DEVIATION_MARKS.iter().any(|m| l.starts_with(m)))
        .flat_map(|l| l.match_indices(DEVIATION_ITEM).map(move |(at, _)| &l[at + DEVIATION_ITEM.len()..]))
        .filter_map(|rest| rest.chars().take_while(char::is_ascii_digit).collect::<String>().parse().ok())
}

fn relative(path: &Path) -> String {
    path.to_string_lossy().split("/android/").last().unwrap_or_default().to_string()
}

#[test]
fn every_rule_has_a_test() {
    let doc = workflow_doc();
    let ids = rule_ids(&doc);
    assert!(ids.len() > 90, "only {} rule ids found in docs/workflow.md", ids.len());
    let mut covered = BTreeSet::new();
    let mut unknown = Vec::new();
    for file in test_sources() {
        let Ok(source) = std::fs::read_to_string(&file) else { continue };
        for (line, id) in tagged(&source) {
            if ids.iter().any(|i| i == id) {
                covered.insert(id.to_string());
            } else {
                unknown.push(format!("{}:{line}: `{id}`", relative(&file)));
            }
        }
    }
    assert!(unknown.is_empty(), "tests name rules the specification does not have:\n{}", unknown.join("\n"));
    let missing: Vec<&str> =
        ids.iter().map(String::as_str).filter(|id| !covered.contains(*id) && !UNTESTABLE.iter().any(|(u, _)| u == id)).collect();
    let (awaiting, missing): (Vec<&str>, Vec<&str>) = missing.into_iter().partition(|id| AWAITING.iter().any(|(a, _)| a == id));
    for id in &awaiting {
        let why = AWAITING.iter().find(|(a, _)| a == id).map_or("", |(_, w)| w);
        eprintln!("rule {id} has no test yet: {why}");
    }
    assert!(missing.is_empty(), "{} of {} rules have no test: {}", missing.len(), ids.len(), missing.join(" "));
    let stale: Vec<&str> = AWAITING.iter().map(|(id, _)| *id).filter(|id| covered.contains(*id) || !ids.iter().any(|i| i == id)).collect();
    assert!(
        stale.is_empty(),
        "rules listed as awaiting a test that have one, or that the specification no longer has: {}",
        stale.join(" ")
    );
}

#[test]
fn every_known_deviation_has_a_test() {
    let items = deviation_items(&workflow_doc());
    assert!(items.len() >= 19, "section 11 lists {} items", items.len());
    let mut cited = BTreeSet::new();
    for file in test_sources() {
        if let Ok(source) = std::fs::read_to_string(&file) {
            cited.extend(deviations_cited(&source));
        }
    }
    let open = |n: &usize| items.iter().any(|i| i.number == *n && !i.fixed);
    let awaits = |n: usize| AWAITING_DEVIATIONS.iter().find(|(a, _)| *a == n).map(|(_, why)| *why);
    let untested = items.iter().filter(|i| !i.fixed && !cited.contains(&i.number));
    let (awaiting, missing): (Vec<&DeviationItem>, Vec<&DeviationItem>) = untested.partition(|i| awaits(i.number).is_some());
    for i in awaiting {
        eprintln!("§11.{} has no test yet: {}", i.number, awaits(i.number).unwrap_or_default());
    }
    let missing: Vec<String> = missing.iter().map(|i| format!("§11.{}", i.number)).collect();
    assert!(missing.is_empty(), "deviations without a test: {}", missing.join(" "));
    let stale_wait: Vec<String> =
        AWAITING_DEVIATIONS.iter().filter(|(n, _)| cited.contains(n) || !open(n)).map(|(n, _)| format!("§11.{n}")).collect();
    assert!(stale_wait.is_empty(), "deviations listed as awaiting a test that have one or are no longer open: {}", stale_wait.join(" "));
    let stale: Vec<String> = cited.iter().filter(|n| !open(n)).map(|n| format!("§11.{n}")).collect();
    assert!(stale.is_empty(), "tests are marked for deviations section 11 no longer lists as open: {}", stale.join(" "));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rule_ids_are_found_in_backticks_and_bold_principles() {
        let doc = "**P1 – Only this.** text `T-3-skip` and `I-pause`, `P12`, not `T-`, `x-1`, `T-A` or `CALIB_STATE`.\n\
                   **P2 – Next.** again `T-3-skip`; a cell `T-5-placed`.";
        assert_eq!(rule_ids(doc), ["T-3-skip", "I-pause", "P12", "T-5-placed", "P1", "P2"]);
    }

    #[test]
    fn tags_list_ids_after_the_marker() {
        let src = "// spec: T-3-skip, P9\nfn a() {}\n    // spec: I-pause (the resume half)\nlet s = \"// spec: T-1-x\";";
        let got: Vec<(usize, &str)> = tagged(src).collect();
        assert_eq!(got, [(1, "T-3-skip"), (1, "P9"), (3, "I-pause")]);
    }

    #[test]
    fn section_11_items_are_counted() {
        let doc = "## 10. Tests\n1. not this\n## 11. Where\n\nIntro.\n\n1. One\n   more.\n2. *(fixed)* Two\n10. Ten\n## 12. Next\n3. no";
        let item = |number, fixed| DeviationItem { number, fixed };
        assert_eq!(deviation_items(doc), [item(1, false), item(2, true), item(10, false)]);
        let src = "#[ignore = \"spec §11.3 and §11.12: …\"]\n// deviation: §11.4\n// see §11.5\nlet s = \"#[ignore = \\\"spec §11.6\";";
        assert_eq!(deviations_cited(src).collect::<Vec<_>>(), [3, 12, 4]);
    }
}
