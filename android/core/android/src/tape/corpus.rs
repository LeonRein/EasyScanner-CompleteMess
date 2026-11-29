//! The regression corpus: real recordings, trimmed to the frames that show
//! one problem, that every build must replay as expected (`tape corpus`).
//!
//! A corpus is a directory with one directory per case. A case is a trimmed
//! tape (`tape trim`) plus:
//!
//! - `case.json`: why the case exists and what the replay must show
//!   ([`Case`]): the checks are the case's point, written by hand;
//! - `baseline.json`: the replay's pixel slots per frame, written by
//!   `tape corpus --update`. Any change to them fails the case until the
//!   baseline is updated, so a change of what the engine sees in real frames
//!   is always a reviewed diff.
//!
//! Privacy: a case from a real recording holds no image at all (its
//! frames may show the user's home, and the corpus is in the public
//! repository): `tape trim` leaves them out, and a case that holds one
//! anyway fails ([`real_images`]). Only a simulated tape's case keeps
//! pixels.
//!
//! A case may hold at most [`MAX_CASE_BYTES`]: the corpus has to stay quick
//! to check and small enough for the repository. Keep a case to the few
//! frames that show its problem (`tape trim --every`).

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use scan_algo::tape::timeline::{engine_story, timeline};
use scan_algo::tape::trim::size_on_disk;
use scan_algo::tape::{Record, Tape};
use serde::{Deserialize, Serialize};

use super::replay::{PIXEL_SLOTS, replay};

/// The most a case may hold on disk (bytes).
pub const MAX_CASE_BYTES: u64 = 8 << 20;

const CASE_FILE: &str = "case.json";
const BASELINE_FILE: &str = "baseline.json";

/// `case.json`.
#[derive(Debug, Deserialize)]
pub struct Case {
    /// What the recording shows, and where it came from.
    pub about: String,
    #[serde(default)]
    pub checks: Vec<Check>,
}

/// What the replay of a case must show.
#[derive(Debug, Deserialize)]
#[serde(tag = "check", rename_all = "snake_case")]
pub enum Check {
    /// On at least `share` of the replayed frames in `frames` (all when
    /// left out), `slot` lies in `min..=max`.
    SlotShare {
        slot: String,
        #[serde(default)]
        frames: Option<[u64; 2]>,
        #[serde(default = "neg_inf")]
        min: f64,
        #[serde(default = "inf")]
        max: f64,
        #[serde(default = "one")]
        share: f64,
    },
    /// The replay's engine events include this line (as `tape timeline` prints it).
    StoryContains { text: String },
    /// … and do not include it.
    StoryLacks { text: String },
}

fn neg_inf() -> f64 {
    f64::NEG_INFINITY
}

fn inf() -> f64 {
    f64::INFINITY
}

fn one() -> f64 {
    1.0
}

/// `baseline.json`: the replay's pixel slots per frame.
#[derive(Debug, Default, PartialEq, Serialize, Deserialize)]
struct Baseline {
    slots: Vec<String>,
    frames: BTreeMap<u64, Vec<Option<f32>>>,
}

#[derive(Debug)]
pub struct CaseResult {
    pub name: String,
    pub about: String,
    pub replayed: usize,
    pub failures: Vec<String>,
}

#[derive(Debug, Default)]
pub struct Report {
    pub cases: Vec<CaseResult>,
}

impl Report {
    pub fn passed(&self) -> bool {
        self.cases.iter().all(|c| c.failures.is_empty())
    }

    pub fn text(&self) -> String {
        let mut s = String::new();
        for c in &self.cases {
            let verdict = if c.failures.is_empty() { "ok" } else { "FAILED" };
            let _ = writeln!(s, "{verdict:6} {} ({} frames): {}", c.name, c.replayed, c.about);
            for f in &c.failures {
                let _ = writeln!(s, "         - {f}");
            }
        }
        let failed = self.cases.iter().filter(|c| !c.failures.is_empty()).count();
        let _ = writeln!(s, "{} cases, {failed} failed", self.cases.len());
        s
    }
}

/// Check every case under `dir`; with `update`, write this build's
/// baselines instead of comparing with them.
pub fn check(dir: &Path, update: bool) -> Result<Report, String> {
    let mut cases: Vec<PathBuf> = fs::read_dir(dir)
        .map_err(|e| format!("{}: {e}", dir.display()))?
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.join(CASE_FILE).is_file())
        .collect();
    cases.sort();
    let work = std::env::temp_dir().join(format!("es-corpus-{}", std::process::id()));
    let mut report = Report::default();
    for case in cases {
        report.cases.push(check_case(&case, &work, update));
    }
    let _ = fs::remove_dir_all(&work);
    Ok(report)
}

fn check_case(dir: &Path, work: &Path, update: bool) -> CaseResult {
    let name = dir.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    let mut result = CaseResult { name, about: String::new(), replayed: 0, failures: Vec::new() };
    let case: Case = match fs::read_to_string(dir.join(CASE_FILE))
        .map_err(|e| e.to_string())
        .and_then(|t| serde_json::from_str(&t).map_err(|e| e.to_string()))
    {
        Ok(c) => c,
        Err(e) => {
            result.failures.push(format!("{CASE_FILE}: {e}"));
            return result;
        }
    };
    result.about = case.about.clone();
    match size_on_disk(dir) {
        Ok(n) if n > MAX_CASE_BYTES => {
            result.failures.push(format!("{:.1} MB, more than {} MB: trim it", n as f64 / 1e6, MAX_CASE_BYTES >> 20))
        }
        Ok(_) => {}
        Err(e) => result.failures.push(format!("size: {e}")),
    }
    let tape = match Tape::open(dir) {
        Ok(t) => t,
        Err(e) => {
            result.failures.push(format!("tape: {e}"));
            return result;
        }
    };
    if !tape.header.is_simulated() {
        let images = real_images(dir);
        if !images.is_empty() {
            result.failures.push(format!(
                "a real recording's images may not be in the corpus (privacy), remove them: {}",
                images.iter().map(|p| p.strip_prefix(dir).unwrap_or(p).display().to_string()).collect::<Vec<_>>().join(", ")
            ));
            return result;
        }
    }
    let replayed = match replay(&tape, &work.join(&result.name)) {
        Ok(r) => r,
        Err(e) => {
            result.failures.push(format!("replay: {e}"));
            return result;
        }
    };
    result.replayed = replayed.replayed;
    result.failures.extend(replayed.errors.iter().map(|e| format!("engine: {e}")));
    let story = engine_story(&timeline(&replayed.tape));
    for c in &case.checks {
        if let Some(f) = run_check(c, &replayed.tape, &story) {
            result.failures.push(f);
        }
    }
    let baseline = baseline_of(&replayed.tape);
    let path = dir.join(BASELINE_FILE);
    if update {
        if let Err(e) = serde_json::to_string_pretty(&baseline)
            .map_err(|e| e.to_string())
            .and_then(|t| fs::write(&path, t + "\n").map_err(|e| e.to_string()))
        {
            result.failures.push(format!("{BASELINE_FILE}: {e}"));
        }
    } else {
        match fs::read_to_string(&path)
            .map_err(|e| e.to_string())
            .and_then(|t| serde_json::from_str::<Baseline>(&t).map_err(|e| e.to_string()))
        {
            Ok(old) => result.failures.extend(baseline_diff(&old, &baseline)),
            Err(e) => result.failures.push(format!("{BASELINE_FILE}: {e} (write one with --update)")),
        }
    }
    result
}

/// Image files anywhere under `dir`.
pub fn real_images(dir: &Path) -> Vec<PathBuf> {
    const IMAGE: [&str; 7] = ["png", "jpg", "jpeg", "webp", "yuv", "i420", "raw"];
    let mut found = Vec::new();
    let mut todo = vec![dir.to_path_buf()];
    while let Some(d) = todo.pop() {
        for e in fs::read_dir(&d).into_iter().flatten().filter_map(Result::ok) {
            let p = e.path();
            if p.is_dir() {
                todo.push(p);
            } else if p.extension().is_some_and(|x| IMAGE.contains(&x.to_string_lossy().to_lowercase().as_str())) {
                found.push(p);
            }
        }
    }
    found.sort();
    found
}

fn run_check(check: &Check, tape: &Tape, story: &[String]) -> Option<String> {
    match check {
        Check::SlotShare { slot, frames, min, max, share } => {
            let Some(index) = tape.header.slot(slot) else { return Some(format!("no slot {slot} in this build")) };
            let in_window = |seq: u64| frames.is_none_or(|[a, b]| (a..=b).contains(&seq));
            let values: Vec<Option<f64>> = tape.frames().filter(|f| in_window(f.seq)).map(|f| f.get(Some(index))).collect();
            if values.is_empty() {
                return Some(format!("{slot}: no replayed frames in {frames:?}"));
            }
            let ok = values.iter().filter(|v| v.is_some_and(|v| (*min..=*max).contains(&v))).count();
            let got = ok as f64 / values.len() as f64;
            (got + 1e-9 < *share).then(|| {
                format!("{slot} in {min}..={max} on {:.0} % of {} frames, expected {:.0} %", 100.0 * got, values.len(), 100.0 * share)
            })
        }
        Check::StoryContains { text } => (!story.iter().any(|l| l == text)).then(|| format!("missing event \u{201c}{text}\u{201d}")),
        Check::StoryLacks { text } => story.iter().any(|l| l == text).then(|| format!("unexpected event \u{201c}{text}\u{201d}")),
    }
}

fn baseline_of(tape: &Tape) -> Baseline {
    let slots: Vec<(String, Option<usize>)> = PIXEL_SLOTS.iter().map(|(n, _)| (n.to_string(), tape.header.slot(n))).collect();
    let frames = tape
        .records
        .iter()
        .filter_map(|r| match r {
            Record::Frame(f) => Some((f.seq, slots.iter().map(|(_, i)| i.and_then(|i| f.head.get(i).copied().flatten())).collect())),
            _ => None,
        })
        .collect();
    Baseline { slots: slots.into_iter().map(|(n, _)| n).collect(), frames }
}

/// The ways `new` differs from `old`, at most a few lines.
fn baseline_diff(old: &Baseline, new: &Baseline) -> Vec<String> {
    if old.slots != new.slots {
        return vec![format!("the baseline's slots changed ({:?} → {:?}): run --update", old.slots, new.slots)];
    }
    let mut out = Vec::new();
    for (seq, values) in &new.frames {
        match old.frames.get(seq) {
            None => out.push(format!("frame {seq}: replayed now, not in the baseline")),
            Some(before) if before != values => {
                let diffs: Vec<String> = old
                    .slots
                    .iter()
                    .zip(before.iter().zip(values))
                    .filter(|(_, (a, b))| a != b)
                    .map(|(n, (a, b))| format!("{n} {} → {}", fmt(*a), fmt(*b)))
                    .collect();
                out.push(format!("frame {seq}: {}", diffs.join(", ")));
            }
            Some(_) => {}
        }
    }
    out.extend(old.frames.keys().filter(|s| !new.frames.contains_key(s)).map(|s| format!("frame {s}: in the baseline, not replayed")));
    let n = out.len();
    if n > 5 {
        out.truncate(5);
        out.push(format!("… {} more frames differ from the baseline", n - 5));
    }
    out
}

fn fmt(v: Option<f32>) -> String {
    v.map_or("–".into(), |v| v.to_string())
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    /// The repository's corpus (tests/field-corpus): every case replays as
    /// its checks and baseline say.
    #[test]
    fn field_corpus_replays_as_expected() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/field-corpus");
        let report = super::check(&dir, false).unwrap();
        eprint!("{}", report.text());
        assert!(report.passed(), "{}", report.text());
    }
}
