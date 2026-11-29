//! A tape's summary as Markdown: what to look at first, so nobody has to dig
//! through the raw records. It is written next to the tape when the tape is
//! finished, and printed by the host tool (`tape summary`).
//!
//! Sections: the marks with what happened around each, the problems the
//! records show by themselves, time per step, frame timing, the calibration
//! per target, and the whole timeline.

use std::collections::BTreeMap;
use std::fmt::Write as _;

use super::timeline::{Event, What, clock, timeline};
use super::{FrameRecord, Header, Millis, Record, Tape};

/// Timeline lines shown around a mark (ms before and after it).
const AROUND_MARK_MS: Millis = 5000.0;
/// The full timeline is cut after this many lines.
const MAX_TIMELINE_LINES: usize = 600;
/// A frame slower than this misses the 20 fps the scan is sized for (ms).
const SLOW_FRAME_MS: f32 = 50.0;

/// `CALIB_PHASE` values (`frame_out::calib_phase`).
const PHASE_ALIGNING: f64 = 2.0;
const PHASE_HOLDING: f64 = 3.0;

/// Summarise `tape` as Markdown.
pub fn summary(tape: &Tape) -> String {
    let events = timeline(tape);
    let steps = step_of_frames(tape);
    let mut s = String::new();
    title(&mut s, tape);
    marks(&mut s, tape, &events, &steps);
    problems(&mut s, tape, &events);
    per_step(&mut s, tape, &steps);
    frame_timing(&mut s, tape);
    calibration(&mut s, tape);
    full_timeline(&mut s, &events);
    s
}

fn title(s: &mut String, tape: &Tape) {
    let h = &tape.header;
    let frames: Vec<&FrameRecord> = tape.frames().collect();
    let duration = frames.last().map_or(0.0, |f| f.t_ms);
    let _ = writeln!(s, "# Field tape {}\n", h.started_utc);
    let app =
        h.app.as_object().map(|o| o.iter().map(|(k, v)| format!("{k}: {}", v.as_str().unwrap_or(&v.to_string()))).collect::<Vec<_>>());
    if let Some(app) = app.filter(|a| !a.is_empty()) {
        let _ = writeln!(s, "- {}", app.join(" · "));
    }
    let state = match tape.end() {
        Some(e) => format!("finished ({})", e.reason),
        None => "cut off (the app stopped before the tape was finished)".into(),
    };
    let _ = writeln!(
        s,
        "- {state}; {} of frames, {} frames, {} marks, {} clips",
        clock(duration),
        frames.len(),
        tape.marks().count(),
        tape.clips().count()
    );
    if h.frames_before > 0 {
        let _ = writeln!(s, "- started {} frames into the engine's life: a replay does not start in the same state", h.frames_before);
    }
    if let Some(e) = tape.end().filter(|e| e.write_failures > 0) {
        let _ = writeln!(s, "- {} frame files were not written: {}", e.write_failures, e.write_error.as_deref().unwrap_or("?"));
    }
    s.push('\n');
}

/// The guided step each frame was taken in (from the app's `step` events).
fn step_of_frames(tape: &Tape) -> BTreeMap<u64, String> {
    let mut step = "(none)".to_string();
    let mut out = BTreeMap::new();
    for r in &tape.records {
        match r {
            Record::App { event, .. } if event.kind == "step" => step = event.text("step").unwrap_or("?").to_string(),
            Record::Frame(f) => {
                out.insert(f.seq, step.clone());
            }
            _ => {}
        }
    }
    out
}

fn marks(s: &mut String, tape: &Tape, events: &[Event], steps: &BTreeMap<u64, String>) {
    let marks: Vec<_> = tape.marks().collect();
    if marks.is_empty() {
        return;
    }
    let _ = writeln!(s, "## Marks\n");
    for m in marks {
        let step = steps.range(..=m.seq).next_back().map_or("?", |(_, st)| st.as_str());
        let clip = m.clip.map_or("no clip (budget spent)".to_string(), |c| format!("clip {c}"));
        let _ = writeln!(s, "### Mark {} at {} — {}\n", m.id, clock(m.t_ms), m.cause.describe());
        let _ = writeln!(s, "Step {step}, {clip}, frame {}.\n", m.seq);
        let _ = writeln!(s, "```");
        for e in events.iter().filter(|e| (e.t_ms - m.t_ms).abs() <= AROUND_MARK_MS) {
            let _ = writeln!(s, "{}  {}", clock(e.t_ms), e.what);
        }
        let _ = writeln!(s, "```\n");
    }
}

fn problems(s: &mut String, tape: &Tape, events: &[Event]) {
    let mut found = Vec::new();
    for e in events {
        let line = match &e.what {
            What::Error { .. } => Some(e.what.to_string()),
            What::Slot { slot, value: Some(v), .. } if *v != 0.0 && is_trouble_slot(slot) => Some(e.what.to_string()),
            What::Notice { level, .. } if level.eq_ignore_ascii_case("warning") => Some(e.what.to_string()),
            What::Gap(ms) if *ms > 2000.0 => Some(e.what.to_string()),
            _ => None,
        };
        if let Some(l) = line {
            found.push(format!("{}  {l}", clock(e.t_ms)));
        }
    }
    let frames: Vec<&FrameRecord> = tape.frames().collect();
    let slow = frames.iter().filter(|f| f.proc_ms > SLOW_FRAME_MS).count();
    if !frames.is_empty() && slow * 20 > frames.len() {
        found.push(format!("{} % of frames took over {SLOW_FRAME_MS} ms in the engine", 100 * slow / frames.len()));
    }
    let _ = writeln!(s, "## Problems the records show\n");
    if found.is_empty() {
        let _ = writeln!(s, "None (no errors, rejections, stops, warnings or long pauses).\n");
    } else {
        for l in found {
            let _ = writeln!(s, "- {l}");
        }
        s.push('\n');
    }
}

fn is_trouble_slot(slot: &str) -> bool {
    matches!(slot, "CALIB_REJECTION" | "CALIB_EXHAUSTED" | "SCAN_STOP_REASON" | "FOREIGN_MARKERS")
}

fn per_step(s: &mut String, tape: &Tape, steps: &BTreeMap<u64, String>) {
    let detected = tape.header.slot("DETECTED");
    let mut rows: Vec<(String, Millis, Millis, usize, usize)> = Vec::new();
    for f in tape.frames() {
        let step = steps.get(&f.seq).cloned().unwrap_or_default();
        let seen = f.get(detected).is_some_and(|v| v > 0.0) as usize;
        match rows.last_mut() {
            Some(r) if r.0 == step => {
                r.2 = f.t_ms;
                r.3 += 1;
                r.4 += seen;
            }
            _ => rows.push((step, f.t_ms, f.t_ms, 1, seen)),
        }
    }
    if rows.is_empty() {
        return;
    }
    let _ = writeln!(s, "## Steps\n\n| step | from | for | frames | board seen |\n|---|---|---|---|---|");
    for (step, from, to, n, seen) in rows {
        let _ = writeln!(s, "| {step} | {} | {:.1} s | {n} | {} % |", clock(from), (to - from) / 1e3, 100 * seen / n);
    }
    s.push('\n');
}

fn frame_timing(s: &mut String, tape: &Tape) {
    let frames: Vec<&FrameRecord> = tape.frames().collect();
    if frames.len() < 2 {
        return;
    }
    let intervals: Vec<f64> = frames.windows(2).map(|w| (w[1].ts_ns - w[0].ts_ns) as f64 / 1e6).filter(|d| *d > 0.0).collect();
    let proc: Vec<f64> = frames.iter().map(|f| f.proc_ms as f64).collect();
    let exposure: Vec<f64> = frames.iter().filter(|f| f.exposure_ns > 0).map(|f| f.exposure_ns as f64 / 1e6).collect();
    let mut sizes: BTreeMap<(u32, u32), usize> = BTreeMap::new();
    for f in &frames {
        *sizes.entry((f.width, f.height)).or_default() += 1;
    }
    let _ = writeln!(s, "## Frames\n");
    if let Some(m) = percentile(&intervals, 0.5) {
        let _ = writeln!(
            s,
            "- {:.1} frames/s (median interval {m:.1} ms, 95 % under {:.1} ms)",
            1e3 / m,
            percentile(&intervals, 0.95).unwrap_or(m)
        );
    }
    if let (Some(p50), Some(p95), Some(max)) = (percentile(&proc, 0.5), percentile(&proc, 0.95), percentile(&proc, 1.0)) {
        let _ = writeln!(s, "- engine time per frame: median {p50:.1} ms, 95 % {p95:.1} ms, max {max:.1} ms");
    }
    if let (Some(p50), Some(max)) = (percentile(&exposure, 0.5), percentile(&exposure, 1.0)) {
        let _ = writeln!(s, "- exposure: median {p50:.2} ms, max {max:.2} ms");
    }
    let sizes: Vec<String> = sizes.iter().map(|((w, h), n)| format!("{w}x{h} ({n})")).collect();
    let _ = writeln!(s, "- frame sizes: {}\n", sizes.join(", "));
}

/// Per calibration target: how long it was on screen, how long the board
/// was found, held and aligned, and which check kept it from fitting.
fn calibration(s: &mut String, tape: &Tape) {
    let h = &tape.header;
    let (Some(target), Some(phase), Some(fit), Some(active)) =
        (h.slot("CALIB_TARGET_INDEX"), h.slot("CALIB_PHASE"), h.slot("CALIB_FIT"), h.slot("CALIB_ACTIVE"))
    else {
        return;
    };
    let captured_bit = h.events.get("CALIB_CAPTURED").copied().unwrap_or(0);
    let events = h.slot("EVENTS");
    let checks = fit_checks(h);
    #[derive(Default)]
    struct Target {
        first_ms: Millis,
        shown_ms: Millis,
        aligning_ms: Millis,
        holding_ms: Millis,
        captured: usize,
        unmet_ms: Vec<Millis>,
    }
    let mut targets: BTreeMap<i64, Target> = BTreeMap::new();
    let frames: Vec<&FrameRecord> = tape.frames().collect();
    for w in frames.windows(2) {
        let (f, dt) = (w[0], (w[1].t_ms - w[0].t_ms).min(200.0));
        let Some(t) = f.get(Some(target)).filter(|_| f.get(Some(active)).is_some_and(|a| a > 0.0)) else { continue };
        let entry =
            targets.entry(t as i64).or_insert_with(|| Target { first_ms: f.t_ms, unmet_ms: vec![0.0; checks.len()], ..Target::default() });
        entry.shown_ms += dt;
        match f.get(Some(phase)) {
            Some(p) if p == PHASE_ALIGNING => {
                entry.aligning_ms += dt;
                let met = f.get(Some(fit)).map_or(0, |v| v as u32);
                for (i, (bit, _)) in checks.iter().enumerate() {
                    if met & bit == 0 {
                        entry.unmet_ms[i] += dt;
                    }
                }
            }
            Some(p) if p == PHASE_HOLDING => entry.holding_ms += dt,
            _ => {}
        }
        if f.get(events).is_some_and(|e| e as u32 & captured_bit != 0) {
            entry.captured += 1;
        }
    }
    if targets.is_empty() {
        return;
    }
    let names: Vec<&str> = checks.iter().map(|(_, n)| n.as_str()).collect();
    let _ = writeln!(s, "## Calibration targets\n");
    let _ = writeln!(s, "Time each check did not fit while aligning, as a share of the aligning time.\n");
    let _ = writeln!(s, "| target | first shown | on screen | aligning | holding | captured | {} |", names.join(" | "));
    let _ = writeln!(s, "|---|---|---|---|---|---|{}", "---|".repeat(names.len()));
    for (i, t) in &targets {
        let unmet: Vec<String> = t
            .unmet_ms
            .iter()
            .map(|ms| if t.aligning_ms > 0.0 { format!("{:.0} %", 100.0 * ms / t.aligning_ms) } else { "–".into() })
            .collect();
        let _ = writeln!(
            s,
            "| {i} | {} | {:.1} s | {:.1} s | {:.1} s | {} | {} |",
            clock(t.first_ms),
            t.shown_ms / 1e3,
            t.aligning_ms / 1e3,
            t.holding_ms / 1e3,
            t.captured,
            unmet.join(" | ")
        );
    }
    s.push('\n');
}

/// The `CALIB_FIT` bits and their names, from the tape's labels.
fn fit_checks(h: &Header) -> Vec<(u32, String)> {
    match h.labels.get("CALIB_FIT") {
        Some(l) => l.iter().filter_map(|(bit, name)| Some((bit.parse().ok()?, name.clone()))).collect(),
        None => Vec::new(),
    }
}

fn full_timeline(s: &mut String, events: &[Event]) {
    let _ = writeln!(s, "## Timeline\n\n```");
    for e in events.iter().take(MAX_TIMELINE_LINES) {
        let _ = writeln!(s, "{}  {}", clock(e.t_ms), e.what);
    }
    if events.len() > MAX_TIMELINE_LINES {
        let _ = writeln!(s, "… {} more lines (`tape timeline` prints all)", events.len() - MAX_TIMELINE_LINES);
    }
    let _ = writeln!(s, "```");
}

/// The `q` quantile (0–1) by nearest rank; `None` for no values.
fn percentile(values: &[f64], q: f64) -> Option<f64> {
    if values.is_empty() {
        return None;
    }
    let mut v = values.to_vec();
    v.sort_by(f64::total_cmp);
    let i = ((q * (v.len() - 1) as f64).round() as usize).min(v.len() - 1);
    Some(v[i])
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use super::super::tests::{frame, header, text};
    use super::super::{AppEvent, End, Mark, MarkCause, Record};
    use super::*;

    #[test]
    fn a_mark_shows_its_surroundings_and_trouble_is_listed() {
        let step =
            |s: &str| Record::App { t_ms: 0.0, event: AppEvent { kind: "step".into(), fields: [("step".to_string(), s.into())].into() } };
        let mut records = vec![step("SCAN")];
        records.extend((0..20).map(|i| frame(i, [1.0, 20.0, 1.0, 0.0, 0.0, 0.0])));
        records.extend((20..40).map(|i| frame(i, [1.0, 20.0, 1.0, 0.0, 2.0, 0.0])));
        records.push(Record::Mark(Mark {
            id: 1,
            t_ms: 1000.0,
            seq: 20,
            cause: MarkCause::Auto { reason: "scan stopped".into() },
            clip: Some(1),
        }));
        records.push(Record::End(End { t_ms: 2000.0, reason: "closed".into(), frames: 40, write_failures: 0, write_error: None }));
        let tape = Tape::read(Path::new(""), text(&header(), &records).as_bytes()).unwrap();
        let md = summary(&tape);
        assert!(md.contains("### Mark 1 at 00:01.0 — auto: scan stopped"), "{md}");
        assert!(md.contains("Step SCAN, clip 1, frame 20."), "{md}");
        assert!(md.contains("SCAN_STOP_REASON = board moved"), "{md}");
        assert!(md.contains("| SCAN | 00:00.0 | 1.9 s | 40 | 100 % |"), "{md}");
        assert!(md.contains("finished (closed)"), "{md}");
    }

    #[test]
    fn percentiles_by_nearest_rank() {
        let v = [5.0, 1.0, 3.0, 2.0, 4.0];
        assert_eq!(percentile(&v, 0.5), Some(3.0));
        assert_eq!(percentile(&v, 1.0), Some(5.0));
        assert_eq!(percentile(&[], 0.5), None);
    }
}
