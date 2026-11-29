//! A tape played back through the engine on a computer.
//!
//! The engine starts from the tape's snapshot of its saved files and gets
//! every configuration, command and gyroscope batch in the order the phone
//! gave them. Frames whose pixels are on the tape (the clips) are processed;
//! the others are skipped, as if the camera had dropped them.
//!
//! The result is compared with what the phone's engine said, slot by slot,
//! for the frames both have. Two kinds of slots are told apart:
//!
//! - **pixel slots** depend on the frame alone (corners, markers, the
//!   stripe): the same engine must give the same values, wherever the clip
//!   lies in the session;
//! - **state slots** depend also on what the engine collected before
//!   (calibration, gyro fit, board shape): they agree only where the replay
//!   saw the frames that built that state, e.g. a clip from the session's
//!   start, or a tape with every frame in clips.
//!
//! A newer engine replaying an older tape shows what the change does on
//! real frames.
//!
//! Background jobs (the calibration solve, the board-shape fit) finish
//! after a different number of frames than on the phone, because the
//! replay does not run in real time; state slots can differ around them.

use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use scan_algo::laser::YuvFrame;
use scan_algo::rolling::RowClock;
use scan_algo::tape::{FrameRecord, Header, Record, Tape, json_floats};
use serde_json::Value;

use super::images::read_png;
use super::names;
use crate::engine::Engine;
use crate::frame_out::h;

/// Slots that depend on the frame's pixels only.
pub(crate) const PIXEL_SLOTS: &[(&str, f32)] = &[
    ("DETECTED", 0.0),
    ("N_CORNERS", 0.0),
    ("N_MARKERS", 0.0),
    ("FOREIGN_MARKERS", 0.0),
    ("LASER_STATE", 0.0),
    ("LASER_POINTS", 0.0),
    ("CALIB_SHARP_CORNERS", 0.0),
];

/// Slots that depend on the engine's state as well, with the difference
/// still taken as equal.
const STATE_SLOTS: &[(&str, f32)] = &[
    ("K_OK", 0.0),
    ("FX", 0.5),
    ("REPROJ_RMS", 0.02),
    ("DISTANCE", 0.5),
    ("CAM_X", 0.5),
    ("CAM_Y", 0.5),
    ("CAM_Z", 0.5),
    ("SCAN_GATE", 0.0),
    ("GYRO_STATE", 0.0),
    ("SURFACE_STATE", 0.0),
    ("CALIB_TARGET_INDEX", 0.0),
    ("CALIB_PHASE", 0.0),
    ("CALIB_FIT", 0.0),
    ("SCAN_ON", 0.0),
    ("PLANE_OK", 0.0),
];

/// How one slot compared over the replayed frames.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SlotAgreement {
    pub slot: String,
    pub pixel: bool,
    pub compared: usize,
    pub equal: usize,
    /// The largest difference where both had a value.
    pub max_diff: f32,
    /// The first frame that differed: seq, phone, replay.
    pub first_diff: Option<(u64, Option<f32>, Option<f32>)>,
}

impl SlotAgreement {
    pub fn agrees(&self) -> bool {
        self.equal == self.compared
    }
}

/// A command whose reply differed.
#[derive(Clone, Debug, PartialEq)]
pub struct ReplyDiff {
    pub t_ms: f64,
    pub command: String,
    pub phone: String,
    pub replay: String,
}

#[derive(Debug)]
pub struct Replay {
    /// The replay as a tape: the phone's records with the frames and
    /// replies of the replay; frames without pixels are left out.
    pub tape: Tape,
    pub frames: usize,
    pub replayed: usize,
    pub slots: Vec<SlotAgreement>,
    pub replies: Vec<ReplyDiff>,
    /// Calls into the engine that failed in the replay.
    pub errors: Vec<String>,
}

impl Replay {
    /// Whether every pixel slot agreed on every replayed frame.
    pub fn pixels_agree(&self) -> bool {
        self.slots.iter().filter(|s| s.pixel).all(SlotAgreement::agrees)
    }

    /// Whether every compared slot agreed.
    pub fn all_agree(&self) -> bool {
        self.slots.iter().all(SlotAgreement::agrees)
    }

    /// The comparison as Markdown.
    pub fn report(&self) -> String {
        let mut s = String::new();
        let _ = writeln!(s, "# Replay of {}\n", self.tape.header.started_utc);
        let _ = writeln!(
            s,
            "{} of {} frames had pixels and were replayed. Pixel slots {}; state slots {}.\n",
            self.replayed,
            self.frames,
            if self.pixels_agree() { "agree" } else { "DIFFER" },
            if self.slots.iter().filter(|s| !s.pixel).all(SlotAgreement::agrees) { "agree" } else { "differ" },
        );
        let _ = writeln!(s, "| slot | kind | equal | max diff | first difference (frame: phone → replay) |\n|---|---|---|---|---|");
        for a in &self.slots {
            let first = a.first_diff.map_or(String::new(), |(seq, p, r)| format!("{seq}: {} → {}", show(p), show(r)));
            let _ = writeln!(
                s,
                "| {} | {} | {}/{} | {} | {first} |",
                a.slot,
                if a.pixel { "pixel" } else { "state" },
                a.equal,
                a.compared,
                if a.max_diff > 0.0 { format!("{:.3}", a.max_diff) } else { String::new() }
            );
        }
        if !self.replies.is_empty() {
            let _ = writeln!(s, "\n## Command replies that differ\n");
            for r in &self.replies {
                let _ = writeln!(
                    s,
                    "- {} `{}`: phone \u{201c}{}\u{201d}, replay \u{201c}{}\u{201d}",
                    scan_algo::tape::timeline::clock(r.t_ms),
                    r.command,
                    r.phone,
                    r.replay
                );
            }
        }
        if !self.errors.is_empty() {
            let _ = writeln!(s, "\n## Errors in the replay\n");
            for e in &self.errors {
                let _ = writeln!(s, "- {e}");
            }
        }
        s
    }
}

fn show(v: Option<f32>) -> String {
    v.map_or("–".into(), |v| format!("{v}"))
}

/// Replay `tape` through a fresh engine working in `work` (emptied first).
pub fn replay(tape: &Tape, work: &Path) -> Result<Replay, String> {
    let io = |what: &str, e: std::io::Error| format!("{what} {}: {e}", work.display());
    let _ = fs::remove_dir_all(work);
    let engine_dir = work.join("engine");
    fs::create_dir_all(&engine_dir).map_err(|e| io("cannot create", e))?;
    for (name, text) in &tape.header.snapshot {
        // names come from the tape: only plain file names
        if Path::new(name).file_name().is_some_and(|n| n == name.as_str()) {
            fs::write(engine_dir.join(name), text).map_err(|e| io("cannot write the snapshot into", e))?;
        }
    }
    let sessions = work.join("sessions");
    let mut engine = Engine::new(engine_dir).map_err(|e| format!("engine: {e}"))?;
    let mut errors = Vec::new();
    if let Some(cfg) = &tape.header.config
        && let Err(e) = engine.configure(&local_config(cfg, &sessions))
    {
        errors.push(format!("start config: {e}"));
    }
    let pixels = tape.clip_frames();
    let compare = Comparison::new(&tape.header);
    let mut agreements = compare.empty();
    let mut records = Vec::with_capacity(tape.records.len());
    let mut replies = Vec::new();
    let (mut frames, mut replayed) = (0, 0);
    let mut buf = Vec::new();
    for r in &tape.records {
        match r {
            Record::Configure { t_ms, json } => {
                if let Err(e) = engine.configure(&local_config(json, &sessions)) {
                    errors.push(format!("{}: configure: {e}", scan_algo::tape::timeline::clock(*t_ms)));
                }
                records.push(r.clone());
            }
            Record::Command { t_ms, code, arg, reply } => {
                let again = engine.command(*code, arg);
                if &again != reply {
                    replies.push(ReplyDiff {
                        t_ms: *t_ms,
                        command: tape.header.command_name(*code),
                        phone: reply.clone(),
                        replay: again.clone(),
                    });
                }
                records.push(Record::Command { t_ms: *t_ms, code: *code, arg: arg.clone(), reply: again });
            }
            Record::Gyro { samples } => {
                engine.push_gyro(samples);
                records.push(r.clone());
            }
            Record::Messages { t_ms, .. } => {
                let json = engine.messages();
                records.push(Record::Messages { t_ms: *t_ms, json: serde_json::from_str(&json).unwrap_or(Value::String(json)) });
            }
            Record::Frame(f) => {
                frames += 1;
                let Some(path) = pixels.get(&f.seq) else { continue };
                let again = match process(&mut engine, f, path, &mut buf) {
                    Ok(again) => again,
                    Err(e) => {
                        errors.push(format!("frame {}: {e}", f.seq));
                        continue;
                    }
                };
                replayed += 1;
                compare.add(&mut agreements, f, &again);
                records.push(Record::Frame(Box::new(again)));
            }
            other => records.push(other.clone()),
        }
    }
    let header = Header {
        slots: names::slots(),
        labels: names::labels(),
        events: names::events(),
        commands: names::commands(),
        ..tape.header.clone()
    };
    let tape = Tape { dir: tape.dir.clone(), header, records, cut_off: tape.cut_off };
    Ok(Replay { tape, frames, replayed, slots: agreements, replies, errors })
}

/// One recorded frame through `engine`, from its clip file.
fn process(engine: &mut Engine, f: &FrameRecord, path: &Path, buf: &mut Vec<f32>) -> Result<FrameRecord, String> {
    let img = read_png(path).map_err(|e| e.to_string())?;
    let (w, hgt) = (f.width as usize, f.height as usize);
    if img.width as usize != w || img.height as usize != hgt * 3 / 2 {
        return Err(format!("{}: {}x{} is not a {w}x{hgt} I420 frame", path.display(), img.width, img.height));
    }
    let frame = YuvFrame::from_packed_planar(w, hgt, &img.pixels).map_err(|e| e.to_string())?;
    let clock = RowClock { start_ns: f.ts_ns, readout_ns: f.readout_ns, exposure_ns: f.exposure_ns, height: hgt as f64 };
    let t0 = std::time::Instant::now();
    let out = engine.process(&frame, clock).map_err(|e| e.to_string())?;
    buf.clear();
    buf.extend_from_slice(out);
    engine.clear_events();
    let layers = f.layers.as_ref().filter(|_| buf.len() > h::LEN).map(|_| json_floats(&buf[h::LEN..]));
    Ok(FrameRecord { proc_ms: t0.elapsed().as_secs_f32() * 1e3, head: json_floats(&buf[..h::LEN.min(buf.len())]), layers, ..f.clone() })
}

/// The phone's configuration with its storage paths moved into `sessions`.
fn local_config(json: &str, sessions: &Path) -> String {
    match serde_json::from_str::<Value>(json) {
        Ok(Value::Object(mut cfg)) => {
            if cfg.get("sessions_root").is_some_and(|v| !v.is_null()) {
                cfg.insert("sessions_root".into(), Value::String(sessions.to_string_lossy().into_owned()));
            }
            Value::Object(cfg).to_string()
        }
        _ => json.to_string(),
    }
}

/// Which slots are compared, at which index on the tape and in this build.
struct Comparison {
    slots: Vec<(String, bool, f32, usize, usize)>,
}

impl Comparison {
    fn new(tape: &Header) -> Comparison {
        let here = names::slots();
        let slots = PIXEL_SLOTS
            .iter()
            .map(|s| (s, true))
            .chain(STATE_SLOTS.iter().map(|s| (s, false)))
            .filter_map(|(&(name, tol), pixel)| Some((name.to_string(), pixel, tol, tape.slot(name)?, *here.get(name)?)))
            .collect();
        Comparison { slots }
    }

    fn empty(&self) -> Vec<SlotAgreement> {
        self.slots.iter().map(|(name, pixel, ..)| SlotAgreement { slot: name.clone(), pixel: *pixel, ..SlotAgreement::default() }).collect()
    }

    fn add(&self, agreements: &mut [SlotAgreement], phone: &FrameRecord, replay: &FrameRecord) {
        for ((_, _, tol, at_phone, at_here), a) in self.slots.iter().zip(agreements) {
            let p = phone.head.get(*at_phone).copied().flatten();
            let r = replay.head.get(*at_here).copied().flatten();
            a.compared += 1;
            let equal = match (p, r) {
                (Some(p), Some(r)) => {
                    let d = (p - r).abs();
                    a.max_diff = a.max_diff.max(d);
                    d <= *tol
                }
                (None, None) => true,
                _ => false,
            };
            if equal {
                a.equal += 1;
            } else if a.first_diff.is_none() {
                a.first_diff = Some((phone.seq, p, r));
            }
        }
    }
}

/// A default place for a replay's working files: beside the tape.
pub fn default_work_dir(tape: &Path) -> PathBuf {
    let name = tape.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_else(|| "tape".into());
    std::env::temp_dir().join(format!("{name}-replay"))
}
