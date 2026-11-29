//! Writes a tape while the app runs (see `scan_algo::tape` for the format).
//!
//! Everything but pixels goes into `tape.jsonl` as it happens, one line per
//! record, so a killed app loses at most the last line. Pixels are costly:
//! the last [`TapeSettings::pre_s`] seconds of frames are held in memory and
//! written only when a mark comes, together with the frames of the
//! [`TapeSettings::post_s`] seconds after it. A thumbnail a second shows the
//! rest.

use std::collections::{BTreeMap, VecDeque};
use std::fs::{self, File};
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant, SystemTime};

use scan_algo::imu::GyroSample;
use scan_algo::laser::YuvFrame;
use scan_algo::rolling::RowClock;
use scan_algo::tape::{self, AppEvent, ClipInfo, End, FrameRecord, Header, Mark, MarkCause, Millis, Record, TapeSettings, json_floats};
use serde_json::Value;

use super::images::{Gray, ImageWriter, Job, thumbnail};
use super::names;
use crate::calib::record::utc_id;
use crate::frame_out::h;

/// Saved engine files larger than this are left out of the snapshot (bytes).
const MAX_SNAPSHOT_FILE: u64 = 1 << 20;

/// What the app tells the recorder when it starts it.
#[derive(Debug, Default, serde::Deserialize)]
#[serde(default)]
pub struct StartArgs {
    /// Build, phone model, …: copied into the header.
    pub app: Value,
    pub settings: TapeSettings,
}

/// The engine's state the recorder starts from.
pub struct EngineState<'a> {
    pub dir: &'a Path,
    pub config: Option<&'a str>,
    pub frames_before: u64,
}

/// A frame held in memory until a mark saves it, or until it is too old.
struct HeldFrame {
    seq: u64,
    ts_ns: i64,
    width: u32,
    height: u32,
    i420: Vec<u8>,
}

/// The clip being written: the frames before its mark are queued, the
/// ones after it go straight to the writer until `until_ns`.
struct OpenClip {
    id: u32,
    first_seq: u64,
    last_seq: u64,
    until_ns: i64,
    frames: u32,
}

pub struct TapeRecorder {
    dir: PathBuf,
    out: BufWriter<File>,
    t0: Instant,
    settings: TapeSettings,
    seq: u64,
    /// The sensor time of the last frame.
    last_ts_ns: Option<i64>,
    held: VecDeque<HeldFrame>,
    held_bytes: usize,
    /// Buffers of frames that aged out, for the next ones.
    spare: Vec<Vec<u8>>,
    writer: ImageWriter,
    clip: Option<OpenClip>,
    clips: u32,
    marks: u32,
    auto_marks: u32,
    last_auto_ms: Option<Millis>,
    last_thumb_ms: Option<Millis>,
    last_layers_ms: Option<Millis>,
    last_messages: Option<String>,
    /// Header values the automatic marks watch, from the last frame.
    last_rejection: f32,
    last_stop: f32,
}

impl TapeRecorder {
    /// Start a tape in a new directory under `root`.
    pub fn start(root: &Path, args: StartArgs, engine: EngineState) -> io::Result<TapeRecorder> {
        let started_utc = utc_id(SystemTime::now());
        let dir = (1..)
            .map(|i| root.join(if i == 1 { format!("tape-{started_utc}") } else { format!("tape-{started_utc}-{i}") }))
            .find(|d| !d.exists())
            .expect("a free name");
        fs::create_dir_all(&dir)?;
        let s = args.settings;
        // the frames before and after a mark, at up to 30 fps, plus thumbnails
        let capacity = ((s.pre_s + s.post_s) * 30.0).ceil() as usize + 16;
        let mut rec = TapeRecorder {
            out: BufWriter::new(File::create(dir.join(tape::TAPE_FILE))?),
            dir,
            t0: Instant::now(),
            settings: s,
            seq: 0,
            last_ts_ns: None,
            held: VecDeque::new(),
            held_bytes: 0,
            spare: Vec::new(),
            writer: ImageWriter::new(2, capacity),
            clip: None,
            clips: 0,
            marks: 0,
            auto_marks: 0,
            last_auto_ms: None,
            last_thumb_ms: None,
            last_layers_ms: None,
            last_messages: None,
            last_rejection: 0.0,
            last_stop: 0.0,
        };
        let header = Header {
            version: tape::VERSION,
            started_utc,
            app: args.app,
            settings: s,
            frames_before: engine.frames_before,
            config: engine.config.map(str::to_string),
            snapshot: snapshot(engine.dir),
            slots: names::slots(),
            labels: names::labels(),
            events: names::events(),
            commands: names::commands(),
        };
        rec.line(&Record::Header(Box::new(header)))?;
        Ok(rec)
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    fn now(&self) -> Millis {
        self.t0.elapsed().as_secs_f64() * 1e3
    }

    pub fn configure(&mut self, json: &str) -> io::Result<()> {
        self.line(&Record::Configure { t_ms: self.now(), json: json.to_string() })
    }

    pub fn command(&mut self, code: i32, arg: &str, reply: &str) -> io::Result<()> {
        self.line(&Record::Command { t_ms: self.now(), code, arg: arg.to_string(), reply: reply.to_string() })
    }

    pub fn gyro(&mut self, samples: &[GyroSample]) -> io::Result<()> {
        if samples.is_empty() {
            return Ok(());
        }
        self.line(&Record::Gyro { samples: samples.to_vec() })
    }

    /// The status messages the app pulled; written only when they changed.
    pub fn messages(&mut self, json: &str) -> io::Result<()> {
        if self.last_messages.as_deref() == Some(json) {
            return Ok(());
        }
        self.last_messages = Some(json.to_string());
        let json = serde_json::from_str(json).unwrap_or_else(|_| Value::String(json.to_string()));
        self.line(&Record::Messages { t_ms: self.now(), json })
    }

    pub fn app(&mut self, event: AppEvent) -> io::Result<()> {
        self.line(&Record::App { t_ms: self.now(), event })
    }

    pub fn error(&mut self, during: &str, msg: &str) -> io::Result<()> {
        let t_ms = self.now();
        self.line(&Record::Error { t_ms, during: during.to_string(), msg: msg.to_string() })?;
        self.auto_mark(&format!("{during} failed"))
    }

    /// One frame through the engine: `out` is its result (or why it failed),
    /// `took` the time the engine spent on it.
    pub fn frame(&mut self, f: &YuvFrame, clock: &RowClock, out: Result<&[f32], &str>, took: Duration) -> io::Result<()> {
        let seq = self.seq;
        self.seq += 1;
        let t_ms = self.now();
        let (width, height) = (f.width() as u32, f.height() as u32);
        self.last_ts_ns = Some(clock.start_ns);
        self.keep_pixels(seq, clock.start_ns, f);
        let thumb = self.thumbnail_due(t_ms) && self.write_thumbnail(seq, f);
        let head = out.map(|o| &o[..h::LEN.min(o.len())]).unwrap_or_default();
        let layers =
            out.ok().filter(|o| o.len() > h::LEN && (self.clip.is_some() || self.layers_due(t_ms))).map(|o| json_floats(&o[h::LEN..]));
        let record = FrameRecord {
            seq,
            t_ms,
            ts_ns: clock.start_ns,
            readout_ns: clock.readout_ns,
            exposure_ns: clock.exposure_ns,
            width,
            height,
            proc_ms: took.as_secs_f32() * 1e3,
            head: json_floats(head),
            layers,
            thumb,
        };
        self.line(&Record::Frame(Box::new(record)))?;
        if let Err(msg) = out {
            return self.error("process", msg);
        }
        self.end_clip_if_done(clock.start_ns)?;
        self.watch(head)
    }

    /// Mark the moment: the frames held and the next ones are saved as a clip.
    /// Returns the mark's description for the app.
    pub fn mark(&mut self, cause: MarkCause) -> io::Result<String> {
        self.marks += 1;
        let id = self.marks;
        let clip = self.open_clip();
        let t_ms = self.now();
        self.line(&Record::Mark(Mark { id, t_ms, seq: self.seq.saturating_sub(1), cause, clip }))?;
        self.flush()?;
        Ok(match clip {
            Some(c) => format!("mark {id} saved with clip {c}"),
            None => format!("mark {id} saved without pixels: the tape holds {} clips already", self.settings.max_clips),
        })
    }

    pub fn flush(&mut self) -> io::Result<()> {
        self.out.flush()
    }

    /// Close the tape: the open clip ends, the writers finish, and the
    /// summary is written next to it. Returns the tape's directory.
    pub fn finish(mut self, reason: &str) -> io::Result<PathBuf> {
        if let Some(c) = self.clip.take() {
            self.line(&Record::Clip(ClipInfo { id: c.id, first_seq: c.first_seq, last_seq: c.last_seq, frames: c.frames }))?;
        }
        let report = self.writer.finish();
        let lost = report.failed + report.dropped;
        let write_error = report
            .first_error
            .or_else(|| (report.dropped > 0).then(|| format!("{} frames dropped: the writers fell behind", report.dropped)));
        let end = End {
            t_ms: self.t0.elapsed().as_secs_f64() * 1e3,
            reason: reason.to_string(),
            frames: self.seq,
            write_failures: lost,
            write_error,
        };
        serde_json::to_writer(&mut self.out, &Record::End(end))?;
        self.out.write_all(b"\n")?;
        self.out.flush()?;
        let tape = tape::Tape::open(&self.dir)?;
        fs::write(self.dir.join(tape::SUMMARY_FILE), tape::summary::summary(&tape))?;
        Ok(self.dir)
    }

    fn line(&mut self, record: &Record) -> io::Result<()> {
        serde_json::to_writer(&mut self.out, record)?;
        self.out.write_all(b"\n")
    }

    /// Hold the frame for a later mark, or send it to the open clip.
    fn keep_pixels(&mut self, seq: u64, ts_ns: i64, f: &YuvFrame) {
        let mut i420 = self.spare.pop().unwrap_or_default();
        f.write_packed_planar(&mut i420);
        let (width, height) = (f.width() as u32, f.height() as u32);
        if let Some(clip) = &mut self.clip {
            clip.last_seq = seq;
            clip.frames += 1;
            let path = tape::clip_frame_path(&self.dir, clip.id, seq);
            self.writer.submit(Job { path, image: i420_image(width, height, i420) });
            return;
        }
        if self.settings.pre_s <= 0.0 {
            self.spare.push(i420);
            return;
        }
        self.held_bytes += i420.len();
        self.held.push_back(HeldFrame { seq, ts_ns, width, height, i420 });
        let max_bytes = self.settings.max_ring_mb as usize * (1 << 20);
        let window_ns = (self.settings.pre_s * 1e9) as i64;
        while let Some(old) = self.held.front() {
            // a camera clock restart (ts going back) also ages the frames out
            let aged = ts_ns - old.ts_ns > window_ns || old.ts_ns > ts_ns;
            if !(aged || self.held_bytes > max_bytes) || self.held.len() == 1 {
                break;
            }
            let old = self.held.pop_front().expect("checked");
            self.held_bytes -= old.i420.len();
            if self.spare.len() < 4 {
                self.spare.push(old.i420);
            }
        }
    }

    /// Open a clip with the held frames, or extend the open one. `None`
    /// when the tape's clips are used up, or no frame came yet.
    fn open_clip(&mut self) -> Option<u32> {
        let post_ns = (self.settings.post_s * 1e9) as i64;
        // before the first frame there is nothing to clip
        let until_ns = self.last_ts_ns?.saturating_add(post_ns);
        if let Some(c) = &mut self.clip {
            c.until_ns = c.until_ns.max(until_ns);
            return Some(c.id);
        }
        if self.clips >= self.settings.max_clips {
            return None;
        }
        self.clips += 1;
        let id = self.clips;
        let first_seq = self.held.front().map_or(self.seq, |f| f.seq);
        let mut clip = OpenClip { id, first_seq, last_seq: first_seq, until_ns, frames: 0 };
        for f in std::mem::take(&mut self.held) {
            clip.last_seq = f.seq;
            clip.frames += 1;
            self.writer.submit(Job { path: tape::clip_frame_path(&self.dir, id, f.seq), image: i420_image(f.width, f.height, f.i420) });
        }
        self.held_bytes = 0;
        self.clip = Some(clip);
        Some(id)
    }

    fn end_clip_if_done(&mut self, ts_ns: i64) -> io::Result<()> {
        if let Some(c) = self.clip.take_if(|c| ts_ns >= c.until_ns) {
            self.line(&Record::Clip(ClipInfo { id: c.id, first_seq: c.first_seq, last_seq: c.last_seq, frames: c.frames }))?;
        }
        Ok(())
    }

    fn thumbnail_due(&self, t_ms: Millis) -> bool {
        let every = self.settings.thumb_every_s * 1e3;
        every > 0.0 && self.last_thumb_ms.is_none_or(|t| t_ms - t >= every)
    }

    fn write_thumbnail(&mut self, seq: u64, f: &YuvFrame) -> bool {
        self.last_thumb_ms = Some(self.now());
        let image = thumbnail(f.luma(), f.y_stride(), (f.width(), f.height()), self.settings.thumb_scale as usize);
        self.writer.submit(Job { path: tape::thumb_path(&self.dir, seq), image })
    }

    fn layers_due(&mut self, t_ms: Millis) -> bool {
        let every = self.settings.layers_every_s * 1e3;
        let due = every > 0.0 && self.last_layers_ms.is_none_or(|t| t_ms - t >= every);
        if due {
            self.last_layers_ms = Some(t_ms);
        }
        due
    }

    /// Mark by itself when the engine reports trouble: a calibration it
    /// would not save, or a scan it stopped.
    fn watch(&mut self, head: &[f32]) -> io::Result<()> {
        let value = |i: usize| head.get(i).copied().filter(|v| v.is_finite()).unwrap_or(0.0);
        let (rejection, stop) = (value(h::CALIB_REJECTION), value(h::SCAN_STOP_REASON));
        let rose = |now: f32, before: f32| now != 0.0 && now != before;
        let reason = if rose(rejection, self.last_rejection) {
            Some(format!("camera calibration not accepted (rejection {rejection})"))
        } else if rose(stop, self.last_stop) {
            Some(format!(
                "scan stopped ({})",
                names::labels()["SCAN_STOP_REASON"].get(&(stop as i64).to_string()).cloned().unwrap_or_default()
            ))
        } else {
            None
        };
        (self.last_rejection, self.last_stop) = (rejection, stop);
        match reason {
            Some(r) => self.auto_mark(&r),
            None => Ok(()),
        }
    }

    /// An automatic mark, unless too many were set or the last was too recent.
    pub fn auto_mark(&mut self, reason: &str) -> io::Result<()> {
        let now = self.now();
        let s = self.settings;
        if self.auto_marks >= s.max_auto_marks || self.last_auto_ms.is_some_and(|t| now - t < s.auto_mark_gap_s * 1e3) {
            return Ok(());
        }
        self.auto_marks += 1;
        self.last_auto_ms = Some(now);
        self.mark(MarkCause::Auto { reason: reason.to_string() }).map(drop)
    }
}

/// A packed planar I420 frame as the grey image it is stored as.
fn i420_image(width: u32, height: u32, i420: Vec<u8>) -> Gray {
    Gray { width, height: height * 3 / 2, pixels: i420 }
}

/// The engine's saved files: small text files directly in its directory.
fn snapshot(dir: &Path) -> BTreeMap<String, String> {
    let Ok(entries) = fs::read_dir(dir) else { return BTreeMap::new() };
    entries
        .filter_map(Result::ok)
        .filter(|e| e.metadata().is_ok_and(|m| m.is_file() && m.len() <= MAX_SNAPSHOT_FILE))
        .filter_map(|e| Some((e.file_name().into_string().ok()?, fs::read_to_string(e.path()).ok()?)))
        .collect()
}
