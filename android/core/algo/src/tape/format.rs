//! The tape's records: what one line of `tape.jsonl` holds.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::imu::GyroSample;

/// The version this build writes and reads. It changes only when an existing
/// record changes meaning; new fields (with defaults) and new kinds keep it.
pub const VERSION: u32 = 1;

/// The record file in a tape's directory.
pub const TAPE_FILE: &str = "tape.jsonl";
/// The summary written when the tape is finished.
pub const SUMMARY_FILE: &str = "summary.md";
/// Clip frames: `clips/<clip>/<seq>.png`, packed planar I420 as an 8-bit grey
/// image `width` × `height · 3/2` (luma on top, then the U and the V plane).
pub const CLIPS_DIR: &str = "clips";
/// Thumbnails: `thumbs/<seq>.png`, the luma plane scaled down.
pub const THUMBS_DIR: &str = "thumbs";

/// Milliseconds since the tape started (the recorder's monotonic clock).
pub type Millis = f64;

/// One line of the tape.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Record {
    /// The first line, once.
    Header(Box<Header>),
    /// The app's configuration JSON, as the engine got it.
    Configure {
        t_ms: Millis,
        json: String,
    },
    /// A command and the engine's reply.
    Command {
        t_ms: Millis,
        code: i32,
        arg: String,
        reply: String,
    },
    /// Gyroscope samples, in the order the engine got them (before the next frame).
    Gyro {
        samples: Vec<GyroSample>,
    },
    Frame(Box<FrameRecord>),
    /// The status messages the app pulled, when they changed.
    Messages {
        t_ms: Millis,
        json: Value,
    },
    /// Something the app did or showed (see [`AppEvent`]).
    App {
        t_ms: Millis,
        event: AppEvent,
    },
    Mark(Mark),
    /// A clip whose frames are all handed to the writer.
    Clip(ClipInfo),
    /// A call into the engine failed.
    Error {
        t_ms: Millis,
        during: String,
        msg: String,
    },
    /// The last line of a tape that was finished (not cut off).
    End(End),
    /// A kind a later version added.
    #[serde(other)]
    Unknown,
}

/// What stays the same for the whole tape.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Header {
    pub version: u32,
    /// Start, `YYYYMMDD-HHMMSS` UTC.
    pub started_utc: String,
    /// What the app said about itself and the phone (build, model, …).
    #[serde(default)]
    pub app: Value,
    pub settings: TapeSettings,
    /// Frames the engine processed before the tape started: 0 when the tape
    /// saw the engine from its creation, so a replay starts in the same state.
    pub frames_before: u64,
    /// The configuration in force when the tape started.
    #[serde(default)]
    pub config: Option<String>,
    /// The engine's saved files (calibrations, plane, shape) when the tape
    /// started, by file name: a replay starts from them.
    #[serde(default)]
    pub snapshot: BTreeMap<String, String>,
    /// The frame header's slots by name, in this build.
    pub slots: BTreeMap<String, usize>,
    /// Labels for coded slot values: slot → code (an integer, as text) → label.
    #[serde(default)]
    pub labels: BTreeMap<String, BTreeMap<String, String>>,
    /// Event bits of the `EVENTS` slot by name.
    #[serde(default)]
    pub events: BTreeMap<String, u32>,
    /// Command codes by name.
    #[serde(default)]
    pub commands: BTreeMap<String, i32>,
}

impl Header {
    /// What a simulated session puts into [`Header::app`] as `source`.
    pub const SIMULATION: &str = "simulation";

    /// Whether the tape was recorded from simulated frames (the engine
    /// tests). Anything else is a real recording: its pixels may show the
    /// user's home and never leave their machine (see [`super::trim`]).
    pub fn is_simulated(&self) -> bool {
        self.app.get("source").and_then(Value::as_str) == Some(Self::SIMULATION)
    }

    pub fn slot(&self, name: &str) -> Option<usize> {
        self.slots.get(name).copied()
    }

    pub fn command_name(&self, code: i32) -> String {
        self.commands.iter().find(|(_, c)| **c == code).map_or_else(|| format!("#{code}"), |(n, _)| n.clone())
    }

    pub fn label(&self, slot: &str, code: f64) -> String {
        let code = (code as i64).to_string();
        self.labels.get(slot).and_then(|l| l.get(&code)).cloned().unwrap_or(code)
    }
}

/// How much the recorder keeps. Pixel data is the costly part, so it is kept
/// only around marks: the few seconds before one (held in memory) and after it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TapeSettings {
    /// Seconds of full frames held in memory, saved when a mark comes.
    pub pre_s: f64,
    /// Seconds of full frames saved after a mark.
    pub post_s: f64,
    /// Clips at most per tape; later marks are recorded without pixels.
    pub max_clips: u32,
    /// Marks the recorder sets by itself, at most per tape.
    pub max_auto_marks: u32,
    /// The least time between two automatic marks (s).
    pub auto_mark_gap_s: f64,
    /// A thumbnail every this many seconds (0: none).
    pub thumb_every_s: f64,
    /// Thumbnails are the luma plane scaled down by this factor.
    pub thumb_scale: u32,
    /// The frame's layers are kept every this many seconds (0: never),
    /// and for every frame of a clip.
    pub layers_every_s: f64,
    /// The in-memory frames' size limit (MB): fewer seconds are held when
    /// frames are large.
    pub max_ring_mb: u32,
}

impl Default for TapeSettings {
    fn default() -> Self {
        TapeSettings {
            pre_s: 3.0,
            post_s: 1.0,
            max_clips: 8,
            max_auto_marks: 6,
            auto_mark_gap_s: 20.0,
            thumb_every_s: 1.0,
            thumb_scale: 4,
            layers_every_s: 1.0,
            max_ring_mb: 600,
        }
    }
}

/// One frame through the engine.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct FrameRecord {
    /// The tape's frame counter (0 = the first frame on the tape).
    pub seq: u64,
    pub t_ms: Millis,
    /// Sensor timestamp, rolling-shutter readout and exposure (ns), as the engine got them.
    pub ts_ns: i64,
    #[serde(default)]
    pub readout_ns: i64,
    #[serde(default)]
    pub exposure_ns: i64,
    pub width: u32,
    pub height: u32,
    /// Time inside the engine (ms).
    #[serde(default)]
    pub proc_ms: f32,
    /// The result's header slots (`None` for NaN, "not set"). Empty when the engine failed.
    #[serde(default)]
    pub head: Vec<Option<f32>>,
    /// The result's layers after the header, when kept (see [`TapeSettings::layers_every_s`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub layers: Option<Vec<Option<f32>>>,
    /// A thumbnail was written for this frame.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub thumb: bool,
}

impl FrameRecord {
    /// A header slot's value; `None` when the slot is missing or not set.
    pub fn get(&self, slot: Option<usize>) -> Option<f64> {
        slot.and_then(|i| self.head.get(i).copied().flatten()).map(f64::from)
    }
}

/// Floats as JSON allows them: NaN (and infinities) as `None`.
pub fn json_floats(v: &[f32]) -> Vec<Option<f32>> {
    v.iter().map(|&x| x.is_finite().then_some(x)).collect()
}

/// What the app did or showed: a `type` and its fields, as the app sent it.
/// Known types (docs/field-tape.md): `step`, `panel`, `notice`, `tap`,
/// `focus`, `lifecycle`, `camera`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct AppEvent {
    #[serde(rename = "type")]
    pub kind: String,
    #[serde(flatten)]
    pub fields: BTreeMap<String, Value>,
}

impl AppEvent {
    pub fn text(&self, field: &str) -> Option<&str> {
        self.fields.get(field).and_then(Value::as_str)
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mark {
    pub id: u32,
    pub t_ms: Millis,
    /// The last frame before the mark.
    pub seq: u64,
    pub cause: MarkCause,
    /// The clip holding the frames around it; `None` when the tape's clip
    /// budget was spent.
    pub clip: Option<u32>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "by", rename_all = "snake_case")]
pub enum MarkCause {
    /// The user tapped *Mark problem*.
    User { note: String },
    /// The recorder or the app saw trouble.
    Auto { reason: String },
}

impl MarkCause {
    pub fn describe(&self) -> String {
        match self {
            MarkCause::User { note } if note.is_empty() => "marked by the user".into(),
            MarkCause::User { note } => format!("marked by the user: {note}"),
            MarkCause::Auto { reason } => format!("auto: {reason}"),
        }
    }
}

/// A clip's frames: `seq` `first_seq..=last_seq` (each frame's file is
/// named by its seq; a frame the writer could not keep up with is missing).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClipInfo {
    pub id: u32,
    pub first_seq: u64,
    pub last_seq: u64,
    /// Frames handed to the writer.
    pub frames: u32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct End {
    pub t_ms: Millis,
    pub reason: String,
    pub frames: u64,
    /// Frame files the writer failed to write, and its first error.
    #[serde(default)]
    pub write_failures: u32,
    #[serde(default)]
    pub write_error: Option<String>,
}
