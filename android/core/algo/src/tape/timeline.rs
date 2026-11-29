//! What happened on a tape, as a list of events in time: the steps and
//! texts the app showed, the commands, and the changes of the engine's state
//! read from the frames' header slots. The summary prints it; a replay
//! compares its engine part with the replay's own.

use std::collections::BTreeMap;
use std::fmt;

use serde_json::Value;

use super::{FrameRecord, Millis, Record, Tape};

/// A slot whose changes are events, and how long a new value must last
/// before it counts (ms): a state that flickers for a frame is noise.
struct Watch {
    slot: &'static str,
    settle_ms: Millis,
}

/// The engine states the timeline follows.
const WATCHED: &[Watch] = &[
    Watch { slot: "STEP", settle_ms: 0.0 },
    Watch { slot: "DETECTED", settle_ms: 500.0 },
    Watch { slot: "K_OK", settle_ms: 0.0 },
    Watch { slot: "CALIB_ACTIVE", settle_ms: 0.0 },
    Watch { slot: "CALIB_TARGET_INDEX", settle_ms: 0.0 },
    Watch { slot: "CALIB_REJECTION", settle_ms: 0.0 },
    Watch { slot: "CALIB_RETRY_REASON", settle_ms: 0.0 },
    Watch { slot: "CALIB_EXHAUSTED", settle_ms: 0.0 },
    Watch { slot: "GYRO_STATE", settle_ms: 0.0 },
    Watch { slot: "SURFACE_STATE", settle_ms: 0.0 },
    Watch { slot: "FOREIGN_MARKERS", settle_ms: 500.0 },
    Watch { slot: "LASER_STATE", settle_ms: 500.0 },
    Watch { slot: "PLANE_ACTIVE", settle_ms: 0.0 },
    Watch { slot: "PLANE_OK", settle_ms: 0.0 },
    Watch { slot: "PLANE_ADVICE", settle_ms: 0.0 },
    Watch { slot: "PLACE_CHECK", settle_ms: 0.0 },
    Watch { slot: "SCAN_ON", settle_ms: 0.0 },
    Watch { slot: "SCAN_STOP_REASON", settle_ms: 0.0 },
];

/// A pause between two frames longer than this is an event (ms).
const GAP_MS: Millis = 500.0;

#[derive(Clone, Debug, PartialEq)]
pub struct Event {
    pub t_ms: Millis,
    pub what: What,
}

#[derive(Clone, Debug, PartialEq)]
pub enum What {
    /// The app's guided step.
    Step(String),
    /// The panel's title and instruction, when either changed.
    Panel {
        title: String,
        text: String,
    },
    Notice {
        level: String,
        text: String,
    },
    /// Any other app event, as `type: fields`.
    App(String),
    Command {
        name: String,
        arg: String,
        reply: String,
    },
    /// The configuration changed: the keys whose value changed.
    Configured(Vec<String>),
    /// A status message changed.
    Message {
        field: String,
        text: String,
    },
    /// The watched slots at the first frame, as `slot = value`.
    State(Vec<String>),
    /// A watched slot settled on a new value (`None`: not set).
    Slot {
        slot: String,
        value: Option<f64>,
        label: Option<String>,
    },
    /// One-shot engine events (`EVENTS` bits), by name.
    EngineEvent(String),
    FrameSize {
        width: u32,
        height: u32,
    },
    /// No frame for this long (ms): the app was paused, or frames were dropped.
    Gap(Millis),
    Mark {
        id: u32,
        cause: String,
        clip: Option<u32>,
    },
    Error {
        during: String,
        msg: String,
    },
}

impl What {
    /// Whether the engine (not the app) produced it: the part a replay
    /// through the same engine should reproduce.
    pub fn from_engine(&self) -> bool {
        matches!(self, What::State(_) | What::Slot { .. } | What::EngineEvent(_))
    }
}

impl fmt::Display for What {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            What::Step(s) => write!(f, "STEP {s}"),
            What::Panel { title, text } => write!(f, "panel \u{201c}{title}\u{201d}: {text}"),
            What::Notice { level, text } => write!(f, "notice ({level}): {text}"),
            What::App(s) => write!(f, "app {s}"),
            What::Command { name, arg, reply } if arg.is_empty() => write!(f, "cmd {name} → {reply}"),
            What::Command { name, arg, reply } => write!(f, "cmd {name}({arg}) → {reply}"),
            What::Configured(keys) => write!(f, "settings changed: {}", keys.join(", ")),
            What::Message { field, text } => write!(f, "msg {field}: {text}"),
            What::State(slots) => write!(f, "state: {}", slots.join(", ")),
            What::Slot { slot, value: None, .. } => write!(f, "{slot} = –"),
            What::Slot { slot, label: Some(l), .. } => write!(f, "{slot} = {l}"),
            What::Slot { slot, value: Some(v), .. } => write!(f, "{slot} = {v}"),
            What::EngineEvent(e) => write!(f, "event {e}"),
            What::FrameSize { width, height } => write!(f, "frame size {width}x{height}"),
            What::Gap(ms) => write!(f, "no frames for {:.1} s", ms / 1e3),
            What::Mark { id, cause, clip: Some(c) } => write!(f, "MARK {id} ({cause}), clip {c}"),
            What::Mark { id, cause, clip: None } => write!(f, "MARK {id} ({cause}), no clip"),
            What::Error { during, msg } => write!(f, "ERROR in {during}: {msg}"),
        }
    }
}

/// `mm:ss.s` from the tape's start.
pub fn clock(t_ms: Millis) -> String {
    let s = (t_ms / 1e3).max(0.0);
    format!("{:02}:{:04.1}", (s / 60.0).floor() as u64, s % 60.0)
}

/// Follows one slot, reporting a value once it has lasted `settle_ms`.
struct Settler {
    slot: String,
    index: Option<usize>,
    settle_ms: Millis,
    reported: Option<Option<f64>>,
    candidate: Option<(Option<f64>, Millis)>,
}

impl Settler {
    fn step(&mut self, f: &FrameRecord) -> Option<(Millis, Option<f64>)> {
        let v = f.get(self.index);
        if self.reported == Some(v) {
            self.candidate = None;
            return None;
        }
        let since = match self.candidate {
            Some((c, since)) if c == v => since,
            _ => {
                self.candidate = Some((v, f.t_ms));
                f.t_ms
            }
        };
        // the first frame's value is the starting state, reported at once
        if self.reported.is_none() || f.t_ms - since >= self.settle_ms {
            self.reported = Some(v);
            self.candidate = None;
            return Some((since, v));
        }
        None
    }
}

/// The tape's events in time order.
pub fn timeline(tape: &Tape) -> Vec<Event> {
    let h = &tape.header;
    let mut settlers: Vec<Settler> = WATCHED
        .iter()
        .filter_map(|w| {
            let index = h.slot(w.slot)?;
            Some(Settler { slot: w.slot.to_string(), index: Some(index), settle_ms: w.settle_ms, reported: None, candidate: None })
        })
        .collect();
    let events_slot = h.slot("EVENTS");
    let mut out = Vec::new();
    let mut config: Option<Value> = h.config.as_deref().and_then(|c| serde_json::from_str(c).ok());
    let mut messages: BTreeMap<String, String> = BTreeMap::new();
    let mut last_frame: Option<(Millis, u32, u32)> = None;
    let mut panel: Option<(String, String)> = None;
    for r in &tape.records {
        match r {
            Record::Frame(f) => {
                match last_frame {
                    Some((t, w, hgt)) => {
                        if f.t_ms - t > GAP_MS {
                            out.push(Event { t_ms: t, what: What::Gap(f.t_ms - t) });
                        }
                        if (w, hgt) != (f.width, f.height) {
                            out.push(Event { t_ms: f.t_ms, what: What::FrameSize { width: f.width, height: f.height } });
                        }
                    }
                    None => out.push(Event { t_ms: f.t_ms, what: What::FrameSize { width: f.width, height: f.height } }),
                }
                let first = last_frame.is_none();
                last_frame = Some((f.t_ms, f.width, f.height));
                let mut start = Vec::new();
                for s in &mut settlers {
                    if let Some((t_ms, value)) = s.step(f) {
                        let label = value.filter(|_| h.labels.contains_key(&s.slot)).map(|v| h.label(&s.slot, v));
                        let what = What::Slot { slot: s.slot.clone(), value, label };
                        if first {
                            start.push(what.to_string());
                        } else {
                            out.push(Event { t_ms, what });
                        }
                    }
                }
                if first {
                    out.push(Event { t_ms: f.t_ms, what: What::State(start) });
                }
                let bits = f.get(events_slot).map_or(0, |v| v as u32);
                for (name, bit) in &h.events {
                    if bits & bit != 0 && name != "MESSAGES" {
                        out.push(Event { t_ms: f.t_ms, what: What::EngineEvent(name.clone()) });
                    }
                }
            }
            Record::Configure { t_ms, json } => {
                let new: Option<Value> = serde_json::from_str(json).ok();
                let keys = changed_keys(config.as_ref(), new.as_ref());
                if !keys.is_empty() {
                    out.push(Event { t_ms: *t_ms, what: What::Configured(keys) });
                }
                config = new;
            }
            Record::Command { t_ms, code, arg, reply } => {
                out.push(Event { t_ms: *t_ms, what: What::Command { name: h.command_name(*code), arg: arg.clone(), reply: reply.clone() } })
            }
            Record::Messages { t_ms, json } => {
                for (field, v) in json.as_object().into_iter().flatten() {
                    let text = match v {
                        Value::String(s) => s.clone(),
                        Value::Null => String::new(),
                        other => other.to_string(),
                    };
                    if messages.get(field) != Some(&text) {
                        if !text.is_empty() {
                            out.push(Event { t_ms: *t_ms, what: What::Message { field: field.clone(), text: text.clone() } });
                        }
                        messages.insert(field.clone(), text);
                    }
                }
            }
            Record::App { t_ms, event } => {
                let what = match event.kind.as_str() {
                    "step" => What::Step(event.text("step").unwrap_or("?").to_string()),
                    "panel" => {
                        let now = (event.text("title").unwrap_or("").to_string(), event.text("text").unwrap_or("").to_string());
                        if panel.as_ref() == Some(&now) {
                            continue;
                        }
                        panel = Some(now.clone());
                        What::Panel { title: now.0, text: now.1 }
                    }
                    "notice" => What::Notice {
                        level: event.text("level").unwrap_or("info").to_string(),
                        text: event.text("text").unwrap_or("").to_string(),
                    },
                    _ => {
                        let fields: Vec<String> = event.fields.iter().map(|(k, v)| format!("{k}={}", plain(v))).collect();
                        What::App(format!("{}: {}", event.kind, fields.join(" ")))
                    }
                };
                out.push(Event { t_ms: *t_ms, what });
            }
            Record::Mark(m) => out.push(Event { t_ms: m.t_ms, what: What::Mark { id: m.id, cause: m.cause.describe(), clip: m.clip } }),
            Record::Error { t_ms, during, msg } => {
                out.push(Event { t_ms: *t_ms, what: What::Error { during: during.clone(), msg: msg.clone() } })
            }
            Record::Header(_) | Record::Gyro { .. } | Record::Clip(_) | Record::End(_) | Record::Unknown => {}
        }
    }
    // settled slots are reported at the frame their value began: keep time order
    out.sort_by(|a, b| a.t_ms.total_cmp(&b.t_ms));
    out
}

fn plain(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        other => other.to_string(),
    }
}

/// The top-level keys whose values differ (one level deep: `camera.focus_diopters`).
fn changed_keys(old: Option<&Value>, new: Option<&Value>) -> Vec<String> {
    let (Some(Value::Object(old)), Some(Value::Object(new))) = (old, new) else {
        return if new.is_some() { vec!["(all)".into()] } else { Vec::new() };
    };
    let mut keys = Vec::new();
    for (k, v) in new {
        match (old.get(k), v) {
            (Some(Value::Object(a)), Value::Object(b)) => {
                keys.extend(b.iter().filter(|(sk, sv)| a.get(*sk) != Some(sv)).map(|(sk, _)| format!("{k}.{sk}")))
            }
            (Some(a), b) if a == b => {}
            _ => keys.push(k.clone()),
        }
    }
    keys.extend(old.keys().filter(|k| !new.contains_key(*k)).cloned());
    keys
}

/// The engine part of a timeline, without the times: what a replay compares.
pub fn engine_story(events: &[Event]) -> Vec<String> {
    events.iter().filter(|e| e.what.from_engine()).map(|e| e.what.to_string()).collect()
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use super::super::tests::{frame, header, text};
    use super::super::{AppEvent, Mark, MarkCause};
    use super::*;

    fn tape(records: Vec<Record>) -> Tape {
        Tape::read(Path::new(""), text(&header(), &records).as_bytes()).unwrap()
    }

    #[test]
    fn a_board_lost_for_one_frame_is_noise_but_for_a_second_an_event() {
        let mut records: Vec<Record> = (0..10).map(|i| frame(i, [1.0, 20.0, 0.0, 0.0, 0.0, 0.0])).collect();
        records[4] = frame(4, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        records.extend((10..40).map(|i| frame(i, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])));
        let events = timeline(&tape(records));
        let detected: Vec<_> = events
            .iter()
            .filter_map(|e| match &e.what {
                What::Slot { slot, value, .. } if slot == "DETECTED" => Some((e.t_ms, *value)),
                _ => None,
            })
            .collect();
        // the loss from frame 10 on, reported at its start
        assert_eq!(detected, vec![(500.0, Some(0.0))]);
        assert!(events.iter().any(|e| e.what.to_string().starts_with("state: DETECTED = 1, ")), "{events:?}");
    }

    #[test]
    fn engine_events_labels_app_texts_and_marks_are_in_order() {
        let records = vec![
            Record::App { t_ms: 0.0, event: AppEvent { kind: "step".into(), fields: [("step".to_string(), "SCAN".into())].into() } },
            frame(0, [1.0, 20.0, 1.0, 32.0, 0.0, 0.0]),
            frame(1, [1.0, 20.0, 1.0, 0.0, 2.0, 0.0]),
            Record::Mark(Mark { id: 1, t_ms: 60.0, seq: 1, cause: MarkCause::Auto { reason: "scan stopped".into() }, clip: Some(1) }),
        ];
        let lines: Vec<String> = timeline(&tape(records)).iter().map(|e| e.what.to_string()).collect();
        assert_eq!(lines[0], "STEP SCAN");
        assert!(lines.contains(&"event CALIB_CAPTURED".to_string()), "{lines:?}");
        assert!(lines.contains(&"SCAN_STOP_REASON = board moved".to_string()), "{lines:?}");
        assert_eq!(lines.last().unwrap(), "MARK 1 (auto: scan stopped), clip 1");
    }

    #[test]
    fn changed_settings_are_named_by_key() {
        let old = serde_json::json!({"a": 1, "camera": {"id": "0", "focus_diopters": null}});
        let new = serde_json::json!({"a": 1, "camera": {"id": "0", "focus_diopters": 2.5}});
        assert_eq!(changed_keys(Some(&old), Some(&new)), vec!["camera.focus_diopters"]);
    }
}
