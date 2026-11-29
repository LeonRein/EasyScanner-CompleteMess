//! The field tape: a record of one real session on the phone, taken at the
//! boundary between the app and the engine, so it can be summarised, looked
//! at and replayed on a computer (docs/field-tape.md).
//!
//! A tape is a directory:
//!
//! | path | what |
//! |---|---|
//! | `tape.jsonl` | JSON lines, one [`Record`] each, in the order they happened |
//! | `clips/<clip>/<seq>.png` | full frames around a mark (packed planar I420) |
//! | `thumbs/<seq>.png` | a small luma thumbnail every second |
//! | `summary.md` | the [`summary`], written when the tape is finished |
//!
//! Everything the engine was given except pixels is on the tape for the whole
//! session: configurations, commands, gyroscope samples and each frame's
//! clock, plus each frame's result header and what the app showed. Pixels are
//! kept only in short clips around marks, so a tape stays small enough to
//! upload and to read quickly.
//!
//! This module reads tapes and is free of OpenCV and JNI; the recorder and
//! the replay live in the engine crate (`easyscanner-core`, feature
//! `field-tape`).

mod format;
pub mod summary;
pub mod timeline;
pub mod trim;

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{self, BufRead, BufReader};
use std::path::{Path, PathBuf};

pub use format::*;

/// A tape read into memory.
#[derive(Clone, Debug)]
pub struct Tape {
    pub dir: PathBuf,
    pub header: Header,
    /// Every record after the header, in order.
    pub records: Vec<Record>,
    /// The tape has no `end` record: the app was killed or is still recording.
    pub cut_off: bool,
}

impl Tape {
    /// Read the tape in `dir`. A last line cut off mid-way is left out.
    pub fn open(dir: &Path) -> io::Result<Tape> {
        let file = File::open(dir.join(TAPE_FILE)).map_err(|e| io::Error::new(e.kind(), format!("{}: {e}", dir.display())))?;
        Tape::read(dir, BufReader::new(file))
    }

    /// Read a tape's records from `r`; `dir` is where its pixel files are.
    pub fn read(dir: &Path, mut r: impl BufRead) -> io::Result<Tape> {
        let invalid = |no: usize, msg: String| io::Error::new(io::ErrorKind::InvalidData, format!("line {no}: {msg}"));
        let mut header: Option<Header> = None;
        let mut records = Vec::new();
        let mut buf = String::new();
        for no in 1.. {
            buf.clear();
            if r.read_line(&mut buf)? == 0 {
                break;
            }
            if buf.trim().is_empty() {
                continue;
            }
            let record: Record = match serde_json::from_str(&buf) {
                Ok(rec) => rec,
                Err(_) if !buf.ends_with('\n') => break,
                Err(e) => return Err(invalid(no, e.to_string())),
            };
            match (&header, record) {
                (None, Record::Header(h)) if h.version != VERSION => {
                    return Err(invalid(no, format!("tape version {} (this build reads version {VERSION})", h.version)));
                }
                (None, Record::Header(h)) => header = Some(*h),
                (None, _) => return Err(invalid(no, "a tape starts with its header".into())),
                (Some(_), Record::Header(_)) => return Err(invalid(no, "a second header".into())),
                (Some(_), rec) => records.push(rec),
            }
        }
        let header = header.ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "empty tape"))?;
        let cut_off = !matches!(records.last(), Some(Record::End(_)));
        Ok(Tape { dir: dir.to_path_buf(), header, records, cut_off })
    }

    pub fn frames(&self) -> impl Iterator<Item = &FrameRecord> {
        self.records.iter().filter_map(|r| match r {
            Record::Frame(f) => Some(f.as_ref()),
            _ => None,
        })
    }

    pub fn marks(&self) -> impl Iterator<Item = &Mark> {
        self.records.iter().filter_map(|r| match r {
            Record::Mark(m) => Some(m),
            _ => None,
        })
    }

    pub fn clips(&self) -> impl Iterator<Item = &ClipInfo> {
        self.records.iter().filter_map(|r| match r {
            Record::Clip(c) => Some(c),
            _ => None,
        })
    }

    pub fn end(&self) -> Option<&End> {
        match self.records.last() {
            Some(Record::End(e)) => Some(e),
            _ => None,
        }
    }

    /// The clip frame file of frame `seq`, by clip; frames the writer did
    /// not get to are left out.
    pub fn clip_frames(&self) -> BTreeMap<u64, PathBuf> {
        self.clips()
            .flat_map(|c| (c.first_seq..=c.last_seq).map(move |seq| (seq, clip_frame_path(Path::new(""), c.id, seq))))
            .map(|(seq, rel)| (seq, self.dir.join(rel)))
            .filter(|(_, p)| p.is_file())
            .collect()
    }

    pub fn thumb_path(&self, seq: u64) -> PathBuf {
        thumb_path(&self.dir, seq)
    }
}

/// Where frame `seq` of clip `clip` is stored, under the tape's `dir`.
pub fn clip_frame_path(dir: &Path, clip: u32, seq: u64) -> PathBuf {
    dir.join(CLIPS_DIR).join(clip.to_string()).join(format!("{seq}.png"))
}

/// Where frame `seq`'s thumbnail is stored, under the tape's `dir`.
pub fn thumb_path(dir: &Path, seq: u64) -> PathBuf {
    dir.join(THUMBS_DIR).join(format!("{seq}.png"))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub(crate) fn header() -> Header {
        let slots = [("DETECTED", 0), ("N_CORNERS", 1), ("K_OK", 2), ("EVENTS", 3), ("SCAN_STOP_REASON", 4), ("CALIB_REJECTION", 5)];
        Header {
            version: VERSION,
            started_utc: "20261129-090000".into(),
            slots: slots.iter().map(|(n, i)| (n.to_string(), *i)).collect(),
            events: [("CALIB_CAPTURED".to_string(), 32), ("CALIBRATION_ADOPTED".to_string(), 16)].into(),
            commands: [("CALIB_START".to_string(), 1)].into(),
            labels: [("SCAN_STOP_REASON".to_string(), [("2".to_string(), "board moved".to_string())].into())].into(),
            ..Header::default()
        }
    }

    pub(crate) fn frame(seq: u64, head: [f32; 6]) -> Record {
        Record::Frame(Box::new(FrameRecord {
            seq,
            t_ms: seq as f64 * 50.0,
            ts_ns: seq as i64 * 50_000_000,
            width: 1920,
            height: 1440,
            proc_ms: 20.0,
            head: json_floats(&head),
            ..FrameRecord::default()
        }))
    }

    pub(crate) fn text(header: &Header, records: &[Record]) -> String {
        let mut s = serde_json::to_string(&Record::Header(Box::new(header.clone()))).unwrap() + "\n";
        for r in records {
            s += &(serde_json::to_string(r).unwrap() + "\n");
        }
        s
    }

    #[test]
    fn reads_what_was_written_and_notes_a_missing_end() {
        let records = vec![
            Record::Configure { t_ms: 0.0, json: "{}".into() },
            frame(0, [1.0, 12.0, 0.0, 0.0, 0.0, f32::NAN]),
            Record::App { t_ms: 60.0, event: AppEvent { kind: "step".into(), fields: [("step".to_string(), "CALIBRATE".into())].into() } },
        ];
        let tape = Tape::read(Path::new("/x"), text(&header(), &records).as_bytes()).unwrap();
        assert_eq!(tape.records, records);
        assert!(tape.cut_off);
        assert_eq!(tape.frames().next().unwrap().get(tape.header.slot("CALIB_REJECTION")), None);
        assert_eq!(tape.frames().next().unwrap().get(tape.header.slot("N_CORNERS")), Some(12.0));
    }

    #[test]
    fn a_cut_off_line_is_dropped_a_broken_one_refused_and_unknown_kinds_kept_as_unknown() {
        let mut s = text(&header(), &[frame(0, [0.0; 6]), frame(1, [0.0; 6])]);
        s.truncate(s.len() - 7);
        assert_eq!(Tape::read(Path::new(""), s.as_bytes()).unwrap().frames().count(), 1);
        let s = text(&header(), &[]) + "{\"kind\":\"later\",\"x\":1}\n";
        assert_eq!(Tape::read(Path::new(""), s.as_bytes()).unwrap().records, vec![Record::Unknown]);
        let s = text(&header(), &[]) + "{\"kind\":\"frame\",\"seq\":\"x\"}\n";
        assert!(Tape::read(Path::new(""), s.as_bytes()).is_err());
    }

    #[test]
    fn another_version_and_a_headless_file_are_refused() {
        let h = Header { version: VERSION + 1, ..header() };
        let err = Tape::read(Path::new(""), text(&h, &[]).as_bytes()).unwrap_err();
        assert!(err.to_string().contains("version"), "{err}");
        let headless = serde_json::to_string(&frame(0, [0.0; 6])).unwrap() + "\n";
        assert!(Tape::read(Path::new(""), headless.as_bytes()).is_err());
    }
}
