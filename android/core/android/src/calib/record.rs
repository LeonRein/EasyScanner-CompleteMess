//! A record of a camera calibration as the phone ran it, so it can be
//! replayed and turned into a test: every frame's corners with their
//! sharpness, the pose, the image speed and what the calibration did with
//! the frame, plus a full grey frame every [`CalibRecorder::IMAGE_EVERY_NS`].
//!
//! It is written to `<sessions root>/calib-<UTC time>/` (debug builds
//! only; it is no scan, so the app does not offer it for Download: fetch it
//! with adb; the newest [`CalibRecorder::KEEP`] are kept):
//!
//! * `calibration.jsonl`: JSON lines tagged by `kind`: one `header`, a
//!   `frame` per frame while collecting, an `outcome` per solve;
//! * `frames/<ts_ns>.png`: the grey frames.
//!
//! A failed write ends the record; the calibration carries on without it.

use std::fs::{self, File};
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::SystemTime;

use scan_algo::geom::Pose;

use crate::utc::utc_id;
use serde::Serialize;
use serde_json::Value;

/// The record's file name in its directory.
pub const FILE_NAME: &str = "calibration.jsonl";

/// One frame while collecting.
#[derive(Serialize)]
pub struct FrameLine<'a> {
    pub ts_ns: i64,
    pub width: u32,
    pub height: u32,
    /// `[id, x, y, edge σ px (NaN: not measurable)]` per detected corner.
    pub corners: Vec<(i32, f32, f32, f32)>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pose: Option<PoseLine>,
    /// Median corner speed (px/s at 1920 px wide), when known.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub image_speed: Option<f64>,
    /// What the calibration did with the frame (`Verdict`).
    pub verdict: &'a str,
    /// The grey frame saved with it, relative to the record's directory.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub image: Option<String>,
}

/// A board pose: rotation rows and translation (mm), board to camera.
#[derive(Serialize)]
pub struct PoseLine {
    pub r: [[f64; 3]; 3],
    pub t: [f64; 3],
}

impl From<&Pose> for PoseLine {
    fn from(p: &Pose) -> Self {
        PoseLine { r: p.r, t: p.t }
    }
}

#[derive(Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum Line<'a> {
    Header { version: u32, setup: &'a Value },
    Frame(&'a FrameLine<'a>),
    Outcome { outcome: &'a Value },
}

pub struct CalibRecorder {
    dir: PathBuf,
    out: BufWriter<File>,
    last_image_ns: Option<i64>,
    images: usize,
    frames: usize,
}

impl CalibRecorder {
    pub const VERSION: u32 = 1;
    /// A grey frame is kept at most this often.
    pub const IMAGE_EVERY_NS: i64 = 2_000_000_000;
    /// At most this many grey frames (about 0.5 MB each).
    pub const MAX_IMAGES: usize = 150;

    /// Records kept under the sessions root: the newest, the older ones
    /// are deleted when a new one starts (up to 75 MB each).
    pub const KEEP: usize = 5;

    /// Start a record under `root`, describing the calibration's `setup`
    /// (board, camera guess, focus, frame size). Older records beyond
    /// [`Self::KEEP`] are deleted first.
    pub fn start(root: &Path, setup: &Value) -> io::Result<CalibRecorder> {
        prune(root, Self::KEEP - 1);
        let dir = (1..)
            .map(|i| {
                let id = utc_id(SystemTime::now());
                root.join(if i == 1 { format!("calib-{id}") } else { format!("calib-{id}-{i}") })
            })
            .find(|d| !d.exists())
            .expect("a free name");
        fs::create_dir_all(dir.join("frames"))?;
        let mut rec =
            CalibRecorder { out: BufWriter::new(File::create(dir.join(FILE_NAME))?), dir, last_image_ns: None, images: 0, frames: 0 };
        rec.line(&Line::Header { version: Self::VERSION, setup })?;
        Ok(rec)
    }

    #[cfg(test)]
    pub fn dir(&self) -> &Path {
        &self.dir
    }

    /// Whether the frame at `ts_ns` should keep its grey image.
    pub fn image_due(&self, ts_ns: i64) -> bool {
        self.images < Self::MAX_IMAGES && self.last_image_ns.is_none_or(|t| !(0..Self::IMAGE_EVERY_NS).contains(&(ts_ns - t)))
    }

    /// Save a grey frame (`wh` pixels, rows `stride` bytes apart); returns
    /// its path relative to the record.
    pub fn image(&mut self, ts_ns: i64, gray: &[u8], stride: usize, wh: (u32, u32)) -> io::Result<String> {
        let rel = format!("frames/{ts_ns}.png");
        let (w, h) = (wh.0 as usize, wh.1 as usize);
        let mut png = png::Encoder::new(BufWriter::new(File::create(self.dir.join(&rel))?), wh.0, wh.1);
        png.set_color(png::ColorType::Grayscale);
        png.set_depth(png::BitDepth::Eight);
        png.set_compression(png::Compression::Fast);
        let mut writer = png.write_header().map_err(io::Error::other)?;
        let mut rows = Vec::with_capacity(w * h);
        for y in 0..h {
            rows.extend_from_slice(&gray[y * stride..y * stride + w]);
        }
        writer.write_image_data(&rows).map_err(io::Error::other)?;
        writer.finish().map_err(io::Error::other)?;
        self.last_image_ns = Some(ts_ns);
        self.images += 1;
        Ok(rel)
    }

    pub fn frame(&mut self, f: &FrameLine) -> io::Result<()> {
        self.frames += 1;
        self.line(&Line::Frame(f))
    }

    pub fn outcome(&mut self, outcome: &Value) -> io::Result<()> {
        self.line(&Line::Outcome { outcome })
    }

    /// Flush and close; a one-line account for the status messages.
    pub fn finish(mut self) -> String {
        let flushed = self.out.flush();
        let name = self.dir.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        match flushed {
            Ok(()) => format!("{name}: {} frames, {} images", self.frames, self.images),
            Err(e) => format!("{name}: write failed: {e}"),
        }
    }

    fn line(&mut self, line: &Line) -> io::Result<()> {
        serde_json::to_writer(&mut self.out, line)?;
        self.out.write_all(b"\n")?;
        // a killed app keeps everything up to the last frame
        self.out.flush()
    }
}

/// Delete all but the newest `keep` records under `root` (their names sort
/// by time). A record that cannot be deleted stays: it only costs space.
fn prune(root: &Path, keep: usize) {
    let Ok(entries) = fs::read_dir(root) else { return };
    let mut records: Vec<PathBuf> = entries
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.is_dir() && p.file_name().is_some_and(|n| n.to_string_lossy().starts_with("calib-")))
        .collect();
    records.sort();
    let old = records.len().saturating_sub(keep);
    for dir in &records[..old] {
        let _ = fs::remove_dir_all(dir);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames_and_images_are_written_as_they_come() {
        let root = std::env::temp_dir().join(format!("calib_record_{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let mut r = CalibRecorder::start(&root, &serde_json::json!({ "board": "A2" })).unwrap();
        let gray = vec![128u8; 8 * 4 + 4];
        assert!(r.image_due(0));
        let image = Some(r.image(0, &gray, 9, (8, 4)).unwrap());
        assert!(!r.image_due(1_000_000_000), "too soon");
        assert!(r.image_due(CalibRecorder::IMAGE_EVERY_NS));
        r.frame(&FrameLine {
            ts_ns: 0,
            width: 8,
            height: 4,
            corners: vec![(3, 1.0, 2.0, 1.1)],
            pose: None,
            image_speed: None,
            verdict: "added",
            image,
        })
        .unwrap();
        r.outcome(&serde_json::json!({ "saved": true })).unwrap();
        let dir = r.dir().to_path_buf();
        assert!(r.finish().ends_with("1 frames, 1 images"));
        let text = fs::read_to_string(dir.join(FILE_NAME)).unwrap();
        let kinds: Vec<String> =
            text.lines().map(|l| serde_json::from_str::<Value>(l).unwrap()["kind"].as_str().unwrap().to_string()).collect();
        assert_eq!(kinds, ["header", "frame", "outcome"]);
        assert!(dir.join("frames/0.png").is_file());
        fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn only_the_newest_records_are_kept() {
        let root = std::env::temp_dir().join(format!("calib_prune_{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let old: Vec<PathBuf> = (0..CalibRecorder::KEEP + 2).map(|i| root.join(format!("calib-20261129-0{i}0000"))).collect();
        for d in &old {
            fs::create_dir_all(d).unwrap();
        }
        // a scan session is never touched
        fs::create_dir_all(root.join("20261129-000000")).unwrap();
        let r = CalibRecorder::start(&root, &serde_json::json!({})).unwrap();
        let mut left: Vec<PathBuf> = fs::read_dir(&root).unwrap().map(|e| e.unwrap().path()).collect();
        left.sort();
        let mut want: Vec<PathBuf> = old[old.len() - (CalibRecorder::KEEP - 1)..].to_vec();
        want.push(r.dir().to_path_buf());
        want.push(root.join("20261129-000000"));
        want.sort();
        assert_eq!(left, want);
        fs::remove_dir_all(&root).unwrap();
    }
}
