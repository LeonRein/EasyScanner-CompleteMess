//! Which frame size the scan can run at (docs/workflow.md, section 9,
//! `frame_size`).
//!
//! The frame size is locked from the first calibration view to the end of
//! the session, so it is chosen for the scan: the largest size at which the
//! board detector and the laser detector together keep up with
//! [`TARGET_FPS`]. When *Start* is tapped in step 3, the app asks for this
//! benchmark (`cmd::BENCHMARK`); the next frame is copied, and a thread of
//! its own times both detectors on copies of it scaled to each candidate
//! size. Nothing of it is used, drawn or reported in `h::RAN`.

use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use opencv::core::{CV_8UC1, Mat};
use scan_algo::config::BoardSpec;
use scan_algo::laser::{LaserDetector, LaserParams, Roi, YuvFrame, YuvImage};

use crate::board::BoardTracker;

/// The frame rate the scan's detectors must reach.
pub const TARGET_FPS: f64 = 20.0;
/// The whole benchmark stays below this.
const BUDGET: Duration = Duration::from_millis(900);
/// Frames timed per size; the first only warms the detectors up.
const FRAMES_PER_SIZE: usize = 4;

/// The detectors' time per frame at one size.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct SizeTiming {
    pub width: usize,
    pub height: usize,
    /// Median time of board and laser detection together (ms).
    pub ms: f64,
}

impl SizeTiming {
    /// Fast enough for [`TARGET_FPS`].
    pub fn fits(&self) -> bool {
        self.ms <= 1000.0 / TARGET_FPS
    }
}

/// What the detectors are timed with: the session's own settings.
#[derive(Clone, Copy, Debug)]
pub struct Detectors {
    pub board: BoardSpec,
    pub aruco3: bool,
    pub roi_tracking: bool,
    pub laser: LaserParams,
}

/// A benchmark asked for, running, or done.
#[derive(Default)]
pub struct SizeBenchmark {
    /// The sizes to time, largest first, until the next frame starts them.
    due: Option<Vec<(usize, usize)>>,
    running: Option<JoinHandle<Vec<SizeTiming>>>,
    /// The last result, with a serial the app tells a new one by.
    result: Option<(u32, Vec<SizeTiming>)>,
}

impl SizeBenchmark {
    /// Time `sizes` (largest first) on the next frame. Parses
    /// `"1920x1440,1600x1200"`; `None` when that is malformed.
    pub fn request(&mut self, sizes: &str) -> Option<usize> {
        let parsed: Option<Vec<(usize, usize)>> = sizes
            .split(',')
            .map(|s| {
                let (w, h) = s.trim().split_once('x')?;
                let (w, h) = (w.parse().ok()?, h.parse().ok()?);
                (w >= 16 && h >= 16 && w % 2 == 0 && h % 2 == 0).then_some((w, h))
            })
            .collect();
        let parsed = parsed.filter(|p| !p.is_empty())?;
        let n = parsed.len();
        self.due = Some(parsed);
        Some(n)
    }

    /// A frame: starts a requested benchmark on a copy of it. Returns true
    /// when a running one finished (its result is then [`Self::result`]).
    pub fn frame(&mut self, f: &YuvFrame, detectors: Detectors) -> bool {
        if let Some(sizes) = self.due.take() {
            // one plain copy here; the scaled ones are made on the benchmark's thread
            let copy = f.to_image();
            self.running = Some(std::thread::spawn(move || run(&copy, &sizes, detectors)));
        }
        if !self.running.as_ref().is_some_and(JoinHandle::is_finished) {
            return false;
        }
        let timings = self.running.take().and_then(|j| j.join().ok()).unwrap_or_default();
        let serial = self.result.as_ref().map_or(1, |(s, _)| s + 1);
        self.result = Some((serial, timings));
        true
    }

    /// The last result and its serial.
    pub fn result(&self) -> Option<(u32, &[SizeTiming])> {
        self.result.as_ref().map(|(s, t)| (*s, t.as_slice()))
    }
}

/// Time the detectors on `frame` scaled to each of `sizes`, largest first,
/// until one fits or the budget is spent.
fn run(frame: &YuvImage, sizes: &[(usize, usize)], d: Detectors) -> Vec<SizeTiming> {
    let start = Instant::now();
    let mut out = Vec::new();
    for &(w, h) in sizes {
        if start.elapsed() > BUDGET {
            break;
        }
        let f = frame.frame();
        let scaled = if (w, h) == (f.width(), f.height()) { frame.clone() } else { f.resized(w, h) };
        let Some(t) = time_one(&scaled, d) else { continue };
        out.push(t);
        if t.fits() {
            break;
        }
    }
    out
}

fn time_one(copy: &YuvImage, d: Detectors) -> Option<SizeTiming> {
    let f = copy.frame();
    let (w, h) = (f.width(), f.height());
    let mut tracker = BoardTracker::new(d.board, d.aruco3, d.roi_tracking).ok()?;
    let mut laser = LaserDetector::default();
    let roi = Roi::full(w, h);
    let mut stripe = Vec::new();
    // SAFETY: the Mat borrows the copy's luma plane, which outlives it
    let gray =
        unsafe { Mat::new_rows_cols_with_data_unsafe(h as i32, w as i32, CV_8UC1, f.luma().as_ptr().cast_mut().cast(), f.y_stride()) }
            .ok()?;
    let mut ms: Vec<f64> = (0..FRAMES_PER_SIZE)
        .filter_map(|_| {
            let t0 = Instant::now();
            tracker.detect(&gray).ok()?;
            laser.detect(&f, &roi, &d.laser, &mut stripe);
            Some(t0.elapsed().as_secs_f64() * 1e3)
        })
        .skip(1)
        .collect();
    if ms.is_empty() {
        return None;
    }
    ms.sort_by(f64::total_cmp);
    Some(SizeTiming { width: w, height: h, ms: ms[ms.len() / 2] })
}

#[cfg(test)]
mod tests {
    use super::*;
    use scan_algo::laser::YuvLayout;

    fn grey_frame(w: usize, h: usize) -> (Vec<u8>, Vec<u8>) {
        let y: Vec<u8> = (0..w * h).map(|i| ((i % w) * 255 / w) as u8).collect();
        (y, vec![128u8; w * h / 4])
    }

    fn detectors() -> Detectors {
        Detectors { board: BoardSpec::default(), aruco3: false, roi_tracking: true, laser: LaserParams::default() }
    }

    #[test]
    fn a_request_names_its_sizes() {
        let mut b = SizeBenchmark::default();
        assert_eq!(b.request("1920x1440, 1280x960"), Some(2));
        assert_eq!(b.request(""), None);
        assert_eq!(b.request("1920x"), None);
        assert_eq!(b.request("1921x1440"), None);
    }

    #[test]
    fn the_next_frame_is_timed_at_every_size_until_one_fits() {
        let (y, uv) = grey_frame(640, 480);
        let f = YuvFrame::new(YuvLayout::packed_planar(640, 480), &y, &uv, &uv).unwrap();
        let mut b = SizeBenchmark::default();
        b.request("1280x960,640x480,320x240").unwrap();
        let t0 = Instant::now();
        while !b.frame(&f, detectors()) {
            assert!(t0.elapsed() < Duration::from_secs(10), "the benchmark never finished");
            std::thread::sleep(Duration::from_millis(5));
        }
        let (serial, timings) = b.result().unwrap();
        assert_eq!(serial, 1);
        assert!(!timings.is_empty());
        assert_eq!((timings[0].width, timings[0].height), (1280, 960));
        // largest first, stopping at the first that fits
        assert!(timings.iter().rev().skip(1).all(|t| !t.fits()));
        assert!(timings.iter().all(|t| t.ms.is_finite() && t.ms >= 0.0));
        // nothing more until asked again
        assert!(!b.frame(&f, detectors()));
    }
}
