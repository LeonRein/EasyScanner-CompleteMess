//! The release build's stand-in for `record.rs` (docs/workflow.md, P12):
//! the same calls, and nothing is recorded. No recording writer is
//! compiled into a build without the `recording` feature.

use std::path::Path;

use scan_algo::geom::Pose;
use scan_algo::imu::GyroSample;
use scan_algo::laser::YuvFrame;
use scan_algo::recording::ScanOutcome;
use scan_algo::rolling::RowClock;

use super::Engine;
use crate::board::PoseResult;
use crate::calib::Step;

impl Engine {
    pub(super) fn start_calib_record(&mut self) {}

    pub(super) fn record_calib_frame(&mut self, _ts_ns: i64, _wh: (u32, u32), _gray: (&[u8], usize), _pose: Option<&Pose>, _step: Step) {}

    pub(super) fn record_calib_outcome(&mut self, _outcome: serde_json::Value) {}

    /// Nothing was recorded: nothing to add to a status line.
    pub(super) fn end_calib_record(&mut self) -> String {
        String::new()
    }

    pub(super) fn open_recording(&mut self, _dir: &Path) {}

    pub(super) fn announce_setup(&mut self) {}

    pub(super) fn record_gyro(&mut self, _samples: &[GyroSample]) {}

    pub(super) fn record_frame(&mut self, _f: &YuvFrame, _clock: &RowClock, _pose: Option<&PoseResult>, _scan: ScanOutcome) {}

    pub(super) fn flush_recording(&mut self) {}

    /// No recording was open.
    pub(super) fn finish_recording(&mut self) -> (bool, String) {
        (false, String::new())
    }
}
