//! The engine's development recordings (docs/workflow.md, P12): the camera
//! calibration's `calibration.jsonl` with its grey frames, and a scan
//! session's `recording.jsonl`. Compiled only with the `recording` feature,
//! which only the debug build enables; `no_record.rs` stands in for it
//! everywhere else, so a release build holds no recording writer.

use std::path::Path;

use scan_algo::calib_guide::Phase;
use scan_algo::config::Config;
use scan_algo::corner_sharpness::MAX_SHARP_SIGMA_PX;
use scan_algo::geom::Pose;
use scan_algo::imu::GyroSample;
use scan_algo::laser::YuvFrame;
use scan_algo::recording::session::SessionRecorder;
use scan_algo::recording::{CornerRec, FrameRec, Header, PlaneRec, PoseObs, ScanOutcome, Setup};
use scan_algo::rolling::RowClock;

use super::Engine;
use crate::board::PoseResult;
use crate::calib::Step;
use crate::calib::record::{CalibRecorder, FrameLine, PoseLine};
use crate::workflow::Row;

/// The recordings that are open, when *Record sessions* is on.
#[derive(Default)]
pub(super) struct DevRecord {
    /// The running camera calibration's record.
    calib: Option<CalibRecorder>,
    /// The open scan session's raw recording.
    session: Option<SessionRecorder>,
}

impl Engine {
    /// Record the calibration that starts now, when sessions are recorded
    /// and none is being recorded yet (a resumed one goes on in its record).
    pub(super) fn start_calib_record(&mut self) {
        let Some(root) = self.cfg.sessions_root.as_ref().filter(|_| self.cfg.record_sessions && self.record.calib.is_none()) else {
            return;
        };
        let k = self.k_base;
        let setup = serde_json::json!({
            "board": self.cfg.board,
            "camera_id": self.cfg.camera.id,
            "focus_diopters": self.cfg.camera.focus_diopters,
            "k_start": { "fx": k.fx, "fy": k.fy, "cx": k.cx, "cy": k.cy, "dist": k.dist, "width": k.width, "height": k.height },
            "targets": self.calib.guide().targets().map(|(t, _)| serde_json::json!({ "aim_mm": t.aim_mm, "tilt_deg": t.tilt.deg, "toward_deg": t.tilt.toward_deg })).collect::<Vec<_>>(),
            "view_gate": self.cfg.view_gate,
            "max_sharp_sigma_px": MAX_SHARP_SIGMA_PX,
        });
        match CalibRecorder::start(Path::new(root), &setup) {
            Ok(r) => self.record.calib = Some(r),
            Err(e) => log::warn!("calibration record not started: {e}"),
        }
    }

    /// One collecting frame into the calibration's record; a failed write ends it.
    pub(super) fn record_calib_frame(
        &mut self,
        ts_ns: i64,
        wh: (u32, u32),
        (gray, stride): (&[u8], usize),
        pose: Option<&Pose>,
        step: Step,
    ) {
        let Some(rec) = self.record.calib.as_mut() else { return };
        self.ran |= Row::CalibRecording.bit();
        let corners = self.tracker.corners.iter().zip(&self.tracker.ids).zip(&self.corner_sigma);
        let line = |image| FrameLine {
            ts_ns,
            width: wh.0,
            height: wh.1,
            corners: corners.map(|((p, id), s)| (id, p.x, p.y, s.unwrap_or(f32::NAN))).collect(),
            pose: pose.map(PoseLine::from),
            image_speed: self.image_speed,
            verdict: step_verdict(step, self.calib.few_corners()),
            image,
        };
        let written = if rec.image_due(ts_ns) { rec.image(ts_ns, gray, stride, wh).map(Some) } else { Ok(None) }
            .and_then(|image| rec.frame(&line(image)));
        if let Err(e) = written {
            log::warn!("calibration record ended: {e}");
            self.record.calib = None;
        }
    }

    /// A solve's outcome into the calibration's record; a failed write ends it.
    pub(super) fn record_calib_outcome(&mut self, outcome: serde_json::Value) {
        if let Some(rec) = self.record.calib.as_mut()
            && let Err(e) = rec.outcome(&outcome)
        {
            log::warn!("calibration record ended: {e}");
            self.record.calib = None;
        }
    }

    /// Close the calibration's record; " | <what it holds>" for a status line.
    pub(super) fn end_calib_record(&mut self) -> String {
        self.record.calib.take().map(|r| format!(" | recorded {}", r.finish())).unwrap_or_default()
    }

    /// Start the raw recording of the session just opened in `dir`, when sessions are recorded.
    pub(super) fn open_recording(&mut self, dir: &Path) {
        let max_bytes = self.cfg.recording_max_mb << 20;
        self.record.session = self.cfg.record_sessions.then(|| SessionRecorder::new(dir, max_bytes, self.current_setup()));
    }

    /// Tell the recording the calibration may have changed.
    pub(super) fn announce_setup(&mut self) {
        let setup = self.current_setup();
        if let Some(r) = &mut self.record.session {
            r.set_setup(setup);
        }
    }

    /// The gyro samples that arrived since the last frame.
    pub(super) fn record_gyro(&mut self, samples: &[GyroSample]) {
        if let Some(r) = &mut self.record.session {
            r.push_gyro(samples);
        }
    }

    /// Hand a frame's raw observations, and what the scan made of it, to the
    /// session's recorder.
    pub(super) fn record_frame(&mut self, f: &YuvFrame, clock: &RowClock, pose: Option<&PoseResult>, scan: ScanOutcome) {
        if self.record.session.is_none() {
            return;
        }
        self.mark(Row::Recording);
        let corners: Vec<CornerRec> = self
            .tracker
            .ids
            .iter()
            .zip(self.tracker.corners.iter())
            .filter_map(|(id, q)| Some(CornerRec { id: u32::try_from(id).ok()?, u: q.x.into(), v: q.y.into() }))
            .collect();
        let frame = FrameRec {
            ts_ns: clock.start_ns,
            readout_ns: clock.readout_ns,
            exposure_ns: clock.exposure_ns,
            width: f.width() as u32,
            height: f.height() as u32,
            pose: pose.map(|p| PoseObs { r: p.pose.r, t: p.pose.t, reproj_rms: p.reproj_rms, margin: p.margin }),
            scan: Some(scan),
            corners: corners.into(),
            // a cleared stripe when none was found
            laser_px: self.laser_px.as_slice().into(),
        };
        let cfg = &self.cfg;
        if let Some(r) = &mut self.record.session {
            r.frame(|| recording_header(cfg), &frame);
        }
    }

    /// Write what the recording buffers, at a checkpoint.
    pub(super) fn flush_recording(&mut self) {
        if let Some(r) = &mut self.record.session {
            r.flush();
        }
    }

    /// Close the session's recording: whether it holds any frame, and
    /// " | <what it holds>" for a status line.
    pub(super) fn finish_recording(&mut self) -> (bool, String) {
        match self.record.session.take().map(SessionRecorder::finish) {
            Some(o) => (o.frames > 0, format!(" | {o}")),
            None => (false, String::new()),
        }
    }

    /// The calibration frames are processed with, for the session's recording.
    fn current_setup(&self) -> Setup {
        Setup {
            intrinsics: self.k_base.into(),
            laser_plane: self.usable_plane().map(|(n, d)| PlaneRec { n, d }),
            board_surface: self.surface.measured().map(|m| m.surface.clone()),
        }
    }
}

/// What stays the same for a session's recording.
fn recording_header(cfg: &Config) -> Header {
    Header {
        source: format!("easyscanner, camera {}", cfg.camera.id),
        board: cfg.board.into(),
        volume: cfg.volume.into(),
        cam_from_imu: cfg.camera.cam_from_imu,
        fusion: cfg.fusion,
        scan_gate: cfg.scan_gate,
    }
}

/// What a calibration frame did, for the calibration's record;
/// `few_corners`: too few corners were in view to judge their sharpness.
fn step_verdict(step: Step, few_corners: bool) -> &'static str {
    match step {
        Step::Idle => "not_collecting",
        Step::Guided(Phase::Finished) => "finished",
        Step::Guided(Phase::NoBoard) => "no_pose",
        Step::Guided(Phase::Aligning { .. }) => "aligning",
        Step::Guided(Phase::Holding { still: false, .. }) => "holding_moving",
        Step::Guided(Phase::Holding { sharp: false, .. }) if few_corners => "holding_few_corners",
        Step::Guided(Phase::Holding { sharp: false, .. }) => "holding_blurred",
        Step::Guided(Phase::Holding { .. }) => "holding",
        Step::Guided(Phase::Capture) => "captured",
    }
}
