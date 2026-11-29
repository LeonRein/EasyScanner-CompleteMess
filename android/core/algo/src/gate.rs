//! Quality gates: which frames may add points to the scan (and lines to the
//! laser-plane calibration). A laser point is only as good as the board pose
//! it is triangulated with, so a frame whose pose is weak — a poor fit, few
//! corners, an ambiguous planar solution, or a camera moving fast enough to
//! blur and shear the image — is shown, but not kept.

use serde::{Deserialize, Serialize};

/// Thresholds for the scan's per-frame gate. Every check can be switched off
/// on its own: 0 (or a non-finite value) disables it.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq)]
#[serde(default)]
pub struct ScanGateCfg {
    /// Off: every posed frame adds points, as before the gate existed.
    pub enabled: bool,
    /// Board pose reprojection RMS above this (px) rejects the frame.
    pub max_reproj_px: f64,
    /// Fewer pose points ([`FrameQuality::corners`]) than this rejects the frame.
    pub min_corners: usize,
    /// … or points from fewer markers than this …
    pub min_markers: usize,
    /// … or points reaching across less of the picture than this
    /// ([`spread`]): a pose from a small patch tilts easily.
    pub min_spread: f64,
    /// Runner-up IPPE branch error / chosen branch error below this rejects
    /// the frame: near-frontal views where the two planar solutions tie and
    /// the tilt can flip. A pose from the iterative fallback (no margin) is
    /// rejected too while this check is on.
    pub min_ippe_margin: f64,
    /// Camera moving faster than this (mm/s) rejects the frame: motion blur,
    /// and the rolling shutter shears the stripe against the board.
    pub max_speed_mm_s: f64,
    /// … or turning faster than this (deg/s).
    pub max_turn_deg_s: f64,
    /// Without a speed estimate (the board was just (re)acquired) the frame
    /// is rejected rather than trusted; only while a speed limit is set.
    pub require_speed: bool,
}

impl Default for ScanGateCfg {
    fn default() -> Self {
        ScanGateCfg {
            enabled: true,
            // synthetic views fit at < 0.5 px; a real phone at 1080p well
            // under 1 px — 1.5 lets through all but the clearly broken
            max_reproj_px: 1.5,
            // at scanning distance a small object in the middle of the
            // board leaves 8–9 ChArUco corners; with the corners of the
            // whole markers around it there are a few dozen points
            // (docs/workflow.md, T-5-pose-points). The pose checks (RMS,
            // IPPE margin, spread) judge whether they pin the pose down
            min_corners: 12,
            min_markers: 3,
            min_spread: 1.0 / 3.0,
            // board.rs already treats < 3 as ambiguous and disambiguates
            // against the previous pose; below 1.5 that guess is weak
            min_ippe_margin: 1.5,
            // a slow hand sweep is ~20–60 mm/s; at 120 mm/s and 30 fps the
            // camera moves 4 mm per frame
            max_speed_mm_s: 120.0,
            max_turn_deg_s: 25.0,
            require_speed: true,
        }
    }
}

/// What one frame offers the gate.
#[derive(Clone, Copy, Debug)]
pub struct FrameQuality {
    pub reproj_rms: f64,
    /// The points the pose was solved from: the ChArUco corners, and in
    /// LASER and SCAN also the four corners of every whole marker
    /// (docs/workflow.md, `T-5-pose-points`).
    pub corners: usize,
    /// The markers those points belong to.
    pub markers: usize,
    /// How far they reach across the picture ([`spread`]).
    pub spread: f64,
    /// NaN when IPPE gave no alternative branch (iterative fallback).
    pub margin: f64,
    /// Camera speed (mm/s, deg/s) over the recent window, if known.
    pub speed: Option<(f64, f64)>,
}

/// How far `px` reach across a `w`×`h` picture: the larger of their
/// extent's fractions of the width and of the height. 0 without points.
pub fn spread(px: impl IntoIterator<Item = [f64; 2]>, w: f64, h: f64) -> f64 {
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in px {
        for i in 0..2 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    if lo[0] > hi[0] {
        return 0.0;
    }
    ((hi[0] - lo[0]) / w).max((hi[1] - lo[1]) / h)
}

/// Why a frame was not kept. The numeric codes go into the frame header.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Reject {
    PoseRms = 1,
    FewCorners = 2,
    Ambiguous = 3,
    Moving = 4,
    Settling = 5,
}

fn on(limit: f64) -> bool {
    limit.is_finite() && limit > 0.0
}

/// `x ≤ limit`, false for NaN: an unknown value never passes.
fn at_most(x: f64, limit: f64) -> bool {
    x <= limit
}

impl ScanGateCfg {
    /// The pose-only checks (no motion): fit, corners, IPPE margin. Used for
    /// the laser-plane calibration, where the board is tilted by hand
    /// between still views and the motion check would get in the way.
    pub fn check_pose(&self, q: &FrameQuality) -> Result<(), Reject> {
        if !self.enabled {
            return Ok(());
        }
        if on(self.max_reproj_px) && !at_most(q.reproj_rms, self.max_reproj_px) {
            return Err(Reject::PoseRms);
        }
        self.check_geometry(q)
    }

    /// Every check: the pose, then the motion.
    pub fn check(&self, q: &FrameQuality) -> Result<(), Reject> {
        self.check_pose(q)?;
        if !self.enabled {
            return Ok(());
        }
        self.check_motion(q.speed)
    }

    /// The gate for a scan without a usable gyro (docs/workflow.md 4.3):
    /// nothing corrects the rolling shutter then, so the stripe shears
    /// against the board in proportion to the motion. Half the speed and
    /// turn rate keep that shear where the corrected scan has it.
    pub fn without_gyro(&self) -> ScanGateCfg {
        ScanGateCfg { max_speed_mm_s: 0.5 * self.max_speed_mm_s, max_turn_deg_s: 0.5 * self.max_turn_deg_s, ..*self }
    }

    /// The motion limits alone: camera `speed` (mm/s, deg/s) within them.
    /// Applied whether or not the gate is enabled.
    pub fn check_motion(&self, speed: Option<(f64, f64)>) -> Result<(), Reject> {
        if !on(self.max_speed_mm_s) && !on(self.max_turn_deg_s) {
            return Ok(());
        }
        match speed {
            None if self.require_speed => Err(Reject::Settling),
            None => Ok(()),
            Some((v, w)) => {
                if (on(self.max_speed_mm_s) && !at_most(v, self.max_speed_mm_s))
                    || (on(self.max_turn_deg_s) && !at_most(w, self.max_turn_deg_s))
                {
                    Err(Reject::Moving)
                } else {
                    Ok(())
                }
            }
        }
    }

    /// Enough points, from enough markers, spread far enough.
    pub fn enough_points(&self, q: &FrameQuality) -> bool {
        q.corners >= self.min_corners && q.markers >= self.min_markers && (!on(self.min_spread) || at_most(self.min_spread, q.spread))
    }

    /// Points, markers, spread and IPPE margin.
    fn check_geometry(&self, q: &FrameQuality) -> Result<(), Reject> {
        if !self.enough_points(q) {
            return Err(Reject::FewCorners);
        }
        if on(self.min_ippe_margin) && !at_most(self.min_ippe_margin, q.margin) {
            return Err(Reject::Ambiguous);
        }
        Ok(())
    }
}

/// What a view that measures something (the camera, the board's shape)
/// needs. It is not a scan frame: the scan gate's limits do not apply.
/// Such views are taken at the scanning distance, where a partial view of
/// the board shows a dozen corners, and they must be still in the image
/// rather than slow in millimetres (see [`crate::image_motion`]).
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq)]
#[serde(default)]
pub struct ViewGateCfg {
    /// Fewest ChArUco corners: a pose and a few heights need far fewer
    /// than a scan frame's stripe does.
    pub min_corners: usize,
    /// Fewest IPPE margin for a board-shape view: a flipped pose would
    /// put its corners into the shape. 0 switches it off.
    pub min_ippe_margin: f64,
    /// Fastest corner speed (px/s at [`crate::image_motion::ImageMotion::REF_WIDTH`]).
    /// A phone held still by hand trembles at about 8–12 Hz by a few
    /// hundredths of a degree, which peaks near 4 °/s, ~100 px/s at
    /// fx ≈ 1400: a limit below that is never met by hand. At 150 px/s and
    /// 30 fps the corners move 5 px a frame at 1920 px; the blur over a
    /// 10 ms exposure is 1.5 px and the rolling shutter's shear over a
    /// 15 ms readout 2 px, zero-mean over the many views a solve takes.
    pub max_image_speed_px_s: f64,
}

impl Default for ViewGateCfg {
    fn default() -> Self {
        ViewGateCfg { min_corners: 8, min_ippe_margin: 1.5, max_image_speed_px_s: 150.0 }
    }
}

impl ViewGateCfg {
    /// Corners that move at `image_speed` ([`crate::image_motion::ImageMotion::update`]):
    /// still enough, moving, or not known yet (settling).
    pub fn check_still(&self, image_speed: Option<f64>) -> Result<(), Reject> {
        match image_speed {
            None => Err(Reject::Settling),
            Some(v) if v.is_finite() && v <= self.max_image_speed_px_s => Ok(()),
            Some(_) => Err(Reject::Moving),
        }
    }

    /// A pose good enough to read the camera's motion from (the gyro
    /// calibration): the geometry of a view ([`Self::check_geometry`]),
    /// moving or not, with a reprojection RMS of at most `max_reproj_px`. A
    /// partial view at scanning distance has far fewer corners than a scan
    /// frame needs, and the gyro must calibrate from exactly those.
    pub fn check_gyro_pose(&self, q: &FrameQuality, max_reproj_px: f64) -> Result<(), Reject> {
        self.check_geometry(q)?;
        if on(max_reproj_px) && !at_most(q.reproj_rms, max_reproj_px) {
            return Err(Reject::PoseRms);
        }
        Ok(())
    }

    /// Enough corners and an unambiguous pose.
    pub fn check_geometry(&self, q: &FrameQuality) -> Result<(), Reject> {
        if q.corners < self.min_corners {
            return Err(Reject::FewCorners);
        }
        if on(self.min_ippe_margin) && !at_most(self.min_ippe_margin, q.margin) {
            return Err(Reject::Ambiguous);
        }
        Ok(())
    }

    /// A view for the board's shape: enough corners, an unambiguous pose,
    /// still. The reprojection RMS is left out: it is computed with the
    /// shape in use, the very thing such a view may correct.
    pub fn check(&self, q: &FrameQuality, image_speed: Option<f64>) -> Result<(), Reject> {
        self.check_geometry(q)?;
        self.check_still(image_speed)
    }
}

/// Running tally of the gate's verdicts during a scan.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize)]
pub struct GateStats {
    pub kept: u64,
    pub pose_rms: u64,
    pub few_corners: u64,
    pub ambiguous: u64,
    pub moving: u64,
    pub settling: u64,
}

impl GateStats {
    pub fn record(&mut self, r: Result<(), Reject>) {
        match r {
            Ok(()) => self.kept += 1,
            Err(Reject::PoseRms) => self.pose_rms += 1,
            Err(Reject::FewCorners) => self.few_corners += 1,
            Err(Reject::Ambiguous) => self.ambiguous += 1,
            Err(Reject::Moving) => self.moving += 1,
            Err(Reject::Settling) => self.settling += 1,
        }
    }

    pub fn rejected(&self) -> u64 {
        self.pose_rms + self.few_corners + self.ambiguous + self.moving + self.settling
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_small_object_in_the_middle_leaves_a_pose_to_scan_with() {
        // T-5-pose-points: 9 ChArUco corners alone are too few, with the
        // corners of the six whole markers around them they are enough
        let g = ScanGateCfg::default();
        let charuco = FrameQuality { corners: 9, markers: 6, spread: 0.5, ..good() };
        assert_eq!(g.check(&charuco), Err(Reject::FewCorners));
        assert_eq!(g.check(&FrameQuality { corners: 9 + 6 * 4, ..charuco }), Ok(()));
    }

    #[test]
    fn spread_is_the_larger_reach() {
        assert_eq!(spread([[100.0, 100.0], [740.0, 200.0]], 1280.0, 960.0), 0.5);
        assert_eq!(spread([[0.0, 0.0], [10.0, 480.0]], 1280.0, 960.0), 0.5);
        assert_eq!(spread([], 1280.0, 960.0), 0.0);
    }

    #[test]
    fn without_a_gyro_only_slower_motion_passes() {
        let gate = ScanGateCfg::default();
        let q = FrameQuality { speed: Some((0.7 * gate.max_speed_mm_s, 5.0)), ..good() };
        assert_eq!(gate.check(&q), Ok(()));
        assert_eq!(gate.without_gyro().check(&q), Err(Reject::Moving));
        let turning = FrameQuality { speed: Some((10.0, 0.7 * gate.max_turn_deg_s)), ..good() };
        assert_eq!(gate.without_gyro().check(&turning), Err(Reject::Moving));
        let slow = FrameQuality { speed: Some((0.4 * gate.max_speed_mm_s, 5.0)), ..good() };
        assert_eq!(gate.without_gyro().check(&slow), Ok(()));
    }

    fn good() -> FrameQuality {
        FrameQuality { reproj_rms: 0.4, corners: 40, markers: 8, spread: 0.6, margin: 12.0, speed: Some((30.0, 5.0)) }
    }

    #[test]
    fn a_good_frame_passes() {
        assert_eq!(ScanGateCfg::default().check(&good()), Ok(()));
    }

    #[test]
    fn each_check_rejects_with_its_reason() {
        let g = ScanGateCfg::default();
        assert_eq!(g.check(&FrameQuality { reproj_rms: 2.0, ..good() }), Err(Reject::PoseRms));
        assert_eq!(g.check(&FrameQuality { reproj_rms: f64::NAN, ..good() }), Err(Reject::PoseRms));
        assert_eq!(g.check(&FrameQuality { corners: 11, ..good() }), Err(Reject::FewCorners));
        assert_eq!(g.check(&FrameQuality { markers: 2, ..good() }), Err(Reject::FewCorners));
        assert_eq!(g.check(&FrameQuality { spread: 0.3, ..good() }), Err(Reject::FewCorners));
        assert_eq!(g.check(&FrameQuality { spread: f64::NAN, ..good() }), Err(Reject::FewCorners));
        assert_eq!(g.check(&FrameQuality { margin: 1.1, ..good() }), Err(Reject::Ambiguous));
        assert_eq!(g.check(&FrameQuality { margin: f64::NAN, ..good() }), Err(Reject::Ambiguous), "iterative fallback");
        assert_eq!(g.check(&FrameQuality { speed: Some((300.0, 5.0)), ..good() }), Err(Reject::Moving));
        assert_eq!(g.check(&FrameQuality { speed: Some((30.0, 60.0)), ..good() }), Err(Reject::Moving));
        assert_eq!(g.check(&FrameQuality { speed: None, ..good() }), Err(Reject::Settling));
    }

    #[test]
    fn pose_check_ignores_motion() {
        let g = ScanGateCfg::default();
        let fast = FrameQuality { speed: Some((900.0, 200.0)), ..good() };
        assert_eq!(g.check_pose(&fast), Ok(()));
        assert_eq!(g.check_pose(&FrameQuality { speed: None, ..good() }), Ok(()));
        assert_eq!(g.check_pose(&FrameQuality { corners: 4, ..fast }), Err(Reject::FewCorners));
    }

    #[test]
    fn a_measuring_view_needs_a_few_corners_a_clear_pose_and_still_corners() {
        let g = ViewGateCfg::default();
        let still = Some(40.0);
        // a fit off because the board's shape in use is wrong: still a view
        assert_eq!(g.check(&FrameQuality { reproj_rms: 4.0, ..good() }, still), Ok(()));
        // a partial view at the scanning distance: far fewer corners than a scan frame needs
        assert_eq!(g.check(&FrameQuality { corners: 10, ..good() }, still), Ok(()));
        assert_eq!(g.check(&FrameQuality { corners: 6, ..good() }, still), Err(Reject::FewCorners));
        assert_eq!(g.check(&FrameQuality { margin: 1.1, ..good() }, still), Err(Reject::Ambiguous));
        // the camera's speed in mm/s does not matter, the corners' in the image does
        assert_eq!(g.check(&FrameQuality { speed: Some((300.0, 30.0)), ..good() }, still), Ok(()));
        assert_eq!(g.check(&good(), Some(400.0)), Err(Reject::Moving));
        assert_eq!(g.check_still(None), Err(Reject::Settling));
    }

    #[test]
    fn checks_switch_off_one_by_one() {
        let bad = FrameQuality { reproj_rms: 9.0, corners: 4, markers: 1, spread: 0.05, margin: 1.0, speed: None };
        let all_off = ScanGateCfg {
            max_reproj_px: 0.0,
            min_corners: 0,
            min_markers: 0,
            min_spread: 0.0,
            min_ippe_margin: 0.0,
            max_speed_mm_s: 0.0,
            max_turn_deg_s: 0.0,
            ..ScanGateCfg::default()
        };
        assert_eq!(all_off.check(&bad), Ok(()));
        assert_eq!(ScanGateCfg { enabled: false, ..ScanGateCfg::default() }.check(&bad), Ok(()));
        let no_require = ScanGateCfg { require_speed: false, ..ScanGateCfg::default() };
        assert_eq!(no_require.check(&FrameQuality { speed: None, ..good() }), Ok(()));
    }

    #[test]
    fn config_json_is_partial() {
        let g: ScanGateCfg = serde_json::from_str(r#"{"max_reproj_px":0.8}"#).unwrap();
        assert_eq!(g.max_reproj_px, 0.8);
        assert_eq!(g.min_corners, ScanGateCfg::default().min_corners);
    }

    #[test]
    fn stats_tally() {
        let g = ScanGateCfg::default();
        let mut s = GateStats::default();
        s.record(g.check(&good()));
        s.record(g.check(&FrameQuality { corners: 3, ..good() }));
        s.record(g.check(&FrameQuality { speed: Some((500.0, 0.0)), ..good() }));
        assert_eq!((s.kept, s.few_corners, s.moving, s.rejected()), (1, 1, 1, 2));
    }

    #[test]
    fn a_partial_view_is_enough_to_read_the_motion_from() {
        let g = ViewGateCfg::default();
        let q = |corners, reproj_rms, margin| FrameQuality { reproj_rms, corners, margin, speed: Some((300.0, 40.0)), ..good() };
        // a dozen corners at scanning distance, the phone turning: fine for the gyro
        assert_eq!(g.check_gyro_pose(&q(12, 0.8, 4.0), 1.5), Ok(()));
        assert_eq!(g.check_gyro_pose(&q(5, 0.8, 4.0), 1.5), Err(Reject::FewCorners));
        assert_eq!(g.check_gyro_pose(&q(12, 0.8, 1.1), 1.5), Err(Reject::Ambiguous));
        assert_eq!(g.check_gyro_pose(&q(12, 2.5, 4.0), 1.5), Err(Reject::PoseRms));
    }
}
