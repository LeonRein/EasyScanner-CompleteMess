//! Does the saved laser plane still describe the laser? While scanning, the
//! part of the stripe that falls on the empty board is measured twice: once
//! as the board surface seen through the board pose, once as the laser plane
//! the calibration saved. Both must agree. A laser bumped or re-aimed in its
//! holder, or the other module put in, moves the real sheet of light away
//! from the saved plane, and every point triangulated with it is then off by
//! about as much as the on-board stripe is.

use std::collections::VecDeque;

use serde::Deserialize;

use crate::geom::{V3, dot};

/// When the on-board stripe disagrees with the saved laser plane.
#[derive(Deserialize, Clone, Copy, Debug, PartialEq)]
#[serde(default)]
pub struct PlaneCheckCfg {
    /// Median distance (mm) of the on-board stripe from the saved plane,
    /// over the recent frames, above which the plane no longer holds. 0 (or
    /// a non-finite value) switches the check off.
    pub max_offset_mm: f64,
    /// Frames the median is taken over, and the fewest before a verdict.
    pub window: usize,
}

impl Default for PlaneCheckCfg {
    fn default() -> Self {
        // A good plane leaves the on-board stripe within the pose noise
        // (~0.3 mm at scanning distance) of it; the benchmark's 0.1° plane
        // tilt, already 1.3 mm of scan error, is ~0.6 mm here. 2 mm is a
        // laser that clearly moved, not noise.
        PlaneCheckCfg { max_offset_mm: 2.0, window: 30 }
    }
}

/// What the recent on-board stripes say about the saved plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlaneVerdict {
    /// Too few frames yet.
    Unknown,
    /// The stripe lies on the plane, `offset_mm` off on median.
    Holds { offset_mm: f64 },
    /// The stripe is `offset_mm` off the plane on median.
    Off { offset_mm: f64 },
}

/// Collects the on-board stripe's distance from the saved plane, frame by
/// frame, and judges the plane on the median of the recent frames, so a
/// single frame with a poor pose cannot condemn it.
#[derive(Clone, Debug, Default)]
pub struct PlaneCheck {
    cfg: PlaneCheckCfg,
    offsets: VecDeque<f64>,
}

impl PlaneCheck {
    pub fn new(cfg: PlaneCheckCfg) -> Self {
        PlaneCheck { cfg, offsets: VecDeque::new() }
    }

    pub fn set_cfg(&mut self, cfg: PlaneCheckCfg) {
        if cfg != self.cfg {
            self.cfg = cfg;
            self.reset();
        }
    }

    /// Forget the frames so far: another plane, or the scan starts anew.
    pub fn reset(&mut self) {
        self.offsets.clear();
    }

    fn enabled(&self) -> bool {
        self.cfg.max_offset_mm.is_finite() && self.cfg.max_offset_mm > 0.0 && self.cfg.window > 0
    }

    /// One frame's on-board stripe `cam_pts` (camera frame, mm) against the
    /// saved plane `n·X = d`.
    pub fn observe(&mut self, cam_pts: &[V3], (n, d): (V3, f64)) {
        if !self.enabled() || cam_pts.is_empty() {
            return;
        }
        let mut dist: Vec<f64> = cam_pts.iter().map(|&p| (dot(n, p) - d).abs()).collect();
        if self.offsets.len() >= self.cfg.window {
            self.offsets.pop_front();
        }
        self.offsets.push_back(median(&mut dist));
    }

    pub fn verdict(&self) -> PlaneVerdict {
        if !self.enabled() || self.offsets.len() < self.cfg.window {
            return PlaneVerdict::Unknown;
        }
        let offset_mm = median(&mut Vec::from(self.offsets.clone()));
        if offset_mm > self.cfg.max_offset_mm { PlaneVerdict::Off { offset_mm } } else { PlaneVerdict::Holds { offset_mm } }
    }
}

/// The median of `xs` (reordered in place); NaN when empty.
fn median(xs: &mut [f64]) -> f64 {
    if xs.is_empty() {
        return f64::NAN;
    }
    let mid = xs.len() / 2;
    let (_, m, _) = xs.select_nth_unstable_by(mid, f64::total_cmp);
    *m
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::normalize;

    /// A stripe of points `off` mm from the plane `n·X = d`.
    fn stripe(n: V3, d: f64, off: f64) -> Vec<V3> {
        (0..50)
            .map(|i| {
                let t = i as f64 * 4.0 - 100.0;
                // any point on the plane, moved along it and then off it
                let on = [n[0] * d + t * n[1], n[1] * d - t * n[0], n[2] * d];
                [on[0] + off * n[0], on[1] + off * n[1], on[2] + off * n[2]]
            })
            .collect()
    }

    fn plane() -> (V3, f64) {
        (normalize([0.8, 0.0, -0.6]).unwrap(), -120.0)
    }

    #[test]
    fn needs_a_full_window_before_judging() {
        let mut c = PlaneCheck::new(PlaneCheckCfg::default());
        for _ in 0..29 {
            c.observe(&stripe(plane().0, plane().1, 5.0), plane());
        }
        assert_eq!(c.verdict(), PlaneVerdict::Unknown);
        c.observe(&stripe(plane().0, plane().1, 5.0), plane());
        assert!(matches!(c.verdict(), PlaneVerdict::Off { offset_mm } if (offset_mm - 5.0).abs() < 1e-9));
    }

    #[test]
    fn a_laser_on_its_plane_holds_despite_a_few_bad_frames() {
        let mut c = PlaneCheck::new(PlaneCheckCfg::default());
        for i in 0..60 {
            let off = if i % 7 == 0 { 9.0 } else { 0.3 };
            c.observe(&stripe(plane().0, plane().1, off), plane());
        }
        assert!(matches!(c.verdict(), PlaneVerdict::Holds { offset_mm } if offset_mm < 0.5));
    }

    #[test]
    fn a_moved_laser_takes_over_the_window_and_is_noticed() {
        let mut c = PlaneCheck::new(PlaneCheckCfg::default());
        for _ in 0..30 {
            c.observe(&stripe(plane().0, plane().1, 0.3), plane());
        }
        assert!(matches!(c.verdict(), PlaneVerdict::Holds { .. }));
        for _ in 0..16 {
            c.observe(&stripe(plane().0, plane().1, -4.0), plane());
        }
        assert!(matches!(c.verdict(), PlaneVerdict::Off { offset_mm } if (offset_mm - 4.0).abs() < 1e-9));
        c.reset();
        assert_eq!(c.verdict(), PlaneVerdict::Unknown);
    }

    #[test]
    fn switched_off_never_judges() {
        let mut c = PlaneCheck::new(PlaneCheckCfg { max_offset_mm: 0.0, ..PlaneCheckCfg::default() });
        for _ in 0..40 {
            c.observe(&stripe(plane().0, plane().1, 9.0), plane());
        }
        assert_eq!(c.verdict(), PlaneVerdict::Unknown);
    }
}
