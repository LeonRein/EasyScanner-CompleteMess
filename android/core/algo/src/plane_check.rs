//! Does the saved laser plane still describe the laser? While scanning, the
//! part of the stripe that falls on the empty board is measured twice: once
//! as the board surface seen through the board pose, once as the laser plane
//! the calibration saved. Both must agree. A laser bumped or re-aimed in its
//! holder, or the other module put in, moves the real sheet of light away
//! from the saved plane, and every point triangulated with it is then off by
//! about as much as the on-board stripe is.
//!
//! The stripe handed in is every stripe pixel inside the board's footprint
//! met with the board surface, and while scanning most of it may lie on the
//! object. Such a pixel's board point lies beyond the object, farther from
//! the camera than the laser plane: it is off the plane by about a third of
//! the object's height, always on the far side. The board's own pixels sit
//! on the plane, or all on one side of it by the same amount when the laser
//! moved: they form a tight cluster of offsets, and the *nearest* such
//! cluster is the board (see [`board_offset`]). The object cannot make a
//! laser look moved as long as a few dozen pixels of the line are on the
//! board, however much of the line it takes; a frame without such a cluster
//! says nothing and is left out. A laser moved either way still shows.
//!
//! One case the offsets alone cannot tell apart: no board in the line at
//! all, and a flat top of the object under it. Its pixels cluster too, on
//! the far side, as a laser moved away from the camera would. The engine
//! therefore hands in only the stripe pixels near the board corners the
//! frame shows (`stripe::near_corners`): an object hides the corners under
//! it. As a second guard, far-side clusters beyond [`FAR_LIMIT_MM`] are
//! not taken for the board.

use std::collections::VecDeque;

use serde::Deserialize;

use crate::geom::{V3, dot};

/// Fewest stripe points on the board itself a frame needs to count.
pub const MIN_POINTS: usize = 20;

/// Width (mm) of the cluster of offsets the board's own pixels form: their
/// noise is ~0.2–0.3 mm at scanning distance, plus a board printed not
/// quite flat.
pub const CLUSTER_MM: f64 = 1.5;

/// Farthest on the far side (mm) a cluster is taken for the board. A flat
/// object top `h` above the board clusters about h/3 beyond it: a top
/// lower than ~18 mm with no board in the line can still read as a moved
/// laser, and the window's median needs most frames to be such.
pub const FAR_LIMIT_MM: f64 = 6.0;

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

    /// One frame's stripe `cam_pts`: the stripe pixels inside the board's
    /// footprint met with the board surface (camera frame, mm), against the
    /// saved plane `n·X = d`. Frames with fewer than [`MIN_POINTS`] are left
    /// out.
    pub fn observe(&mut self, cam_pts: &[V3], (n, d): (V3, f64)) {
        if !self.enabled() || cam_pts.len() < MIN_POINTS {
            return;
        }
        // signed so that a board point beyond the plane, seen from the
        // camera at the origin, is positive: along a ray X = t·r, n·X − d
        // grows with t when n·r > 0
        let mut signed: Vec<f64> = cam_pts.iter().map(|&p| (dot(n, p) - d) * dot(n, p).signum()).collect();
        let Some(offset) = board_offset(&mut signed) else { return };
        if self.offsets.len() >= self.cfg.window {
            self.offsets.pop_front();
        }
        self.offsets.push_back(offset.abs());
    }

    pub fn verdict(&self) -> PlaneVerdict {
        if !self.enabled() || self.offsets.len() < self.cfg.window {
            return PlaneVerdict::Unknown;
        }
        let offset_mm = median(&mut Vec::from(self.offsets.clone()));
        if offset_mm > self.cfg.max_offset_mm { PlaneVerdict::Off { offset_mm } } else { PlaneVerdict::Holds { offset_mm } }
    }
}

/// The board's offset among a frame's signed offsets (far side positive,
/// sorted in place): the median of the nearest [`CLUSTER_MM`]-wide cluster
/// of at least [`MIN_POINTS`]. A few stray pixels nearer than the board
/// (a speck, a reflection) form no such cluster; everything on the object
/// lies beyond the board's. None when no cluster is that full, or the
/// nearest lies beyond [`FAR_LIMIT_MM`].
pub fn board_offset(signed: &mut [f64]) -> Option<f64> {
    signed.sort_unstable_by(f64::total_cmp);
    let mut end = 0;
    for start in 0..signed.len() {
        end = end.max(start);
        while end < signed.len() && signed[end] <= signed[start] + CLUSTER_MM {
            end += 1;
        }
        if end - start >= MIN_POINTS {
            let cluster = &signed[start..end];
            let offset = cluster[cluster.len() / 2];
            return (offset <= FAR_LIMIT_MM).then_some(offset);
        }
    }
    None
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

    /// Replays a bench scan (true poses, the bench's laser) through the
    /// check, with the stripe met with the board as the engine does, the
    /// laser moved by `shift_mm` along its normal since the plane was saved.
    fn replay(shapes: Vec<crate::bench::scene::Shape>, shift_mm: f64) -> (PlaneVerdict, usize) {
        replay_at(shapes, shift_mm, crate::bench::BenchCfg::default().trajectory.distance_mm)
    }

    fn replay_at(shapes: Vec<crate::bench::scene::Shape>, shift_mm: f64, distance_mm: f64) -> (PlaneVerdict, usize) {
        use crate::bench::{self, BenchCfg};
        use crate::board_surface::BoardSurface;
        use crate::geom::{Intrinsics, Pose};
        let mut cfg = BenchCfg::default();
        cfg.trajectory.duration_s = 6.0;
        cfg.trajectory.azimuth_span_deg = 180.0;
        cfg.trajectory.distance_mm = distance_mm;
        cfg.shapes = shapes;
        let syn = bench::simulate(&cfg).unwrap();
        let (n, d) = cfg.laser.plane();
        // the saved plane where the laser was before it moved by shift_mm
        let saved = (n, d - shift_mm);
        let k: Intrinsics = syn.truth.intrinsics.into();
        let vol = cfg.volume.volume(&cfg.board);
        let mut c = PlaneCheck::new(PlaneCheckCfg::default());
        let mut judged = 0;
        for (f, p) in syn.recording.frames.iter().zip(&syn.truth.poses) {
            let pose: Pose = (*p).into();
            let px: Vec<[f32; 2]> = f.laser_px.iter().map(|q| [q[0], q[1]]).collect();
            if let Some(s) = crate::stripe::on_board(&px, &k, &pose, None, &BoardSurface::flat(), &vol) {
                // as the engine does: the stripe near the corners the frame shows
                let corners: Vec<[f32; 2]> = f.corners.iter().map(|c| [c.u as f32, c.v as f32]).collect();
                let near = crate::stripe::near_corners(&s.footprint_px, &corners);
                let pts: Vec<V3> = s.footprint_cam_pts.iter().zip(&near).filter(|&(_, &b)| b).map(|(&p, _)| p).collect();
                judged += usize::from(pts.len() >= MIN_POINTS);
                c.observe(&pts, saved);
            }
        }
        (c.verdict(), judged)
    }

    #[test]
    fn a_large_object_seen_from_afar_leaves_enough_board_to_judge() {
        // from 500 mm the object hides all but a few rows of corners
        let (v, judged) = replay_at(big_box(), 0.0, 500.0);
        assert!(judged > 30, "{judged} frames");
        assert!(matches!(v, PlaneVerdict::Holds { offset_mm } if offset_mm < 0.5), "{v:?}");
        let (v, _) = replay_at(big_box(), 4.0, 500.0);
        assert!(matches!(v, PlaneVerdict::Off { offset_mm } if offset_mm > 2.0), "{v:?}");
    }

    fn big_box() -> Vec<crate::bench::scene::Shape> {
        // most of the line falls on it from every side
        vec![crate::bench::scene::Shape::block_on_board(54.0, 64.0, 180.0, 160.0, 60.0)]
    }

    #[test]
    fn a_large_object_under_the_line_does_not_look_like_a_moved_laser() {
        let (v, judged) = replay(big_box(), 0.0);
        assert!(judged > 60, "{judged} frames");
        assert!(matches!(v, PlaneVerdict::Holds { offset_mm } if offset_mm < 0.5), "{v:?}");
    }

    #[test]
    fn a_laser_moved_either_way_shows_with_a_large_object_in_view() {
        for shift in [-4.0, 4.0] {
            let (v, _) = replay(big_box(), shift);
            assert!(matches!(v, PlaneVerdict::Off { offset_mm } if offset_mm > 2.0), "shift {shift}: {v:?}");
        }
    }

    #[test]
    fn switched_off_never_judges() {
        let mut c = PlaneCheck::new(PlaneCheckCfg { max_offset_mm: 0.0, ..PlaneCheckCfg::default() });
        for _ in 0..40 {
            c.observe(&stripe(plane().0, plane().1, 9.0), plane());
        }
        assert_eq!(c.verdict(), PlaneVerdict::Unknown);
    }

    #[test]
    fn an_object_taking_nearly_all_of_the_line_does_not_look_like_a_moved_laser() {
        use crate::bench::scene::Shape;
        // a 260 mm box on the 288 mm board: a tenth of the line or less is
        // on the board, and too few of its corners show to judge by (a
        // smaller box that leaves the board's rows of corners in view is
        // judged, see a_laser_moved_either_way_shows_with_a_large_object_in_view)
        let huge = || vec![Shape::block_on_board(0.0, 0.0, 260.0, 260.0, 100.0)];
        let (v, _) = replay_at(huge(), 0.0, 380.0);
        assert!(!matches!(v, PlaneVerdict::Off { .. }), "{v:?}");
        // close in, the line never reaches the board: nothing to judge, no false alarm
        let (v, _) = replay_at(vec![Shape::block_on_board(0.0, 0.0, 240.0, 240.0, 60.0)], 0.0, 250.0);
        assert!(!matches!(v, PlaneVerdict::Off { .. }), "{v:?}");
        // a low flat object over the whole board: its top lines up like a
        // board, but hides the board's corners
        for h in [6.0, 9.0, 12.0, 15.0] {
            for dist in [300.0, 380.0] {
                let (v, _) = replay_at(vec![Shape::block_on_board(0.0, 0.0, 300.0, 300.0, h)], 0.0, dist);
                assert!(!matches!(v, PlaneVerdict::Off { .. }), "{h} mm high at {dist} mm: {v:?}");
            }
        }
    }

    #[test]
    fn stray_pixels_nearer_than_the_board_do_not_set_its_offset() {
        let mut signed: Vec<f64> = (0..5)
            .map(|i| -8.0 + f64::from(i))
            .chain((0..40).map(|i| 0.3 + 0.01 * f64::from(i)))
            .chain((0..200).map(|i| 5.0 + 0.1 * f64::from(i)))
            .collect();
        let off = board_offset(&mut signed).unwrap();
        assert!((off - 0.5).abs() < 0.1, "{off}");
        assert_eq!(board_offset(&mut (0..19).map(f64::from).collect::<Vec<_>>()), None);
    }
}
