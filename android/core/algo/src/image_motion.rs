//! How fast the board moves in the image, from the ChArUco corners of
//! consecutive frames.
//!
//! A view that measures the camera or the board's shape must be still in
//! the image: motion blurs the corners and the rolling shutter shears them.
//! What matters is how far the corners move in pixels, not how fast the
//! camera moves in millimetres: a pose-derived camera speed scales with the
//! distance and, from a partial view at 20 cm, is dominated by pose noise
//! (two poses 3 mm apart over 0.2 s already read as 15 mm/s). The corners
//! themselves are located to a tenth of a pixel, and every corner carries
//! its id, so the same corner is compared across frames.

/// The image speed of the corners seen in two consecutive frames.
#[derive(Clone, Debug, Default)]
pub struct ImageMotion {
    last: Option<Frame>,
}

#[derive(Clone, Debug)]
struct Frame {
    ts_ns: i64,
    width: u32,
    /// Corners sorted by id.
    corners: Vec<(i32, [f32; 2])>,
}

impl ImageMotion {
    /// Frame pixels are scaled to this width, so a limit holds at every
    /// resolution.
    pub const REF_WIDTH: f64 = 1920.0;
    /// Corners both frames must share for a speed.
    pub const MIN_SHARED: usize = 4;
    /// Frames further apart than this (a dropped frame, the board lost)
    /// give no speed.
    pub const MAX_GAP_NS: i64 = 100_000_000;

    /// The median speed (px/s at [`Self::REF_WIDTH`]) of the corners this
    /// frame shares with the previous one; `None` without one, or with
    /// fewer than [`Self::MIN_SHARED`] shared corners.
    pub fn update(&mut self, ts_ns: i64, width: u32, ids: &[i32], px: &[[f32; 2]]) -> Option<f64> {
        let mut corners: Vec<(i32, [f32; 2])> = ids.iter().copied().zip(px.iter().copied()).collect();
        corners.sort_unstable_by_key(|&(id, _)| id);
        let frame = Frame { ts_ns, width, corners };
        let speed = self.last.as_ref().and_then(|last| speed(last, &frame));
        self.last = Some(frame);
        speed
    }

    /// The board was not seen: the next frame starts over.
    pub fn lost(&mut self) {
        self.last = None;
    }
}

fn speed(a: &Frame, b: &Frame) -> Option<f64> {
    let dt_ns = b.ts_ns - a.ts_ns;
    if a.width != b.width || dt_ns <= 0 || dt_ns > ImageMotion::MAX_GAP_NS {
        return None;
    }
    let mut moved = Vec::with_capacity(b.corners.len());
    let (mut i, mut j) = (0, 0);
    while i < a.corners.len() && j < b.corners.len() {
        let ((ia, pa), (ib, pb)) = (a.corners[i], b.corners[j]);
        match ia.cmp(&ib) {
            std::cmp::Ordering::Less => i += 1,
            std::cmp::Ordering::Greater => j += 1,
            std::cmp::Ordering::Equal => {
                moved.push(f64::from((pb[0] - pa[0]).hypot(pb[1] - pa[1])));
                i += 1;
                j += 1;
            }
        }
    }
    if moved.len() < ImageMotion::MIN_SHARED {
        return None;
    }
    moved.sort_by(f64::total_cmp);
    let median = moved[moved.len() / 2];
    Some(median * ImageMotion::REF_WIDTH / f64::from(b.width) / (dt_ns as f64 * 1e-9))
}

#[cfg(test)]
mod tests {
    use super::*;

    const FRAME_NS: i64 = 33_333_333;

    fn grid(shift: [f32; 2]) -> (Vec<i32>, Vec<[f32; 2]>) {
        let ids: Vec<i32> = (0..12).collect();
        let px = ids.iter().map(|&i| [100.0 + 50.0 * (i % 4) as f32 + shift[0], 100.0 + 50.0 * (i / 4) as f32 + shift[1]]).collect();
        (ids, px)
    }

    #[test]
    fn the_corners_speed_is_scaled_to_the_reference_width() {
        let mut m = ImageMotion::default();
        let (ids, px) = grid([0.0, 0.0]);
        assert_eq!(m.update(0, 1280, &ids, &px), None, "no previous frame");
        // 2 px per frame at 1280 px: 3 px at 1920, 90 px/s
        let (ids, px) = grid([2.0, 0.0]);
        let v = m.update(FRAME_NS, 1280, &ids, &px).unwrap();
        assert!((v - 90.0).abs() < 0.1, "{v}");
    }

    #[test]
    fn corners_are_matched_by_id_and_outliers_do_not_count() {
        let mut m = ImageMotion::default();
        let (ids, px) = grid([0.0, 0.0]);
        m.update(0, 1920, &ids, &px);
        // the same board, listed in another order, one corner misplaced, one new
        let (mut ids, mut px) = grid([0.0, 0.0]);
        ids.reverse();
        px.reverse();
        px[0][0] += 40.0;
        ids.push(99);
        px.push([0.0, 0.0]);
        assert!(m.update(FRAME_NS, 1920, &ids, &px).unwrap() < 1e-6);
    }

    #[test]
    fn a_gap_or_a_new_resolution_gives_no_speed() {
        let mut m = ImageMotion::default();
        let (ids, px) = grid([0.0, 0.0]);
        m.update(0, 1920, &ids, &px);
        assert_eq!(m.update(4 * FRAME_NS, 1920, &ids, &px), None, "dropped frames");
        assert_eq!(m.update(5 * FRAME_NS, 1280, &ids, &px), None, "another resolution");
        m.lost();
        assert_eq!(m.update(6 * FRAME_NS, 1280, &ids, &px), None, "board lost");
        let few: Vec<i32> = vec![0, 1, 2];
        m.update(7 * FRAME_NS, 1280, &few, &px[..3]);
        assert_eq!(m.update(8 * FRAME_NS, 1280, &few, &px[..3]), None, "too few shared corners");
    }
}
