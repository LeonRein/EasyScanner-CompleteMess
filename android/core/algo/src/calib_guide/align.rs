//! How far the camera is from a [`Target`], in the three quantities the
//! screen shows: where the aimed patch lies against the ring in the middle
//! of the picture, how big it is against the ring (the distance), and
//! where the tilt ball lies against its ring.

use super::plan::Target;
use crate::geom::{Intrinsics, M3, Pose, mat_mul, mat_vec, norm, rodrigues, scale, sub};

/// The tilt ball: the board's normal (pointing into the table) in the
/// camera's image axes. Square-on it is `[0, 0]`; tilting the phone so
/// one of its sides goes down toward the board moves the ball toward that
/// side, `sin(tilt)` far, like a marble rolling to the lowered edge.
pub fn ball(pose: &Pose) -> [f64; 2] {
    let n = pose.board_normal();
    // a board seen from behind (a flipped pose) leans the other way
    let s = if n[2] < 0.0 { -1.0 } else { 1.0 };
    [s * n[0], s * n[1]]
}

/// The camera against one target, in one frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Alignment {
    /// The aimed point in the picture (px), also when it is outside it
    /// (then only its direction from the centre is meaningful).
    pub aim_px: [f64; 2],
    /// The patch around the aimed point (px, corners in order), when all
    /// four project.
    pub patch_px: Option<[[f64; 2]; 4]>,
    /// The ring's radius (px): the patch's half side as it looks from the
    /// target distance. The ring is centred in the picture.
    pub ring_px: f64,
    /// The aimed point's distance from the picture's centre, in ring radii.
    pub aim_err: f64,
    /// The camera's distance from the aimed point over the target distance.
    pub range_ratio: f64,
    /// The camera's distance from the aimed point (mm).
    pub range_mm: f64,
    pub ball: [f64; 2],
    /// The ball's distance from its target, in the ball's units (sin of
    /// the tilt).
    pub tilt_err: f64,
}

/// Measure `pose` against `target`, with the board patch `half_mm` from
/// the aimed point to each side, at the target distance `range_mm` (the
/// camera's own distance when there is none yet). `k` is the frame's
/// camera model.
pub fn align(pose: &Pose, k: &Intrinsics, target: &Target, half_mm: f64, target_range_mm: Option<f64>) -> Alignment {
    let [ax, ay] = target.aim_mm;
    let aim_cam = pose.to_cam([ax, ay, 0.0]);
    let range_mm = norm(aim_cam);
    let reference = target_range_mm.unwrap_or(range_mm).max(1.0);
    let aim_px = guide_pixel(k, aim_cam);
    let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        .map(|(sx, sy)| k.project(pose.to_cam([ax + sx * half_mm, ay + sy * half_mm, 0.0])));
    let patch_px = corners.iter().all(Option::is_some).then(|| corners.map(|c| c.unwrap_or_default()));
    let f = 0.5 * (k.fx + k.fy);
    let ring_px = f * half_mm / reference;
    let centre = [0.5 * k.width, 0.5 * k.height];
    let aim_err = (aim_px[0] - centre[0]).hypot(aim_px[1] - centre[1]) / ring_px;
    let b = ball(pose);
    let tb = target.tilt.ball();
    Alignment {
        aim_px,
        patch_px,
        ring_px,
        aim_err,
        range_ratio: range_mm / reference,
        range_mm,
        ball: b,
        tilt_err: (b[0] - tb[0]).hypot(b[1] - tb[1]),
    }
}

/// Where the camera-frame point `p` is in the frame, for pointing at it:
/// through the lens model where that is valid (within about 45° of the
/// axis), else the pinhole's direction, which far off the axis is still
/// the right way to turn while the distortion polynomial no longer is;
/// a point behind the camera lies far out in its direction.
fn guide_pixel(k: &Intrinsics, p: [f64; 3]) -> [f64; 2] {
    if p[2] > 1e-6 {
        let (x, y) = (p[0] / p[2], p[1] / p[2]);
        if let Some(px) = k.project(p).filter(|_| x * x + y * y <= 1.0) {
            return px;
        }
        return [k.cx + k.fx * x, k.cy + k.fy * y];
    }
    let n = p[0].hypot(p[1]).max(1e-9);
    [k.cx + 10.0 * k.fx * p[0] / n, k.cy + 10.0 * k.fy * p[1] / n]
}

/// The camera pose that holds `target` exactly: the aimed point on the
/// optical axis `range_mm` ahead, the phone tilted as asked and turned
/// about its axis by `spin_deg` (which the target leaves free).
pub fn target_pose(target: &Target, range_mm: f64, spin_deg: f64) -> Pose {
    let tilt = target.tilt;
    // lower the phone's `toward` side: turn the camera about the in-image
    // axis perpendicular to it
    let a = tilt.toward_deg.to_radians();
    let lean = rodrigues(scale([-a.sin(), a.cos(), 0.0], tilt.deg.to_radians()));
    let spin: M3 = rodrigues([0.0, 0.0, spin_deg.to_radians()]);
    // R maps the board to the camera; square-on the axes coincide
    let r = mat_mul(&lean, &spin);
    let [ax, ay] = target.aim_mm;
    let t = sub([0.0, 0.0, range_mm], mat_vec(&r, [ax, ay, 0.0]));
    Pose { r, t }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::calib_guide::plan::Tilt;

    pub fn k() -> Intrinsics {
        Intrinsics { fx: 920.0, fy: 920.0, cx: 640.0, cy: 480.0, dist: [0.0; 5], width: 1280.0, height: 960.0 }
    }

    pub fn pose_at(aim: [f64; 2], range: f64, tilt: Tilt, spin: f64) -> Pose {
        target_pose(&Target { aim_mm: aim, tilt }, range, spin)
    }

    #[test]
    fn on_target_everything_is_zero() {
        for spin in [0.0, 37.0, 170.0] {
            for tilt in [Tilt::SQUARE_ON, Tilt { deg: 30.0, toward_deg: 0.0 }, Tilt { deg: 30.0, toward_deg: 225.0 }] {
                let target = Target { aim_mm: [180.0, 225.0], tilt };
                let pose = pose_at(target.aim_mm, 200.0, tilt, spin);
                let a = align(&pose, &k(), &target, 45.0, Some(200.0));
                assert!(a.aim_err < 1e-9, "{a:?}");
                assert!((a.range_ratio - 1.0).abs() < 1e-9);
                assert!(a.tilt_err < 1e-9, "spin {spin} {tilt:?}: {a:?}");
                assert!((a.ring_px - 920.0 * 45.0 / 200.0).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn lowering_a_side_of_the_phone_rolls_the_ball_to_that_side() {
        // the camera's +x side lowered toward the board: in the camera's
        // frame the board's normal (into the table, gravity) gains +x
        let pose = pose_at([180.0, 225.0], 200.0, Tilt { deg: 20.0, toward_deg: 0.0 }, 0.0);
        let b = ball(&pose);
        assert!(b[0] > 0.3 && b[1].abs() < 1e-9, "{b:?}");
        // physically: the +x end of the camera's x axis is nearer the board
        let c = pose.camera_position();
        let x_axis_board = [pose.r[0][0], pose.r[0][1], pose.r[0][2]];
        assert!(x_axis_board[2] > 0.0, "the +x side points into the table: {x_axis_board:?} from {c:?}");
    }

    #[test]
    fn a_patch_off_the_middle_or_too_far_shows_as_errors() {
        let target = Target { aim_mm: [180.0, 225.0], tilt: Tilt::SQUARE_ON };
        // aimed 45 mm (one ring radius at 200 mm) beside the point
        let pose = pose_at([225.0, 225.0], 200.0, Tilt::SQUARE_ON, 0.0);
        let a = align(&pose, &k(), &target, 45.0, Some(200.0));
        assert!((a.aim_err - 1.0).abs() < 1e-6, "{a:?}");
        let far = align(&pose_at([180.0, 225.0], 240.0, Tilt::SQUARE_ON, 0.0), &k(), &target, 45.0, Some(200.0));
        assert!((far.range_ratio - 1.2).abs() < 1e-9);
    }
}
