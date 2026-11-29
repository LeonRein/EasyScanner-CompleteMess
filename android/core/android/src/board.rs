//! ChArUco board detection and the camera-relative-to-board pose — the same
//! math as the desktop prototype's `detect.py` (CharucoDetector → matchImagePoints →
//! solvePnPGeneric/IPPE with temporal flip disambiguation), then refined
//! against the board's measured shape (`scan_algo::board_surface`), plus a
//! tracking ROI so a found board is searched for near where it was, and the
//! rolling-shutter correction of the corners (`scan_algo::rolling`).

use std::collections::HashMap;

use opencv::core::{self, Mat, Point2f, Point3f, Rect, Vector};
use opencv::prelude::*;
use opencv::{calib3d, objdetect};
use scan_algo::board_surface::{BoardSurface, SurfaceView, refine_pose};
use scan_algo::config::BoardSpec;
use scan_algo::geom::{Intrinsics, M3, Pose, V3, norm, rodrigues};
use scan_algo::ippe::{self, Branch};
use scan_algo::rolling::{Correction, solve_corrected};

/// The markers whose centres lie within this many squares of a marker's
/// check it for [`BoardTracker::is_whole`]: its ring of eight neighbours,
/// near enough that lens distortion and a bent print stay below the
/// tolerance.
const NEIGHBOUR_SQUARES: f64 = 2.9;

/// A whole marker's corners lie this close (a fraction of its side) to where
/// its neighbours put them …
const WHOLE_TOLERANCE: f64 = 0.05;

/// … or this close (px), for small markers and blurred ones.
const WHOLE_MIN_PX: f64 = 2.0;

/// Whole markers enough to track the board by when its corners are hidden:
/// the scan gate's fewest ([`scan_algo::gate::ScanGateCfg::min_markers`]).
const MIN_TRACKED_MARKERS: usize = 3;

pub fn make_board(spec: &BoardSpec) -> opencv::Result<objdetect::CharucoBoard> {
    let dict = objdetect::get_predefined_dictionary_i32(spec.dict)?;
    objdetect::CharucoBoard::new_def(core::Size::new(spec.squares_x, spec.squares_y), spec.square_mm, spec.marker_mm, &dict)
}

pub struct PoseResult {
    pub pose: Pose,
    pub reproj_rms: f64,
    /// Runner-up IPPE branch's error / the chosen one's: ≫1 unambiguous,
    /// ≈1 near-frontal and genuinely flippable.
    pub margin: Option<f64>,
    /// The points the pose was solved from: nominal board positions (mm)…
    pub xy: Vec<[f64; 2]>,
    /// … and their pixels, rolling-shutter corrected when the pose is.
    pub px: Vec<[f64; 2]>,
    /// The first this many of them are ChArUco corners; the rest are the
    /// corners of whole markers ([`BoardTracker::solve_pose`]).
    pub charuco: usize,
    /// The markers the points belong to.
    pub markers: usize,
}

impl PoseResult {
    /// The ChArUco corners and the pose, for measuring the board's shape:
    /// a marker's corners are located less precisely than the chessboard's.
    pub fn surface_view(&self) -> SurfaceView {
        SurfaceView { xy: self.xy[..self.charuco].to_vec(), px: self.px[..self.charuco].to_vec(), pose: self.pose }
    }
}

pub struct BoardTracker {
    pub spec: BoardSpec,
    board: objdetect::CharucoBoard,
    /// The ids of the board's markers, sorted.
    board_ids: Vec<i32>,
    /// Each marker's corners on the board (mm), by id.
    marker_mm: HashMap<i32, [[f64; 2]; 4]>,
    /// The two markers next to each ChArUco corner, by corner id.
    corner_markers: Vec<[i32; 2]>,
    /// The markers of the current frame that are whole (P11), by id, in
    /// full-frame pixels.
    pub whole: Vec<(i32, [Point2f; 4])>,
    /// Markers off the board in the latest full-frame detection (a tracking
    /// window may crop them away), or more seen since.
    foreign: usize,
    detector: objdetect::CharucoDetector,
    roi_tracking: bool,
    prev_r: Option<M3>,
    /// Next search window and the frame size it was computed for: a window
    /// from another resolution (the governor switched) is meaningless.
    search: Option<(Rect, (i32, i32))>,
    frames_since_full: u32,
    // detections of the current frame, full-frame pixel coordinates
    pub corners: Vector<Point2f>,
    pub ids: Vector<i32>,
    marker_corners: Vector<Vector<Point2f>>,
    marker_ids: Vector<i32>,
    obj: Vector<Point3f>,
    img: Vector<Point2f>,
}

impl BoardTracker {
    pub fn new(spec: BoardSpec, aruco3: bool, roi_tracking: bool) -> opencv::Result<Self> {
        let board = make_board(&spec)?;
        let ids = board.get_ids()?.to_vec();
        let marker_mm = ids
            .iter()
            .zip(board.get_obj_points()?.iter())
            .map(|(&id, q)| {
                let c: Vec<[f64; 2]> = q.iter().map(|p| [f64::from(p.x), f64::from(p.y)]).collect();
                (id, [c[0], c[1], c[2], c[3]])
            })
            .collect();
        let corner_markers = board
            .get_nearest_marker_idx()?
            .iter()
            .map(|near| {
                let near = near.to_vec();
                // every inner corner of a ChArUco board touches two markers
                [ids[near[0] as usize], ids[near[near.len() - 1] as usize]]
            })
            .collect();
        let mut board_ids = ids;
        board_ids.sort_unstable();
        let mut params = objdetect::DetectorParameters::default()?;
        // sub-pixel marker corners feed the ChArUco interpolation and the pose
        params.set_corner_refinement_method(objdetect::CornerRefineMethod::CORNER_REFINE_SUBPIX as i32);
        params.set_use_aruco3_detection(aruco3);
        let detector = objdetect::CharucoDetector::new(
            &board,
            &objdetect::CharucoParameters::default()?,
            &params,
            objdetect::RefineParameters::new_def()?,
        )?;
        Ok(BoardTracker {
            spec,
            board,
            board_ids,
            marker_mm,
            corner_markers,
            whole: Vec::new(),
            foreign: 0,
            detector,
            roi_tracking,
            prev_r: None,
            search: None,
            frames_since_full: 0,
            corners: Vector::new(),
            ids: Vector::new(),
            marker_corners: Vector::new(),
            marker_ids: Vector::new(),
            obj: Vector::new(),
            img: Vector::new(),
        })
    }

    /// Detect the board's ChArUco corners in a luma image. Tries the tracking
    /// window first and falls back to the full frame on a miss (and every
    /// 15th frame, to pick up parts of the board that just came into view).
    pub fn detect(&mut self, gray: &Mat) -> opencv::Result<usize> {
        let (w, h) = (gray.cols(), gray.rows());
        let windowed = self.roi_tracking && self.frames_since_full < 15;
        let window = self.search.take().filter(|&(_, size)| size == (w, h)).map(|(r, _)| r);
        if let (true, Some(r)) = (windowed, window) {
            let sub = Mat::roi(gray, r)?;
            self.detect_in(&sub)?;
            if self.corners.len() >= 4 || self.whole.len() >= MIN_TRACKED_MARKERS {
                let shift = Point2f::new(r.x as f32, r.y as f32);
                for i in 0..self.corners.len() {
                    self.corners.set(i, self.corners.get(i)? + shift)?;
                }
                for (_, quad) in &mut self.whole {
                    for p in quad {
                        *p += shift;
                    }
                }
                self.frames_since_full += 1;
                self.foreign = self.foreign.max(self.count_foreign());
                self.update_search(w, h)?;
                return Ok(self.corners.len());
            }
        }
        self.detect_in(gray)?;
        self.frames_since_full = 0;
        self.foreign = self.count_foreign();
        self.update_search(w, h)?;
        Ok(self.corners.len())
    }

    fn detect_in(&mut self, img: &impl core::ToInputArray) -> opencv::Result<()> {
        self.corners.clear();
        self.ids.clear();
        self.marker_corners.clear();
        self.marker_ids.clear();
        self.detector.detect_board(img, &mut self.corners, &mut self.ids, &mut self.marker_corners, &mut self.marker_ids)?;
        self.keep_sure_corners()
    }

    /// P11 (docs/workflow.md): a corner counts only when both markers next
    /// to it are whole. The detector already wants both found, but a marker
    /// with a sliver of its border hidden (by the object, or the frame's
    /// edge) is still decoded, its quad drawn to the hiding edge. That quad
    /// no longer agrees with its neighbours: a marker is whole when its
    /// corners lie where the homography of the markers around it puts them.
    fn keep_sure_corners(&mut self) -> opencv::Result<()> {
        let found: HashMap<i32, [Point2f; 4]> = self
            .marker_ids
            .iter()
            .zip(self.marker_corners.iter())
            .filter_map(|(id, q)| Some((id, <[Point2f; 4]>::try_from(q.to_vec()).ok()?)))
            .collect();
        let mut whole = Vec::with_capacity(found.len());
        for (&id, quad) in &found {
            if self.is_whole(id, &found)? {
                whole.push((id, *quad));
            }
        }
        whole.sort_unstable_by_key(|&(id, _)| id);
        let is_whole = |id: &i32| whole.binary_search_by_key(id, |&(m, _)| m).is_ok();
        let sure = |c: i32| usize::try_from(c).ok().and_then(|c| self.corner_markers.get(c)).is_some_and(|m| m.iter().all(is_whole));
        let (corners, ids): (Vec<Point2f>, Vec<i32>) = self.corners.iter().zip(self.ids.iter()).filter(|&(_, id)| sure(id)).unzip();
        self.corners = corners.into();
        self.ids = ids.into();
        self.whole = whole;
        Ok(())
    }

    /// Marker `id`'s detected quad agrees with the markers found around it
    /// (within [`NEIGHBOUR_SQUARES`]): their homography puts its corners
    /// within [`WHOLE_TOLERANCE`] of its side, or [`WHOLE_MIN_PX`].
    fn is_whole(&self, id: i32, found: &HashMap<i32, [Point2f; 4]>) -> opencv::Result<bool> {
        let (Some(own_mm), Some(own_px)) = (self.marker_mm.get(&id), found.get(&id)) else {
            return Ok(false);
        };
        let centre = |q: &[[f64; 2]; 4]| [q.iter().map(|p| p[0]).sum::<f64>() / 4.0, q.iter().map(|p| p[1]).sum::<f64>() / 4.0];
        let c = centre(own_mm);
        let reach = NEIGHBOUR_SQUARES * f64::from(self.spec.square_mm);
        let (mut src, mut dst): (Vector<Point2f>, Vector<Point2f>) = (Vector::new(), Vector::new());
        for (other, px) in found {
            let Some(mm) = self.marker_mm.get(other).filter(|_| *other != id) else { continue };
            let o = centre(mm);
            if (o[0] - c[0]).hypot(o[1] - c[1]) > reach {
                continue;
            }
            for (m, p) in mm.iter().zip(px) {
                src.push(Point2f::new(m[0] as f32, m[1] as f32));
                dst.push(*p);
            }
        }
        // a lone marker: nothing to check it against, so not sure. The two
        // markers of a ChArUco corner are each other's neighbours
        if src.len() < 4 {
            return Ok(false);
        }
        let h = calib3d::find_homography(&src, &dst, &mut core::no_array(), 0, 3.0)?;
        if h.empty() {
            return Ok(false);
        }
        let own: Vector<Point2f> = own_mm.iter().map(|m| Point2f::new(m[0] as f32, m[1] as f32)).collect();
        let mut predicted: Vector<Point2f> = Vector::new();
        core::perspective_transform(&own, &mut predicted, &h)?;
        let side = (0..4).map(|i| (own_px[i] - own_px[(i + 1) % 4]).norm()).sum::<f64>() / 4.0;
        let worst = predicted.iter().zip(own_px).map(|(q, p)| (q - *p).norm()).fold(0.0, f64::max);
        Ok(worst <= (WHOLE_TOLERANCE * side).max(WHOLE_MIN_PX))
    }

    /// Next frame's search window: the bounding box of the corners and
    /// whole markers grown by a border-square's worth (markers extend past
    /// the outer corners) plus room for motion.
    fn update_search(&mut self, w: i32, h: i32) -> opencv::Result<()> {
        if self.corners.len() < 4 && self.whole.len() < MIN_TRACKED_MARKERS {
            self.search = None;
            return Ok(());
        }
        let (mut x0, mut y0, mut x1, mut y1) = (f32::MAX, f32::MAX, f32::MIN, f32::MIN);
        for p in self.corners.iter().chain(self.whole.iter().flat_map(|(_, q)| q.iter().copied())) {
            x0 = x0.min(p.x);
            y0 = y0.min(p.y);
            x1 = x1.max(p.x);
            y1 = y1.max(p.y);
        }
        let (bw, bh) = (x1 - x0, y1 - y0);
        let inner = ((self.spec.squares_x - 2).max(1)).min((self.spec.squares_y - 2).max(1)) as f32;
        let square = bw.max(bh) / inner;
        let pad = 1.5 * square + 0.25 * bw.max(bh) + 16.0;
        let rx0 = ((x0 - pad).floor() as i32).clamp(0, w - 1);
        let ry0 = ((y0 - pad).floor() as i32).clamp(0, h - 1);
        let rx1 = ((x1 + pad).ceil() as i32).clamp(rx0 + 1, w);
        let ry1 = ((y1 + pad).ceil() as i32).clamp(ry0 + 1, h);
        // a window covering most of the frame buys nothing
        self.search = ((rx1 - rx0) * (ry1 - ry0) < w * h * 3 / 4).then(|| (Rect::new(rx0, ry0, rx1 - rx0, ry1 - ry0), (w, h)));
        Ok(())
    }

    /// ArUco markers of the current frame: many markers but no corners means
    /// the board settings do not match the printed board.
    pub fn n_markers(&self) -> usize {
        self.marker_ids.len()
    }

    /// Markers in view that are not on the configured board, as of the
    /// latest full-frame detection.
    /// The detector reports every marker of the dictionary, so a printed
    /// board larger than the one in the settings shows up here: its first
    /// rows are the smaller board's very layout and are found as that
    /// board, while its further rows carry the ids past the smaller board's.
    pub fn n_foreign_markers(&self) -> usize {
        self.foreign
    }

    fn count_foreign(&self) -> usize {
        self.marker_ids.iter().filter(|id| self.board_ids.binary_search(id).is_err()).count()
    }

    /// Board→camera pose from the current detection, with the board's
    /// corners lying on `surface`. `with_markers` adds the four corners of
    /// every whole marker to the ChArUco corners (`T-5-pose-points`): an
    /// object hides most corners around it, but leaves the markers further
    /// out. The camera calibration measures ChArUco corners only.
    ///
    /// `expected` is the rotation the camera should have now (the last pose
    /// turned on by the gyro); without it the last pose this tracker solved
    /// decides IPPE's near-frontal ambiguity. `corr` undoes the rolling
    /// shutter: the pose is then the one at the frame's middle row.
    pub fn solve_pose(
        &mut self,
        k: &Intrinsics,
        surface: &BoardSurface,
        expected: Option<&M3>,
        corr: Option<&Correction>,
        with_markers: bool,
    ) -> opencv::Result<Option<PoseResult>> {
        self.obj.clear();
        self.img.clear();
        if !self.corners.is_empty() {
            self.board.match_image_points(&self.corners, &self.ids, &mut self.obj, &mut self.img)?;
        }
        let mut xy: Vec<[f64; 2]> = self.obj.iter().map(|p| [f64::from(p.x), f64::from(p.y)]).collect();
        let mut img: Vec<[f64; 2]> = self.img.iter().map(|p| [f64::from(p.x), f64::from(p.y)]).collect();
        let charuco = xy.len();
        let markers = if with_markers {
            for (id, quad) in &self.whole {
                let Some(mm) = self.marker_mm.get(id) else { continue };
                xy.extend_from_slice(mm);
                img.extend(quad.iter().map(|p| [f64::from(p.x), f64::from(p.y)]));
            }
            self.whole.len()
        } else {
            let mut near: Vec<i32> =
                self.ids.iter().filter_map(|c| self.corner_markers.get(usize::try_from(c).ok()?)).flatten().copied().collect();
            near.sort_unstable();
            near.dedup();
            near.len()
        };
        if xy.len() < 4 {
            return Ok(None);
        }
        let expected = expected.copied().or(self.prev_r);
        let obj_cv: Vector<Point3f> = xy.iter().map(|&[x, y]| Point3f::new(x as f32, y as f32, 0.0)).collect();
        let obj_cv = &obj_cv;
        // the corners where they are (for the rolling-shutter depths), and on the plane (for IPPE)
        let obj: Vec<V3> = xy.iter().map(|&[x, y]| surface.point(x, y)).collect();
        let flat: Vec<V3> = xy.iter().map(|&[x, y]| [x, y, 0.0]).collect();
        let solve = |px: &[[f64; 2]]| -> opencv::Result<Option<PoseResult>> {
            let Some(planar) = solve_planar(obj_cv, k, &flat, px, expected.as_ref())? else { return Ok(None) };
            // IPPE assumes a plane: refine against the board's real shape
            // (on a flat board this is the iterative refinement IPPE lacks)
            let (pose, reproj_rms) = refine_pose(k, surface, &xy, px, planar.pose).unwrap_or((planar.pose, planar.reproj_rms));
            Ok(Some(PoseResult { pose, reproj_rms, margin: planar.margin, xy: xy.clone(), px: px.to_vec(), charuco, markers }))
        };
        let res = solve_corrected(corr, k, &obj, &img, solve, |r| r.pose)?;
        if let Some(r) = &res {
            self.prev_r = Some(r.pose.r);
        }
        Ok(res)
    }
}

/// A pose from IPPE (or the iterative fallback).
struct Planar {
    pose: Pose,
    reproj_rms: f64,
    margin: Option<f64>,
}

/// IPPE on the board points and their (possibly corrected) pixels, with the
/// branch chosen by [`ippe::choose`]; plain iterative PnP (no margin) when
/// IPPE refuses the view.
fn solve_planar(
    obj_cv: &Vector<Point3f>,
    k: &Intrinsics,
    obj: &[V3],
    px: &[[f64; 2]],
    expected: Option<&M3>,
) -> opencv::Result<Option<Planar>> {
    let k_mat = Mat::from_slice_2d(&[[k.fx, 0.0, k.cx], [0.0, k.fy, k.cy], [0.0, 0.0, 1.0]])?;
    let d_mat = Mat::from_slice(&k.dist)?;
    let img: Vector<Point2f> = px.iter().map(|p| Point2f::new(p[0] as f32, p[1] as f32)).collect();

    let mut rvecs: Vector<Mat> = Vector::new();
    let mut tvecs: Vector<Mat> = Vector::new();
    let solutions = calib3d::solve_pnp_generic(
        obj_cv,
        &img,
        &k_mat,
        &d_mat,
        &mut rvecs,
        &mut tvecs,
        false,
        calib3d::SolvePnPMethod::SOLVEPNP_IPPE,
        &core::no_array(),
        &core::no_array(),
        &mut core::no_array(),
    )
    .unwrap_or(0);

    let n = (solutions.max(0) as usize).min(rvecs.len());
    let poses = (0..n).map(|i| pose_from(&rvecs.get(i)?, &tvecs.get(i)?)).collect::<opencv::Result<Vec<Pose>>>()?;
    let branches: Vec<Branch> = poses.iter().map(|p| Branch { rotation: p.r, rms: reproj_rms(k, p, obj, px) }).collect();
    if let Some(choice) = ippe::choose(&branches, expected) {
        let i = choice.index;
        return Ok(Some(Planar { pose: poses[i], reproj_rms: branches[i].rms, margin: Some(choice.margin) }));
    }
    // IPPE refused the view — plain iterative PnP, no margin
    let (mut rvec, mut tvec) = (Mat::default(), Mat::default());
    if !calib3d::solve_pnp(obj_cv, &img, &k_mat, &d_mat, &mut rvec, &mut tvec, false, calib3d::SOLVEPNP_ITERATIVE)? {
        return Ok(None);
    }
    let pose = pose_from(&rvec, &tvec)?;
    Ok(Some(Planar { pose, reproj_rms: reproj_rms(k, &pose, obj, px), margin: None }))
}

pub(crate) fn pose_from(rvec: &Mat, tvec: &Mat) -> opencv::Result<Pose> {
    let r = [*rvec.at::<f64>(0)?, *rvec.at::<f64>(1)?, *rvec.at::<f64>(2)?];
    let t = [*tvec.at::<f64>(0)?, *tvec.at::<f64>(1)?, *tvec.at::<f64>(2)?];
    Ok(Pose { r: rodrigues(r), t })
}

/// Per-point reprojection RMS (px).
fn reproj_rms(k: &Intrinsics, pose: &Pose, obj: &[V3], img: &[[f64; 2]]) -> f64 {
    let mut ss = 0.0;
    let mut n = 0usize;
    for (o, i) in obj.iter().zip(img) {
        if let Some(p) = k.project(pose.to_cam(*o)) {
            ss += (p[0] - i[0]).powi(2) + (p[1] - i[1]).powi(2);
            n += 1;
        }
    }
    if n == 0 { f64::INFINITY } else { (ss / n as f64).sqrt() }
}

/// Bounding box of the detected corners `(x0, y0, x1, y1)` in pixels.
pub fn corner_bbox(corners: &Vector<Point2f>) -> Option<(usize, usize, usize, usize)> {
    if corners.is_empty() {
        return None;
    }
    let (mut x0, mut y0, mut x1, mut y1) = (f32::MAX, f32::MAX, f32::MIN, f32::MIN);
    for p in corners.iter() {
        x0 = x0.min(p.x);
        y0 = y0.min(p.y);
        x1 = x1.max(p.x);
        y1 = y1.max(p.y);
    }
    Some((x0.max(0.0) as usize, y0.max(0.0) as usize, x1.ceil().max(0.0) as usize, y1.ceil().max(0.0) as usize))
}

/// Distance from the camera to the board origin (mm).
pub fn distance(pose: &Pose) -> f64 {
    norm(pose.t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use scan_algo::geom::{mat_mul, rotation_distance, scale};
    use scan_algo::ippe::AMBIGUOUS_MARGIN;

    /// The replay bench counts the markers next to recorded corners from the
    /// board's layout alone: it must name the markers OpenCV interpolates from.
    #[test]
    fn the_layout_names_the_markers_next_to_each_corner() {
        use scan_algo::recording::BoardDims;
        let spec = BoardSpec::default();
        let board = make_board(&spec).unwrap();
        let obj = board.get_obj_points().unwrap();
        let dims = BoardDims::from(spec);
        for (corner, near) in board.get_nearest_marker_idx().unwrap().iter().enumerate() {
            let mut squares: Vec<(u32, u32)> = near
                .iter()
                .map(|m| {
                    let p = obj.get(m as usize).unwrap().get(0).unwrap();
                    ((f64::from(p.x) / spec.square_mm as f64) as u32, (f64::from(p.y) / spec.square_mm as f64) as u32)
                })
                .collect();
            squares.sort_unstable();
            let mut expected = dims.corner_markers(corner as u32);
            expected.sort_unstable();
            assert_eq!(squares, expected, "corner {corner}");
        }
    }

    /// A small patch of board corners seen nearly head-on from afar, with
    /// pixel noise: the textbook case of IPPE's two-fold ambiguity.
    #[test]
    fn expected_rotation_steers_an_ambiguous_ippe_view() {
        let k = Intrinsics { fx: 920.0, fy: 920.0, cx: 639.5, cy: 479.5, dist: [0.0; 5], width: 1280.0, height: 960.0 };
        let obj: Vec<V3> = (0..5).flat_map(|i| (0..5).map(move |j| [15.0 * i as f64, 15.0 * j as f64, 0.0])).collect();
        let obj_cv: Vector<Point3f> = obj.iter().map(|p| Point3f::new(p[0] as f32, p[1] as f32, p[2] as f32)).collect();
        // camera 700 mm above the patch, tilted 6° off the normal
        let r = mat_mul(&rodrigues([0.1, 0.0, 0.0]), &rodrigues([std::f64::consts::PI, 0.0, 0.0]));
        let truth = Pose { r, t: [-30.0, 30.0, 700.0] };
        // deterministic pixel noise (σ ≈ 0.3 px)
        let mut state = 0x2545_f491_u64;
        let mut noise = || {
            state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
            ((state >> 11) as f64 / (1u64 << 53) as f64 - 0.5) * 1.04
        };
        let px: Vec<[f64; 2]> = obj
            .iter()
            .map(|&o| {
                let [u, v] = k.project(truth.to_cam(o)).unwrap();
                [u + noise(), v + noise()]
            })
            .collect();

        let unguided = solve_planar(&obj_cv, &k, &obj, &px, None).unwrap().unwrap();
        let margin = unguided.margin.unwrap();
        assert!(margin < AMBIGUOUS_MARGIN, "the view must be ambiguous: margin {margin:.2}");
        // the mirrored branch: tilted the other way
        let mirrored = mat_mul(&rodrigues(scale([1.0, 0.0, 0.0], -0.1)), &rodrigues([std::f64::consts::PI, 0.0, 0.0]));
        for (expected, name) in [(truth.r, "truth"), (mirrored, "mirror")] {
            let got = solve_planar(&obj_cv, &k, &obj, &px, Some(&expected)).unwrap().unwrap();
            let off = rotation_distance(&got.pose.r, &expected).to_degrees();
            assert!(off < 2.0, "expected the {name} branch, got one {off:.1}° away from it");
        }
    }
}
