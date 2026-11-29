//! The intrinsics solve — port of the desktop prototype's `calib_live.py`:
//! one `cv::calibrateCamera` (USE_INTRINSIC_GUESS | ZERO_TANGENT_DIST |
//! FIX_K3) over the collected ChArUco views, behind RMS, plausibility and
//! focal-uncertainty gates.
//!
//! The views also measure the board's shape (`scan_algo::board_surface`):
//! a printed board is rarely flat, a K solved for a flat one absorbs the
//! warp, and a warp seen through the wrong K is wrong. So the flat solve
//! only starts one bundle adjustment of the camera, the shape and every
//! view's pose together ([`board_surface::fit_with_camera`]), whose joint
//! covariance says how well each is known. When the camera or the shape
//! is not known well enough, the same covariance picks the poses that help
//! most ([`next_view`]), and they are asked for next.

use opencv::calib3d;
use opencv::core::{self, Mat, Point2f, Point3f, Size, TermCriteria, Vector};
use opencv::prelude::*;
use scan_algo::board_surface::{self, BoardSurface, CameraFit, MIN_DEGREE, SurfaceFit, SurfaceView};
use scan_algo::calib_guide::next_view::{self, Goal, NextPoses, Optimism, Viewing, Want};
use scan_algo::calib_guide::{PlanCfg, Target};
use scan_algo::config::{BoardSpec, intrinsics_plausible};
use scan_algo::geom::{Intrinsics, Pose};
use scan_algo::surface_monitor::{self, MeasuredSurface, SurfaceMonitor};

use crate::board::{make_board, pose_from};

/// Reprojection-RMS ceiling (px) at 1920 px, scaled up for larger frames.
/// A phone with a printed board reaches 0.3–0.6 px; more means blurred or
/// misdetected views, or a board that is not the one configured.
const MAX_RMS_PX: f64 = 1.5;
/// A relative error `e` of the focal length moves the scanned points by
/// about this · `e` · the scan distance (mm, RMS), with the laser plane
/// calibrated through the same K, as every new calibration demands
/// (`I-new-calibration`): the plane absorbs most of it. Measured with
/// `scan_bench` (plane calibrated, f +0.3/0.5/1 %): 0.084–0.085 at 190 mm,
/// 0.077 at 380 mm. With the true plane instead it is ten times as much,
/// but no scan uses a plane from another K.
const FOCAL_SCAN_ERROR_PER_MM: f64 = 0.085;
/// What a focal length one σ off may add to the scan (mm, RMS): a hand-held
/// scan with every other error source at a phone's level reaches 0.18 mm
/// (`scan_bench run --realistic`), so this adds 4 % in quadrature.
pub const MAX_FOCAL_SCAN_ERROR_MM: f64 = 0.05;
/// A focal length no more poses of the rounds left can pin down is still
/// saved, *approximate*, within this many times its gate: the scan then
/// errs by up to 0.10 mm more from it (0.21 mm in all instead of 0.18 in
/// the realistic bench), which is far better than no scan. Beyond it the
/// pass stops for too few corners.
const APPROXIMATE_FOCAL_FACTOR: f64 = 2.0;
/// A view reprojecting this many times worse than the median view (and at
/// least `OUTLIER_MIN_PX`) is dropped and K solved again without it.
const OUTLIER_FACTOR: f64 = 3.0;
const OUTLIER_MIN_PX: f64 = 0.5;
/// At most this fraction of the views is dropped as outliers. More than
/// that is no stray view but a systematic problem, left to the RMS gate.
const MAX_OUTLIER_FRAC: f64 = 0.2;

/// A camera calibration that passed the gates.
pub struct Calibration {
    pub k: Intrinsics,
    pub rms: f64,
    /// Standard deviations of fx, fy, cx, cy (px).
    pub sigma: [f64; 4],
    /// Views dropped as outliers before the final solve.
    pub dropped: usize,
    /// The board's shape measured with it, when asked for: the highest
    /// degree the views determine, else the best determined one (see
    /// [`SurfaceFit::height_sigma_mm`]).
    pub surface: Option<SurfaceFit>,
    /// `k` was held fixed: only the shape was measured.
    pub k_fixed: bool,
    /// What the focal length's σ may add to a scan at the views' distance
    /// (mm RMS, [`FOCAL_SCAN_ERROR_PER_MM`]); above
    /// [`MAX_FOCAL_SCAN_ERROR_MM`] the calibration is approximate: saved
    /// because more poses could not pin it down, with the scan's accuracy
    /// reduced. NaN with `k_fixed`.
    pub scan_error_mm: f64,
}

impl Calibration {
    /// Saved with the focal length short of its gate (see
    /// [`Self::scan_error_mm`]).
    pub fn approximate(&self) -> bool {
        self.scan_error_mm > MAX_FOCAL_SCAN_ERROR_MM
    }
}

/// Why a solve's result was not saved.
#[derive(Clone, Debug, PartialEq)]
pub enum Rejection {
    /// Fewer views than the target held enough matched corners.
    TooFewViews { usable: usize, needed: usize },
    /// The views do not agree on one camera model (blur, misdetections, a
    /// board other than the one configured).
    HighRms { rms: f64, limit: f64 },
    /// The solved K is no camera a phone has.
    Implausible { rms: f64, k: Intrinsics },
    /// The views fit, but do not pin the focal length down; `next` are the
    /// poses that would help most, `more` about how many are still needed
    /// ([`views_to_reach`]).
    FocalUncertain { rms: f64, sigma: f64, f: f64, more: usize, next: NextPoses },
    /// OpenCV failed, or the solver thread died.
    SolverFailed(String),
    /// K is good, but the views do not pin the board's shape down: the
    /// worst height sigma (mm), where on the board it is (mm), the poses
    /// that would help most and about how many are still needed.
    ShapeUncertain { rms: f64, sigma_mm: f64, at_mm: [f64; 2], more: usize, next: NextPoses },
    /// The camera delivered another frame size while views were held (it
    /// refused the locked size after a resume): the views were dropped.
    SizeChanged,
    /// K and the shape pass, but the phone's gyro is not fitted yet: the
    /// tilted poses that would help most follow.
    GyroUnfitted { rms: f64, next: NextPoses },
    /// The earlier and the later views show two shapes (`T-3-board-moved`):
    /// the board was moved or bent during the pass, by this much (mm).
    BoardMoved { rms: f64, difference_mm: f64 },
    /// The views hold too few sharp corners to pin the focal length down
    /// in the rounds left (`T-3-too-few-corners`): a median of `corners`
    /// per view, where squares of at most `max_square_mm` would give
    /// enough ([`max_square_mm`]); `more` and `next` as for
    /// [`Rejection::FocalUncertain`], for *Continue anyway*.
    TooFewCorners { rms: f64, corners: usize, max_square_mm: f64, more: usize, next: NextPoses },
}

impl Rejection {
    /// The code the app reads from `h::CALIB_REJECTION` (0 is none).
    pub fn code(&self) -> u8 {
        match self {
            Rejection::TooFewViews { .. } => 1,
            Rejection::HighRms { .. } => 2,
            Rejection::Implausible { .. } => 3,
            Rejection::FocalUncertain { .. } => 4,
            Rejection::SolverFailed(_) => 5,
            Rejection::ShapeUncertain { .. } => 6,
            Rejection::SizeChanged => 7,
            Rejection::GyroUnfitted { .. } => 8,
            Rejection::BoardMoved { .. } => 9,
            Rejection::TooFewCorners { .. } => 10,
        }
    }

    /// The solve's reprojection RMS, when it got that far.
    pub fn rms(&self) -> Option<f64> {
        match self {
            Rejection::HighRms { rms, .. }
            | Rejection::Implausible { rms, .. }
            | Rejection::FocalUncertain { rms, .. }
            | Rejection::ShapeUncertain { rms, .. }
            | Rejection::GyroUnfitted { rms, .. }
            | Rejection::BoardMoved { rms, .. }
            | Rejection::TooFewCorners { rms, .. } => Some(*rms),
            Rejection::TooFewViews { .. } | Rejection::SolverFailed(_) | Rejection::SizeChanged => None,
        }
    }
}

impl std::fmt::Display for Rejection {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Rejection::TooFewViews { usable, needed } => write!(f, "only {usable} usable views of {needed}"),
            Rejection::HighRms { rms, limit } => write!(f, "rms {rms:.2} px > {limit:.2}"),
            Rejection::Implausible { k, .. } => {
                write!(f, "K implausible (fx {:.0} fy {:.0} cx {:.0} cy {:.0} k1 {:.3})", k.fx, k.fy, k.cx, k.cy, k.dist[0])
            }
            Rejection::FocalUncertain { sigma, f: focal, .. } => write!(f, "focal length uncertain (±{sigma:.1} px of {focal:.0})"),
            Rejection::SolverFailed(e) => write!(f, "solver failed: {e}"),
            Rejection::GyroUnfitted { .. } => write!(f, "the gyro is not calibrated yet — it needs the phone turned more"),
            Rejection::BoardMoved { difference_mm, .. } => {
                write!(f, "the board seems to have moved or bent ({difference_mm:.1} mm) — the poses start again")
            }
            Rejection::TooFewCorners { corners, max_square_mm, .. } => write!(
                f,
                "only {corners} sharp corners per view: at this distance the squares are too big — print a board with squares of at most {max_square_mm:.0} mm, or focus farther away"
            ),
            Rejection::SizeChanged => write!(f, "the camera changed its picture size — the poses start again"),
            Rejection::ShapeUncertain { sigma_mm, at_mm, .. } => {
                write!(f, "board shape uncertain (±{sigma_mm:.2} mm at {:.0}, {:.0} mm)", at_mm[0], at_mm[1])
            }
        }
    }
}

/// What came of a solve.
pub enum Outcome {
    Solved(Box<Calibration>),
    Rejected(Rejection),
}

/// One view's matched-up ChArUco detection.
pub struct ViewCorners {
    pub corners: Vec<Point2f>,
    pub ids: Vec<i32>,
}

/// How the views were planned, for planning more.
#[derive(Clone)]
pub struct Planning {
    /// The distance the views were taken at (mm).
    pub range_mm: f64,
    pub cfg: PlanCfg,
    /// The poses already taken, not to be asked for again.
    pub taken: Vec<Target>,
    /// How far short of their predictions the rounds so far fell.
    pub optimism: Optimism,
}

/// What a solve needs from the views, and whether it measures the shape.
#[derive(Clone)]
pub struct Limits {
    pub min_corners: usize,
    pub min_views: usize,
    /// Measure the board's shape, with height terms up to this degree.
    pub surface_degree: Option<u8>,
    /// A shape the views do not determine rejects the solve (more views
    /// follow); otherwise K is saved and the shape left undetermined.
    pub surface_required: bool,
    /// How the views were planned; without it no poses are proposed.
    pub planning: Option<Planning>,
    /// Hold the camera at this calibration and measure only the board's
    /// shape (`T-3-remeasure`).
    pub fixed_k: Option<Intrinsics>,
    /// The phone's gyro is not fitted yet: a solve in its other gates is
    /// rejected for tilted poses (the fit needs the phone turned).
    pub gyro_required: bool,
    /// Views the rounds left can still add: a gate whose estimate
    /// ([`views_to_reach`]) is beyond them is not asked poses for.
    pub views_left: usize,
    /// *Continue anyway* was chosen on [`Rejection::TooFewCorners`]: a
    /// focal length out of reach asks for poses again.
    pub few_corners_accepted: bool,
}

/// Solve K from `views`, behind the RMS, plausibility and focal
/// uncertainty gates.
pub fn solve(spec: BoardSpec, views: &[ViewCorners], (w, h): (u32, u32), seed: Intrinsics, limits: Limits) -> opencv::Result<Outcome> {
    let Limits {
        min_corners,
        min_views,
        surface_degree,
        surface_required,
        planning,
        fixed_k,
        gyro_required,
        views_left,
        few_corners_accepted,
    } = limits;
    let board = make_board(&spec)?;
    let mut obj_all: Vector<Vector<Point3f>> = Vector::new();
    let mut img_all: Vector<Vector<Point2f>> = Vector::new();
    for v in views {
        let (mut obj, mut img) = (Vector::<Point3f>::new(), Vector::<Point2f>::new());
        board.match_image_points(&Vector::from_slice(&v.corners), &Vector::from_slice(&v.ids), &mut obj, &mut img)?;
        if obj.len() >= min_corners {
            obj_all.push(obj);
            img_all.push(img);
        }
    }
    if obj_all.len() < min_views {
        return Ok(Outcome::Rejected(Rejection::TooFewViews { usable: obj_all.len(), needed: min_views }));
    }

    // Seed with the camera's own estimate when it is sane, else the classic
    // centred guess with f ≈ the longer side.
    let seed = seed.for_frame(w, h);
    let seed = if intrinsics_plausible(&seed) {
        seed
    } else {
        let f = w.max(h) as f64;
        Intrinsics { fx: f, fy: f, cx: w as f64 / 2.0, cy: h as f64 / 2.0, dist: [0.0; 5], width: w as f64, height: h as f64 }
    };
    // the distortion starts from zero, as it always did
    let seed = Intrinsics { dist: [0.0; 5], ..seed };
    let size = Size::new(w as i32, h as i32);
    if let Some(k) = fixed_k {
        return remeasure(&spec, k, surface_degree.unwrap_or(MIN_DEGREE), &obj_all, &img_all, planning.as_ref(), surface_required);
    }
    let mut solved = calibrate(&obj_all, &img_all, size, &seed)?;

    // views far worse than the rest (blurred, a misdetected corner): drop
    // them and solve again
    let mut dropped = 0;
    if let Some(keep) = inliers(&solved.view_errors) {
        dropped = keep.iter().filter(|&&k| !k).count();
        obj_all = obj_all.iter().zip(&keep).filter(|&(_, &k)| k).map(|(v, _)| v).collect();
        img_all = img_all.iter().zip(&keep).filter(|&(_, &k)| k).map(|(v, _)| v).collect();
        solved = calibrate(&obj_all, &img_all, size, &solved.k)?;
    }

    // the camera, the board's shape and the poses at once, starting from
    // the flat solve; without a shape model, the flat solve is the result
    let joint = surface_degree.and_then(|degree| joint_fit(&spec, degree, &solved, &obj_all, &img_all, false));
    // a shape the views leave open inflates the camera's uncertainty in
    // the joint fit; when no more views are asked for it, the camera of the
    // flat solve is saved and the shape left to the views that follow
    if let Some(difference_mm) = joint.as_ref().and_then(|j| moved_during_pass(&spec, j, &obj_all, &img_all)) {
        return Ok(Outcome::Rejected(Rejection::BoardMoved { rms: joint.as_ref().map_or(f64::NAN, |j| j.surface.rms_px), difference_mm }));
    }
    let shape_open = joint.as_ref().is_some_and(|j| !determined(j.surface.height_sigma_mm));
    // a shape more views than the rounds can give would not pin down is
    // saved approximate now, not asked poses for (Exit 2)
    let shape_more = joint.as_ref().map_or(0, |j| views_to_reach(obj_all.len(), j.surface.height_sigma_mm / SurfaceMonitor::MAX_SIGMA_MM));
    let surface_required = surface_required && shape_more <= views_left;
    let (out, rms, sigma) = match &joint {
        Some(j) if surface_required || !shape_open => {
            let k = Intrinsics { dist: [j.k.dist[0], j.k.dist[1], 0.0, 0.0, 0.0], ..j.k };
            (k, j.surface.rms_px, [j.k_sigma[0], j.k_sigma[1], j.k_sigma[2], j.k_sigma[3]])
        }
        _ => (solved.k, solved.rms, solved.sigma),
    };
    let surface = joint.as_ref().map(|j| j.surface.clone());

    let limit = MAX_RMS_PX * (w as f64 / 1920.0).max(1.0);
    if !rms.is_finite() || rms > limit {
        return Ok(Outcome::Rejected(Rejection::HighRms { rms, limit }));
    }
    if !intrinsics_plausible(&out) {
        return Ok(Outcome::Rejected(Rejection::Implausible { rms, k: out }));
    }
    // what is not known well enough yet, and the poses that help most
    let distance_mm = view_distance_mm(&solved.poses, &obj_all);
    let goal = goal(distance_mm);
    let next = |want: fn(Optimism) -> Want| match (&joint, &planning, solved.poses.last()) {
        (Some(j), Some(plan), Some(last)) => {
            let viewing = Viewing { range_mm: plan.range_mm, spin_deg: Viewing::spin_of(last), area_mm: covered(&obj_all) };
            next_view::next_targets(j, &spec, &plan.cfg, &viewing, &goal, &plan.taken, want(plan.optimism), NEXT_POSES)
        }
        _ => NextPoses::default(),
    };
    let focal_open = (sigma[0] / (goal.max_focal_sigma_rel * out.fx)).max(sigma[1] / (goal.max_focal_sigma_rel * out.fy));
    let scan_error_mm = focal_open * MAX_FOCAL_SCAN_ERROR_MM;
    let more = views_to_reach(obj_all.len(), focal_open);
    let sigma_f = sigma[0].max(sigma[1]);
    match focal_verdict(focal_open, more, views_left, few_corners_accepted) {
        FocalVerdict::Pinned | FocalVerdict::Approximate => {}
        FocalVerdict::MorePoses => {
            return Ok(Outcome::Rejected(Rejection::FocalUncertain { rms, sigma: sigma_f, f: out.fx, more, next: next(Want::Goal) }));
        }
        FocalVerdict::TooFewCorners => {
            let corners = median_corners(&obj_all);
            let max_square_mm = max_square_mm(distance_mm, w, out.fx);
            return Ok(Outcome::Rejected(Rejection::TooFewCorners { rms, corners, max_square_mm, more, next: next(Want::Goal) }));
        }
    }
    if surface_required {
        let (sigma_mm, at_mm) = surface
            .as_ref()
            .map_or((f64::INFINITY, [0.5 * spec.width_mm(), 0.5 * spec.height_mm()]), |f| (f.height_sigma_mm, f.least_certain_mm));
        if !determined(sigma_mm) {
            return Ok(Outcome::Rejected(Rejection::ShapeUncertain { rms, sigma_mm, at_mm, more: shape_more, next: next(Want::Goal) }));
        }
    }
    if gyro_required {
        return Ok(Outcome::Rejected(Rejection::GyroUnfitted { rms, next: next(|_| Want::Turns) }));
    }
    Ok(Outcome::Solved(Box::new(Calibration { k: out, rms, sigma, dropped, surface, k_fixed: false, scan_error_mm })))
}

/// The board's shape through the camera `k` held fixed (`T-3-remeasure`):
/// each view posed through `k`, then the shape and the poses fitted
/// together, behind the shape's gate, with the next best poses for it.
fn remeasure(
    spec: &BoardSpec,
    k: Intrinsics,
    degree: u8,
    obj: &Vector<Vector<Point3f>>,
    img: &Vector<Vector<Point2f>>,
    planning: Option<&Planning>,
    surface_required: bool,
) -> opencv::Result<Outcome> {
    let km = Mat::from_slice_2d(&[[k.fx, 0.0, k.cx], [0.0, k.fy, k.cy], [0.0, 0.0, 1.0]])?;
    let d = Mat::from_slice(&k.dist)?;
    let mut poses = Vec::with_capacity(obj.len());
    for (o, i) in obj.iter().zip(img.iter()) {
        let (mut r, mut t) = (Mat::default(), Mat::default());
        if !calib3d::solve_pnp(&o, &i, &km, &d, &mut r, &mut t, false, calib3d::SOLVEPNP_ITERATIVE)? {
            return Ok(Outcome::Rejected(Rejection::SolverFailed("a view could not be posed".into())));
        }
        poses.push(pose_from(&r, &t)?);
    }
    let solved = Solved { k, rms: f64::NAN, sigma: [0.0; 4], view_errors: Vec::new(), poses };
    let Some(fit) = joint_fit(spec, degree, &solved, obj, img, true) else {
        return Ok(Outcome::Rejected(Rejection::SolverFailed("the shape fit failed".into())));
    };
    let rms = fit.surface.rms_px;
    if let Some(difference_mm) = moved_during_pass(spec, &fit, obj, img) {
        return Ok(Outcome::Rejected(Rejection::BoardMoved { rms, difference_mm }));
    }
    if !determined(fit.surface.height_sigma_mm) && surface_required {
        let next = match (planning, solved.poses.last()) {
            (Some(plan), Some(last)) => {
                let viewing = Viewing { range_mm: plan.range_mm, spin_deg: Viewing::spin_of(last), area_mm: covered(obj) };
                let goal = goal(view_distance_mm(&solved.poses, obj));
                next_view::next_targets(&fit, spec, &plan.cfg, &viewing, &goal, &plan.taken, Want::Goal(plan.optimism), NEXT_POSES)
            }
            _ => NextPoses::default(),
        };
        let (sigma_mm, at_mm) = (fit.surface.height_sigma_mm, fit.surface.least_certain_mm);
        let more = views_to_reach(obj.len(), sigma_mm / SurfaceMonitor::MAX_SIGMA_MM);
        return Ok(Outcome::Rejected(Rejection::ShapeUncertain { rms, sigma_mm, at_mm, more, next }));
    }
    Ok(Outcome::Solved(Box::new(Calibration {
        k,
        rms,
        sigma: [0.0; 4],
        dropped: 0,
        surface: Some(fit.surface),
        k_fixed: true,
        scan_error_mm: f64::NAN,
    })))
}

/// One `calibrateCamera` result.
struct Solved {
    k: Intrinsics,
    rms: f64,
    /// Standard deviations of fx, fy, cx, cy (px).
    sigma: [f64; 4],
    /// Each view's reprojection RMS (px).
    view_errors: Vec<f64>,
    poses: Vec<Pose>,
}

/// Which views to keep, given each view's reprojection error: `None` when
/// there is no outlier, or more than [`MAX_OUTLIER_FRAC`] of them. The drop
/// may leave fewer views than the target: the solve runs as soon as the
/// target is reached, so any drop at all would otherwise be refused.
fn inliers(view_errors: &[f64]) -> Option<Vec<bool>> {
    let mut sorted = view_errors.to_vec();
    sorted.sort_by(f64::total_cmp);
    let median = *sorted.get(sorted.len() / 2)?;
    let limit = (OUTLIER_FACTOR * median).max(OUTLIER_MIN_PX);
    let keep: Vec<bool> = view_errors.iter().map(|&e| e <= limit).collect();
    let outliers = keep.iter().filter(|&&k| !k).count();
    (outliers > 0 && outliers as f64 <= MAX_OUTLIER_FRAC * view_errors.len() as f64).then_some(keep)
}

/// `cv::calibrateCamera` from `seed`. Board points off the plane z = 0 need
/// the intrinsic guess, which is always given.
fn calibrate(obj: &Vector<Vector<Point3f>>, img: &Vector<Vector<Point2f>>, size: Size, seed: &Intrinsics) -> opencv::Result<Solved> {
    let mut k = Mat::from_slice_2d(&[[seed.fx, 0.0, seed.cx], [0.0, seed.fy, seed.cy], [0.0, 0.0, 1.0]])?;
    let mut d = Mat::from_slice(&seed.dist)?.try_clone()?;
    let (mut rvecs, mut tvecs) = (Vector::<Mat>::new(), Vector::<Mat>::new());
    // never FIX_ASPECT_RATIO / FIX_PRINCIPAL_POINT (same as the server)
    let flags = calib3d::CALIB_USE_INTRINSIC_GUESS | calib3d::CALIB_ZERO_TANGENT_DIST | calib3d::CALIB_FIX_K3;
    // stop once the parameters move by less than 1e-9 (relative): the
    // solution is then settled to far below a px, and OpenCV's default
    // (machine epsilon) runs all 30 iterations, three times as long
    let criteria = TermCriteria::new(core::TermCriteria_COUNT + core::TermCriteria_EPS, 30, 1e-9)?;
    let (mut std_intrinsics, mut std_extrinsics, mut per_view) = (Mat::default(), Mat::default(), Mat::default());
    let rms = calib3d::calibrate_camera_extended(
        obj,
        img,
        size,
        &mut k,
        &mut d,
        &mut rvecs,
        &mut tvecs,
        &mut std_intrinsics,
        &mut std_extrinsics,
        &mut per_view,
        flags,
        criteria,
    )?;
    let mut sigma = [0.0; 4];
    for (i, v) in sigma.iter_mut().enumerate() {
        *v = *std_intrinsics.at::<f64>(i as i32)?;
    }
    let view_errors = (0..per_view.rows()).map(|i| per_view.at::<f64>(i).copied()).collect::<opencv::Result<Vec<f64>>>()?;
    let mut dist = [0.0; 5];
    for (i, v) in dist.iter_mut().enumerate() {
        *v = *d.at::<f64>(i as i32)?;
    }
    let k = Intrinsics {
        fx: *k.at_2d::<f64>(0, 0)?,
        fy: *k.at_2d::<f64>(1, 1)?,
        cx: *k.at_2d::<f64>(0, 2)?,
        cy: *k.at_2d::<f64>(1, 2)?,
        dist,
        width: f64::from(size.width),
        height: f64::from(size.height),
    };
    let poses = rvecs.iter().zip(tvecs.iter()).map(|(r, t)| pose_from(&r, &t)).collect::<opencv::Result<_>>()?;
    Ok(Solved { k, rms, sigma, view_errors, poses })
}

/// A shape this well determined is used (see [`SurfaceMonitor::MAX_SIGMA_MM`]).
fn determined(sigma_mm: f64) -> bool {
    sigma_mm.is_finite() && sigma_mm <= SurfaceMonitor::MAX_SIGMA_MM
}

/// What a calibration whose views were taken `distance_mm` from the board
/// must reach before it is saved: the focal lengths within what keeps the
/// scan at that distance inside [`MAX_FOCAL_SCAN_ERROR_MM`], the shape as
/// [`SurfaceMonitor::MAX_SIGMA_MM`]. The scan is taken at the views'
/// distance: the focus is locked for both.
fn goal(distance_mm: f64) -> Goal {
    Goal { max_height_sigma_mm: SurfaceMonitor::MAX_SIGMA_MM, max_focal_sigma_rel: max_focal_sigma_rel(distance_mm) }
}

/// See [`goal`].
fn max_focal_sigma_rel(distance_mm: f64) -> f64 {
    MAX_FOCAL_SCAN_ERROR_MM / (FOCAL_SCAN_ERROR_PER_MM * distance_mm)
}

/// What a solve's focal length allows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FocalVerdict {
    /// Within its gate.
    Pinned,
    /// Short of it, but the rounds left can give the poses it needs.
    MorePoses,
    /// Short of it, beyond the rounds left, but within
    /// [`APPROXIMATE_FOCAL_FACTOR`]: saved approximate.
    Approximate,
    /// Far short and beyond the rounds left (`T-3-too-few-corners`).
    TooFewCorners,
}

/// The focal length's σ at `open` times its gate, `more` views from it,
/// with `views_left` to give; `accepted`: *Continue anyway* was chosen,
/// so a focal length out of reach asks for poses again.
fn focal_verdict(open: f64, more: usize, views_left: usize, accepted: bool) -> FocalVerdict {
    if open <= 1.0 {
        FocalVerdict::Pinned
    } else if more <= views_left {
        FocalVerdict::MorePoses
    } else if open <= APPROXIMATE_FOCAL_FACTOR {
        FocalVerdict::Approximate
    } else if accepted {
        FocalVerdict::MorePoses
    } else {
        FocalVerdict::TooFewCorners
    }
}

/// About how many views more of the kind taken so far bring a σ that is
/// `ratio` times its goal down to it: a σ falls as 1/√n with n alike
/// views, so `n · ratio²` are needed in all. 0 once reached.
pub(super) fn views_to_reach(n: usize, ratio: f64) -> usize {
    if ratio <= 1.0 {
        return 0;
    }
    if !ratio.is_finite() {
        return usize::MAX;
    }
    (n as f64 * (ratio * ratio - 1.0)).ceil() as usize
}

/// Squares spanning a frame's width this many times give a view enough
/// sharp corners (`T-3-too-few-corners`): 7 squares, 6 × 4 inner corners
/// in a 4:3 frame, of which the edges and the depth of field keep 15–20.
pub(super) const SQUARES_ACROSS: f64 = 7.0;

/// The largest square (mm) that spans a `width`-px frame
/// [`SQUARES_ACROSS`] times at `distance_mm` through a lens of focal
/// length `fx` (px).
pub(super) fn max_square_mm(distance_mm: f64, width: u32, fx: f64) -> f64 {
    distance_mm * f64::from(width) / (SQUARES_ACROSS * fx)
}

/// Median number of matched corners per view.
fn median_corners(obj: &Vector<Vector<Point3f>>) -> usize {
    let mut n: Vec<usize> = obj.iter().map(|o| o.len()).collect();
    n.sort_unstable();
    n.get(n.len() / 2).copied().unwrap_or(0)
}

/// Median distance (mm) from the camera to the corners it saw, over the
/// views posed as `poses`.
fn view_distance_mm(poses: &[Pose], obj: &Vector<Vector<Point3f>>) -> f64 {
    let mut depths: Vec<f64> = poses
        .iter()
        .zip(obj.iter())
        .filter(|(_, o)| !o.is_empty())
        .map(|(pose, o)| o.iter().map(|p| pose.to_cam([f64::from(p.x), f64::from(p.y), f64::from(p.z)])[2]).sum::<f64>() / o.len() as f64)
        .collect();
    depths.sort_by(f64::total_cmp);
    depths.get(depths.len() / 2).copied().unwrap_or(f64::NAN)
}
/// Poses asked for after a solve that fell short.
pub(super) const NEXT_POSES: usize = 2;

/// The joint fit of the camera, the board's shape and the poses from the
/// flat solve's views: with height terms up to `degree`, or the highest
/// degree below it whose shape the views determine (a few close partial
/// views pin a bowl or a twist down where they cannot pin finer waves);
/// when none is, the best determined one.
fn joint_fit(
    spec: &BoardSpec,
    degree: u8,
    solved: &Solved,
    obj: &Vector<Vector<Point3f>>,
    img: &Vector<Vector<Point2f>>,
    camera_fixed: bool,
) -> Option<CameraFit> {
    let views: Vec<SurfaceView> = obj
        .iter()
        .zip(img.iter())
        .zip(&solved.poses)
        .map(|((o, i), pose)| SurfaceView {
            xy: o.iter().map(|p| [f64::from(p.x), f64::from(p.y)]).collect(),
            px: i.iter().map(|p| [f64::from(p.x), f64::from(p.y)]).collect(),
            pose: *pose,
        })
        .collect();
    let (bw, bh) = (spec.width_mm(), spec.height_mm());
    let mut best: Option<CameraFit> = None;
    for d in (MIN_DEGREE..=degree.max(MIN_DEGREE)).rev() {
        let start = BoardSurface::for_board(bw, bh, d);
        let fit = if camera_fixed {
            board_surface::fit_with_fixed_camera(&solved.k, &start, &views, bw, bh)
        } else {
            board_surface::fit_with_camera(&solved.k, &start, &views, bw, bh)
        };
        let Some(fit) = fit else { continue };
        if determined(fit.surface.height_sigma_mm) {
            return Some(fit);
        }
        if best.as_ref().is_none_or(|b| fit.surface.height_sigma_mm < b.surface.height_sigma_mm) {
            best = Some(fit);
        }
    }
    best
}

/// How far the shape of the earlier half of the views (by capture time)
/// differs from that of the later half, each refitted through the joint
/// fit's camera, when that is beyond their uncertainty (`T-3-board-moved`).
/// The residuals cannot show it: with partial views the poses absorb a
/// shape changed by some 3 mm at 0.2 px. A board moved as a whole changes
/// nothing a calibration measures, as every view has its own pose. `None`
/// when the halves agree, or when either leaves the shape open.
fn moved_during_pass(spec: &BoardSpec, joint: &CameraFit, obj: &Vector<Vector<Point3f>>, img: &Vector<Vector<Point2f>>) -> Option<f64> {
    let views: Vec<SurfaceView> = obj
        .iter()
        .zip(img.iter())
        .zip(&joint.surface.poses)
        .map(|((o, i), pose)| SurfaceView {
            xy: o.iter().map(|p| [f64::from(p.x), f64::from(p.y)]).collect(),
            px: i.iter().map(|p| [f64::from(p.x), f64::from(p.y)]).collect(),
            pose: *pose,
        })
        .collect();
    let (bw, bh) = (spec.width_mm(), spec.height_mm());
    let (earlier, later) = views.split_at(views.len() / 2);
    let half = |views: &[SurfaceView]| {
        board_surface::fit(&joint.k, &joint.surface.surface, views, bw, bh)
            .filter(|f| determined(f.height_sigma_mm))
            .map(MeasuredSurface::from)
    };
    surface_monitor::changed(&half(earlier)?, &half(later)?, bw, bh)
}

/// The part of the board the views' corners cover (mm, min and max corner).
fn covered(obj: &Vector<Vector<Point3f>>) -> [[f64; 2]; 2] {
    let mut area = [[f64::INFINITY; 2], [f64::NEG_INFINITY; 2]];
    for p in obj.iter().flat_map(|o| o.into_iter()) {
        for (a, v) in [f64::from(p.x), f64::from(p.y)].into_iter().enumerate() {
            area[0][a] = area[0][a].min(v);
            area[1][a] = area[1][a].max(v);
        }
    }
    area
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_blurred_view_is_dropped_even_at_the_target_count() {
        let mut errors = vec![0.3; 64];
        errors[17] = 2.4;
        let keep = inliers(&errors).expect("an outlier");
        assert_eq!(keep.iter().filter(|&&k| !k).count(), 1);
        assert!(!keep[17]);
    }

    #[test]
    fn small_or_widespread_errors_drop_nothing() {
        assert_eq!(inliers(&[0.3; 64]), None);
        // above 3x the median but below the floor: the views are all fine
        assert_eq!(inliers(&[0.05, 0.05, 0.05, 0.4]), None);
        // a quarter of the views off is a systematic problem, not stray views
        let errors: Vec<f64> = (0..64).map(|i| if i % 4 == 0 { 3.0 } else { 0.3 }).collect();
        assert_eq!(inliers(&errors), None);
        assert_eq!(inliers(&[]), None);
    }
}

/// Leon's calibration of 2026-11-29 (`tests/field-calib`): 21 views at
/// 19–20 cm of an A2 board with 45 mm squares, some ten sharp corners each.
/// On the phone every solve failed the old focal gate (σ 0.2 % of f) and
/// the pass ended "failed" after 21 poses.
#[cfg(test)]
mod field_replay {
    use super::*;

    pub(in crate::calib) struct Field {
        pub spec: BoardSpec,
        pub wh: (u32, u32),
        pub views: Vec<ViewCorners>,
    }

    fn leon_a2_45mm_19cm() -> Field {
        field("2026-11-29-a2-45mm-19cm.json")
    }

    /// A record of `tests/field-calib`: image-free, the captured views'
    /// corners only.
    pub(in crate::calib) fn field(name: &str) -> Field {
        let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/field-calib").join(name);
        let v: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(p).unwrap()).unwrap();
        let b = &v["board"];
        let int = |v: &serde_json::Value| v.as_i64().unwrap() as i32;
        let spec = BoardSpec {
            squares_x: int(&b["squares_x"]),
            squares_y: int(&b["squares_y"]),
            square_mm: b["square_mm"].as_f64().unwrap() as f32,
            marker_mm: b["marker_mm"].as_f64().unwrap() as f32,
            dict: int(&b["dict"]),
        };
        let views = v["views"]
            .as_array()
            .unwrap()
            .iter()
            .map(|view| {
                let c = view["corners"].as_array().unwrap();
                ViewCorners {
                    ids: c.iter().map(|c| int(&c[0])).collect(),
                    corners: c.iter().map(|c| Point2f::new(c[1].as_f64().unwrap() as f32, c[2].as_f64().unwrap() as f32)).collect(),
                }
            })
            .collect();
        Field { spec, wh: (v["width"].as_u64().unwrap() as u32, v["height"].as_u64().unwrap() as u32), views }
    }

    /// The solve after the first `n` views, with the rounds that are then
    /// left (13 planned views, two more per round, as on the phone).
    fn solve_first(field: &Field, n: usize) -> Outcome {
        let rounds_done = (n - 13) / NEXT_POSES;
        let views: Vec<ViewCorners> =
            field.views[..n].iter().map(|v| ViewCorners { corners: v.corners.clone(), ids: v.ids.clone() }).collect();
        let (w, h) = field.wh;
        let seed = Intrinsics {
            fx: 1210.0,
            fy: 1210.0,
            cx: f64::from(w) / 2.0,
            cy: f64::from(h) / 2.0,
            dist: [0.0; 5],
            width: f64::from(w),
            height: f64::from(h),
        };
        let limits = Limits {
            min_corners: 8,
            min_views: super::super::MIN_VIEWS,
            surface_degree: Some(3),
            surface_required: true,
            planning: None,
            fixed_k: None,
            gyro_required: false,
            views_left: (super::super::MAX_EXTRA_ROUNDS - rounds_done) * NEXT_POSES,
            few_corners_accepted: false,
        };
        solve(field.spec, &views, field.wh, seed, limits).unwrap()
    }

    #[test]
    fn a_close_calibration_with_coarse_squares_saves_k_with_the_shape_approximate() {
        let field = leon_a2_45mm_19cm();
        // the planned 13 miss the focal gate at 20 cm narrowly, and say so
        match solve_first(&field, 13) {
            Outcome::Rejected(Rejection::FocalUncertain { sigma, f, more, .. }) => {
                assert!(sigma / f < 0.0032, "σ {sigma:.2} px of {f:.0}");
                assert!((1..=NEXT_POSES).contains(&more), "about {more} more poses");
            }
            Outcome::Rejected(r) => panic!("13 views: {r}"),
            Outcome::Solved(_) => panic!("13 views solved"),
        }
        // two more pass it; the shape would need far more than the rounds
        // give, so K is saved now and the shape left approximate
        match solve_first(&field, 15) {
            Outcome::Solved(c) => {
                assert!((c.k.fx / 1213.0 - 1.0).abs() < 0.01, "fx {:.1}", c.k.fx);
                let shape = c.surface.expect("the shape comes along");
                assert!(!determined(shape.height_sigma_mm), "σ {:.2} mm", shape.height_sigma_mm);
            }
            Outcome::Rejected(r) => panic!("15 views: {r}"),
        }
    }

    /// Leon's second calibration (17 cm, nine sharp corners per view): the
    /// focal length is out of reach of the rounds but within twice its
    /// gate, so K is saved approximate after the planned 13 views.
    #[test]
    fn a_closer_calibration_is_saved_approximate_and_says_so() {
        let field = field("2026-11-29-a2-45mm-17cm.json");
        match solve_first(&field, 13) {
            Outcome::Solved(c) => {
                assert!(c.approximate(), "scan error {:.3} mm", c.scan_error_mm);
                assert!(c.scan_error_mm <= APPROXIMATE_FOCAL_FACTOR * MAX_FOCAL_SCAN_ERROR_MM, "{:.3} mm", c.scan_error_mm);
                assert!((c.k.fx / 1214.0 - 1.0).abs() < 0.01, "fx {:.1}", c.k.fx);
            }
            Outcome::Rejected(r) => panic!("13 views: {r}"),
        }
    }

    #[test]
    fn a_focal_length_far_out_of_reach_stops_unless_continued() {
        use FocalVerdict::*;
        assert_eq!(focal_verdict(0.9, 0, 8, false), Pinned);
        assert_eq!(focal_verdict(1.3, 6, 8, false), MorePoses);
        assert_eq!(focal_verdict(1.3, 9, 8, false), Approximate);
        assert_eq!(focal_verdict(2.5, 70, 8, false), TooFewCorners);
        assert_eq!(focal_verdict(2.5, 70, 8, true), MorePoses);
        assert_eq!(focal_verdict(f64::NAN, usize::MAX, 8, false), TooFewCorners);
    }

    #[test]
    fn the_square_size_spans_the_frame_seven_times() {
        // Leon's 1600 px frames at ~205 mm through f 1213 px: 38.6 mm
        assert!((max_square_mm(205.0, 1600, 1213.0) - 38.6).abs() < 0.1);
    }

    #[test]
    fn the_estimate_follows_one_over_root_n() {
        assert_eq!(views_to_reach(13, 1.0), 0);
        assert_eq!(views_to_reach(13, 0.5), 0);
        // σ at 1.04× its goal after 13 views: two more of the kind
        assert_eq!(views_to_reach(13, 1.04), 2);
        assert_eq!(views_to_reach(10, 2.0), 30);
        assert_eq!(views_to_reach(10, f64::INFINITY), usize::MAX);
    }

    #[test]
    fn the_focal_gate_follows_the_scan_distance() {
        // 0.29 % at 205 mm, 0.20 % at 300 mm, 0.15 % at 380 mm (workflow 4.3)
        for (d, rel) in [(205.0, 0.0029), (300.0, 0.0020), (380.0, 0.0015)] {
            assert!((max_focal_sigma_rel(d) - rel).abs() < 0.00005, "{d} mm: {}", max_focal_sigma_rel(d));
        }
    }
}
