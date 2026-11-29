//! The printed board's shape: how far it lies off a plane.
//!
//! Everyone prints their own board and lays it on whatever table they have,
//! so it is rarely flat: paper bows, curls at the edges, sags into a soft
//! mat. Every board point the pipeline uses (the corners for the pose, the
//! laser stripe for the laser-plane calibration) would be off by that much
//! if the board were taken as the plane z = 0, and the laser plane, which
//! must be good to a few hundredths of a millimetre, takes the error 1:1.
//!
//! [`BoardSurface`] models the height as a smooth polynomial over the board
//! and is measured, not assumed: [`fit`] estimates it jointly with the
//! camera poses from corner views taken at different tilts (a height only
//! shows from an oblique view), and [`SurfaceViews`] gathers such views as
//! they come. The shape belongs to one placement of the board: it holds
//! while the board lies where it is and has to be measured again when it is
//! laid down anew, which the engine notices by re-fitting recent views and
//! comparing ([`BoardSurface::max_difference`]).
//!
//! Constant, tilt and offset terms are not part of the model: a tilted or
//! shifted plane is the same board in another pose, so the poses absorb
//! them, and the surface starts at the quadratic terms.

use serde::{Deserialize, Serialize};

use crate::geom::{Intrinsics, Pose, V3, add, cross, dot, mat_mul, mat_t_vec, mat_vec, norm, normalize, rodrigues, scale, sub};
use crate::linalg::{invert, solve_dense};

/// Highest total degree of the height polynomial a surface may have.
pub const MAX_DEGREE: u8 = 6;
/// Lowest degree a measured surface has: below it there are no terms (the
/// constant and the tilt are the pose's).
pub const MIN_DEGREE: u8 = 2;

/// Height of the board over its plane, `z = h(x, y)` in the board frame
/// (OpenCV's: the camera looks along +Z, so a bump toward the camera is
/// negative), mm.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "SurfaceFile", into = "SurfaceFile")]
pub struct BoardSurface {
    /// Board centre and half-diagonal (mm): `(x, y)` are normalised by them
    /// to `(u, v)`, with `u² + v² = 1` at the board's corners, so every
    /// coefficient is in mm.
    centre: [f64; 2],
    half_diagonal: f64,
    degree: u8,
    /// One coefficient per term `uⁱ·vʲ`, `2 ≤ i + j ≤ degree`, in
    /// [`BoardSurface::terms`] order.
    coeffs: Vec<f64>,
}

/// The on-disk shape of a [`BoardSurface`], checked on the way in.
#[derive(Clone, Debug, Serialize, Deserialize)]
struct SurfaceFile {
    centre: [f64; 2],
    half_diagonal: f64,
    degree: u8,
    coeffs: Vec<f64>,
}

impl TryFrom<SurfaceFile> for BoardSurface {
    type Error = String;

    fn try_from(f: SurfaceFile) -> Result<Self, String> {
        if f.degree > MAX_DEGREE {
            return Err(format!("surface degree {} above {MAX_DEGREE}", f.degree));
        }
        if !(f.half_diagonal.is_finite() && f.half_diagonal > 0.0) {
            return Err(format!("bad surface scale {}", f.half_diagonal));
        }
        if f.coeffs.len() != BoardSurface::n_terms(f.degree) {
            return Err(format!("{} coefficients for degree {}", f.coeffs.len(), f.degree));
        }
        if !f.coeffs.iter().chain(&f.centre).all(|c| c.is_finite()) {
            return Err("non-finite surface coefficient".into());
        }
        Ok(BoardSurface { centre: f.centre, half_diagonal: f.half_diagonal, degree: f.degree, coeffs: f.coeffs })
    }
}

impl From<BoardSurface> for SurfaceFile {
    fn from(s: BoardSurface) -> Self {
        SurfaceFile { centre: s.centre, half_diagonal: s.half_diagonal, degree: s.degree, coeffs: s.coeffs }
    }
}

impl Default for BoardSurface {
    fn default() -> Self {
        Self::flat()
    }
}

impl BoardSurface {
    /// The plane z = 0.
    pub const fn flat() -> Self {
        BoardSurface { centre: [0.0, 0.0], half_diagonal: 1.0, degree: 1, coeffs: Vec::new() }
    }

    /// A flat start for a `width`×`height` mm board with terms up to `degree`
    /// (clamped to [`MIN_DEGREE`]..=[`MAX_DEGREE`]).
    pub fn for_board(width_mm: f64, height_mm: f64, degree: u8) -> Self {
        let degree = degree.clamp(MIN_DEGREE, MAX_DEGREE);
        BoardSurface {
            centre: [0.5 * width_mm, 0.5 * height_mm],
            half_diagonal: (0.5 * width_mm.hypot(height_mm)).max(1.0),
            degree,
            coeffs: vec![0.0; Self::n_terms(degree)],
        }
    }

    /// The same board's surface with these coefficients (`None` when their
    /// number does not match the degree).
    pub fn with_coeffs(&self, coeffs: Vec<f64>) -> Option<Self> {
        (coeffs.len() == self.coeffs.len()).then(|| BoardSurface { coeffs, ..self.clone() })
    }

    /// Number of terms of degree 2 up to `degree`.
    pub fn n_terms(degree: u8) -> usize {
        let d = degree as usize;
        if d < 2 { 0 } else { (d + 1) * (d + 2) / 2 - 3 }
    }

    pub fn degree(&self) -> u8 {
        self.degree
    }

    pub fn coeffs(&self) -> &[f64] {
        &self.coeffs
    }

    pub fn is_flat(&self) -> bool {
        self.coeffs.iter().all(|&c| c == 0.0)
    }

    /// The exponents `(i, j)` of each term `uⁱ·vʲ`.
    fn terms(&self) -> impl Iterator<Item = (i32, i32)> {
        (2..=self.degree as i32).flat_map(|d| (0..=d).rev().map(move |i| (i, d - i)))
    }

    fn normalised(&self, x: f64, y: f64) -> (f64, f64) {
        ((x - self.centre[0]) / self.half_diagonal, (y - self.centre[1]) / self.half_diagonal)
    }

    /// Each term's value at board point `(x, y)`: the derivative of the
    /// height by its coefficient.
    fn basis(&self, x: f64, y: f64, out: &mut Vec<f64>) {
        let (u, v) = self.normalised(x, y);
        out.clear();
        out.extend(self.terms().map(|(i, j)| u.powi(i) * v.powi(j)));
    }

    /// Height at board point `(x, y)` (mm).
    pub fn height(&self, x: f64, y: f64) -> f64 {
        let (u, v) = self.normalised(x, y);
        self.terms().zip(&self.coeffs).map(|((i, j), c)| c * u.powi(i) * v.powi(j)).sum()
    }

    /// `(∂h/∂x, ∂h/∂y)` at board point `(x, y)`.
    pub fn gradient(&self, x: f64, y: f64) -> [f64; 2] {
        let (u, v) = self.normalised(x, y);
        let pow = |b: f64, e: i32| if e > 0 { b.powi(e - 1) * e as f64 } else { 0.0 };
        let (mut gu, mut gv) = (0.0, 0.0);
        for ((i, j), c) in self.terms().zip(&self.coeffs) {
            gu += c * pow(u, i) * v.powi(j);
            gv += c * u.powi(i) * pow(v, j);
        }
        [gu / self.half_diagonal, gv / self.half_diagonal]
    }

    /// The board point at `(x, y)`, on the surface.
    pub fn point(&self, x: f64, y: f64) -> V3 {
        [x, y, self.height(x, y)]
    }

    /// Where the camera ray `s·dir` (camera frame) meets the surface, for
    /// the board→camera `pose`: `(camera point, board point)`. `None` when
    /// the ray runs (nearly) parallel to the board, misses it, or does not
    /// converge.
    pub fn intersect(&self, pose: &Pose, dir: V3) -> Option<(V3, V3)> {
        let o = pose.camera_position();
        let d = mat_t_vec(&pose.r, dir);
        let s = self.meet(o, d)?;
        Some((scale(dir, s), add(o, scale(d, s))))
    }

    /// The ray parameter `s > 0` where the board-frame ray `o + s·d` meets
    /// the surface: Newton from the plane's intersection.
    pub fn meet(&self, o: V3, d: V3) -> Option<f64> {
        if d[2].abs() < 1e-9 {
            return None;
        }
        let at = |s: f64| add(o, scale(d, s));
        let mut s = -o[2] / d[2];
        if self.is_flat() {
            return (s > 0.0).then_some(s);
        }
        for _ in 0..8 {
            let b = at(s);
            let f = b[2] - self.height(b[0], b[1]);
            let g = self.gradient(b[0], b[1]);
            let df = d[2] - g[0] * d[0] - g[1] * d[1];
            if df.abs() < 1e-12 {
                return None;
            }
            let step = f / df;
            s -= step;
            if step.abs() < 1e-9 * s.abs().max(1.0) {
                break;
            }
        }
        let b = at(s);
        ((b[2] - self.height(b[0], b[1])).abs() < 1e-6 && s > 0.0).then_some(s)
    }

    /// Largest height difference between two surfaces over a
    /// `width`×`height` mm board, sampled on a grid. A pose absorbs any
    /// offset or tilt between them, so the best-fitting plane of the
    /// difference is removed first.
    pub fn max_difference(&self, other: &BoardSurface, width_mm: f64, height_mm: f64) -> f64 {
        self.max_difference_within(other, [0.0, 0.0], [width_mm, height_mm])
    }

    /// [`Self::max_difference`] over the rectangle from `lo` to `hi` (mm),
    /// e.g. the part of the board its inner corners cover.
    pub fn max_difference_within(&self, other: &BoardSurface, lo: [f64; 2], hi: [f64; 2]) -> f64 {
        let diff: Vec<V3> = grid(hi[0] - lo[0], hi[1] - lo[1])
            .map(|(x, y)| (x + lo[0], y + lo[1]))
            .map(|(x, y)| [x, y, self.height(x, y) - other.height(x, y)])
            .collect();
        let Some((a, b, c)) = plane_fit(&diff) else { return 0.0 };
        diff.iter().map(|p| (p[2] - (a + b * p[0] + c * p[1])).abs()).fold(0.0, f64::max)
    }

    /// Peak-to-valley height over a `width`×`height` mm board (mm), the
    /// best-fitting plane removed.
    pub fn peak_to_valley(&self, width_mm: f64, height_mm: f64) -> f64 {
        let pts: Vec<V3> = grid(width_mm, height_mm).map(|(x, y)| self.point(x, y)).collect();
        let Some((a, b, c)) = plane_fit(&pts) else { return 0.0 };
        let res = pts.iter().map(|p| p[2] - (a + b * p[0] + c * p[1]));
        let (lo, hi) = res.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), r| (lo.min(r), hi.max(r)));
        if lo.is_finite() { hi - lo } else { 0.0 }
    }
}

/// A 9×9 grid of sample points over a `w`×`h` mm board.
fn grid(w: f64, h: f64) -> impl Iterator<Item = (f64, f64)> {
    const N: usize = 9;
    (0..N).flat_map(move |i| (0..N).map(move |j| (w * i as f64 / (N - 1) as f64, h * j as f64 / (N - 1) as f64)))
}

/// Least-squares `z = a + b·x + c·y`.
fn plane_fit(pts: &[V3]) -> Option<(f64, f64, f64)> {
    let mut ata = vec![vec![0.0; 3]; 3];
    let mut atb = vec![0.0; 3];
    for p in pts {
        let row = [1.0, p[0], p[1]];
        for r in 0..3 {
            for c in 0..3 {
                ata[r][c] += row[r] * row[c];
            }
            atb[r] += row[r] * p[2];
        }
    }
    let s = solve_dense(ata, atb)?;
    Some((s[0], s[1], s[2]))
}

/// One view of the board for the shape fit: the detected corners' nominal
/// board positions `(x, y)` (mm), their pixels, and a starting pose.
#[derive(Clone, Debug)]
pub struct SurfaceView {
    pub xy: Vec<[f64; 2]>,
    pub px: Vec<[f64; 2]>,
    pub pose: Pose,
}

impl SurfaceView {
    /// Direction from the board centre toward the camera (board frame, unit).
    pub(crate) fn direction(&self, centre: [f64; 2]) -> Option<V3> {
        normalize(sub(self.pose.camera_position(), [centre[0], centre[1], 0.0]))
    }
}

/// The result of [`fit`].
#[derive(Clone, Debug)]
pub struct SurfaceFit {
    pub surface: BoardSurface,
    /// The views' poses, refined with the surface.
    pub poses: Vec<Pose>,
    /// Reprojection RMS over all corners with the fitted surface (px).
    pub rms_px: f64,
    /// … and with the board taken as flat (poses refined as well).
    pub flat_rms_px: f64,
    /// Largest standard deviation of the fitted height over the part of the
    /// board the corners cover (mm): how well the views pin the shape down.
    pub height_sigma_mm: f64,
    /// Where on the board (mm) that largest deviation is: the place more
    /// views help most.
    pub least_certain_mm: [f64; 2],
    /// The part of the board the corners cover (mm, low and high corner):
    /// outside it the polynomial is extrapolated.
    pub covered_mm: [[f64; 2]; 2],
}

/// What [`Bundle::solve`] solves for, besides the views' poses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Unknowns {
    Poses,
    PosesAndSurface,
    /// The surface and the camera's [`CAMERA_TERMS`] together: neither can
    /// be known without the other (a K solved for a flat board absorbs the
    /// warp, and a warp seen through the wrong K is wrong).
    PosesSurfaceAndCamera,
}

/// The camera terms a joint fit solves for, in this order: the k1/k2 model
/// the calibration uses (OpenCV's ZERO_TANGENT_DIST | FIX_K3).
pub const CAMERA_TERMS: usize = 6;

/// Estimate the board's shape (the terms of `start`) jointly with the
/// views' poses by Levenberg–Marquardt on the corners' reprojection error,
/// for the camera `k`. `None` with fewer than 3 views or when the problem
/// is singular (all views from one direction cannot see a height).
pub fn fit(k: &Intrinsics, start: &BoardSurface, views: &[SurfaceView], width_mm: f64, height_mm: f64) -> Option<SurfaceFit> {
    if views.len() < 3 {
        return None;
    }
    let flat = Bundle::solve(k, &start.with_coeffs(vec![0.0; start.coeffs.len()])?, views, Unknowns::Poses)?;
    let full = Bundle::solve(k, start, views, Unknowns::PosesAndSurface)?;
    full.surface_fit(flat.rms(), width_mm, height_mm)
}

/// The views' poses refined through `k` on `surface` (each view on its
/// own): the poses a new camera model gives the same corners. `None` when
/// the refinement fails.
pub fn refine_poses(k: &Intrinsics, surface: &BoardSurface, views: &[SurfaceView]) -> Option<Vec<Pose>> {
    if views.is_empty() {
        return Some(Vec::new());
    }
    Some(Bundle::solve(k, surface, views, Unknowns::Poses)?.poses)
}

/// A camera and the board's shape estimated together ([`fit_with_camera`]),
/// or the shape through a camera held fixed ([`fit_with_fixed_camera`]).
#[derive(Clone, Debug)]
pub struct CameraFit {
    /// The camera, with `k` (fx, fy, cx, cy, k1, k2) re-estimated unless
    /// it was held fixed.
    pub k: Intrinsics,
    /// The camera was solved for: [`Self::information`] holds its terms.
    pub camera_solved: bool,
    /// Standard deviations of fx, fy, cx, cy (px) and k1, k2, from the
    /// joint covariance: they include what the shape leaves open.
    pub k_sigma: [f64; CAMERA_TERMS],
    /// The shape, its poses and fit; its height sigma includes what the
    /// camera leaves open.
    pub surface: SurfaceFit,
    /// The global terms' information (inverse covariance): the surface's
    /// terms, then the camera's, the views' poses eliminated. More views
    /// add theirs ([`view_information`]).
    pub information: Vec<Vec<f64>>,
    /// The corners' reprojection variance (px²).
    pub variance: f64,
}

impl CameraFit {
    /// The covariance of the global terms with `extra` information added
    /// (that of planned views), `None` when singular.
    pub fn covariance_with(&self, extra: &[Vec<Vec<f64>>]) -> Option<Vec<Vec<f64>>> {
        let mut info = self.information.clone();
        for e in extra {
            assert_eq!(e.len(), info.len(), "information of another set of terms");
            for (row, er) in info.iter_mut().zip(e) {
                for (v, ev) in row.iter_mut().zip(er) {
                    *v += ev;
                }
            }
        }
        determined(invert(&info)?)
    }

    /// The camera terms' standard deviations from a covariance of the
    /// global terms (see [`Self::k_sigma`]).
    pub fn camera_sigma_of(&self, cov: &[Vec<f64>]) -> [f64; CAMERA_TERMS] {
        if !self.camera_solved {
            return [0.0; CAMERA_TERMS];
        }
        let p = self.surface.surface.coeffs.len();
        std::array::from_fn(|i| cov[p + i][p + i].max(0.0).sqrt())
    }

    /// Largest height sigma (mm) over the samples `at` (board mm) from a
    /// covariance of the global terms, and where it is.
    pub fn height_sigma_of(&self, cov: &[Vec<f64>], at: impl Iterator<Item = [f64; 2]>) -> (f64, [f64; 2]) {
        let p = self.surface.surface.coeffs.len();
        let mut basis = Vec::new();
        let mut worst = (0.0, [0.0; 2]);
        for [x, y] in at {
            self.surface.surface.basis(x, y, &mut basis);
            let q: f64 = (0..p).map(|i| (0..p).map(|j| basis[i] * cov[i][j] * basis[j]).sum::<f64>()).sum();
            let sigma = q.max(0.0).sqrt();
            if sigma > worst.0 {
                worst = (sigma, [x, y]);
            }
        }
        worst
    }
}

/// `cov` when it is a usable covariance: a near-singular information
/// matrix inverts to round-off, which can show as zero or negative
/// variances that would read as perfectly known terms.
fn determined(cov: Vec<Vec<f64>>) -> Option<Vec<Vec<f64>>> {
    cov.iter().enumerate().all(|(i, row)| row.iter().all(|v| v.is_finite()) && row[i] > 0.0).then_some(cov)
}

/// The information (see [`CameraFit::information`]) one more view would add
/// to `fit`: the board corners `xy` (mm) seen from `pose`, its own pose
/// eliminated, at the fit's reprojection variance. `None` when a corner
/// does not project.
pub fn view_information(fit: &CameraFit, pose: Pose, xy: &[[f64; 2]]) -> Option<Vec<Vec<f64>>> {
    let px = xy.iter().map(|&[x, y]| fit.k.project(pose.to_cam(fit.surface.surface.point(x, y)))).collect::<Option<Vec<_>>>()?;
    let view = [SurfaceView { xy: xy.to_vec(), px, pose }];
    let unknowns = if fit.camera_solved { Unknowns::PosesSurfaceAndCamera } else { Unknowns::PosesAndSurface };
    let b = Bundle::at(&fit.k, &fit.surface.surface, &view, unknowns)?;
    let ne = b.normal()?;
    let (s, _) = schur(&ne, b.globals(), 0.0)?;
    Some(s.into_iter().map(|row| row.into_iter().map(|v| v / fit.variance).collect()).collect())
}

/// One bundle adjustment over the views for the camera (fx, fy, cx, cy,
/// k1, k2, starting from `k`), the board's shape (the terms of `start`)
/// and every view's pose at once, with the uncertainty of each from the
/// joint covariance. The views' poses must already fit `k` roughly (a
/// flat-board calibration). `None` with fewer than 3 views or when the
/// problem is singular.
pub fn fit_with_camera(k: &Intrinsics, start: &BoardSurface, views: &[SurfaceView], width_mm: f64, height_mm: f64) -> Option<CameraFit> {
    if views.len() < 3 {
        return None;
    }
    let flat = Bundle::solve(k, &start.with_coeffs(vec![0.0; start.coeffs.len()])?, views, Unknowns::Poses)?;
    let full = Bundle::solve(k, start, views, Unknowns::PosesSurfaceAndCamera)?;
    let k_sigma = full.camera_sigma()?;
    let variance = full.variance();
    let information = full.schur.as_ref()?.iter().map(|row| row.iter().map(|v| v / variance).collect()).collect();
    let k = full.k;
    Some(CameraFit { k, camera_solved: true, k_sigma, surface: full.surface_fit(flat.rms(), width_mm, height_mm)?, information, variance })
}

/// [`fit_with_camera`] with the camera `k` held fixed: the board's shape
/// and the poses only, with the shape's uncertainty and information in
/// the same form, so that the next best views are planned alike.
pub fn fit_with_fixed_camera(
    k: &Intrinsics,
    start: &BoardSurface,
    views: &[SurfaceView],
    width_mm: f64,
    height_mm: f64,
) -> Option<CameraFit> {
    if views.len() < 3 {
        return None;
    }
    let flat = Bundle::solve(k, &start.with_coeffs(vec![0.0; start.coeffs.len()])?, views, Unknowns::Poses)?;
    let full = Bundle::solve(k, start, views, Unknowns::PosesAndSurface)?;
    let variance = full.variance();
    let information = full.schur.as_ref()?.iter().map(|row| row.iter().map(|v| v / variance).collect()).collect();
    let k = full.k;
    Some(CameraFit {
        k,
        camera_solved: false,
        k_sigma: [0.0; CAMERA_TERMS],
        surface: full.surface_fit(flat.rms(), width_mm, height_mm)?,
        information,
        variance,
    })
}

/// Refine one pose against the board's surface: the corners' nominal
/// positions `xy`, their pixels `px`. Returns the pose and its reprojection
/// RMS (px); `None` with fewer than 4 corners or when the fit diverges.
pub fn refine_pose(k: &Intrinsics, surface: &BoardSurface, xy: &[[f64; 2]], px: &[[f64; 2]], init: Pose) -> Option<(Pose, f64)> {
    if xy.len() < 4 || xy.len() != px.len() {
        return None;
    }
    let view = SurfaceView { xy: xy.to_vec(), px: px.to_vec(), pose: init };
    let b = Bundle::solve(k, surface, std::slice::from_ref(&view), Unknowns::Poses)?;
    let rms = b.rms();
    Some((b.poses[0], rms))
}

/// Normal equations of one LM step, split as poses | global terms (the
/// surface's, then the camera's when it is solved for).
struct Normal {
    /// Per view: `JpᵀJp` (6×6), `JpᵀJg` (6×G), `Jpᵀr` (6).
    u: Vec<[[f64; 6]; 6]>,
    w: Vec<Vec<[f64; 6]>>,
    gp: Vec<[f64; 6]>,
    /// `JgᵀJg` (G×G), `Jgᵀr` (G).
    v: Vec<Vec<f64>>,
    gs: Vec<f64>,
}

/// The joint pose, surface (and camera) problem at one estimate.
struct Bundle<'a> {
    k: Intrinsics,
    views: &'a [SurfaceView],
    surface: BoardSurface,
    poses: Vec<Pose>,
    cost: f64,
    n_residuals: usize,
    /// Surface terms solved for, and whether the camera's are too.
    p: usize,
    camera: bool,
    /// The undamped Schur complement of the global terms at the solution,
    /// for their covariance.
    schur: Option<Vec<Vec<f64>>>,
}

impl<'a> Bundle<'a> {
    const ITERATIONS: usize = 30;

    /// The problem at the views' own poses, not solved.
    fn at(k: &Intrinsics, surface: &BoardSurface, views: &'a [SurfaceView], unknowns: Unknowns) -> Option<Bundle<'a>> {
        let poses: Vec<Pose> = views.iter().map(|v| v.pose).collect();
        let (cost, n_residuals) = cost(k, surface, views, &poses)?;
        let (p, camera) = match unknowns {
            Unknowns::Poses => (0, false),
            Unknowns::PosesAndSurface => (surface.coeffs.len(), false),
            Unknowns::PosesSurfaceAndCamera => (surface.coeffs.len(), true),
        };
        Some(Bundle { k: *k, views, surface: surface.clone(), poses, cost, n_residuals, p, camera, schur: None })
    }

    fn solve(k: &Intrinsics, surface: &BoardSurface, views: &'a [SurfaceView], unknowns: Unknowns) -> Option<Bundle<'a>> {
        let mut b = Bundle::at(k, surface, views, unknowns)?;
        let mut lambda = 1e-3;
        for _ in 0..Self::ITERATIONS {
            let ne = b.normal()?;
            let mut improved = false;
            for _ in 0..8 {
                let Some((poses, surface, k)) = b.step(&ne, lambda) else {
                    lambda *= 10.0;
                    continue;
                };
                match cost(&k, &surface, b.views, &poses) {
                    Some((c, _)) if c < b.cost => {
                        let converged = b.cost - c < 1e-10 * b.cost.max(1e-12);
                        (b.poses, b.surface, b.k, b.cost) = (poses, surface, k, c);
                        lambda = (lambda * 0.3).max(1e-9);
                        improved = !converged;
                        break;
                    }
                    _ => lambda *= 10.0,
                }
            }
            if !improved {
                break;
            }
        }
        if b.globals() > 0 {
            let ne = b.normal()?;
            b.schur = Some(schur(&ne, b.globals(), 0.0)?.0);
        }
        Some(b)
    }

    /// Number of global terms.
    fn globals(&self) -> usize {
        self.p + if self.camera { CAMERA_TERMS } else { 0 }
    }

    fn rms(&self) -> f64 {
        (self.cost / (self.n_residuals / 2).max(1) as f64).sqrt()
    }

    /// The residuals' variance (px²), from the cost and the degrees of freedom.
    fn variance(&self) -> f64 {
        let dof = self.n_residuals.saturating_sub(6 * self.poses.len() + self.globals()).max(1);
        self.cost / dof as f64
    }

    /// The covariance of the global terms: the Schur complement's inverse
    /// scaled by the residual variance.
    fn covariance(&self) -> Option<Vec<Vec<f64>>> {
        let cov = determined(invert(self.schur.as_ref()?)?)?;
        let var = self.variance();
        Some(cov.into_iter().map(|row| row.into_iter().map(|c| c * var).collect()).collect())
    }

    /// The camera terms' standard deviations (see [`CameraFit::k_sigma`]).
    fn camera_sigma(&self) -> Option<[f64; CAMERA_TERMS]> {
        if !self.camera {
            return None;
        }
        let cov = self.covariance()?;
        Some(std::array::from_fn(|i| cov[self.p + i][self.p + i].max(0.0).sqrt()))
    }

    /// The fit's shape, poses and how well they are determined.
    fn surface_fit(self, flat_rms_px: f64, width_mm: f64, height_mm: f64) -> Option<SurfaceFit> {
        let (height_sigma_mm, least_certain_mm, covered_mm) = self.height_sigma(width_mm, height_mm)?;
        Some(SurfaceFit {
            rms_px: self.rms(),
            flat_rms_px,
            height_sigma_mm,
            least_certain_mm,
            covered_mm,
            poses: self.poses,
            surface: self.surface,
        })
    }

    /// Largest σ of the surface height over the part of the board the
    /// views' corners cover (within `width_mm` × `height_mm`), where it is
    /// and that part, from the surface terms' block of the covariance (which, in a
    /// joint fit, includes what the camera leaves open). The heights are
    /// only ever used at the corners, so the margin outside the grid, where
    /// the polynomial is extrapolated, does not count.
    fn height_sigma(&self, width_mm: f64, height_mm: f64) -> Option<(f64, [f64; 2], [[f64; 2]; 2])> {
        let cov = self.covariance()?;
        let (mut lo, mut hi) = ([width_mm, height_mm], [0.0f64, 0.0f64]);
        for p in self.views.iter().flat_map(|v| &v.xy) {
            for a in 0..2 {
                lo[a] = lo[a].min(p[a]);
                hi[a] = hi[a].max(p[a]);
            }
        }
        if hi[0] <= lo[0] || hi[1] <= lo[1] {
            return None;
        }
        let mut basis = Vec::new();
        let mut worst = (0.0, [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])]);
        for (x, y) in grid(hi[0] - lo[0], hi[1] - lo[1]).map(|(x, y)| (x + lo[0], y + lo[1])) {
            self.surface.basis(x, y, &mut basis);
            let q: f64 = (0..self.p).map(|i| (0..self.p).map(|j| basis[i] * cov[i][j] * basis[j]).sum::<f64>()).sum();
            let sigma = q.max(0.0).sqrt();
            if sigma > worst.0 {
                worst = (sigma, [x, y]);
            }
        }
        Some((worst.0, worst.1, [lo, hi]))
    }

    /// Accumulate `JᵀJ` and `Jᵀr` for the poses and the global terms.
    fn normal(&self) -> Option<Normal> {
        let (p, g) = (self.p, self.globals());
        let mut ne = Normal {
            u: vec![[[0.0; 6]; 6]; self.views.len()],
            w: vec![vec![[0.0; 6]; g]; self.views.len()],
            gp: vec![[0.0; 6]; self.views.len()],
            v: vec![vec![0.0; g]; g],
            gs: vec![0.0; g],
        };
        let mut basis = Vec::new();
        let mut jg: Vec<[f64; 2]> = Vec::with_capacity(g);
        for (vi, (view, pose)) in self.views.iter().zip(&self.poses).enumerate() {
            let normal_col = [pose.r[0][2], pose.r[1][2], pose.r[2][2]];
            for (xy, px) in view.xy.iter().zip(&view.px) {
                let x = self.surface.point(xy[0], xy[1]);
                let rx = mat_vec(&pose.r, x);
                let xc = add(rx, pose.t);
                let q = self.k.project(xc)?;
                let res = [q[0] - px[0], q[1] - px[1]];
                let jp = projection_jacobian(&self.k, xc, q)?;
                // ∂xc/∂ω = −[R·X]ₓ for R ← exp(ω)·R, ∂xc/∂τ = I
                let mut jpose = [[0.0; 6]; 2];
                for (row, jrow) in jp.iter().zip(jpose.iter_mut()) {
                    let jw = cross(rx, *row);
                    jrow[..3].copy_from_slice(&jw);
                    jrow[3..].copy_from_slice(row);
                }
                // ∂xc/∂cₖ = R·e_z·bₖ(x, y)
                self.surface.basis(xy[0], xy[1], &mut basis);
                jg.clear();
                jg.extend(basis[..p].iter().map(|b| [dot(jp[0], normal_col) * b, dot(jp[1], normal_col) * b]));
                if self.camera {
                    jg.extend(camera_jacobian(&self.k, xc));
                }
                for r in 0..2 {
                    for a in 0..6 {
                        ne.gp[vi][a] += jpose[r][a] * res[r];
                        for c in 0..6 {
                            ne.u[vi][a][c] += jpose[r][a] * jpose[r][c];
                        }
                        for (s, jsk) in jg.iter().enumerate() {
                            ne.w[vi][s][a] += jpose[r][a] * jsk[r];
                        }
                    }
                    for (s, jsk) in jg.iter().enumerate() {
                        ne.gs[s] += jsk[r] * res[r];
                        for (t, jst) in jg.iter().enumerate() {
                            ne.v[s][t] += jsk[r] * jst[r];
                        }
                    }
                }
            }
        }
        Some(ne)
    }

    /// The damped LM step: new poses, surface and camera.
    fn step(&self, ne: &Normal, lambda: f64) -> Option<(Vec<Pose>, BoardSurface, Intrinsics)> {
        let g = self.globals();
        let dg = if g > 0 {
            let (s, rhs) = schur(ne, g, lambda)?;
            solve_dense(s, rhs)?
        } else {
            Vec::new()
        };
        let mut poses = Vec::with_capacity(self.poses.len());
        for (vi, pose) in self.poses.iter().enumerate() {
            // δp = −U⁻¹·(g + W·δg)
            let mut rhs: Vec<f64> = (0..6).map(|a| -ne.gp[vi][a]).collect();
            for (s, d) in dg.iter().enumerate() {
                for (a, r) in rhs.iter_mut().enumerate() {
                    *r -= ne.w[vi][s][a] * d;
                }
            }
            let dp = solve_dense(damped(&ne.u[vi], lambda), rhs)?;
            poses.push(Pose { r: mat_mul(&rodrigues([dp[0], dp[1], dp[2]]), &pose.r), t: add(pose.t, [dp[3], dp[4], dp[5]]) });
        }
        let coeffs: Vec<f64> = self.surface.coeffs.iter().enumerate().map(|(i, c)| c + if i < self.p { dg[i] } else { 0.0 }).collect();
        let mut k = self.k;
        if self.camera {
            let d = &dg[self.p..];
            (k.fx, k.fy, k.cx, k.cy) = (k.fx + d[0], k.fy + d[1], k.cx + d[2], k.cy + d[3]);
            (k.dist[0], k.dist[1]) = (k.dist[0] + d[4], k.dist[1] + d[5]);
        }
        Some((poses, self.surface.with_coeffs(coeffs)?, k))
    }
}

/// `∂(u, v)/∂(fx, fy, cx, cy, k1, k2)` of the projection of the camera
/// point `xc` (the tangential and k3 terms held).
fn camera_jacobian(k: &Intrinsics, xc: V3) -> [[f64; 2]; CAMERA_TERMS] {
    let (x, y) = (xc[0] / xc[2], xc[1] / xc[2]);
    let r2 = x * x + y * y;
    let [k1, k2, p1, p2, k3] = k.dist;
    let radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
    let xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
    let yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
    [[xd, 0.0], [0.0, yd], [1.0, 0.0], [0.0, 1.0], [k.fx * x * r2, k.fy * y * r2], [k.fx * x * r2 * r2, k.fy * y * r2 * r2]]
}

/// `U + λ·diag(U)` as a dense matrix.
fn damped(u: &[[f64; 6]; 6], lambda: f64) -> Vec<Vec<f64>> {
    (0..6).map(|a| (0..6).map(|c| u[a][c] + if a == c { lambda * u[a][a].max(1e-9) } else { 0.0 }).collect()).collect()
}

/// The reduced surface system `(V − Σ WᵀU⁻¹W)·δs = −(gs − Σ WᵀU⁻¹gp)`,
/// damped by `λ`.
fn schur(ne: &Normal, p: usize, lambda: f64) -> Option<(Vec<Vec<f64>>, Vec<f64>)> {
    let mut s: Vec<Vec<f64>> =
        (0..p).map(|a| (0..p).map(|c| ne.v[a][c] + if a == c { lambda * ne.v[a][a].max(1e-9) } else { 0.0 }).collect()).collect();
    let mut rhs: Vec<f64> = ne.gs.iter().map(|g| -g).collect();
    for vi in 0..ne.u.len() {
        let uinv = invert(&damped(&ne.u[vi], lambda))?;
        // U⁻¹·W (6×P) and U⁻¹·g (6)
        let uw: Vec<[f64; 6]> = (0..p).map(|t| std::array::from_fn(|a| (0..6).map(|c| uinv[a][c] * ne.w[vi][t][c]).sum())).collect();
        let ug: [f64; 6] = std::array::from_fn(|a| (0..6).map(|c| uinv[a][c] * ne.gp[vi][c]).sum());
        for a in 0..p {
            for c in 0..p {
                s[a][c] -= (0..6).map(|i| ne.w[vi][a][i] * uw[c][i]).sum::<f64>();
            }
            rhs[a] += (0..6).map(|i| ne.w[vi][a][i] * ug[i]).sum::<f64>();
        }
    }
    Some((s, rhs))
}

/// Sum of squared reprojection residuals and their count; `None` when a
/// corner falls behind the camera.
fn cost(k: &Intrinsics, surface: &BoardSurface, views: &[SurfaceView], poses: &[Pose]) -> Option<(f64, usize)> {
    let mut c = 0.0;
    let mut n = 0;
    for (view, pose) in views.iter().zip(poses) {
        for (xy, px) in view.xy.iter().zip(&view.px) {
            let q = k.project(pose.to_cam(surface.point(xy[0], xy[1])))?;
            c += (q[0] - px[0]).powi(2) + (q[1] - px[1]).powi(2);
            n += 2;
        }
    }
    Some((c, n))
}

/// `∂(u, v)/∂xc` (2×3) of the projection at the camera point `xc`, which
/// projects to `q`, by forward differences.
fn projection_jacobian(k: &Intrinsics, xc: V3, q: [f64; 2]) -> Option<[V3; 2]> {
    let h = 1e-6 * norm(xc).max(1.0);
    let mut j = [[0.0; 3]; 2];
    for a in 0..3 {
        let mut x = xc;
        x[a] += h;
        let qa = k.project(x)?;
        j[0][a] = (qa[0] - q[0]) / h;
        j[1][a] = (qa[1] - q[1]) / h;
    }
    Some(j)
}

/// Board views collected for the shape fit while the camera moves: one per
/// viewing direction, the newest from each, the oldest dropped first. Keeping
/// the newest keeps the set current: after the board was laid down anew, the
/// directions the camera comes back to hold views of the new placement.
#[derive(Clone, Debug)]
pub struct SurfaceViews {
    centre: [f64; 2],
    views: std::collections::VecDeque<(f64, SurfaceView)>,
}

impl SurfaceViews {
    /// Views kept at most.
    pub const CAPACITY: usize = 40;
    /// Views closer than this (deg) look from the same direction…
    pub const MIN_SEPARATION_DEG: f64 = 4.0;
    /// … and a newer one replaces the kept one once that is this old (s).
    pub const REFRESH_S: f64 = 3.0;
    /// Views older than this (s) belong to an earlier placement of the board.
    pub const MAX_AGE_S: f64 = 90.0;
    /// A fit needs views from directions at least this far apart (deg)…
    pub const MIN_SPREAD_DEG: f64 = 30.0;
    /// … and this many of them.
    pub const MIN_VIEWS: usize = 12;

    /// For a `width`×`height` mm board.
    pub fn new(width_mm: f64, height_mm: f64) -> Self {
        SurfaceViews { centre: [0.5 * width_mm, 0.5 * height_mm], views: std::collections::VecDeque::new() }
    }

    pub fn len(&self) -> usize {
        self.views.len()
    }

    pub fn is_empty(&self) -> bool {
        self.views.is_empty()
    }

    pub fn clear(&mut self) {
        self.views.clear();
    }

    /// Offer the view taken at `t_s` (seconds, any monotonic clock). Returns
    /// whether it was kept.
    pub fn offer(&mut self, t_s: f64, view: SurfaceView) -> bool {
        while self.views.front().is_some_and(|(t, _)| t_s - t > Self::MAX_AGE_S || *t > t_s) {
            self.views.pop_front();
        }
        let Some(dir) = view.direction(self.centre) else { return false };
        let min_cos = Self::MIN_SEPARATION_DEG.to_radians().cos();
        let same: Vec<usize> =
            (0..self.views.len()).filter(|&i| self.views[i].1.direction(self.centre).is_some_and(|d| dot(d, dir) > min_cos)).collect();
        if same.iter().any(|&i| t_s - self.views[i].0 < Self::REFRESH_S) {
            return false;
        }
        for &i in same.iter().rev() {
            self.views.remove(i);
        }
        if self.views.len() == Self::CAPACITY {
            self.views.pop_front();
        }
        self.views.push_back((t_s, view));
        true
    }

    /// Largest angle (deg) between two kept views' directions.
    pub fn spread_deg(&self) -> f64 {
        let dirs: Vec<V3> = self.views.iter().filter_map(|(_, v)| v.direction(self.centre)).collect();
        let mut min_cos: f64 = 1.0;
        for (i, a) in dirs.iter().enumerate() {
            for b in &dirs[i + 1..] {
                min_cos = min_cos.min(dot(*a, *b));
            }
        }
        min_cos.clamp(-1.0, 1.0).acos().to_degrees()
    }

    /// Enough views, from directions far enough apart, to see the shape.
    pub fn ready(&self) -> bool {
        self.views.len() >= Self::MIN_VIEWS && self.spread_deg() >= Self::MIN_SPREAD_DEG
    }

    /// The kept views, oldest first.
    pub fn views(&self) -> Vec<SurfaceView> {
        self.views.iter().map(|(_, v)| v.clone()).collect()
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::bench::sim::gauss;
    use crate::geom::rotation_distance;
    use crate::plane::Rng;

    pub(crate) const W: f64 = 288.0;
    pub(crate) const H: f64 = 288.0;

    pub(crate) fn k() -> Intrinsics {
        Intrinsics { fx: 1400.0, fy: 1400.0, cx: 959.5, cy: 719.5, dist: [0.05, -0.1, 0.0, 0.0, 0.0], width: 1920.0, height: 1440.0 }
    }

    /// A bowed sheet: 1.2 mm sag in the middle plus a 0.4 mm twist.
    pub(crate) fn warped() -> BoardSurface {
        let mut s = BoardSurface::for_board(W, H, 3);
        // terms: u², uv, v², u³, u²v, uv², v³
        s.coeffs = vec![-1.2, 0.4, -1.0, 0.0, 0.1, 0.0, -0.05];
        s
    }

    /// A camera at `dist` mm looking at the board centre from elevation
    /// `el_deg`, azimuth `az_deg`.
    pub(crate) fn view_pose(el_deg: f64, az_deg: f64, dist: f64) -> Pose {
        let (el, az) = (el_deg.to_radians(), az_deg.to_radians());
        let c = [0.5 * W, 0.5 * H, 0.0];
        let eye = add(c, scale([el.cos() * az.cos(), el.cos() * az.sin(), -el.sin()], dist));
        let fwd = normalize(sub(c, eye)).unwrap();
        let right = normalize(cross(fwd, [-az.sin(), az.cos(), 0.0])).unwrap();
        let down = cross(fwd, right);
        let r = [right, down, fwd];
        Pose { r, t: scale(mat_vec(&r, eye), -1.0) }
    }

    fn corners() -> Vec<[f64; 2]> {
        (1..8).flat_map(|i| (1..8).map(move |j| [36.0 * i as f64, 36.0 * j as f64])).collect()
    }

    pub(crate) fn observe(truth: &BoardSurface, pose: &Pose, noise_px: f64, rng: &mut Rng) -> SurfaceView {
        let mut xy = Vec::new();
        let mut px = Vec::new();
        for c in corners() {
            if let Some(q) = k().project(pose.to_cam(truth.point(c[0], c[1]))) {
                xy.push(c);
                px.push([q[0] + noise_px * gauss(rng), q[1] + noise_px * gauss(rng)]);
            }
        }
        // the starting pose a flat-board PnP would give: off by a bit
        let start = Pose { r: mat_mul(&rodrigues([0.004, -0.003, 0.002]), &pose.r), t: add(pose.t, [1.0, -0.8, 2.0]) };
        SurfaceView { xy, px, pose: start }
    }

    fn views(truth: &BoardSurface, noise_px: f64) -> Vec<SurfaceView> {
        let mut rng = Rng::new(7);
        let mut out = Vec::new();
        for (i, el) in [45.0, 55.0, 65.0, 75.0].into_iter().enumerate() {
            for az in (0..6).map(|a| 60.0 * a as f64 + 15.0 * i as f64) {
                out.push(observe(truth, &view_pose(el, az, 420.0), noise_px, &mut rng));
            }
        }
        out
    }

    #[test]
    fn terms_and_derivatives() {
        assert_eq!(BoardSurface::n_terms(1), 0);
        assert_eq!(BoardSurface::n_terms(2), 3);
        assert_eq!(BoardSurface::n_terms(3), 7);
        let s = warped();
        let (x, y, h) = (70.0, 190.0, 1e-5);
        let g = s.gradient(x, y);
        assert!((g[0] - (s.height(x + h, y) - s.height(x - h, y)) / (2.0 * h)).abs() < 1e-7);
        assert!((g[1] - (s.height(x, y + h) - s.height(x, y - h)) / (2.0 * h)).abs() < 1e-7);
        assert!(BoardSurface::flat().is_flat() && BoardSurface::flat().height(10.0, 20.0) == 0.0);
    }

    #[test]
    fn rays_meet_the_surface() {
        let s = warped();
        let pose = view_pose(50.0, 30.0, 400.0);
        for b in [[30.0, 40.0], [144.0, 144.0], [250.0, 200.0]] {
            let p = s.point(b[0], b[1]);
            let xc = pose.to_cam(p);
            let (cam, board) = s.intersect(&pose, scale(xc, 1.0 / xc[2])).unwrap();
            assert!(norm(sub(board, p)) < 1e-6 && norm(sub(cam, xc)) < 1e-6);
        }
    }

    #[test]
    fn a_warped_board_is_measured_from_oblique_views() {
        let truth = warped();
        let v = views(&truth, 0.15);
        let fit = fit(&k(), &BoardSurface::for_board(W, H, 3), &v, W, H).unwrap();
        let err = fit.surface.max_difference(&truth, W, H);
        assert!(err < 0.1, "shape off by {err:.3} mm (p-v {:.2} mm)", truth.peak_to_valley(W, H));
        // 0.15 px per axis is 0.21 px per corner: the fit is down at the noise,
        // a flat board is not
        let noise = 0.15 * std::f64::consts::SQRT_2;
        assert!(fit.rms_px < 1.1 * noise && fit.flat_rms_px > 1.5 * fit.rms_px, "rms {:.3} flat {:.3}", fit.rms_px, fit.flat_rms_px);
        assert!(fit.height_sigma_mm < 0.1, "sigma {:.3}", fit.height_sigma_mm);
    }

    /// The camera and the shape at once: started from a K that absorbed
    /// part of the warp (focal length 1 % off, as a flat-board solve of a
    /// bowed sheet gives), the joint fit finds both, and its covariance
    /// says how well.
    #[test]
    fn the_camera_and_the_shape_are_measured_together() {
        let truth = warped();
        let v = views(&truth, 0.15);
        let start = Intrinsics { fx: k().fx * 1.01, fy: k().fy * 1.01, cx: k().cx + 4.0, dist: [0.03, -0.05, 0.0, 0.0, 0.0], ..k() };
        let fit = fit_with_camera(&start, &BoardSurface::for_board(W, H, 3), &v, W, H).unwrap();
        let (got, want) = (fit.k, k());
        assert!((got.fx / want.fx - 1.0).abs() < 0.001 && (got.fy / want.fy - 1.0).abs() < 0.001, "fx {:.1} fy {:.1}", got.fx, got.fy);
        assert!((got.cx - want.cx).abs() < 1.0 && (got.cy - want.cy).abs() < 1.0, "cx {:.1} cy {:.1}", got.cx, got.cy);
        assert!((got.dist[0] - want.dist[0]).abs() < 0.01 && (got.dist[1] - want.dist[1]).abs() < 0.03, "{:?}", got.dist);
        let err = fit.surface.surface.max_difference(&truth, W, H);
        assert!(err < 0.15, "shape off by {err:.3} mm");
        // the errors lie within a few of their sigmas
        assert!((got.fx - want.fx).abs() < 4.0 * fit.k_sigma[0].max(0.1), "fx {:.2} ± {:.2}", got.fx, fit.k_sigma[0]);
        assert!(fit.surface.height_sigma_mm > 0.0 && fit.surface.height_sigma_mm < 0.15, "sigma {:.3}", fit.surface.height_sigma_mm);
        // the information of one more view only lowers the uncertainty
        let more = view_information(&fit, view_pose(60.0, 100.0, 420.0), &corners()).unwrap();
        let (before, after) = (fit.covariance_with(&[]).unwrap(), fit.covariance_with(&[more]).unwrap());
        assert!(fit.camera_sigma_of(&after)[0] < fit.camera_sigma_of(&before)[0]);
    }

    #[test]
    fn a_flat_board_stays_flat() {
        let v = views(&BoardSurface::flat(), 0.15);
        let fit = fit(&k(), &BoardSurface::for_board(W, H, 3), &v, W, H).unwrap();
        assert!(fit.surface.peak_to_valley(W, H) < 0.1, "p-v {:.3}", fit.surface.peak_to_valley(W, H));
    }

    #[test]
    fn the_pose_follows_the_surface() {
        let truth = warped();
        let pose = view_pose(55.0, 200.0, 380.0);
        let v = observe(&truth, &pose, 0.0, &mut Rng::new(1));
        let (with, rms) = refine_pose(&k(), &truth, &v.xy, &v.px, v.pose).unwrap();
        assert!(rms < 1e-6 && rotation_distance(&with.r, &pose.r) < 1e-8 && norm(sub(with.t, pose.t)) < 1e-5);
        let (_, flat_rms) = refine_pose(&k(), &BoardSurface::flat(), &v.xy, &v.px, v.pose).unwrap();
        assert!(flat_rms > 0.3, "a flat model misfits the warped board: {flat_rms:.3} px");
    }

    #[test]
    fn views_are_collected_by_direction() {
        let mut c = SurfaceViews::new(W, H);
        let mut rng = Rng::new(3);
        let flat = BoardSurface::flat();
        assert!(c.offer(0.0, observe(&flat, &view_pose(60.0, 0.0, 400.0), 0.0, &mut rng)));
        assert!(!c.offer(0.1, observe(&flat, &view_pose(61.0, 1.0, 420.0), 0.0, &mut rng)), "same direction");
        assert!(c.offer(0.2, observe(&flat, &view_pose(60.0, 90.0, 400.0), 0.0, &mut rng)));
        assert!(!c.ready());
        // a later view from a covered direction replaces the old one
        assert!(c.offer(SurfaceViews::REFRESH_S + 0.1, observe(&flat, &view_pose(61.0, 1.0, 420.0), 0.0, &mut rng)));
        assert_eq!(c.len(), 2);
        // an old view is dropped
        assert!(c.offer(SurfaceViews::MAX_AGE_S + 0.25, observe(&flat, &view_pose(45.0, 180.0, 400.0), 0.0, &mut rng)));
        assert_eq!(c.len(), 2);
    }
}
