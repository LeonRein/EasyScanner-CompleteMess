//! A phone camera for the end-to-end tests: frames of the board as the
//! analysis stream delivers them, with what a real camera does to them.
//!
//! - the lens's distortion, with terms (k3, decentring) the app's lens
//!   model leaves out;
//! - the depth of field at a locked focus: per pixel, the uniform blur disc
//!   of a round aperture at the depth of the board point it sees;
//! - motion blur: the board averaged over the exposure while the phone
//!   moves, and a rolling shutter that exposes the rows one after another;
//! - uneven light (vignetting and a gradient across the table), a printed
//!   black that is not black, sensor noise, and the ISP's sharpening of it
//!   all;
//! - optionally the laser line where the phone's laser plane meets the
//!   board, moving, blurred and out of focus with it, and an object (a box)
//!   standing on the board, hiding what lies under it.

use opencv::core::{self, Mat, Scalar, Size};
use opencv::imgproc;
use opencv::prelude::*;
use scan_algo::board_surface::BoardSurface;
use scan_algo::config::BoardSpec;
use scan_algo::geom::{Intrinsics, M3, Pose, V3, add, dot, mat_mul, mat_t_vec, rotation_vector, scale, transpose};
use scan_algo::imu::GyroSample;

use scan_algo::rolling::RowClock;

use super::{Renderer, Yuv};

/// The A2 preset the app offers, as Leon printed it.
pub(super) const A2: BoardSpec = BoardSpec { squares_x: 8, squares_y: 10, square_mm: 45.0, marker_mm: 33.3, dict: 5 };

/// A printed A2 sheet lying on a table: 1.5 mm of sag and a little twist.
pub(super) fn printed_a2() -> BoardSurface {
    BoardSurface::for_board(A2.width_mm(), A2.height_mm(), 3).with_coeffs(vec![-1.2, 0.4, -1.0, 0.0, 0.1, 0.0, -0.08]).unwrap()
}

/// A phone's main camera at the 1280×960 analysis size: ~68° across, with
/// the mild barrel distortion of a phone lens left after the ISP, including
/// a sixth-order term and a slightly decentred lens, which the app's model
/// (k1, k2) cannot follow exactly.
pub(super) fn phone_k() -> Intrinsics {
    Intrinsics { fx: 950.0, fy: 950.0, cx: 641.3, cy: 476.8, dist: [0.06, -0.12, 2e-4, -1.5e-4, 0.02], width: 1280.0, height: 960.0 }
}

/// A phone's main camera focused at a fixed distance: its depth of field
/// blurs the board where it is nearer or farther than the focus.
#[derive(Clone, Copy, Debug)]
pub(super) struct Lens {
    /// Focal length (mm) and f-number of the lens.
    pub f_mm: f64,
    pub f_number: f64,
    /// Where the focus is locked (mm from the lens).
    pub focus_mm: f64,
}

impl Lens {
    /// A Pixel 10 Pro-like main camera locked at 20 cm.
    pub const PHONE_20CM: Lens = Lens { f_mm: 6.9, f_number: 1.68, focus_mm: 200.0 };

    /// The blur circle's diameter (px of a frame with focal length `fx`
    /// px) at depth `z_mm`.
    pub fn blur_px(&self, fx: f64, z_mm: f64) -> f64 {
        let aperture_px = fx / self.f_number;
        aperture_px * self.f_mm / (self.focus_mm - self.f_mm) * (z_mm - self.focus_mm).abs() / z_mm
    }
}

/// The light on the table and the sensor's noise.
#[derive(Clone, Copy, Debug)]
pub(super) struct Light {
    /// Grey levels of the printed black and the paper's white in the
    /// middle of the picture.
    pub black: f64,
    pub white: f64,
    /// Brightness lost in the picture's corners (vignetting), 0–1.
    pub vignette: f64,
    /// Brightness change across the picture's width (a window on one side).
    pub gradient: f64,
    /// Sensor noise after the ISP's denoising, before its sharpening (grey
    /// levels, 1 σ).
    pub noise: f64,
}

impl Light {
    /// A room lit from one side, indoors.
    pub const ROOM: Light = Light { black: 38.0, white: 205.0, vignette: 0.25, gradient: 0.2, noise: 2.0 };
}

/// The line laser fixed beside the camera: its light plane in the camera
/// frame (`n · x = d`, mm), so the line moves over the board with the phone.
#[derive(Clone, Copy, Debug)]
pub(super) struct LaserLine {
    pub n: V3,
    pub d: f64,
    /// Width of the line on the board (Gaussian σ, mm).
    pub sigma_mm: f64,
}

impl LaserLine {
    /// The thin red line of the 650 nm line lasers the scanner uses.
    pub fn red((n, d): (V3, f64)) -> LaserLine {
        LaserLine { n, d, sigma_mm: 0.45 }
    }

    /// How bright the line is at camera-frame point `x`, 0–1.
    fn intensity(&self, x: V3) -> f64 {
        let off = (dot(self.n, x) - self.d) / self.sigma_mm;
        (-0.5 * off * off).exp()
    }
}

/// A box standing on the printed face of the board: its footprint (board
/// mm) and height (mm). The board's +z points into the table, so the box
/// rises toward negative z.
#[derive(Clone, Copy, Debug)]
pub(super) struct BoxObject {
    pub min_mm: [f64; 2],
    pub max_mm: [f64; 2],
    pub height_mm: f64,
}

impl BoxObject {
    /// Where the camera's ray `dir` (camera frame) first meets the box:
    /// the camera-frame point. Slab test in the board frame.
    fn intersect(&self, pose: &Pose, dir: V3) -> Option<V3> {
        let o = pose.camera_position();
        let d = mat_t_vec(&pose.r, dir);
        let lo = [self.min_mm[0], self.min_mm[1], -self.height_mm];
        let hi = [self.max_mm[0], self.max_mm[1], 0.0];
        let (mut near, mut far) = (0.0f64, f64::INFINITY);
        for i in 0..3 {
            if d[i].abs() < 1e-12 {
                if o[i] < lo[i] || o[i] > hi[i] {
                    return None;
                }
                continue;
            }
            let (a, b) = ((lo[i] - o[i]) / d[i], (hi[i] - o[i]) / d[i]);
            near = near.max(a.min(b));
            far = far.min(a.max(b));
        }
        (near <= far).then(|| scale(dir, near))
    }
}

/// The colour a fully lit laser pixel takes (RGB), and how much of the
/// board's grey is left under it.
const LASER_RGB: [f64; 3] = [255.0, 40.0, 70.0];
const UNDER_LASER: f64 = 0.4;

/// A phone camera taking the analysis frames.
pub(super) struct PhoneCamera {
    pub k: Intrinsics,
    pub lens: Lens,
    /// Exposure time of one row (s): the phone moves this long while a row
    /// is exposed.
    pub exposure_s: f64,
    /// First to last row readout (s): the rolling shutter exposes the rows
    /// one after the other.
    pub readout_s: f64,
    pub light: Light,
    /// The board as it lies on the table.
    pub surface: BoardSurface,
    /// The laser line on the board, when the laser is plugged in.
    pub laser: Option<LaserLine>,
    /// An object standing on the board.
    pub object: Option<BoxObject>,
    renderer: Renderer,
    /// The true camera's rays at every [`GRID`]-th pixel, a row longer and
    /// a column wider than the frame so every pixel lies inside a cell.
    rays: Vec<[f64; 3]>,
    grid_w: usize,
}

/// Pixels between the points the board is traced at; the board's image
/// coordinates are smooth, so the pixels between are interpolated.
const GRID: usize = 4;

/// Width of the printed board's image (px): finer than the frames ever
/// resolve it, so the camera, not the print's rendering, sets the detail.
const PRINT_PX: i32 = 3600;
/// The print's image is smoothed by this much (Gaussian σ, print px)
/// before the frames sample it, as a frame pixel integrates its area.
const PRINT_SIGMA: f64 = 1.0;
/// The lens's own blur at best focus (Gaussian σ, px).
const LENS_SIGMA: f64 = 0.8;
/// The defocus levels the depths are interpolated between: diameters of
/// the uniform blur disc (px), 0 for the sharp image.
const DISCS: [f64; 10] = [0.0, 1.5, 2.5, 3.5, 5.0, 7.0, 10.0, 14.0, 20.0, 28.0];
/// The motion blur is sampled every this many pixels of image motion…
const BLUR_STEP_PX: f64 = 0.75;
/// …at up to this many instants of the exposure.
const MAX_EXPOSURE_SAMPLES: usize = 12;
/// The ISP's sharpening: an unsharp mask of this strength and radius
/// (Gaussian σ, px), after the noise, so it sharpens the noise too.
const SHARPEN: f64 = 0.6;
const SHARPEN_SIGMA: f64 = 1.2;

impl PhoneCamera {
    /// A phone camera whose rows are read out over 20 ms, as a phone's
    /// main sensor does at the analysis stream's frame rate.
    pub fn new(spec: BoardSpec, k: Intrinsics, lens: Lens, exposure_s: f64, light: Light, surface: BoardSurface) -> PhoneCamera {
        let (grid_w, grid_h) = (k.width as usize / GRID + 2, k.height as usize / GRID + 2);
        let rays = (0..grid_h).flat_map(|r| (0..grid_w).map(move |c| k.ray((c * GRID) as f64, (r * GRID) as f64))).collect();
        let mut renderer = Renderer::for_board_at(spec, PRINT_PX);
        // a frame pixel covers 1.3–2.5 print pixels: average over its area
        // (roughly) so the sampling does not alias the print
        let mut print = Mat::default();
        imgproc::gaussian_blur_def(&renderer.board_img, &mut print, Size::new(0, 0), PRINT_SIGMA).unwrap();
        renderer.board_img = print;
        PhoneCamera { k, lens, exposure_s, readout_s: 0.020, light, surface, laser: None, object: None, renderer, rays, grid_w }
    }

    /// The same camera with `laser` plugged in.
    pub fn with_laser(self, laser: LaserLine) -> PhoneCamera {
        PhoneCamera { laser: Some(laser), ..self }
    }

    /// The same camera looking at `object` placed on the board.
    pub fn with_object(self, object: BoxObject) -> PhoneCamera {
        PhoneCamera { object: Some(object), ..self }
    }

    /// Where the ray `dir` meets the scene: the camera-frame point, and the
    /// board point (mm) when it is the board's printed face that it meets.
    fn trace(&self, pose: &Pose, dir: V3) -> Option<(V3, Option<V3>)> {
        let board = self.surface.intersect(pose, dir);
        let object = self.object.and_then(|o| o.intersect(pose, dir));
        match (board, object) {
            (Some((cam, _)), Some(hit)) if hit[2] < cam[2] => Some((hit, None)),
            (None, Some(hit)) => Some((hit, None)),
            (Some((cam, b)), _) => Some((cam, Some(b))),
            (None, None) => None,
        }
    }

    /// When the rows of a frame whose middle row is exposed around `t_ns`
    /// were taken, as the camera reports it with the frame.
    pub fn clock(&self, t_ns: i64) -> RowClock {
        let (exposure_ns, readout_ns) = ((self.exposure_s * 1e9) as i64, (self.readout_s * 1e9) as i64);
        RowClock { start_ns: t_ns - exposure_ns / 2 - readout_ns / 2, readout_ns, exposure_ns, height: self.k.height }
    }

    /// The frame whose middle row's exposure is centred on `t` (s), the
    /// phone at `pose_at(t)`; `seed` makes its noise.
    pub fn shoot(&self, pose_at: impl Fn(f64) -> Pose, t: f64, seed: u64) -> Yuv {
        let (w, h) = (self.k.width as usize, self.k.height as usize);
        // motion blur: the board's image averaged over the exposure, each
        // row later than the one above it
        let samples = self.exposure_samples(&pose_at(t - 0.5 * self.exposure_s), &pose_at(t + 0.5 * self.exposure_s));
        let mut sum = vec![0f32; w * h];
        let mut laser_sum = self.laser.map(|_| vec![0f32; w * h]);
        let mut depth = Vec::new();
        for i in 0..samples {
            let s = (i as f64 + 0.5) / samples as f64 - 0.5;
            let t_s = t + s * self.exposure_s;
            let traced = self.sample(|v| pose_at(t_s + (v / self.k.height - 0.5) * self.readout_s), i == samples / 2);
            if let Some(z) = traced.depth {
                depth = z;
            }
            for (acc, &g) in sum.iter_mut().zip(traced.board.data_typed::<u8>().unwrap()) {
                *acc += f32::from(g);
            }
            if let (Some(acc), Some(line)) = (laser_sum.as_mut(), traced.laser) {
                acc.iter_mut().zip(line).for_each(|(a, l)| *a += l);
            }
        }
        let mean: Vec<f32> = sum.iter().map(|v| v / samples as f32).collect();
        let raw = Mat::new_rows_cols_with_data(h as i32, w as i32, &mean).unwrap().try_clone().unwrap();
        let mut sharp = Mat::default();
        imgproc::gaussian_blur_def(&raw, &mut sharp, Size::new(0, 0), LENS_SIGMA).unwrap();
        // each pixel's defocus: the blur disc at its depth
        let blur: Vec<(usize, f64)> = depth
            .iter()
            .map(|&z| {
                let d = if z.is_finite() { self.lens.blur_px(self.k.fx, z) } else { 0.0 };
                let i = DISCS.iter().rposition(|&di| di <= d).unwrap_or(0).min(DISCS.len() - 2);
                (i, ((d - DISCS[i]) / (DISCS[i + 1] - DISCS[i])).clamp(0.0, 1.0))
            })
            .collect();
        // only the levels some pixel needs
        let top = blur.iter().map(|&(i, _)| i + 1).max().unwrap_or(1);
        let levels = defocus_levels(&sharp, top);
        // the laser line goes out of focus with the board it lies on
        let laser_levels = laser_sum.map(|acc| {
            let mean: Vec<f32> = acc.iter().map(|v| v / samples as f32).collect();
            let line = Mat::new_rows_cols_with_data(h as i32, w as i32, &mean).unwrap().try_clone().unwrap();
            let mut sharp = Mat::default();
            imgproc::gaussian_blur_def(&line, &mut sharp, Size::new(0, 0), LENS_SIGMA).unwrap();
            defocus_levels(&sharp, top)
        });
        let at_depth = |levels: &[Vec<f32>], j: usize| {
            let (i, u) = blur[j];
            f64::from(levels[i][j]) * (1.0 - u) + f64::from(levels[i + 1][j]) * u
        };
        let Light { black, white, vignette, gradient, noise } = self.light;
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let (cx, cy) = (self.k.cx, self.k.cy);
        let r_max2 = cx * cx + cy * cy;
        let mut exposed = vec![0f32; w * h];
        for row in 0..h {
            for col in 0..w {
                let j = row * w + col;
                let g = at_depth(&levels, j);
                // the board image is 0 (black) to 255 (white)
                let (dx, dy) = (col as f64 - cx, row as f64 - cy);
                let shade = (1.0 - vignette * (dx * dx + dy * dy) / r_max2) * (1.0 + gradient * (col as f64 / w as f64 - 0.5));
                exposed[j] = ((black + (white - black) * g / 255.0) * shade + noise * rng.gauss()) as f32;
            }
        }
        // the ISP sharpens what the sensor delivered, noise and all
        let exposed = Mat::new_rows_cols_with_data(h as i32, w as i32, &exposed).unwrap().try_clone().unwrap();
        let mut soft = Mat::default();
        imgproc::gaussian_blur_def(&exposed, &mut soft, Size::new(0, 0), SHARPEN_SIGMA).unwrap();
        let grey: Vec<f64> = exposed
            .data_typed::<f32>()
            .unwrap()
            .iter()
            .zip(soft.data_typed::<f32>().unwrap())
            .map(|(&v, &s)| (f64::from(v) + SHARPEN * f64::from(v - s)).clamp(0.0, 255.0))
            .collect();
        let Some(laser_levels) = laser_levels else {
            let y = grey.iter().map(|g| g.round() as u8).collect();
            let c = vec![128u8; (w / 2) * (h / 2)];
            return Yuv { w, h, y, u: c.clone(), v: c };
        };
        // the laser's red light over the printed grey, as the sensor sees it
        let rgb: Vec<u8> = grey
            .iter()
            .enumerate()
            .flat_map(|(j, &g)| {
                let l = at_depth(&laser_levels, j).clamp(0.0, 1.0);
                LASER_RGB.map(|c| (g * (1.0 - (1.0 - UNDER_LASER) * l) + c * l).round().clamp(0.0, 255.0) as u8)
            })
            .collect();
        Yuv::from_rgb(&rgb, w, h)
    }

    /// Instants to sample an exposure from pose `a` to pose `b` at: one per
    /// [`BLUR_STEP_PX`] that the board moves in the picture (at its middle
    /// and corners), so a still phone costs one and a sweep is smooth.
    fn exposure_samples(&self, a: &Pose, b: &Pose) -> usize {
        let (w, h) = (self.k.width, self.k.height);
        let moved = [(0.5 * w, 0.5 * h), (0.0, 0.0), (w, 0.0), (0.0, h), (w, h)]
            .into_iter()
            .filter_map(|(u, v)| {
                let (_, board) = self.surface.intersect(a, self.k.ray(u, v))?;
                let p = self.k.project(b.to_cam(board))?;
                Some((p[0] - u).hypot(p[1] - v))
            })
            .fold(0.0, f64::max);
        ((moved / BLUR_STEP_PX).ceil() as usize).clamp(1, MAX_EXPOSURE_SAMPLES)
    }

    /// The board's image through the true camera model (its rays, so the
    /// lens's distortion), the phone at `pose_at(v)` while the row at image
    /// height `v` is exposed, and with `depth`, each pixel's depth along
    /// the optical axis (mm; infinite off the board). With a laser, also
    /// how bright its line is at each pixel.
    ///
    /// The board is traced at the [`GRID`] points and interpolated between
    /// them: the board coordinates a pixel sees change smoothly, so this
    /// differs from tracing every pixel by far less than the corner
    /// detector's precision.
    fn sample(&self, pose_at: impl Fn(f64) -> Pose, depth: bool) -> Traced {
        let (w, h) = (self.k.width as usize, self.k.height as usize);
        let s = f64::from(self.renderer.width_px) / self.renderer.spec.width_mm();
        let gw = self.grid_w;
        let row_poses: Vec<Pose> = (0..self.rays.len() / gw).map(|r| pose_at((r * GRID) as f64)).collect();
        // board pixel (x, y), depth and laser brightness at each grid point; NaN where the ray misses
        let traced: Vec<[f64; 4]> = self
            .rays
            .iter()
            .enumerate()
            .map(|(i, &ray)| match self.trace(&row_poses[i / gw], ray) {
                Some((cam, board)) => {
                    // the object shows no print: its pixels take the table's grey
                    let [bx, by] = board.map_or([f64::NAN; 2], |b| [b[0] * s, b[1] * s]);
                    [bx, by, cam[2], self.laser.map_or(0.0, |l| l.intensity(cam))]
                }
                None => [f64::NAN; 4],
            })
            .collect();
        let mut map_x = Mat::new_rows_cols_with_default(h as i32, w as i32, core::CV_32FC1, Scalar::all(-1.0)).unwrap();
        let mut map_y = map_x.clone();
        let mut z = depth.then(|| vec![f64::INFINITY; w * h]);
        let mut laser = self.laser.map(|_| vec![0f32; w * h]);
        {
            let mx = map_x.data_typed_mut::<f32>().unwrap();
            let my = map_y.data_typed_mut::<f32>().unwrap();
            for row in 0..h {
                let (gr, fy) = (row / GRID, (row % GRID) as f64 / GRID as f64);
                for col in 0..w {
                    let (gc, fx) = (col / GRID, (col % GRID) as f64 / GRID as f64);
                    let i = gr * gw + gc;
                    let (a, b, c, d) = (traced[i], traced[i + 1], traced[i + gw], traced[i + gw + 1]);
                    let lerp = |k: usize| (a[k] * (1.0 - fx) + b[k] * fx) * (1.0 - fy) + (c[k] * (1.0 - fx) + d[k] * fx) * fy;
                    let depth_here = lerp(2);
                    if depth_here.is_nan() {
                        continue;
                    }
                    let j = row * w + col;
                    let (bx, by) = (lerp(0), lerp(1));
                    if bx.is_finite() && by.is_finite() {
                        mx[j] = bx as f32;
                        my[j] = by as f32;
                    }
                    if let Some(z) = z.as_mut() {
                        z[j] = depth_here;
                    }
                    if let Some(laser) = laser.as_mut() {
                        laser[j] = lerp(3) as f32;
                    }
                }
            }
        }
        let mut img = Mat::default();
        // off the board: the table, a mid grey
        imgproc::remap(
            &self.renderer.board_img,
            &mut img,
            &map_x,
            &map_y,
            imgproc::INTER_LINEAR,
            core::BORDER_CONSTANT,
            Scalar::all(140.0),
        )
        .unwrap();
        Traced { board: img, depth: z, laser }
    }
}

/// One instant of an exposure, traced: the board's grey image, each
/// pixel's depth when asked for, and the laser line's brightness 0–1 when
/// the laser is on.
struct Traced {
    board: Mat,
    depth: Option<Vec<f64>>,
    laser: Option<Vec<f32>>,
}

/// `sharp` defocused by each of [`DISCS`] up to index `top`.
fn defocus_levels(sharp: &Mat, top: usize) -> Vec<Vec<f32>> {
    DISCS[..=top]
        .iter()
        .map(|&d| {
            if d == 0.0 {
                return sharp.data_typed::<f32>().unwrap().to_vec();
            }
            defocus(sharp, d).data_typed::<f32>().unwrap().to_vec()
        })
        .collect()
}

/// `img` blurred by a disc of diameter `d` px. A wide disc leaves no fine
/// detail, so it is applied at a reduced scale and scaled back: the same
/// image at a fraction of the cost.
fn defocus(img: &Mat, d: f64) -> Mat {
    let shrink = if d < 6.0 {
        1
    } else if d < 12.0 {
        2
    } else {
        4
    };
    if shrink == 1 {
        let mut out = Mat::default();
        imgproc::filter_2d_def(img, &mut out, -1, &disc(d)).unwrap();
        return out;
    }
    let size = img.size().unwrap();
    let (mut small, mut blurred, mut out) = (Mat::default(), Mat::default(), Mat::default());
    let f = 1.0 / f64::from(shrink);
    imgproc::resize(img, &mut small, Size::new(0, 0), f, f, imgproc::INTER_AREA).unwrap();
    imgproc::filter_2d_def(&small, &mut blurred, -1, &disc(d * f)).unwrap();
    imgproc::resize(&blurred, &mut out, size, 0.0, 0.0, imgproc::INTER_LINEAR).unwrap();
    out
}

/// A normalised uniform disc of diameter `d` px, its edge pixels weighted
/// by how much of them the disc covers (defocus through a round aperture).
fn disc(d: f64) -> Mat {
    let r = 0.5 * d;
    let n = 2 * (r.ceil() as i32) + 1;
    let c = f64::from(n / 2);
    const SUB: i32 = 4;
    let mut k = Mat::new_rows_cols_with_default(n, n, core::CV_32FC1, Scalar::all(0.0)).unwrap();
    let mut total = 0.0;
    for y in 0..n {
        for x in 0..n {
            let inside = (0..SUB * SUB)
                .filter(|&i| {
                    let dx = f64::from(x) - c + (f64::from(i % SUB) + 0.5) / f64::from(SUB) - 0.5;
                    let dy = f64::from(y) - c + (f64::from(i / SUB) + 0.5) / f64::from(SUB) - 0.5;
                    dx * dx + dy * dy <= r * r
                })
                .count();
            let v = inside as f64 / f64::from(SUB * SUB);
            *k.at_2d_mut::<f32>(y, x).unwrap() = v as f32;
            total += v;
        }
    }
    let mut out = Mat::default();
    k.convert_to(&mut out, -1, 1.0 / total, 0.0).unwrap();
    out
}

/// A small deterministic random source (PCG-like LCG), so a test's frames
/// are the same on every run.
struct Rng(u64);

impl Rng {
    fn uniform(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    /// A standard normal sample (sum of four uniforms, close enough for noise).
    fn gauss(&mut self) -> f64 {
        ((0..4).map(|_| self.uniform()).sum::<f64>() - 2.0) * 3f64.sqrt()
    }
}

/// The phone's gyroscope: its axes turned against the camera's as on a
/// phone (Android's sensor frame against the camera's), a small constant
/// bias and white noise, sampled at 200 Hz on the camera's clock.
pub(super) struct Gyro {
    /// IMU→camera rotation: `rate_cam = cam_from_imu · rate_imu`.
    pub cam_from_imu: M3,
    bias: V3,
    noise: f64,
    /// Next sample (s).
    next_s: f64,
    rng: u64,
}

impl Gyro {
    const RATE_HZ: f64 = 200.0;

    /// A phone's back camera held in portrait: image right is the device's
    /// down, image down its left, the view axis out of its back.
    pub fn phone(start_s: f64) -> Gyro {
        Gyro {
            cam_from_imu: [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
            // 0.2 °/s of residual bias, 0.06 °/s of noise per sample
            bias: [0.0035, -0.002, 0.003],
            noise: 0.001,
            next_s: start_s,
            rng: 0x9e37_79b9_7f4a_7c15,
        }
    }

    /// The `cam_from_imu` setting for the engine, as the app reports it.
    pub fn mount_json(&self) -> String {
        format!(r#","cam_from_imu":{:?}"#, self.cam_from_imu)
    }

    /// The samples up to `until_s`, of a camera at `pose_at(t)` (board →
    /// camera); `t0_ns` is the camera clock at 0 s.
    pub fn samples(&mut self, pose_at: impl Fn(f64) -> Pose, until_s: f64, t0_ns: i64) -> Vec<GyroSample> {
        let mut out = Vec::new();
        while self.next_s <= until_s {
            let (t, h) = (self.next_s, 1e-4);
            // R(t + h) = exp(−ω·h)·R(t), ω in the camera frame
            let turn = mat_mul(&pose_at(t + 0.5 * h).r, &transpose(&pose_at(t - 0.5 * h).r));
            let rate_cam = scale(rotation_vector(&turn), -1.0 / h);
            let noise = [self.gauss(), self.gauss(), self.gauss()];
            let rate = add(add(mat_t_vec(&self.cam_from_imu, rate_cam), self.bias), scale(noise, self.noise));
            out.push(GyroSample { t_ns: t0_ns + (t * 1e9) as i64, rate });
            self.next_s += 1.0 / Self::RATE_HZ;
        }
        out
    }

    fn gauss(&mut self) -> f64 {
        let mut uniform = || {
            self.rng = self.rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((self.rng >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        let (a, b) = (uniform(), uniform());
        (-2.0 * a.ln()).sqrt() * (std::f64::consts::TAU * b).cos()
    }
}
