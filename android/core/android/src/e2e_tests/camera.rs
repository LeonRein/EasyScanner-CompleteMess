//! A phone camera for the end-to-end tests: frames of the board as the
//! analysis stream delivers them, with what a real camera does to them.
//!
//! - the lens's distortion (the rays of the true camera model);
//! - the depth of field at a locked focus, per pixel from the depth of the
//!   board point it sees;
//! - motion blur: the board averaged over the exposure while the phone
//!   moves;
//! - uneven light (vignetting and a gradient across the table), a printed
//!   black that is not black, and sensor noise.

use opencv::core::{self, Mat, Scalar, Size};
use opencv::imgproc;
use opencv::prelude::*;
use scan_algo::board_surface::BoardSurface;
use scan_algo::config::BoardSpec;
use scan_algo::geom::{Intrinsics, Pose};

use super::{BOARD_PX, Renderer, Yuv};

/// The A2 preset the app offers, as Leon printed it.
pub(super) const A2: BoardSpec = BoardSpec { squares_x: 8, squares_y: 10, square_mm: 45.0, marker_mm: 33.3, dict: 5 };

/// A phone's main camera at the 1280×960 analysis size: ~68° across, with
/// the mild barrel distortion of a phone lens left after the ISP.
pub(super) fn phone_k() -> Intrinsics {
    Intrinsics { fx: 950.0, fy: 950.0, cx: 641.3, cy: 476.8, dist: [0.06, -0.12, 0.0, 0.0, 0.0], width: 1280.0, height: 960.0 }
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
    /// Sensor noise after the ISP's denoising (grey levels, 1 σ).
    pub noise: f64,
}

impl Light {
    /// A room lit from one side, indoors.
    pub const ROOM: Light = Light { black: 38.0, white: 205.0, vignette: 0.25, gradient: 0.2, noise: 2.5 };
}

/// A phone camera taking the analysis frames.
pub(super) struct PhoneCamera {
    pub k: Intrinsics,
    pub lens: Lens,
    /// Exposure time (s): the phone moves this long while a frame is taken.
    pub exposure_s: f64,
    pub light: Light,
    /// The board as it lies on the table.
    pub surface: BoardSurface,
    renderer: Renderer,
    /// The true camera's rays at every [`GRID`]-th pixel, a row longer and
    /// a column wider than the frame so every pixel lies inside a cell.
    rays: Vec<[f64; 3]>,
    grid_w: usize,
}

/// Pixels between the points the board is traced at; the board's image
/// coordinates are smooth, so the pixels between are interpolated.
const GRID: usize = 4;

/// The blur levels the depths are interpolated between (Gaussian σ, px).
const SIGMAS: [f64; 9] = [0.8, 1.2, 1.7, 2.4, 3.2, 4.2, 5.5, 7.0, 9.0];
/// Instants the exposure is sampled at for the motion blur.
const EXPOSURE_SAMPLES: usize = 3;

impl PhoneCamera {
    pub fn new(spec: BoardSpec, k: Intrinsics, lens: Lens, exposure_s: f64, light: Light, surface: BoardSurface) -> PhoneCamera {
        let (grid_w, grid_h) = (k.width as usize / GRID + 2, k.height as usize / GRID + 2);
        let rays = (0..grid_h).flat_map(|r| (0..grid_w).map(move |c| k.ray((c * GRID) as f64, (r * GRID) as f64))).collect();
        PhoneCamera { k, lens, exposure_s, light, surface, renderer: Renderer::for_board(spec), rays, grid_w }
    }

    /// The frame whose exposure is centred on `t` (s), the phone at
    /// `pose_at(t)`; `seed` makes its noise.
    pub fn shoot(&self, pose_at: impl Fn(f64) -> Pose, t: f64, seed: u64) -> Yuv {
        let (w, h) = (self.k.width as usize, self.k.height as usize);
        // motion blur: the board's image averaged over the exposure
        let mut sum = vec![0f32; w * h];
        let mut depth = Vec::new();
        for i in 0..EXPOSURE_SAMPLES {
            let s = (i as f64 + 0.5) / EXPOSURE_SAMPLES as f64 - 0.5;
            let pose = pose_at(t + s * self.exposure_s);
            let (img, z) = self.sample(&pose, i == EXPOSURE_SAMPLES / 2);
            if let Some(z) = z {
                depth = z;
            }
            for (acc, &g) in sum.iter_mut().zip(img.data_typed::<u8>().unwrap()) {
                *acc += f32::from(g);
            }
        }
        let mean: Vec<f32> = sum.iter().map(|v| v / EXPOSURE_SAMPLES as f32).collect();
        let src = Mat::new_rows_cols_with_data(h as i32, w as i32, &mean).unwrap().try_clone().unwrap();
        // each pixel's blur: a uniform disc of diameter b has σ = b / 4, on top of the lens's own
        let blur: Vec<(usize, f64)> = depth
            .iter()
            .map(|&z| {
                let sigma =
                    if z.is_finite() { (SIGMAS[0].powi(2) + (self.lens.blur_px(self.k.fx, z) / 4.0).powi(2)).sqrt() } else { SIGMAS[0] };
                let i = SIGMAS.iter().rposition(|&s| s <= sigma).unwrap_or(0).min(SIGMAS.len() - 2);
                (i, ((sigma - SIGMAS[i]) / (SIGMAS[i + 1] - SIGMAS[i])).clamp(0.0, 1.0))
            })
            .collect();
        // only the levels some pixel needs
        let top = blur.iter().map(|&(i, _)| i + 1).max().unwrap_or(1);
        let levels: Vec<Vec<f32>> = SIGMAS[..=top]
            .iter()
            .map(|&sg| {
                let mut b = Mat::default();
                imgproc::gaussian_blur_def(&src, &mut b, Size::new(0, 0), sg).unwrap();
                b.data_typed::<f32>().unwrap().to_vec()
            })
            .collect();
        let Light { black, white, vignette, gradient, noise } = self.light;
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let (cx, cy) = (self.k.cx, self.k.cy);
        let r_max2 = cx * cx + cy * cy;
        let mut y = vec![0u8; w * h];
        for row in 0..h {
            for col in 0..w {
                let j = row * w + col;
                let (i, u) = blur[j];
                let g = f64::from(levels[i][j]) * (1.0 - u) + f64::from(levels[i + 1][j]) * u;
                // the board image is 0 (black) to 255 (white)
                let (dx, dy) = (col as f64 - cx, row as f64 - cy);
                let shade = (1.0 - vignette * (dx * dx + dy * dy) / r_max2) * (1.0 + gradient * (col as f64 / w as f64 - 0.5));
                let v = (black + (white - black) * g / 255.0) * shade + noise * rng.gauss();
                y[j] = v.round().clamp(0.0, 255.0) as u8;
            }
        }
        let c = vec![128u8; (w / 2) * (h / 2)];
        Yuv { w, h, y, u: c.clone(), v: c }
    }

    /// The board's image at `pose` through the true camera model (its
    /// rays, so the lens's distortion), and with `depth`, each pixel's
    /// depth along the optical axis (mm; infinite off the board).
    ///
    /// The board is traced at the [`GRID`] points and interpolated between
    /// them: the board coordinates a pixel sees change smoothly, so this
    /// differs from tracing every pixel by far less than the corner
    /// detector's precision.
    fn sample(&self, pose: &Pose, depth: bool) -> (Mat, Option<Vec<f64>>) {
        let (w, h) = (self.k.width as usize, self.k.height as usize);
        let s = f64::from(BOARD_PX) / self.renderer.spec.width_mm();
        // board pixel (x, y) and depth at each grid point; NaN where the ray misses
        let traced: Vec<[f64; 3]> = self
            .rays
            .iter()
            .map(|&ray| match self.surface.intersect(pose, ray) {
                Some((cam, b)) => [b[0] * s, b[1] * s, cam[2]],
                None => [f64::NAN; 3],
            })
            .collect();
        let mut map_x = Mat::new_rows_cols_with_default(h as i32, w as i32, core::CV_32FC1, Scalar::all(-1.0)).unwrap();
        let mut map_y = map_x.clone();
        let mut z = depth.then(|| vec![f64::INFINITY; w * h]);
        {
            let mx = map_x.data_typed_mut::<f32>().unwrap();
            let my = map_y.data_typed_mut::<f32>().unwrap();
            let gw = self.grid_w;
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
                    mx[j] = lerp(0) as f32;
                    my[j] = lerp(1) as f32;
                    if let Some(z) = z.as_mut() {
                        z[j] = depth_here;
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
        (img, z)
    }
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
