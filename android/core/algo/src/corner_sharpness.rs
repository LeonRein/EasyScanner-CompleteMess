//! How sharp a chessboard corner is in the image, on its own.
//!
//! With the focus locked close to the board, a tilted phone sees only a
//! strip of the board in focus: the rest is blurred by the depth of field,
//! and its corners are located less precisely. Each corner's sharpness is
//! measured where it lies, so a calibration can take the sharp strip of a
//! tilted view and leave the rest.
//!
//! The measure is the width of the corner's edges: across a step from dark
//! to light of contrast `C` blurred by a Gaussian of `σ`, the steepest
//! central difference (half the change over two pixels) is
//! `G = C/2 · erf(1 / (σ√2))`, so `σ` follows from the window's contrast
//! and its steepest gradient. The steepest gradient is read along the
//! edges, as the median of the strongest gradients in the window, as many
//! as two edges crossing it have pixels: a single maximum would be raised
//! by sensor noise. It is in pixels and does not depend on the square size,
//! the lighting or how much of the picture the board fills, unlike a whole
//! frame's sharpness score.

/// Half the side of the square window measured around a corner (px). The
/// window must hold the corner's edges as they reach full contrast, but no
/// other feature: the white border around a marker is wider than this from
/// any distance the board is detected at.
pub const WINDOW_RADIUS: usize = 8;

/// Corners with edges wider than this (Gaussian σ, px of the analysis
/// frame) are too blurred to calibrate with.
pub const MAX_SHARP_SIGMA_PX: f32 = 2.0;

/// The edge width σ (px) of the corner at `at` in a grey image of `wh`
/// pixels, rows `stride` bytes apart; `None` when its window leaves the
/// image or holds no contrast.
pub fn edge_sigma(gray: &[u8], stride: usize, wh: (usize, usize), at: [f32; 2]) -> Option<f32> {
    const R: usize = WINDOW_RADIUS;
    let (x0, y0) = (at[0].round() as isize, at[1].round() as isize);
    let r = R as isize;
    // one pixel more on every side for the central differences
    if x0 - r - 1 < 0 || y0 - r - 1 < 0 || x0 + r + 1 >= wh.0 as isize || y0 + r + 1 >= wh.1 as isize {
        return None;
    }
    let px = |x: isize, y: isize| f32::from(gray[y as usize * stride + x as usize]);
    let mut values = Vec::with_capacity((2 * R + 1) * (2 * R + 1));
    let mut gradients = Vec::with_capacity(values.capacity());
    for y in y0 - r..=y0 + r {
        for x in x0 - r..=x0 + r {
            values.push(px(x, y));
            let gx = 0.5 * (px(x + 1, y) - px(x - 1, y));
            let gy = 0.5 * (px(x, y + 1) - px(x, y - 1));
            gradients.push(gx.hypot(gy));
        }
    }
    values.sort_by(f32::total_cmp);
    gradients.sort_by(f32::total_cmp);
    // the pixels of the two edges through the corner: 2 × (2R + 1)
    let along_edges = &gradients[gradients.len() - 2 * (2 * R + 1)..];
    let steepest = along_edges[along_edges.len() / 2];
    // the darkest and brightest 5 % stand for black and white: noise and a
    // stray pixel do not set the contrast
    let n = values.len();
    let contrast = values[n - 1 - n / 20] - values[n / 20];
    if contrast < 20.0 || steepest <= 0.0 {
        return None;
    }
    // a step sharper than the pixels themselves reads as σ ≈ 0.3
    let rise = (2.0 * steepest / contrast).min(0.999);
    Some(1.0 / (std::f32::consts::SQRT_2 * erf_inv(rise)))
}

/// The error function (Abramowitz and Stegun 7.1.26, |error| < 1.5e-7).
fn erf(x: f32) -> f32 {
    let t = 1.0 / (1.0 + 0.327_591_1 * x.abs());
    let y = 1.0 - (((((1.061_405_4 * t - 1.453_152) * t) + 1.421_413_7) * t - 0.284_496_7) * t + 0.254_829_6) * t * (-x * x).exp();
    y.copysign(x)
}

/// The inverse of [`erf`] on (0, 1), by Newton's method.
fn erf_inv(y: f32) -> f32 {
    let mut x = 0.5f32;
    for _ in 0..30 {
        let slope = 2.0 / std::f32::consts::PI.sqrt() * (-x * x).exp();
        let step = (erf(x) - y) / slope;
        x -= step;
        if step.abs() < 1e-6 {
            break;
        }
    }
    x
}

/// Whether a corner of edge width `sigma` is sharp enough to calibrate with.
pub fn is_sharp(sigma: Option<f32>) -> bool {
    sigma.is_some_and(|s| s <= MAX_SHARP_SIGMA_PX)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A chessboard corner at (`cx`, `cy`) blurred by a Gaussian of `sigma`.
    fn corner(w: usize, h: usize, cx: f32, cy: f32, sigma: f32) -> Vec<u8> {
        let step = |d: f32| 0.5 * (1.0 + erf(d / (sigma * std::f32::consts::SQRT_2)));
        let mut img = vec![0u8; w * h];
        for y in 0..h {
            for x in 0..w {
                let (sx, sy) = (step(x as f32 - cx), step(y as f32 - cy));
                // white where exactly one of the two steps is up
                let white = sx * (1.0 - sy) + sy * (1.0 - sx);
                img[y * w + x] = (30.0 + 190.0 * white).round() as u8;
            }
        }
        img
    }

    #[test]
    fn the_edge_width_is_the_blur_whatever_the_contrast() {
        for sigma in [0.8f32, 1.2, 2.0, 3.0] {
            let img = corner(64, 64, 31.3, 32.6, sigma);
            let s = edge_sigma(&img, 64, (64, 64), [31.3, 32.6]).unwrap();
            assert!((s - sigma).abs() < 0.1 * sigma + 0.1, "blur {sigma}: measured {s}");
        }
        let dim: Vec<u8> = corner(64, 64, 32.0, 32.0, 1.5).iter().map(|&v| v / 3 + 60).collect();
        let s = edge_sigma(&dim, 64, (64, 64), [32.0, 32.0]).unwrap();
        assert!((s - 1.5).abs() < 0.3, "low contrast: {s}");
    }

    #[test]
    fn sensor_noise_does_not_make_a_blurred_corner_look_sharp() {
        let mut state = 7u64;
        for sigma in [1.0f32, 2.0, 2.5] {
            let noisy: Vec<u8> = corner(64, 64, 32.3, 31.6, sigma)
                .iter()
                .map(|&v| {
                    state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                    let noise = ((state >> 59) as i32 - 16) / 3; // −5..5, as a phone's grey levels
                    (i32::from(v) + noise).clamp(0, 255) as u8
                })
                .collect();
            let s = edge_sigma(&noisy, 64, (64, 64), [32.3, 31.6]).unwrap();
            assert!((s - sigma).abs() < 0.15 * sigma + 0.1, "blur {sigma} with noise: measured {s}");
        }
    }

    #[test]
    fn sharp_corners_pass_and_blurred_ones_do_not() {
        let sharp = corner(64, 64, 32.0, 32.0, 1.0);
        let blurred = corner(64, 64, 32.0, 32.0, 3.5);
        assert!(is_sharp(edge_sigma(&sharp, 64, (64, 64), [32.0, 32.0])));
        assert!(!is_sharp(edge_sigma(&blurred, 64, (64, 64), [32.0, 32.0])));
    }

    #[test]
    fn a_window_off_the_image_or_without_contrast_has_no_width() {
        let img = corner(64, 64, 32.0, 32.0, 1.0);
        assert_eq!(edge_sigma(&img, 64, (64, 64), [4.0, 32.0]), None);
        assert_eq!(edge_sigma(&vec![128u8; 64 * 64], 64, (64, 64), [32.0, 32.0]), None);
        assert!(!is_sharp(None));
    }
}
