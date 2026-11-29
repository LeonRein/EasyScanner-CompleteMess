//! Laser-stripe detection straight from the camera's YUV_420_888 planes.
//!
//! Port of the desktop prototype's `detect_laser`: score saturated, bright pixels of the
//! laser HUE (not channel dominance, which collapses when the laser
//! oversaturates to magenta or lands on a coloured object), take the response
//! PEAK per scan line with a windowed sub-pixel centroid, and keep only long
//! continuous CHAINS of peaks, tried along both scan axes.
//!
//! The response is computed per pixel from YUV without a colour-space
//! conversion pass: with `R,G,B = Y + a(Cb, Cr)`, the HSV product `S·V/255`
//! the desktop prototype used is exactly the chroma `max − min` of the clamped RGB, and
//! the hue test reduces to integer comparisons. Only rows/columns inside the
//! region of interest are touched, and row bands run in parallel.
//!
//! That response is (up to clamping) a function of chroma alone, and chroma is
//! subsampled 2x2. Sampling it nearest-neighbour would quantise the stripe
//! centroid to 2-px blocks, so chroma is upsampled with libjpeg's "fancy"
//! triangle filter (centred siting, weights 9/3/3/1) — the same smooth profile
//! the desktop prototype got from its JPEG decoder.

use rayon::prelude::*;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LaserColor {
    /// Red, also oversaturated pink / magenta.
    Red,
    Green,
    /// Run both and keep whichever finds the longer stripe.
    Auto,
}

/// Detection tuning, in the desktop prototype's units. The pixel tolerances (peak
/// window, chain gaps) were tuned on a 1920-px-long frame and are scaled to
/// the actual frame by [`LaserDetector::detect`].
#[derive(Clone, Copy, Debug)]
pub struct LaserParams {
    pub color: LaserColor,
    /// Response floor (lower = more sensitive, for a dim laser).
    pub thresh: u8,
    /// Minimum HSV saturation of a laser pixel.
    pub min_sat: u8,
    /// Minimum summed response in a scan line's peak window.
    pub min_mass: f32,
    pub min_points: usize,
    pub max_points: usize,
    /// Adaptive threshold as a fraction of the frame's response peak, and
    /// of its strongest ridge for a scan line's stripe candidate.
    pub frac: f32,
}

impl Default for LaserParams {
    fn default() -> Self {
        Self { color: LaserColor::Red, thresh: 12, min_sat: 40, min_mass: 50.0, min_points: 10, max_points: 400, frac: 0.4 }
    }
}

/// The geometry of a YUV_420_888 image as Camera2's `Image` exposes it: a
/// full-size luma plane and two half-size chroma planes with a shared row
/// stride and a pixel stride of 1 (planar) or 2 (semi-planar NV12/NV21).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct YuvLayout {
    pub width: usize,
    pub height: usize,
    pub y_stride: usize,
    pub uv_stride: usize,
    pub uv_pixel_stride: usize,
}

impl YuvLayout {
    /// Smallest frame the detector and the board tracker work on.
    pub const MIN_SIDE: usize = 16;

    /// Tightly packed planar I420: no row padding, chroma pixel stride 1.
    pub fn packed_planar(width: usize, height: usize) -> Self {
        Self { width, height, y_stride: width, uv_stride: width / 2, uv_pixel_stride: 1 }
    }

    /// Bytes the luma plane must hold: the last row needs only `width`.
    fn y_len(&self) -> Option<usize> {
        (self.height - 1).checked_mul(self.y_stride)?.checked_add(self.width)
    }

    /// Bytes each chroma plane must hold. A semi-planar plane may stop one
    /// byte short of a full row, so the last sample is the bound.
    fn uv_len(&self) -> Option<usize> {
        let last_row = (self.height / 2 - 1).checked_mul(self.uv_stride)?;
        let last_col = (self.width / 2 - 1).checked_mul(self.uv_pixel_stride)?;
        last_row.checked_add(last_col)?.checked_add(1)
    }

    fn check(&self) -> Result<(), FrameError> {
        let bad = |why| Err(FrameError::Geometry { layout: *self, why });
        if self.width < Self::MIN_SIDE || self.height < Self::MIN_SIDE {
            return bad("smaller than 16 px");
        }
        if !self.width.is_multiple_of(2) || !self.height.is_multiple_of(2) {
            return bad("odd size (4:2:0 chroma needs even sides)");
        }
        if i32::try_from(self.width).is_err() || i32::try_from(self.height).is_err() {
            return bad("too large");
        }
        if self.y_stride < self.width {
            return bad("luma stride shorter than a row");
        }
        if !(1..=2).contains(&self.uv_pixel_stride) {
            return bad("chroma pixel stride is not 1 or 2");
        }
        if self.uv_stride < (self.width / 2 - 1) * self.uv_pixel_stride + 1 {
            return bad("chroma stride shorter than a row");
        }
        Ok(())
    }
}

/// Which plane of a [`YuvFrame`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Plane {
    Y,
    U,
    V,
}

/// Why a [`YuvFrame`] could not be built.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FrameError {
    /// The layout itself is unusable.
    Geometry { layout: YuvLayout, why: &'static str },
    /// A plane holds fewer bytes than the layout addresses (`need` is `None`
    /// when that size does not even fit in `usize`).
    PlaneTooShort { plane: Plane, len: usize, need: Option<usize> },
}

impl std::fmt::Display for FrameError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FrameError::Geometry { layout: l, why } => write!(
                f,
                "bad frame geometry {}x{} (stride {}, chroma stride {}, pixel stride {}): {why}",
                l.width, l.height, l.y_stride, l.uv_stride, l.uv_pixel_stride
            ),
            FrameError::PlaneTooShort { plane, len, need: Some(need) } => {
                write!(f, "{plane:?} plane holds {len} bytes, its geometry needs {need}")
            }
            FrameError::PlaneTooShort { plane, len, need: None } => {
                write!(f, "{plane:?} plane holds {len} bytes, its geometry overflows")
            }
        }
    }
}

impl std::error::Error for FrameError {}

/// A borrowed YUV_420_888 image whose planes are known to cover its
/// [`YuvLayout`]: every pixel `(x, y)` with `x < width`, `y < height` can be
/// read from all three planes. [`YuvFrame::new`] is the only way to build
/// one, so code reading the planes (including OpenCV through a raw pointer)
/// may rely on it.
#[derive(Clone, Copy)]
pub struct YuvFrame<'a> {
    layout: YuvLayout,
    y: &'a [u8],
    u: &'a [u8],
    v: &'a [u8],
}

impl<'a> YuvFrame<'a> {
    /// Check the layout and that each plane is long enough for it.
    pub fn new(layout: YuvLayout, y: &'a [u8], u: &'a [u8], v: &'a [u8]) -> Result<Self, FrameError> {
        layout.check()?;
        let fits = |plane, buf: &[u8], need: Option<usize>| match need {
            Some(n) if buf.len() >= n => Ok(()),
            _ => Err(FrameError::PlaneTooShort { plane, len: buf.len(), need }),
        };
        fits(Plane::Y, y, layout.y_len())?;
        fits(Plane::U, u, layout.uv_len())?;
        fits(Plane::V, v, layout.uv_len())?;
        Ok(Self { layout, y, u, v })
    }

    pub fn layout(&self) -> &YuvLayout {
        &self.layout
    }

    pub fn width(&self) -> usize {
        self.layout.width
    }

    pub fn height(&self) -> usize {
        self.layout.height
    }

    /// The luma plane: `height` rows `y_stride` bytes apart, the last one
    /// possibly cut right after `width` bytes.
    pub fn luma(&self) -> &'a [u8] {
        self.y
    }

    pub fn y_stride(&self) -> usize {
        self.layout.y_stride
    }

    /// Bytes of the frame as packed planar I420 (see [`Self::write_packed_planar`]).
    pub fn packed_planar_len(&self) -> usize {
        let (w, h) = (self.layout.width, self.layout.height);
        w * h + 2 * (w / 2) * (h / 2)
    }

    /// Copy the frame into `out` as packed planar I420 (luma rows, then
    /// the U plane, then the V plane, no padding): the same pixels whatever
    /// row and pixel strides the camera used. `out` is replaced.
    pub fn write_packed_planar(&self, out: &mut Vec<u8>) {
        let l = &self.layout;
        out.clear();
        out.reserve(self.packed_planar_len());
        for row in self.y.chunks(l.y_stride).take(l.height) {
            out.extend_from_slice(&row[..l.width]);
        }
        for plane in [self.u, self.v] {
            for y in 0..l.height / 2 {
                let row = y * l.uv_stride;
                out.extend((0..l.width / 2).map(|x| plane[row + x * l.uv_pixel_stride]));
            }
        }
    }

    /// A frame over packed planar I420 bytes (as [`Self::write_packed_planar`] writes them).
    pub fn from_packed_planar(width: usize, height: usize, bytes: &'a [u8]) -> Result<Self, FrameError> {
        let layout = YuvLayout::packed_planar(width, height);
        let (y_len, uv_len) = (width * height, (width / 2) * (height / 2));
        let (y, rest) = bytes.split_at(y_len.min(bytes.len()));
        let (u, v) = rest.split_at(uv_len.min(rest.len()));
        Self::new(layout, y, u, v)
    }

    /// Full-range BT.601 (JFIF) RGB of one pixel. Coordinates past the
    /// frame's edge read its border pixel.
    pub fn rgb_at(&self, x: usize, y: usize) -> [u8; 3] {
        let l = &self.layout;
        let (x, y) = (x.min(l.width - 1), y.min(l.height - 1));
        let yv = self.y[y * l.y_stride + x] as i32;
        let ci = (y >> 1) * l.uv_stride + (x >> 1) * l.uv_pixel_stride;
        let (ar, ag, ab) = chroma_offsets(self.u[ci], self.v[ci]);
        [(yv + ar).clamp(0, 255) as u8, (yv + ag).clamp(0, 255) as u8, (yv + ab).clamp(0, 255) as u8]
    }
}

impl YuvFrame<'_> {
    /// A copy of this frame that owns its planes.
    pub fn to_image(&self) -> YuvImage {
        let l = &self.layout;
        let mut y = Vec::with_capacity(l.width * l.height);
        for row in 0..l.height {
            y.extend_from_slice(&self.y[row * l.y_stride..row * l.y_stride + l.width]);
        }
        let (cw, ch) = (l.width / 2, l.height / 2);
        let chroma = |plane: &[u8]| -> Vec<u8> {
            (0..ch).flat_map(|row| (0..cw).map(move |col| plane[row * l.uv_stride + col * l.uv_pixel_stride])).collect()
        };
        YuvImage { layout: YuvLayout::packed_planar(l.width, l.height), y, u: chroma(self.u), v: chroma(self.v) }
    }

    /// This frame scaled to `width`×`height` (even, at least
    /// [`YuvLayout::MIN_SIDE`]): luma bilinear, chroma nearest. For timing
    /// the detectors at another size on a real picture, not for measuring.
    pub fn resized(&self, width: usize, height: usize) -> YuvImage {
        let l = &self.layout;
        let (sx, sy) = (l.width as f64 / width as f64, l.height as f64 / height as f64);
        let mut y = vec![0u8; width * height];
        for (row, out) in y.chunks_exact_mut(width).enumerate() {
            let fy = ((row as f64 + 0.5) * sy - 0.5).clamp(0.0, (l.height - 1) as f64);
            let (y0, wy) = (fy as usize, fy.fract());
            let y1 = (y0 + 1).min(l.height - 1);
            let (r0, r1) = (&self.y[y0 * l.y_stride..], &self.y[y1 * l.y_stride..]);
            for (col, px) in out.iter_mut().enumerate() {
                let fx = ((col as f64 + 0.5) * sx - 0.5).clamp(0.0, (l.width - 1) as f64);
                let (x0, wx) = (fx as usize, fx.fract());
                let x1 = (x0 + 1).min(l.width - 1);
                let top = f64::from(r0[x0]) * (1.0 - wx) + f64::from(r0[x1]) * wx;
                let bottom = f64::from(r1[x0]) * (1.0 - wx) + f64::from(r1[x1]) * wx;
                *px = (top * (1.0 - wy) + bottom * wy).round() as u8;
            }
        }
        let (cw, ch) = (width / 2, height / 2);
        let (mut u, mut v) = (vec![0u8; cw * ch], vec![0u8; cw * ch]);
        for row in 0..ch {
            let src_row = ((row * l.height / height).min(l.height / 2 - 1)) * l.uv_stride;
            for col in 0..cw {
                let i = src_row + (col * l.width / width).min(l.width / 2 - 1) * l.uv_pixel_stride;
                u[row * cw + col] = self.u[i];
                v[row * cw + col] = self.v[i];
            }
        }
        YuvImage { layout: YuvLayout::packed_planar(width, height), y, u, v }
    }
}

/// A frame that owns its planes, packed planar I420 ([`YuvFrame::resized`]).
#[derive(Clone, Debug)]
pub struct YuvImage {
    layout: YuvLayout,
    y: Vec<u8>,
    u: Vec<u8>,
    v: Vec<u8>,
}

impl YuvImage {
    pub fn frame(&self) -> YuvFrame<'_> {
        YuvFrame { layout: self.layout, y: &self.y, u: &self.u, v: &self.v }
    }
}

/// `(R−Y, G−Y, B−Y)` for one chroma sample, 8.8 fixed point, JFIF matrix.
#[inline(always)]
fn chroma_offsets(u: u8, v: u8) -> (i32, i32, i32) {
    chroma_offsets_16(u as i32 * 16, v as i32 * 16)
}

/// Same, from chroma in 1/16 units (the output of the 9/3/3/1 upsampler).
#[inline(always)]
fn chroma_offsets_16(u16: i32, v16: i32) -> (i32, i32, i32) {
    let cb = u16 - 128 * 16;
    let cr = v16 - 128 * 16;
    ((359 * cr + 2048) >> 12, -((88 * cb + 183 * cr + 2048) >> 12), (454 * cb + 2048) >> 12)
}

/// Laser response of one RGB pixel: the HSV chroma `max − min` when the pixel
/// has the laser hue and enough saturation, else 0. Hue/saturation bounds are
/// OpenCV's 8-bit HSV ones the desktop prototype used (red H ≤ 14 or ≥ 150, green
/// 40..=90, S ≥ `min_sat`), rewritten as divisions-free comparisons.
#[inline(always)]
fn response(r: i32, g: i32, b: i32, color: LaserColor, min_sat: i32) -> u8 {
    let mx = r.max(g).max(b);
    let mn = r.min(g).min(b);
    let c = mx - mn;
    // round(255·c/mx) < min_sat  ⇔  510·c < (2·min_sat − 1)·mx
    if c == 0 || (min_sat > 0 && 510 * c < (2 * min_sat - 1) * mx) {
        return 0;
    }
    // OpenCV's sector order: R wins ties, then G, then B.
    let ok = match color {
        LaserColor::Red | LaserColor::Auto => {
            if r == mx {
                // hue = 60·(g−b)/c, or that + 360 when g < b (always ≥ 300°)
                g < b || 60 * (g - b) < 29 * c
            } else if g == mx {
                false
            } else {
                // hue = 240 + 60·(r−g)/c ≥ 299°
                60 * (r - g) >= 59 * c
            }
        }
        LaserColor::Green => {
            if r == mx {
                false
            } else if g == mx {
                // hue = 120 + 60·(b−r)/c ≥ 79°
                60 * (b - r) >= -41 * c
            } else {
                // hue = 240 + 60·(r−g)/c < 181°
                60 * (r - g) < -59 * c
            }
        }
    };
    if ok { c as u8 } else { 0 }
}

/// The image region to search: one `[x0, x1)` span per row from `y0`.
/// Rows outside `y0..y0 + spans.len()` and pixels outside a row's span are
/// never touched (treated as zero response).
#[derive(Clone, Debug, Default)]
pub struct Roi {
    pub y0: usize,
    pub spans: Vec<(u32, u32)>,
}

impl Roi {
    pub fn full(width: usize, height: usize) -> Roi {
        Roi { y0: 0, spans: vec![(0, width as u32); height] }
    }

    pub fn y1(&self) -> usize {
        self.y0 + self.spans.len()
    }

    /// Number of pixels inside the region.
    pub fn area(&self) -> usize {
        self.spans.iter().map(|&(a, b)| b.saturating_sub(a) as usize).sum()
    }
}

/// Pixel tolerances scaled from the desktop prototype's 1920-px reference.
#[derive(Clone, Copy, Debug)]
struct Tolerances {
    peak_win: usize,
    max_gap: f32,
    dy_step: f32,
    min_chain: usize,
    min_mass: f32,
}

impl Tolerances {
    fn for_frame(w: usize, h: usize, p: &LaserParams) -> Self {
        let s = (w.max(h) as f32 / 1920.0).max(0.1);
        Self {
            peak_win: ((10.0 * s).round() as usize).max(2),
            max_gap: 28.0 * s,
            dy_step: 10.0 * s,
            min_chain: ((15.0 * s).round() as usize).max(p.min_points),
            min_mass: p.min_mass * s,
        }
    }
}

/// What the last detection saw, for the HUD.
#[derive(Clone, Copy, Debug, Default)]
pub struct LaserStats {
    /// Highest response in the region (0..255).
    pub peak: u8,
    /// Pixels above the adaptive level.
    pub above_level: u32,
    /// Pixels scored.
    pub area: u32,
}

#[derive(Default)]
struct Band {
    col_val: Vec<u8>,
    col_row: Vec<u32>,
    hist: Vec<u32>,
    /// One luma row's vertically interpolated chroma, ×4.
    u4: Vec<u16>,
    v4: Vec<u16>,
}

/// Reusable detector: owns the response map and per-band scratch so a frame
/// allocates nothing once warmed up.
#[derive(Default)]
pub struct LaserDetector {
    resp: Vec<u8>,
    row_cen: Vec<f32>,
    /// How far each row's stripe candidate stands above its background
    /// ([`ScanLine::ridge`]).
    row_ridge: Vec<u8>,
    bands: Vec<Band>,
    col_val: Vec<u8>,
    col_row: Vec<u32>,
    col_pts: Vec<[f32; 2]>,
    /// Ridge of each column point's line.
    col_ridge: Vec<u8>,
    /// The column being scanned, contiguous: a scan line reads it many
    /// times over, and the frame holds it a row stride apart.
    col_resp: Vec<u8>,
    col_luma: Vec<u8>,
    row_pts: Vec<[f32; 2]>,
    pub stats: LaserStats,
}

impl LaserDetector {
    /// Find the stripe centre-line. Fills `out` with sub-pixel points ordered
    /// along the stripe and returns true, or clears it and returns false when
    /// no stripe is present.
    pub fn detect(&mut self, f: &YuvFrame, roi: &Roi, p: &LaserParams, out: &mut Vec<[f32; 2]>) -> bool {
        out.clear();
        if p.color == LaserColor::Auto {
            let mut red = Vec::new();
            let mut green = Vec::new();
            let r = self.detect_color(f, roi, p, LaserColor::Red, &mut red);
            let red_stats = self.stats;
            let g = self.detect_color(f, roi, p, LaserColor::Green, &mut green);
            if r && (!g || red.len() >= green.len()) {
                self.stats = red_stats;
                *out = red;
                return true;
            }
            if g {
                *out = green;
                return true;
            }
            return false;
        }
        self.detect_color(f, roi, p, p.color, out)
    }

    fn detect_color(&mut self, f: &YuvFrame, roi: &Roi, p: &LaserParams, color: LaserColor, out: &mut Vec<[f32; 2]>) -> bool {
        let (w, h) = (f.width(), f.height());
        let tol = Tolerances::for_frame(w, h, p);
        let y0 = roi.y0.min(h);
        let y1 = roi.y1().min(h);
        self.stats = LaserStats { area: roi.area() as u32, ..Default::default() };
        if y1 <= y0 {
            return false;
        }

        self.resp.resize(w * h, 0);
        self.row_cen.resize(h, f32::NAN);
        self.row_ridge.resize(h, 0);
        let rows = y1 - y0;
        let n_bands = (rayon::current_num_threads() * 2).min(rows.div_ceil(16)).max(1);
        let band_rows = rows.div_ceil(n_bands);
        if self.bands.len() < n_bands {
            self.bands.resize_with(n_bands, Band::default);
        }
        let min_sat = p.min_sat as i32;
        let win = tol.peak_win;
        let min_mass = tol.min_mass;
        let cw = (w / 2).max(1);
        let ch = (h / 2).max(1);

        // ── pass 1 (parallel by row bands): response map, per-band column
        //    peaks, histogram, and the row-axis centroids. ──
        self.resp[y0 * w..y1 * w]
            .par_chunks_mut(band_rows * w)
            .zip(self.row_cen[y0..y1].par_chunks_mut(band_rows))
            .zip(self.row_ridge[y0..y1].par_chunks_mut(band_rows))
            .zip(self.bands[..n_bands].par_iter_mut())
            .enumerate()
            .for_each(|(bi, (((resp_band, cen_band), ridge_band), band))| {
                band.col_val.clear();
                band.col_val.resize(w, 0);
                band.col_row.clear();
                band.col_row.resize(w, 0);
                band.hist.clear();
                band.hist.resize(256, 0);
                band.u4.resize(cw, 0);
                band.v4.resize(cw, 0);
                let by0 = y0 + bi * band_rows;
                let ps = f.layout.uv_pixel_stride;
                for (ri, ((row_out, cen), row_ridge)) in
                    resp_band.chunks_mut(w).zip(cen_band.iter_mut()).zip(ridge_band.iter_mut()).enumerate()
                {
                    let y = by0 + ri;
                    let (sx0, sx1) = roi.spans[y - roi.y0];
                    let (sx0, sx1) = ((sx0 as usize).min(w), (sx1 as usize).min(w));
                    row_out.fill(0);
                    *cen = f32::NAN;
                    *row_ridge = 0;
                    if sx1 <= sx0 {
                        continue;
                    }
                    let y_row = &f.y[y * f.layout.y_stride..y * f.layout.y_stride + w];
                    // vertical half of the triangle filter: 3/4 own chroma row,
                    // 1/4 the neighbour on this luma row's side
                    let cy = (y >> 1).min(ch - 1);
                    let cyn = if y & 1 == 0 { cy.saturating_sub(1) } else { (cy + 1).min(ch - 1) };
                    let (r0, r1) = (cy * f.layout.uv_stride, cyn * f.layout.uv_stride);
                    let c0 = (sx0 >> 1).saturating_sub(1);
                    let c1 = (((sx1 - 1) >> 1) + 1).min(cw - 1);
                    for cx in c0..=c1 {
                        let o = cx * ps;
                        band.u4[cx] = 3 * f.u[r0 + o] as u16 + f.u[r1 + o] as u16;
                        band.v4[cx] = 3 * f.v[r0 + o] as u16 + f.v[r1 + o] as u16;
                    }
                    let (mut best, mut best_x) = (0u8, 0usize);
                    for x in sx0..sx1 {
                        let cx = (x >> 1).min(cw - 1);
                        let nx = if x & 1 == 0 { cx.saturating_sub(1) } else { (cx + 1).min(cw - 1) };
                        let u16 = 3 * band.u4[cx] as i32 + band.u4[nx] as i32;
                        let v16 = 3 * band.v4[cx] as i32 + band.v4[nx] as i32;
                        let (ar, ag, ab) = chroma_offsets_16(u16, v16);
                        let yv = y_row[x] as i32;
                        let v = response((yv + ar).clamp(0, 255), (yv + ag).clamp(0, 255), (yv + ab).clamp(0, 255), color, min_sat);
                        if v != 0 {
                            row_out[x] = v;
                            band.hist[v as usize] += 1;
                            if v > best {
                                best = v;
                                best_x = x;
                            }
                            if v > band.col_val[x] {
                                band.col_val[x] = v;
                                band.col_row[x] = y as u32;
                            }
                        }
                    }
                    if best == 0 {
                        continue;
                    }
                    let line = ScanLine { lo: sx0, hi: sx1, win, min_mass };
                    let resp = |x: usize| row_out[x];
                    let luma = |x: usize| y_row[x];
                    if let Some((pk, ridge)) = line.stripe_peak(&resp, &luma, best_x, p.thresh)
                        && let Some(c) = line.centroid(resp, &luma, pk)
                    {
                        *cen = c;
                        *row_ridge = ridge;
                    }
                }
            });

        // ── merge bands: histogram + column peaks (topmost wins ties) ──
        let mut hist = [0u32; 256];
        self.col_val.clear();
        self.col_val.resize(w, 0);
        self.col_row.clear();
        self.col_row.resize(w, 0);
        for band in &self.bands[..n_bands] {
            for (hv, bv) in hist.iter_mut().zip(&band.hist) {
                *hv += *bv;
            }
            for x in 0..w {
                if band.col_val[x] > self.col_val[x] {
                    self.col_val[x] = band.col_val[x];
                    self.col_row[x] = band.col_row[x];
                }
            }
        }
        let peak = (1..256).rev().find(|&i| hist[i] > 0).unwrap_or(0);
        self.stats.peak = peak as u8;
        if (peak as f32) < (p.thresh as f32).max(1.0) {
            return false;
        }
        let level = (p.thresh as f32).max(p.frac * peak as f32);
        let above: u32 = hist[(level.floor() as usize + 1).min(256)..].iter().sum();
        self.stats.above_level = above;
        if (above as usize) < p.min_points {
            return false;
        }

        // ── pass 2: column-axis centroids (the stripe runs left-right) ──
        // A scan line holds the stripe only at a ridge ([`ScanLine::stripe_peak`]):
        // a reddish surface has a response of its own, a plateau or a step.
        self.col_pts.clear();
        self.col_ridge.clear();
        self.col_resp.resize(y1, 0);
        self.col_luma.resize(y1, 0);
        for x in 0..w {
            if self.col_val[x] == 0 {
                continue;
            }
            for yy in y0..y1 {
                self.col_resp[yy] = self.resp[yy * w + x];
                self.col_luma[yy] = f.y[yy * f.layout.y_stride + x];
            }
            let line = ScanLine { lo: y0, hi: y1, win, min_mass };
            let (col_resp, col_luma) = (&self.col_resp, &self.col_luma);
            let resp = |yy: usize| col_resp[yy];
            let luma = |yy: usize| col_luma[yy];
            if let Some((pk, ridge)) = line.stripe_peak(&resp, &luma, self.col_row[x] as usize, p.thresh)
                && let Some(c) = line.centroid(resp, &luma, pk)
            {
                self.col_pts.push([x as f32, c]);
                self.col_ridge.push(ridge);
            }
        }
        // The lines' ridges are held against the strongest one, not against
        // the frame's peak response: a saturated object has no ridge, so it
        // cannot raise the bar for a weak stripe, while the stripe's own
        // strength drops the faint ridges of an object's texture.
        let strongest = self.col_ridge.iter().chain(&self.row_ridge[y0..y1]).copied().max().unwrap_or(0);
        let ridge_level = (p.thresh as f32).max(p.frac * strongest as f32);
        let mut ridges = self.col_ridge.iter();
        self.col_pts.retain(|_| ridges.next().is_some_and(|&r| f32::from(r) >= ridge_level));
        self.row_pts.clear();
        for y in y0..y1 {
            let c = self.row_cen[y];
            if !c.is_nan() && f32::from(self.row_ridge[y]) >= ridge_level {
                self.row_pts.push([c, y as f32]);
            }
        }

        // ── keep long chains on each axis; the laser's own axis wins ──
        let a = keep_chains(&mut self.col_pts, false, &tol, p.min_points);
        let b = keep_chains(&mut self.row_pts, true, &tol, p.min_points);
        let pts = match (a, b) {
            (false, false) => return false,
            (true, false) => &self.col_pts,
            (false, true) => &self.row_pts,
            (true, true) if self.col_pts.len() >= self.row_pts.len() => &self.col_pts,
            _ => &self.row_pts,
        };
        if pts.len() < p.min_points {
            return false;
        }
        let step = if pts.len() > p.max_points { pts.len() / p.max_points + 1 } else { 1 };
        out.extend(pts.iter().step_by(step));
        true
    }
}

/// One scan line (a row or a column) of the response map, for locating the
/// stripe's centre across it.
struct ScanLine {
    /// The searched span, `lo..hi`.
    lo: usize,
    hi: usize,
    /// Half-width of the centroid window.
    win: usize,
    /// Least summed response (above the floor) a centre is accepted with.
    min_mass: f32,
}

impl ScanLine {
    /// Luma of a pixel clipped in all three channels: a white stripe core.
    const CLIPPED_LUMA: u8 = 250;
    /// Luma a saturated core stands above the surface beside the stripe. On
    /// a bright surface red clips first, and the core's chroma fades long
    /// before its luma reaches [`Self::CLIPPED_LUMA`]: the light the laser
    /// adds still shows in luma.
    const CORE_LIFT: u8 = 24;
    /// Widest stripe extent, in windows: a clipped stripe of σ 12 px at
    /// the 1920-px reference spans ~60 px.
    const MAX_WIDTH: usize = 7;
    /// Luma a stripe stands above the darker side beside it.
    const LIT_MARGIN: u8 = 2;
    /// A second ridge at least this fraction (numerator, denominator) of the
    /// stripe's makes a scan line ambiguous.
    const AMBIGUOUS_FRACTION: (u8, u8) = (3, 5);
    /// How far (in windows) the background and the stripe's extent are
    /// searched from the peak. A saturated stripe is two chroma flanks
    /// around a paler core: at σ 12 px (bloom, blur across the line, a
    /// grazing surface) its far flank ends ~48 px from the near one.
    const REACH: usize = 8;
    /// Re-centrings of the window before the estimate is taken as final.
    const MAX_ITERATIONS: usize = 4;
    /// The stripe's extent is where the response stays above this fraction
    /// of its peak.
    const EXTENT_FRACTION: u8 = 4;
    /// Pixels of background kept on each side of the stripe's extent.
    const MARGIN: usize = 5;
    /// A ridge stands above its background by at least this fraction
    /// (as a divisor) of its own response.
    const RIDGE_FRACTION: u8 = 3;

    /// Sub-pixel centre of the stripe crossing this line, starting from the
    /// response peak at `peak`: the centroid of the response above the local
    /// floor, in a window that spans the whole stripe and follows the
    /// estimate.
    ///
    /// Each refinement matters on real stripes. A stripe that clips the red
    /// channel loses chroma in its core, so its response has two flanks and
    /// the peak sits on one of them: a window of fixed width around the peak
    /// is lopsided, and on a wide stripe it holds one flank only.
    /// Response away from the stripe (a reddish surface, the laser's glow)
    /// pulls an unfloored centroid toward the window's centre, i.e. toward
    /// whole pixels.
    fn centroid(&self, resp: impl Fn(usize) -> u8, luma: &impl Fn(usize) -> u8, peak: usize) -> Option<f32> {
        let (a, b) = self.extent(&resp, luma, peak);
        let half = self.win.max((b - a).div_ceil(2) + Self::MARGIN);
        let mut centre = (a + b - 1) / 2;
        let mut estimate = None;
        for _ in 0..Self::MAX_ITERATIONS {
            let a = centre.saturating_sub(half).max(self.lo);
            let b = (centre + half + 1).min(self.hi);
            if b <= a {
                break;
            }
            // the window's edges stand for the background under the stripe
            let floor = resp(a).min(resp(b - 1)) as u32;
            let (mut mass, mut moment) = (0u32, 0u64);
            for i in a..b {
                let rv = (resp(i) as u32).saturating_sub(floor);
                mass += rv;
                moment += rv as u64 * i as u64;
            }
            if mass as f32 <= self.min_mass {
                break;
            }
            let c = moment as f64 / mass as f64;
            estimate = Some(c as f32);
            let next = c.round() as usize;
            if next == centre {
                break;
            }
            centre = next;
        }
        estimate
    }

    /// The response the stripe stands on around `peak`: the higher of the
    /// two sides' least responses within [`Self::REACH`] windows. On a reddish surface that
    /// is the surface's own response; at the edge of one, the surface side.
    /// A side cut short by the line's end (less than `win`) may hold nothing
    /// but the stripe's flank, so it counts only when both sides are short,
    /// and then the lower one.
    fn background(&self, resp: &impl Fn(usize) -> u8, peak: usize) -> u8 {
        let reach = Self::REACH * self.win;
        let left = peak.saturating_sub(reach).max(self.lo)..peak;
        let right = peak + 1..(peak + reach + 1).min(self.hi);
        let full = |r: &std::ops::Range<usize>| r.len() >= self.win;
        let least = |r: std::ops::Range<usize>| r.map(resp).min();
        match (full(&left), full(&right)) {
            (true, true) => least(left).max(least(right)).unwrap_or(0),
            (true, false) => least(left).unwrap_or(0),
            (false, true) => least(right).unwrap_or(0),
            (false, false) => least(left).into_iter().chain(least(right)).min().unwrap_or(0),
        }
    }

    /// How far the response at `peak` stands above its
    /// [background](Self::background): high for a stripe, about zero for
    /// a plateau or a step.
    fn ridge(&self, resp: &impl Fn(usize) -> u8, peak: usize) -> u8 {
        resp(peak).saturating_sub(self.background(resp, peak))
    }

    /// A ridge at `i`: it stands above its background by `thresh` and by
    /// [`Self::RIDGE_FRACTION`] of its own response.
    fn is_ridge(&self, resp: &impl Fn(usize) -> u8, i: usize, thresh: u8) -> bool {
        let r = self.ridge(resp, i);
        r >= thresh && r >= resp(i) / Self::RIDGE_FRACTION
    }

    /// Where this line crosses the stripe, and its [ridge](Self::ridge): its
    /// highest response `peak` when that is a [ridge](Self::is_ridge), else
    /// the local maximum that is the most prominent ridge. The highest
    /// response can sit on a reddish object while the stripe crosses the
    /// same line elsewhere.
    ///
    /// A line that crosses a second ridge almost as strong as the stripe,
    /// away from it, is ambiguous and yields nothing: on a glossy object the
    /// line's mirror image is such a ridge, and either one may be the
    /// stronger one in a given scan line ([`Self::AMBIGUOUS_FRACTION`]).
    fn stripe_peak(&self, resp: &impl Fn(usize) -> u8, luma: &impl Fn(usize) -> u8, peak: usize, thresh: u8) -> Option<(usize, u8)> {
        let local_max = |i: usize| resp(i) >= thresh && resp(i) > resp(i - 1) && resp(i) >= resp(i + 1);
        let stripe = |i: usize| self.is_stripe(resp, luma, i, thresh);
        let best = if stripe(peak) {
            (peak, self.ridge(resp, peak))
        } else {
            (self.lo + 1..self.hi.saturating_sub(1))
                .filter(|&i| local_max(i))
                .filter(|&i| stripe(i))
                .map(|i| (i, self.ridge(resp, i)))
                .max_by_key(|&(_, r)| r)?
        };
        // the stripe's own extent holds both flanks of a clipped stripe
        let (a, b) = self.extent(resp, luma, best.0);
        let (a, b) = (a.saturating_sub(self.win), b + self.win);
        let rival = (best.1 as u32 * Self::AMBIGUOUS_FRACTION.0 as u32).div_ceil(Self::AMBIGUOUS_FRACTION.1 as u32) as u8;
        let ambiguous = (self.lo + 1..self.hi.saturating_sub(1))
            .filter(|&i| (i < a || i >= b) && resp(i) >= rival && local_max(i))
            .any(|i| self.ridge(resp, i) >= rival && stripe(i));
        (!ambiguous).then_some(best)
    }

    /// Whether `i` is where a laser stripe crosses this line: a
    /// [ridge](Self::is_ridge) of the response, no wider than a stripe can
    /// be ([`Self::MAX_WIDTH`]), and light added to the surface. The laser
    /// makes its line brighter than the surface beside it, while a red or
    /// pink object between grey surfaces, whose chroma alone is a ridge of
    /// the same shape, is darker than them (its green and blue are
    /// missing). A shaded red object's own brightness hump is both, but
    /// much wider than the line. Not told apart: a red object's narrow,
    /// lit tip between dark squares is a ridge of the same shape. Its colour
    /// is paler than laser light, but a test on that loses real stripes on
    /// bright, chroma-smoothed or low-contrast surfaces, which is worse.
    fn is_stripe(&self, resp: &impl Fn(usize) -> u8, luma: &impl Fn(usize) -> u8, i: usize, thresh: u8) -> bool {
        if !self.is_ridge(resp, i, thresh) {
            return false;
        }
        let (a, b) = self.extent(resp, luma, i);
        if b - a > Self::MAX_WIDTH * self.win {
            return false;
        }
        let beside = luma(a.saturating_sub(1).max(self.lo)).min(luma(b.min(self.hi - 1)));
        luma(i) >= beside.saturating_add(Self::LIT_MARGIN)
    }

    /// The contiguous run `a..b` around `peak` where the response stays
    /// above a fraction of the peak's height over the
    /// [background](Self::background): both flanks of a clipped stripe,
    /// ending where a reddish surface's own response begins. A stripe so
    /// bright that all three channels clip has a white core without any
    /// chroma between its flanks: the run crosses such a core (luma at
    /// least [`Self::CLIPPED_LUMA`], or [`Self::CORE_LIFT`] above the
    /// surface on both sides of the reach) when the other flank follows it. It
    /// grows at most [`Self::REACH`] windows to each side, so a large
    /// reddish area does not become one huge window.
    fn extent(&self, resp: &impl Fn(usize) -> u8, luma: &impl Fn(usize) -> u8, peak: usize) -> (usize, usize) {
        let reach = Self::REACH * self.win;
        let background = self.background(resp, peak);
        let edge = background + resp(peak).saturating_sub(background) / Self::EXTENT_FRACTION;
        let inside = |i: usize| resp(i) > edge;
        let (lo, hi) = (peak.saturating_sub(reach).max(self.lo), (peak + reach).min(self.hi - 1));
        let core = luma(lo).max(luma(hi)).saturating_add(Self::CORE_LIFT).min(Self::CLIPPED_LUMA);
        let clipped = |i: usize| luma(i) >= core;
        // the last index of the run from `peak` over `range`, in its order
        let grow = |range: &mut dyn Iterator<Item = usize>| {
            // a clipped core counts once a flank follows it
            let mut last = None;
            for i in range {
                if inside(i) {
                    last = Some(i);
                } else if !clipped(i) {
                    break;
                }
            }
            last
        };
        let a = grow(&mut (peak.saturating_sub(reach).max(self.lo)..peak).rev()).unwrap_or(peak);
        let b = grow(&mut (peak + 1..(peak + reach + 1).min(self.hi))).map_or(peak + 1, |i| i + 1);
        (a, b)
    }
}

/// Keep only points on LONG continuous chains along the scan axis, in place.
/// Consecutive peaks join a chain when their scan-axis gap ≤ `max_gap`
/// (bridges the board's white squares) and their centre moves by at most
/// `dy_step + 0.6·gap` (follows a curve, rejects a jump to a stray speck).
/// `rows` selects which coordinate is the scan axis. Returns whether at least
/// `min_points` survive.
fn keep_chains(pts: &mut Vec<[f32; 2]>, rows: bool, tol: &Tolerances, min_points: usize) -> bool {
    if pts.len() < min_points {
        pts.clear();
        return false;
    }
    let (ax, co) = if rows { (1, 0) } else { (0, 1) };
    let n = pts.len();
    let mut keep = vec![false; n];
    let mut start = 0;
    for i in 1..=n {
        let split = i == n || {
            let gap = pts[i][ax] - pts[i - 1][ax];
            let dy = (pts[i][co] - pts[i - 1][co]).abs();
            gap > tol.max_gap || dy > tol.dy_step + 0.6 * gap
        };
        if split {
            if i - start >= tol.min_chain {
                keep[start..i].fill(true);
            }
            start = i;
        }
    }
    let mut k = keep.iter();
    pts.retain(|_| *k.next().unwrap());
    pts.len() >= min_points
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_semi_planar_frame_copies_and_scales_to_planar() {
        // 32×16 luma ramp left to right; NV12 chroma: U = column, V = row
        let (w, h) = (32, 16);
        let y: Vec<u8> = (0..w * h).map(|i| (i % w * 8) as u8).collect();
        let uv: Vec<u8> = (0..h / 2).flat_map(|r| (0..w / 2).flat_map(move |c| [c as u8, r as u8])).collect();
        let layout = YuvLayout { width: w, height: h, y_stride: w, uv_stride: w, uv_pixel_stride: 2 };
        let f = YuvFrame::new(layout, &y, &uv, &uv[1..]).unwrap();
        let copy = f.to_image();
        let c = copy.frame();
        assert_eq!((c.width(), c.height()), (w, h));
        assert_eq!(c.rgb_at(5, 3), f.rgb_at(5, 3));
        assert_eq!(c.rgb_at(31, 15), f.rgb_at(31, 15));
        let big = f.resized(64, 32);
        let b = big.frame();
        assert_eq!((b.width(), b.height()), (64, 32));
        // the ramp is kept, scaled: the middle stays in the middle
        let mid = b.luma()[16 * 64 + 32];
        assert!((i32::from(mid) - i32::from(y[8 * w + 16])).abs() <= 8, "{mid}");
        // chroma follows the picture: the right-hand edge reads the right-hand column
        assert_eq!(b.rgb_at(63, 0), f.rgb_at(31, 0));
    }

    /// Planar I420 test image built from an RGB painter. Chroma is the mean
    /// of each 2x2 block (centred siting), like a camera ISP produces.
    struct TestImage {
        w: usize,
        h: usize,
        y: Vec<u8>,
        u: Vec<u8>,
        v: Vec<u8>,
    }

    impl TestImage {
        fn new(w: usize, h: usize, paint: impl Fn(usize, usize) -> [u8; 3]) -> Self {
            let mut y = vec![0; w * h];
            let mut uf = vec![0.0f64; (w / 2) * (h / 2)];
            let mut vf = vec![0.0f64; (w / 2) * (h / 2)];
            for yy in 0..h {
                for xx in 0..w {
                    let [r, g, b] = paint(xx, yy).map(|c| c as f64);
                    y[yy * w + xx] = (0.299 * r + 0.587 * g + 0.114 * b).round().clamp(0.0, 255.0) as u8;
                    let ci = (yy / 2) * (w / 2) + xx / 2;
                    uf[ci] += 0.25 * (128.0 - 0.168736 * r - 0.331264 * g + 0.5 * b);
                    vf[ci] += 0.25 * (128.0 + 0.5 * r - 0.418688 * g - 0.081312 * b);
                }
            }
            let q = |c: &f64| c.round().clamp(0.0, 255.0) as u8;
            TestImage { w, h, y, u: uf.iter().map(q).collect(), v: vf.iter().map(q).collect() }
        }

        fn frame(&self) -> YuvFrame<'_> {
            YuvFrame::new(YuvLayout::packed_planar(self.w, self.h), &self.y, &self.u, &self.v).unwrap()
        }
    }

    /// Grey-ish background with a soft red stripe centred on `line(x)`.
    fn stripe_image(w: usize, h: usize, line: impl Fn(f64) -> f64) -> TestImage {
        TestImage::new(w, h, |x, y| {
            let d = (y as f64 - line(x as f64)).abs();
            let k = (-d * d / 2.0).exp();
            let bg = [90.0, 95.0, 92.0];
            let laser = [255.0, 30.0, 40.0];
            [0, 1, 2].map(|i| (bg[i] * (1.0 - k) + laser[i] * k).round() as u8)
        })
    }

    #[test]
    fn red_response_matches_hsv_definition() {
        // pure red: S = 255, V = 255 → S·V/255 = 255
        assert_eq!(response(255, 0, 0, LaserColor::Red, 40), 255);
        // magenta-ish oversaturated laser still counts as red
        assert!(response(255, 120, 230, LaserColor::Red, 40) > 0);
        // white / grey: no saturation
        assert_eq!(response(200, 200, 200, LaserColor::Red, 40), 0);
        // green object is not red, but is green
        assert_eq!(response(30, 200, 40, LaserColor::Red, 40), 0);
        assert!(response(30, 200, 40, LaserColor::Green, 40) > 0);
        // yellow (hue 60°) is outside the red band
        assert_eq!(response(220, 220, 20, LaserColor::Red, 40), 0);
    }

    #[test]
    fn finds_horizontal_stripe_with_subpixel_centre() {
        let img = stripe_image(640, 480, |x| 200.3 + 0.05 * x);
        let mut det = LaserDetector::default();
        let mut out = Vec::new();
        assert!(det.detect(&img.frame(), &Roi::full(640, 480), &LaserParams::default(), &mut out));
        assert!(out.len() >= 300, "only {} points", out.len());
        let worst = out.iter().map(|p| (p[1] as f64 - (200.3 + 0.05 * p[0] as f64)).abs()).fold(0.0, f64::max);
        assert!(worst < 0.6, "worst centre error {worst} px");
    }

    #[test]
    fn finds_vertical_stripe_on_row_axis() {
        let img = TestImage::new(320, 480, |x, _y| {
            let d = (x as f64 - 150.0).abs();
            if d < 2.0 { [250, 20, 30] } else { [60, 60, 60] }
        });
        let mut det = LaserDetector::default();
        let mut out = Vec::new();
        assert!(det.detect(&img.frame(), &Roi::full(320, 480), &LaserParams::default(), &mut out));
        assert!(out.iter().all(|p| (p[0] - 150.0).abs() < 1.0));
        // 480 rows thinned to ≤ max_points (400) by stride 2
        assert!(out.len() >= 200 && out.len() <= 400, "{} points", out.len());
    }

    #[test]
    fn scattered_specks_are_rejected() {
        // isolated red dots on a regular lattice never form a chain
        let img = TestImage::new(400, 300, |x, y| if x % 37 == 0 && y % 41 == 0 { [255, 0, 0] } else { [80, 80, 80] });
        let mut det = LaserDetector::default();
        let mut out = Vec::new();
        assert!(!det.detect(&img.frame(), &Roi::full(400, 300), &LaserParams::default(), &mut out));
        assert!(out.is_empty());
    }

    #[test]
    fn roi_excludes_stripe_outside_region() {
        let img = stripe_image(320, 240, |_| 60.0);
        let roi = Roi { y0: 120, spans: vec![(0, 320); 120] };
        let mut det = LaserDetector::default();
        let mut out = Vec::new();
        assert!(!det.detect(&img.frame(), &roi, &LaserParams::default(), &mut out));
        let inside = Roi { y0: 30, spans: vec![(0, 320); 60] };
        assert!(det.detect(&img.frame(), &inside, &LaserParams::default(), &mut out));
    }

    #[test]
    fn semi_planar_chroma_layout_matches_planar() {
        let img = stripe_image(256, 128, |x| 50.0 + 0.1 * x);
        // interleave U/V like NV12 (pixel stride 2)
        let mut uv = Vec::with_capacity(img.u.len() * 2);
        for (u, v) in img.u.iter().zip(&img.v) {
            uv.push(*u);
            uv.push(*v);
        }
        let layout = YuvLayout { width: 256, height: 128, y_stride: 256, uv_stride: 256, uv_pixel_stride: 2 };
        let nv12 = YuvFrame::new(layout, &img.y, &uv, &uv[1..]).unwrap();
        let mut det = LaserDetector::default();
        let (mut a, mut b) = (Vec::new(), Vec::new());
        assert!(det.detect(&img.frame(), &Roi::full(256, 128), &LaserParams::default(), &mut a));
        assert!(det.detect(&nv12, &Roi::full(256, 128), &LaserParams::default(), &mut b));
        assert_eq!(a, b);
        assert_eq!(img.frame().rgb_at(10, 10), nv12.rgb_at(10, 10));
    }

    #[test]
    fn frame_accepts_exact_camera_layouts() {
        let (y, uv) = (vec![0u8; 64 * 32], vec![0u8; 64 * 16]);
        // semi-planar: the V plane starts one byte in and stops one byte short
        let nv12 = YuvLayout { width: 64, height: 32, y_stride: 64, uv_stride: 64, uv_pixel_stride: 2 };
        assert!(YuvFrame::new(nv12, &y, &uv[..uv.len() - 1], &uv[1..]).is_ok());
        // padded rows: the last one ends right after its pixels
        let padded = YuvLayout { width: 64, height: 32, y_stride: 80, uv_stride: 40, uv_pixel_stride: 1 };
        let (y, uv) = (vec![0u8; 31 * 80 + 64], vec![0u8; 15 * 40 + 32]);
        let f = YuvFrame::new(padded, &y, &uv, &uv).unwrap();
        assert_eq!(f.rgb_at(1000, 1000), f.rgb_at(63, 31));
    }

    #[test]
    fn frame_rejects_bad_geometry_and_short_planes() {
        let ok = YuvLayout::packed_planar(64, 32);
        let (y, uv) = (vec![0u8; 64 * 32], vec![0u8; 32 * 16]);
        let geometry = |l: YuvLayout| matches!(YuvFrame::new(l, &y, &uv, &uv), Err(FrameError::Geometry { .. }));
        assert!(geometry(YuvLayout { width: 8, ..ok }));
        assert!(geometry(YuvLayout { height: 31, ..ok }));
        assert!(geometry(YuvLayout { y_stride: 63, ..ok }));
        assert!(geometry(YuvLayout { uv_pixel_stride: 0, ..ok }));
        assert!(geometry(YuvLayout { uv_pixel_stride: 3, ..ok }));
        assert!(geometry(YuvLayout { uv_stride: 31, ..ok }));
        assert!(geometry(YuvLayout { width: 1 << 40, ..ok }));

        let short = YuvFrame::new(ok, &y[1..], &uv, &uv);
        assert!(matches!(short, Err(FrameError::PlaneTooShort { plane: Plane::Y, .. })));
        let short = YuvFrame::new(ok, &y, &uv, &uv[1..]);
        assert!(matches!(short, Err(FrameError::PlaneTooShort { plane: Plane::V, .. })));
        // a stride whose size overflows usize is refused, not wrapped
        let huge = YuvLayout { y_stride: usize::MAX / 2, ..ok };
        assert!(matches!(YuvFrame::new(huge, &y, &uv, &uv), Err(FrameError::PlaneTooShort { need: None, .. })));
    }

    /// RMS error (px) of the detected centre of a slightly tilted, Gaussian
    /// red stripe of `sigma` px on a grey surface, rendered at several
    /// sub-pixel offsets. `gain` drives red past 255 (clipping); `bleed` is
    /// the share of it that leaks into green and blue; `bg_red` tints the
    /// surface red.
    fn stripe_rms(gain: f64, bleed: f64, sigma: f64, bg_red: f64) -> f64 {
        use crate::bench::sim::YuvImage;
        let (w, h) = (1280usize, 64usize);
        let mut det = LaserDetector::default();
        let (mut sq, mut n) = (0.0, 0usize);
        for k in 0..5 {
            let centre = |u: f64| 32.0 + k as f64 * 0.2 + 0.013 + (u - 640.0) * 0.003;
            let mut rgb = vec![0u8; w * h * 3];
            for v in 0..h {
                for u in 0..w {
                    // 4x vertical supersampling
                    let mut acc = [0.0; 3];
                    for s in 0..4 {
                        let d = v as f64 + (s as f64 + 0.5) / 4.0 - 0.5 - centre(u as f64);
                        let g = gain * (-0.5 * (d / sigma).powi(2)).exp();
                        let side = (140.0 + bleed * g).min(255.0);
                        acc[0] += (140.0 + bg_red + g).min(255.0);
                        acc[1] += side;
                        acc[2] += side;
                    }
                    for (c, a) in acc.iter().enumerate() {
                        rgb[(v * w + u) * 3 + c] = (a / 4.0).round() as u8;
                    }
                }
            }
            let img = YuvImage::from_rgb(&rgb, w, h);
            let mut out = Vec::new();
            assert!(det.detect(&img.frame().unwrap(), &Roi::full(w, h), &LaserParams::default(), &mut out));
            for q in &out {
                sq += (q[1] as f64 - centre(q[0] as f64)).powi(2);
                n += 1;
            }
        }
        (sq / n as f64).sqrt()
    }

    #[test]
    fn a_clipped_stripe_keeps_its_centre() {
        // the chroma response of a stripe clipping red has two flanks; a
        // window fixed on the peak was off by ~0.3 px here
        assert!(stripe_rms(600.0, 0.12, 2.0, 0.0) < 0.15);
        // a wide clipped stripe: a fixed window held one flank only (~3.4 px)
        assert!(stripe_rms(600.0, 0.12, 4.0, 0.0) < 0.5);
    }

    /// Worst centre error (px) of a saturated stripe of half-width `sigma`
    /// on grey, at the phone's 1920-px frame width: bloom, blur across the
    /// line, or a surface met at a grazing angle make the stripe this wide.
    fn wide_stripe_worst(sigma: f64) -> f64 {
        wide_stripe_worst_on(110.0, 600.0, sigma)
    }

    /// The worst centre error (px) of a red stripe of `gain` and `sigma`
    /// across a 1920-px frame over a grey surface of `surface`.
    fn wide_stripe_worst_on(surface: f64, gain: f64, sigma: f64) -> f64 {
        use crate::bench::sim::YuvImage;
        let (w, h) = (1920usize, 192usize);
        let centre = |u: f64| 96.3 + (u - 960.0) * 0.01;
        let mut rgb = vec![0u8; w * h * 3];
        for v in 0..h {
            for u in 0..w {
                let g = gain * (-0.5 * ((v as f64 - centre(u as f64)) / sigma).powi(2)).exp();
                let px = [surface + g, surface + 0.12 * g, surface + 0.12 * g];
                for c in 0..3 {
                    rgb[(v * w + u) * 3 + c] = px[c].round().min(255.0) as u8;
                }
            }
        }
        let img = YuvImage::from_rgb(&rgb, w, h);
        let mut out = Vec::new();
        assert!(LaserDetector::default().detect(&img.frame().unwrap(), &Roi::full(w, h), &LaserParams::default(), &mut out));
        assert!(out.len() > 300, "{} points", out.len());
        out.iter().map(|q| (q[1] as f64 - centre(q[0] as f64)).abs()).fold(0.0, f64::max)
    }

    #[test]
    fn a_very_wide_saturated_stripe_keeps_its_centre() {
        // a reach of 4 windows held one flank of these: 15 px off
        for sigma in [6.0, 9.0, 12.0] {
            let worst = wide_stripe_worst(sigma);
            assert!(worst < 0.5, "sigma {sigma}: {worst:.2} px");
        }
    }

    #[test]
    fn a_saturated_stripe_on_a_bright_surface_is_found() {
        // red clips first on a white surface: the core's chroma fades long
        // before its luma clips, which the clipped-core rule alone missed
        for (surface, gain, sigma) in [(180.0, 600.0, 8.0), (200.0, 300.0, 4.0), (200.0, 600.0, 8.0)] {
            let worst = wide_stripe_worst_on(surface, gain, sigma);
            assert!(worst < 2.5, "surface {surface}, σ {sigma}: {worst:.2} px");
        }
    }

    #[test]
    fn a_mirror_image_of_the_line_yields_no_points() {
        // a glossy object mirrors the line 60 px below it: weaker over most
        // of the frame, stronger than the line itself over a hot spot
        let line = |u: usize| 50.0 + 0.02 * u as f64;
        let out = detect_in(|u, v| {
            let ghost = if (260..420).contains(&u) { 1.3 } else { 0.4 };
            let d = |c: f64| (-0.5 * ((v as f64 - c) / 1.5).powi(2)).exp();
            let g = 160.0 * (d(line(u)) + ghost * d(line(u) + 60.0));
            [GREY[0] + g, GREY[1] + 0.12 * g, GREY[2] + 0.12 * g]
        });
        let on_line = out.iter().filter(|q| (q[1] as f64 - line(q[0] as usize)).abs() <= 1.0).count();
        assert_eq!(out.len() - on_line, 0, "{} of {} points on the mirror image", out.len() - on_line, out.len());
        // the line itself is kept where its image is faint (the output is
        // thinned to 400 points: every other one of 480 columns)
        assert!(on_line >= 200, "{on_line}");
    }

    const SCENE_W: usize = 640;
    const SCENE_H: usize = 160;

    /// A horizontal red stripe of `gain` over the colour `rgb`, centred on
    /// row `row`, at row `v`.
    fn stripe(rgb: [f64; 3], v: usize, row: f64, gain: f64) -> [f64; 3] {
        let g = gain * (-0.5 * ((v as f64 - row) / 1.5).powi(2)).exp();
        [rgb[0] + g, rgb[1] + 0.12 * g, rgb[2] + 0.12 * g]
    }

    /// Detect the stripe in a 640×160 scene painted by `paint(u, v)`.
    fn detect_in(paint: impl Fn(usize, usize) -> [f64; 3]) -> Vec<[f32; 2]> {
        use crate::bench::sim::YuvImage;
        let (w, h) = (SCENE_W, SCENE_H);
        let mut rgb = vec![0u8; w * h * 3];
        for v in 0..h {
            for u in 0..w {
                let px = paint(u, v);
                for c in 0..3 {
                    rgb[(v * w + u) * 3 + c] = px[c].round().clamp(0.0, 255.0) as u8;
                }
            }
        }
        let img = YuvImage::from_rgb(&rgb, w, h);
        let mut out = Vec::new();
        LaserDetector::default().detect(&img.frame().unwrap(), &Roi::full(w, h), &LaserParams::default(), &mut out);
        out
    }

    const GREY: [f64; 3] = [120.0, 120.0, 120.0];
    const TERRACOTTA: [f64; 3] = [105.0, 58.0, 52.0];
    const SATURATED_RED: [f64; 3] = [200.0, 30.0, 30.0];

    fn near_row(out: &[[f32; 2]], row: f32) -> usize {
        out.iter().filter(|q| (q[1] - row).abs() <= 1.0).count()
    }

    #[test]
    fn a_reddish_object_is_not_taken_for_the_stripe() {
        // the stripe along row 40 over the left half; a reddish object fills
        // the right half's lower rows
        let out = detect_in(|u, v| match (u < 320, v >= 60) {
            (true, _) => stripe(GREY, v, 40.3, 300.0),
            (false, true) => TERRACOTTA,
            (false, false) => GREY,
        });
        assert!(!out.is_empty());
        let stray = out.len() - near_row(&out, 40.3);
        assert_eq!(stray, 0, "{stray} of {} points on the object", out.len());
        assert!(out.iter().all(|q| q[0] < 330.0));
    }

    #[test]
    fn a_saturated_object_elsewhere_does_not_drown_a_weak_stripe() {
        // a weak stripe on a bright surface has little saturation; a
        // saturated red object in a corner sets a far higher frame peak
        let out = detect_in(|u, v| match (u >= 560 && v >= 120, v < 80) {
            (true, _) => SATURATED_RED,
            (false, true) => stripe([180.0; 3], v, 40.3, 120.0),
            (false, false) => [180.0; 3],
        });
        assert!(near_row(&out, 40.3) >= 300, "{} stripe points", near_row(&out, 40.3));
    }

    #[test]
    fn the_stripe_is_found_in_a_column_whose_highest_response_is_an_object() {
        // the object below the stripe responds more than the stripe does
        let out = detect_in(|u, v| {
            let surface = if u >= 480 && v >= 100 { SATURATED_RED } else { GREY };
            stripe(surface, v, 40.3, 200.0)
        });
        // the output is thinned evenly: the object's quarter of the columns
        // should hold a quarter of the stripe points
        let in_object_columns = out.iter().filter(|q| q[0] >= 480.0 && (q[1] - 40.3).abs() <= 1.0).count();
        let all = near_row(&out, 40.3);
        assert!(in_object_columns * 4 >= all * 9 / 10, "{in_object_columns} of {all} points under the object");
    }

    #[test]
    fn a_stripe_at_the_frame_edge_is_found() {
        // two rows from the edge: the side cut short holds only the stripe's
        // flank and must not count as its background (closer still, the
        // centroid has no floor on that side and drops the line)
        let free = near_row(&detect_in(|_, v| stripe(GREY, v, 80.3, 300.0)), 80.3);
        let edge = near_row(&detect_in(|_, v| stripe(GREY, v, 157.6, 300.0)), 157.6);
        assert!(edge * 10 >= free * 9, "{edge} points at the edge, {free} in the middle");
    }

    #[test]
    fn a_reddish_surface_does_not_pull_the_centre_to_whole_pixels() {
        // without the floor ~0.6 px
        assert!(stripe_rms(150.0, 0.12, 1.5, 40.0) < 0.1);
    }
}
