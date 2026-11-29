//! Laser-plane calibration: accumulate laser-on-board stripe lines (camera
//! frame, mm) across board orientations and fit the plane `n·X = d` the
//! rigidly mounted line laser sweeps. Port of the desktop prototype's `laser_plane.py`.

use serde::Deserialize;

use crate::geom::{M3, V3, add, cross, dot, mean_scatter, norm, scale, sub, sym3_eigen};

/// When a laser-plane fit is good enough to save.
#[derive(Deserialize, Clone, Copy, Debug, PartialEq)]
#[serde(default)]
pub struct PlaneFitCfg {
    /// RANSAC inlier band (mm): a point farther from the candidate plane is
    /// an outlier. The refit's RMS can never exceed this, so it also bounds
    /// what `max_rms_mm` can see.
    pub ransac_tol_mm: f64,
    /// Inlier RMS above this (mm) rejects the fit.
    pub max_rms_mm: f64,
    /// Fewer than this share of the points inside the band rejects the fit:
    /// many outliers mean bad poses or a wrong stripe, not a plane.
    pub min_inlier_frac: f64,
    /// The plane's tilt may be this uncertain (degrees, one sigma) at most.
    /// A low RMS says the points lie on a plane, not that the plane is pinned
    /// down: each line's points share their frame's pose error, so a few
    /// lines close together leave the tilt loose however many points they
    /// hold. 0 (or a non-finite value) switches the check off.
    pub max_tilt_sigma_deg: f64,
    /// … and its offset at the middle of the calibrated region (mm).
    pub max_offset_sigma_mm: f64,
}

impl Default for PlaneFitCfg {
    fn default() -> Self {
        // The old gate (RMS ≤ 6 mm over a 3 mm band, ≥ 40 % inliers) could
        // never fail on RMS. The desktop prototype's real fit came out at
        // 0.76 mm; 1.2 mm leaves headroom for a slightly noisier phone.
        // The benchmark prices a 0.1° plane tilt at ~1.3 mm of scan error and
        // a 0.5 mm shift at ~1.6 mm (docs/accuracy-benchmark.md). With the
        // ~0.3 mm pose error of a real frame, 0.1° takes some 40 lines spread
        // over 20 cm, where the first ten lines in a few centimetres gave
        // ~0.3°: a start to be tightened once real recordings show what a
        // hand-held calibration reaches.
        PlaneFitCfg { ransac_tol_mm: 2.5, max_rms_mm: 1.2, min_inlier_frac: 0.6, max_tilt_sigma_deg: 0.1, max_offset_sigma_mm: 0.3 }
    }
}

/// How well the collected lines pin the plane down: jackknife estimates
/// over the holds (each refit leaves the lines of one hold out), so the
/// error a hold's points share, its pose error, is counted once per hold:
/// lines taken a moment apart share most of it, and leaving one of them
/// out alone barely moves the fit while its near twin stays.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneUncertainty {
    /// One sigma of the normal's direction (degrees).
    pub tilt_deg: f64,
    /// One sigma of the plane's offset at the centroid of the points (mm).
    pub offset_mm: f64,
}

/// Running sums over a set of points (count, sum, sum of outer products):
/// the least-squares plane through any union or difference of sets.
#[derive(Clone, Copy, Debug, Default)]
struct PointSums {
    count: f64,
    sum: V3,
    sum_sq: M3,
}

impl PointSums {
    fn push(&mut self, p: V3) {
        self.count += 1.0;
        self.sum = add(self.sum, p);
        for (row, &pi) in self.sum_sq.iter_mut().zip(&p) {
            for (cell, &pj) in row.iter_mut().zip(&p) {
                *cell += pi * pj;
            }
        }
    }

    /// `self` with `other`'s points added (`sign` 1) or taken out (`sign` −1).
    fn combined(&self, other: &PointSums, sign: f64) -> PointSums {
        let mut sum_sq = self.sum_sq;
        for (row, other_row) in sum_sq.iter_mut().zip(&other.sum_sq) {
            for (cell, &o) in row.iter_mut().zip(other_row) {
                *cell += sign * o;
            }
        }
        PointSums { count: self.count + sign * other.count, sum: add(self.sum, scale(other.sum, sign)), sum_sq }
    }

    /// The least-squares plane: its unit normal (`n.z ≤ 0`) and centroid.
    fn plane(&self) -> Option<(V3, V3)> {
        if self.count < 3.0 {
            return None;
        }
        let mean = scale(self.sum, 1.0 / self.count);
        let mut scatter = self.sum_sq;
        for (row, &mi) in scatter.iter_mut().zip(&mean) {
            for (cell, &mj) in row.iter_mut().zip(&mean) {
                *cell -= self.count * mi * mj;
            }
        }
        let (_, vecs) = sym3_eigen(&scatter);
        let n = vecs[2];
        Some((if n[2] > 0.0 { scale(n, -1.0) } else { n }, mean))
    }
}

/// The jackknife over `groups` (each a set of points) of the plane `fit`,
/// on the points within `tol_mm` of it: `None` with fewer than three groups.
/// Fewest holds whose leave-one-out spread is taken for the plane's
/// uncertainty: with three or four, a fit degrees off can still look tight.
pub const MIN_HOLDS: usize = 5;

fn jackknife(groups: &[Vec<&[V3]>], fit: &PlaneFit, tol_mm: f64) -> Option<PlaneUncertainty> {
    let per_line: Vec<PointSums> = groups
        .iter()
        .map(|lines| {
            let mut sums = PointSums::default();
            lines.iter().flat_map(|pts| pts.iter()).filter(|&&p| (dot(fit.n, p) - fit.d).abs() < tol_mm).for_each(|&p| sums.push(p));
            sums
        })
        .filter(|sums| sums.count > 0.0)
        .collect();
    if per_line.len() < MIN_HOLDS {
        return None;
    }
    let total = per_line.iter().fold(PointSums::default(), |acc, line| acc.combined(line, 1.0));
    // the full fit passes through the centroid
    let (n_all, centroid) = total.plane()?;
    let (mut tilt_sq, mut offset_sq, mut used) = (0.0, 0.0, 0usize);
    for (n, m) in per_line.iter().filter_map(|line| total.combined(line, -1.0).plane()) {
        // normals are only oriented by n.z ≤ 0, which flips for a sheet
        // through the optical axis (n.z ≈ 0): compare directions, not signs
        tilt_sq += dot(n, n_all).abs().min(1.0).acos().powi(2);
        // how far this plane passes from the full fit's centroid
        offset_sq += dot(n, sub(centroid, m)).powi(2);
        used += 1;
    }
    if used < MIN_HOLDS {
        return None;
    }
    let k = (used - 1) as f64 / used as f64;
    Some(PlaneUncertainty { tilt_deg: (k * tilt_sq).sqrt().to_degrees(), offset_mm: (k * offset_sq).sqrt() })
}

/// Lines taken less than this far apart (seconds) belong to one hold, and
/// share its pose error.
pub const HOLD_GAP_S: f64 = 1.0;

/// Longest a hold lasts (seconds): a slow, steady sweep gives a line every
/// fraction of a second and never a gap, yet moves on to other viewpoints.
pub const HOLD_SPAN_S: f64 = 2.0;

/// How much looser than the auto-save limits ([`PlaneFitCfg`]) the
/// uncertainty of a forced save may be.
pub const FORCE_SLACK: f64 = 2.0;

/// Small, fast, seedable PRNG (xorshift64*) for RANSAC sampling.
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.max(1))
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    /// Uniform in `0..n` (n > 0).
    pub fn below(&mut self, n: usize) -> usize {
        (((self.next_u64() >> 11) as u128 * n as u128) >> 53) as usize
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneFit {
    /// Unit normal, oriented toward the camera (`n.z ≤ 0`).
    pub n: V3,
    pub d: f64,
    pub rms_mm: f64,
    pub inliers: usize,
}

/// RANSAC (3-point planes, most inliers within `tol_mm`), then a least-squares
/// refit on the inliers.
pub fn fit_plane_ransac(pts: &[V3], tol_mm: f64, iters: usize, rng: &mut Rng) -> Option<PlaneFit> {
    if pts.len() < 3 {
        return None;
    }
    let mut best_cnt = 0usize;
    let mut best: Option<(V3, V3)> = None;
    for _ in 0..iters {
        let a = pts[rng.below(pts.len())];
        let b = pts[rng.below(pts.len())];
        let c = pts[rng.below(pts.len())];
        let nrm = cross(sub(b, a), sub(c, a));
        let ln = norm(nrm);
        if ln < 1e-9 {
            continue;
        }
        let nrm = scale(nrm, 1.0 / ln);
        let cnt = pts.iter().filter(|&&p| dot(sub(p, a), nrm).abs() < tol_mm).count();
        if cnt > best_cnt {
            best_cnt = cnt;
            best = Some((a, nrm));
        }
    }
    let (a, nrm) = best?;
    if best_cnt < 3 {
        return None;
    }
    let inl: Vec<V3> = pts.iter().copied().filter(|&p| dot(sub(p, a), nrm).abs() < tol_mm).collect();
    let (centroid, s) = mean_scatter(&inl)?;
    let (_, vecs) = sym3_eigen(&s);
    let mut n = vecs[2];
    if n[2] > 0.0 {
        n = scale(n, -1.0);
    }
    let d = dot(n, centroid);
    let ss: f64 = inl.iter().map(|&p| dot(sub(p, centroid), n).powi(2)).sum();
    Some(PlaneFit { n, d, rms_mm: (ss / inl.len() as f64).sqrt(), inliers: best_cnt })
}

/// Collects stripe lines until there are enough DISTINCT orientations to pin
/// the plane down. One board pose dumps hundreds of collinear points yet
/// constrains the plane no better than two, so holding still must not make it
/// "ready": a frame only counts when its line differs (angle or offset) from
/// every line already held.
#[derive(Clone, Debug)]
pub struct PlaneCalibrator {
    pub min_lines: usize,
    pub fit: PlaneFitCfg,
    pub max_points: usize,
    pub line_min_pts: usize,
    pub dup_angle_deg: f64,
    pub dup_offset_mm: f64,
    /// Least spread of the points across the lines (mm, the cloud's second
    /// principal standard deviation) before a fit is tried.
    pub min_spread_mm: f64,
    lines: Vec<(V3, V3)>,
    /// The hold each line was taken in (lines less than [`HOLD_GAP_S`]
    /// apart share one, for at most [`HOLD_SPAN_S`]), when that hold began
    /// and when the last line was taken.
    line_hold: Vec<usize>,
    hold_start_s: f64,
    last_line_s: Option<f64>,
    /// The latest line offered repeats one of an earlier hold (see
    /// [`Self::repeating`]).
    repeating: bool,
    pts: Vec<V3>,
    /// Where each line's points end in `pts`.
    line_ends: Vec<usize>,
    // running sums for the O(1) spread
    sum: V3,
    sum_sq: M3,
    pub last_rms: Option<f64>,
    /// Inlier share of the last fit.
    pub last_inlier_frac: Option<f64>,
    /// How well the last fit's lines pin the plane down.
    pub last_uncertainty: Option<PlaneUncertainty>,
    rng: Rng,
}

impl PlaneCalibrator {
    pub fn new(min_lines: usize) -> Self {
        PlaneCalibrator {
            min_lines,
            fit: PlaneFitCfg::default(),
            max_points: 20_000,
            line_min_pts: 8,
            dup_angle_deg: 4.0,
            dup_offset_mm: 8.0,
            min_spread_mm: 10.0,
            lines: Vec::new(),
            line_hold: Vec::new(),
            hold_start_s: 0.0,
            last_line_s: None,
            repeating: false,
            pts: Vec::new(),
            line_ends: Vec::new(),
            sum: [0.0; 3],
            sum_sq: [[0.0; 3]; 3],
            last_rms: None,
            last_inlier_frac: None,
            last_uncertainty: None,
            rng: Rng::new(0x9E37_79B9_7F4A_7C15),
        }
    }

    /// Add one frame's laser-on-board points, taken at `t_s` (seconds, any
    /// monotonic clock). Returns the number of distinct lines held.
    pub fn add(&mut self, cam_pts: &[V3], t_s: f64) -> usize {
        if cam_pts.len() < self.line_min_pts {
            return self.lines.len();
        }
        let Some((cen, s)) = mean_scatter(cam_pts) else { return self.lines.len() };
        let (vals, vecs) = sym3_eigen(&s);
        if vals[0] < 1e-12 {
            return self.lines.len();
        }
        let dir = vecs[0];
        let cos_dup = self.dup_angle_deg.to_radians().cos();
        let in_hold = self.last_line_s.is_some_and(|last| (t_s - last).abs() < HOLD_GAP_S && (t_s - self.hold_start_s).abs() < HOLD_SPAN_S);
        let current_hold = self.line_hold.last().copied().filter(|_| in_hold);
        let dup = self.lines.iter().position(|&(d0, c0)| {
            let cosang = dot(dir, d0).abs().min(1.0);
            let dc = sub(cen, c0);
            let off = norm(sub(dc, scale(d0, dot(dc, d0))));
            cosang > cos_dup && off < self.dup_offset_mm
        });
        if let Some(i) = dup {
            // the hold that took the line goes on; any other repeats it
            self.repeating = current_hold != Some(self.line_hold[i]);
            return self.lines.len();
        }
        self.repeating = false;
        let hold = match (current_hold, self.line_hold.last()) {
            (Some(h), _) => h,
            (_, last) => {
                self.hold_start_s = t_s;
                last.map_or(0, |h| h + 1)
            }
        };
        self.line_hold.push(hold);
        self.last_line_s = Some(t_s);
        self.lines.push((dir, cen));
        for &p in cam_pts {
            self.sum = add(self.sum, p);
            for i in 0..3 {
                for j in 0..3 {
                    self.sum_sq[i][j] += p[i] * p[j];
                }
            }
        }
        self.pts.extend_from_slice(cam_pts);
        self.line_ends.push(self.pts.len());
        self.lines.len()
    }

    pub fn reset(&mut self) {
        self.lines.clear();
        self.line_hold.clear();
        self.hold_start_s = 0.0;
        self.last_line_s = None;
        self.repeating = false;
        self.pts.clear();
        self.line_ends.clear();
        self.sum = [0.0; 3];
        self.sum_sq = [[0.0; 3]; 3];
        self.last_rms = None;
        self.last_inlier_frac = None;
        self.last_uncertainty = None;
    }

    /// The latest line offered was taken already, at an earlier hold or
    /// longer ago than a hold lasts ([`HOLD_SPAN_S`]): the phone is held as
    /// before, and only another height or tilt adds a line.
    pub fn repeating(&self) -> bool {
        self.repeating
    }

    pub fn n_lines(&self) -> usize {
        self.lines.len()
    }

    pub fn count(&self) -> usize {
        self.pts.len()
    }

    /// How far the collected points spread across the lines: the standard
    /// deviation (mm) along the cloud's second principal axis. ~0 when every
    /// line lies on one line (degenerate); a hand moving the phone 5 cm up
    /// and down between holds gives some 15 mm. Unlike a ratio of singular
    /// values it does not shrink when a wider view makes the lines longer.
    pub fn spread_mm(&self) -> f64 {
        let n = self.pts.len() as f64;
        if n < 3.0 {
            return 0.0;
        }
        let mean = scale(self.sum, 1.0 / n);
        let mut s = self.sum_sq;
        for i in 0..3 {
            for j in 0..3 {
                s[i][j] -= n * mean[i] * mean[j];
            }
        }
        let (vals, _) = sym3_eigen(&s);
        (vals[1].max(0.0) / n).sqrt()
    }

    /// Distinct holds so far.
    pub fn n_holds(&self) -> usize {
        self.line_hold.last().map_or(0, |h| h + 1)
    }

    /// Enough lines with real 2-D coverage; fit quality is gated in `solve`.
    pub fn ready(&self) -> bool {
        self.n_lines() >= self.min_lines && self.spread_mm() >= self.min_spread_mm
    }

    /// Fit + validate. `force` saves a fit the lines do not pin down well
    /// enough yet, but never one that is not a plane or not known: its
    /// inlier RMS and share must pass ([`PlaneFitCfg`]), its lines must
    /// spread at least half of [`Self::min_spread_mm`], and its uncertainty
    /// must be measured and within [`FORCE_SLACK`] times the limits.
    pub fn solve(&mut self, force: bool) -> Option<PlaneFit> {
        if self.n_lines() < 3 {
            return None;
        }
        let sample: Vec<V3> = if self.pts.len() > self.max_points {
            // partial Fisher–Yates: a uniform sample without replacement
            let mut idx: Vec<usize> = (0..self.pts.len()).collect();
            for i in 0..self.max_points {
                let j = i + self.rng.below(idx.len() - i);
                idx.swap(i, j);
            }
            idx[..self.max_points].iter().map(|&i| self.pts[i]).collect()
        } else {
            self.pts.clone()
        };
        let fit = fit_plane_ransac(&sample, self.fit.ransac_tol_mm, 250, &mut self.rng)?;
        self.last_rms = Some(fit.rms_mm);
        self.last_inlier_frac = Some(fit.inliers as f64 / sample.len() as f64);
        let mut groups: Vec<Vec<&[V3]>> = vec![Vec::new(); self.n_holds()];
        let mut start = 0;
        for (&end, &hold) in self.line_ends.iter().zip(&self.line_hold) {
            groups[hold].push(&self.pts[start..end]);
            start = end;
        }
        self.last_uncertainty = jackknife(&groups, &fit, self.fit.ransac_tol_mm);
        let accepted = if force {
            self.is_plane(&fit, sample.len()) && self.spread_mm() >= 0.5 * self.min_spread_mm && self.pinned_within(FORCE_SLACK)
        } else {
            self.acceptable(&fit, sample.len())
        };
        accepted.then_some(fit)
    }

    /// The fit passes the quality gate.
    pub fn acceptable(&self, fit: &PlaneFit, n_points: usize) -> bool {
        self.is_plane(fit, n_points) && self.pinned_down()
    }

    /// The points lie on a plane: inlier RMS and share pass.
    fn is_plane(&self, fit: &PlaneFit, n_points: usize) -> bool {
        fit.rms_mm <= self.fit.max_rms_mm && (fit.inliers as f64) >= self.fit.min_inlier_frac * n_points as f64
    }

    /// The last fit's lines pin the plane down well enough.
    pub fn pinned_down(&self) -> bool {
        self.pinned_within(1.0)
    }

    /// The last fit's uncertainty is known and within `slack` times the limits.
    fn pinned_within(&self, slack: f64) -> bool {
        let within = |x: f64, limit: f64| !(limit.is_finite() && limit > 0.0) || x <= slack * limit;
        self.last_uncertainty
            .is_some_and(|u| within(u.tilt_deg, self.fit.max_tilt_sigma_deg) && within(u.offset_mm, self.fit.max_offset_sigma_mm))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::normalize;

    fn plane_line(n: V3, d: f64, along: V3, origin_off: f64, rng: &mut Rng) -> Vec<V3> {
        // points on n·X = d, spread along `along` (projected into the plane)
        let along = normalize(sub(along, scale(n, dot(along, n)))).unwrap();
        let base = add(scale(n, d), scale(normalize(cross(n, along)).unwrap(), origin_off));
        (0..60)
            .map(|i| {
                let jitter = (rng.below(1000) as f64 / 1000.0 - 0.5) * 0.4;
                add(add(base, scale(along, i as f64 * 3.0 - 90.0)), scale(n, jitter))
            })
            .collect()
    }

    #[test]
    fn ransac_recovers_plane_with_outliers() {
        let n = normalize([0.86, -0.22, -0.45]).unwrap();
        let d = -165.0;
        let mut rng = Rng::new(7);
        let mut pts = Vec::new();
        for k in 0..6 {
            pts.extend(plane_line(n, d, [1.0, k as f64 * 0.4, 0.3], k as f64 * 15.0, &mut rng));
        }
        for i in 0..40 {
            pts.push([i as f64 * 7.0, 300.0 - i as f64, 500.0]);
        }
        let fit = fit_plane_ransac(&pts, 3.0, 250, &mut rng).unwrap();
        assert!(dot(fit.n, n).abs() > 0.9999, "{:?}", fit.n);
        assert!((fit.d.abs() - d.abs()).abs() < 0.5);
        assert!(fit.rms_mm < 0.3);
        assert!(fit.n[2] <= 0.0);
    }

    #[test]
    fn calibrator_counts_distinct_lines_only() {
        let n = normalize([0.8, -0.2, -0.5]).unwrap();
        let mut rng = Rng::new(3);
        let mut cal = PlaneCalibrator::new(5);
        let line = plane_line(n, -160.0, [1.0, 0.0, 0.2], 0.0, &mut rng);
        assert_eq!(cal.add(&line, 0.0), 1);
        assert_eq!(cal.add(&line, 0.1), 1, "duplicate orientation must not count");
        for k in 1..6 {
            cal.add(&plane_line(n, -160.0, [1.0, k as f64 * 0.5, 0.2], k as f64 * 20.0, &mut rng), 10.0 * k as f64);
        }
        assert!(cal.n_lines() >= 5);
        assert!(cal.spread_mm() > cal.min_spread_mm, "spread {}", cal.spread_mm());
        assert!(cal.ready());
        let fit = cal.solve(false).unwrap();
        assert!(dot(fit.n, n).abs() > 0.999);
    }

    #[test]
    fn a_line_held_again_later_is_a_repeat_not_the_same_hold() {
        let n = normalize([0.8, -0.2, -0.5]).unwrap();
        let mut rng = Rng::new(3);
        let mut cal = PlaneCalibrator::new(5);
        let line = plane_line(n, -160.0, [1.0, 0.0, 0.2], 0.0, &mut rng);
        cal.add(&line, 0.0);
        // the hold that took it goes on
        cal.add(&line, 0.3);
        assert!(!cal.repeating());
        // the same height and tilt again, at a later hold
        cal.add(&line, 5.0);
        assert!(cal.repeating());
        // another one adds a line and ends the repeat
        assert_eq!(cal.add(&plane_line(n, -160.0, [1.0, 1.0, 0.2], 30.0, &mut rng), 6.0), 2);
        assert!(!cal.repeating());
        cal.reset();
        assert!(!cal.repeating());
    }

    /// Lines on the plane with Gaussian-ish depth noise of about `sigma` mm.
    fn noisy_calibrator(sigma: f64, outliers: usize) -> PlaneCalibrator {
        let n = normalize([0.8, -0.2, -0.5]).unwrap();
        let mut rng = Rng::new(11);
        let mut cal = PlaneCalibrator::new(5);
        for k in 0..8 {
            let mut line = plane_line(n, -160.0, [1.0, k as f64 * 0.4, 0.2], k as f64 * 18.0, &mut rng);
            for p in &mut line {
                // sum of 4 uniforms ≈ normal, std = sigma
                let g: f64 = (0..4).map(|_| rng.below(1_000_000) as f64 / 1e6 - 0.5).sum::<f64>() * (3.0f64).sqrt();
                *p = add(*p, scale(n, g * sigma));
            }
            cal.add(&line, 10.0 * k as f64);
        }
        for i in 0..outliers {
            let f = i as f64;
            cal.pts.push([f * 3.0 % 200.0 - 100.0, (f * 7.0) % 150.0 - 75.0, 400.0 + (f * 13.0) % 200.0]);
        }
        cal
    }

    #[test]
    fn plane_gate_accepts_a_clean_fit_and_rejects_noise_and_outliers() {
        let mut clean = noisy_calibrator(0.3, 0);
        assert!(clean.solve(false).is_some(), "rms {:?}", clean.last_rms);

        // ~2 mm depth noise: a fit that the old 6 mm gate let through
        let mut noisy = noisy_calibrator(2.0, 0);
        assert!(noisy.solve(false).is_none(), "rms {:?}", noisy.last_rms);
        assert!(noisy.last_rms.unwrap() > PlaneFitCfg::default().max_rms_mm);
        let old =
            PlaneFitCfg { ransac_tol_mm: 3.0, max_rms_mm: 6.0, min_inlier_frac: 0.4, max_tilt_sigma_deg: 0.0, max_offset_sigma_mm: 0.0 };
        noisy.fit = old;
        assert!(noisy.solve(false).is_some(), "the old thresholds accepted it");
        // force saves a loose plane, never one its points do not lie on
        assert!(noisy_calibrator(2.0, 0).solve(true).is_none(), "force saved a noisy fit");

        // half the points off the plane
        let mut cal = noisy_calibrator(0.3, 480);
        assert!(cal.solve(false).is_none());
        assert!(cal.last_inlier_frac.unwrap() < 0.6, "{:?}", cal.last_inlier_frac);
    }

    /// `count` lines on the plane, `gap` mm apart across the stripe, each
    /// shifted as a whole by up to ±`pose_err` mm off the plane, the way one
    /// frame's pose error moves all of its points together.
    fn lines_with_pose_error(count: usize, gap: f64, pose_err: f64) -> PlaneCalibrator {
        let n = normalize([0.8, -0.2, -0.5]).unwrap();
        let mut rng = Rng::new(5);
        let mut cal = PlaneCalibrator::new(3);
        for k in 0..count {
            let shift = (rng.below(1000) as f64 / 1000.0 - 0.5) * 2.0 * pose_err;
            let line: Vec<V3> = plane_line(n, -160.0, [1.0, 0.1 * (k % 3) as f64, 0.2], k as f64 * gap, &mut rng)
                .into_iter()
                .map(|p| add(p, scale(n, shift)))
                .collect();
            cal.add(&line, 10.0 * k as f64);
        }
        cal
    }

    #[test]
    fn a_low_rms_from_a_few_close_lines_does_not_pin_the_plane_down() {
        // ten lines within 4 cm: every point lies on a plane, the tilt is loose
        let mut close = lines_with_pose_error(10, 4.0, 0.6);
        assert!(close.ready(), "spread {}", close.spread_mm());
        assert!(close.solve(false).is_none());
        assert!(close.last_rms.unwrap() < PlaneFitCfg::default().max_rms_mm);
        let u = close.last_uncertainty.unwrap();
        assert!(u.tilt_deg > PlaneFitCfg::default().max_tilt_sigma_deg, "{u:?}");
        // force saves it only while the tilt is known to within the slack
        let forced = close.solve(true).is_some();
        assert_eq!(forced, u.tilt_deg <= FORCE_SLACK * PlaneFitCfg::default().max_tilt_sigma_deg, "{u:?}");
        // four holds tell no uncertainty: nothing to save, forced or not
        let mut few = lines_with_pose_error(4, 30.0, 0.6);
        assert!(few.solve(true).is_none() && few.last_uncertainty.is_none());

        // the same pose error over many lines across 20 cm: pinned down
        let mut wide = lines_with_pose_error(40, 5.0, 0.6);
        assert!(wide.solve(false).is_some(), "{:?}", wide.last_uncertainty);
        let u = wide.last_uncertainty.unwrap();
        let cfg = PlaneFitCfg::default();
        assert!(u.tilt_deg < cfg.max_tilt_sigma_deg && u.offset_mm < cfg.max_offset_sigma_mm, "{u:?}");
    }

    #[test]
    fn lines_taken_in_one_hold_count_once() {
        // twelve holds, each giving three slightly different lines a moment
        // apart that share the hold's pose error
        let n = normalize([0.8, -0.2, -0.5]).unwrap();
        let build = |gap_s: f64| {
            let mut rng = Rng::new(9);
            let mut cal = PlaneCalibrator::new(3);
            for hold in 0..12 {
                let shift = (rng.below(1000) as f64 / 1000.0 - 0.5) * 1.2;
                for twin in 0..3 {
                    let line: Vec<V3> =
                        plane_line(n, -160.0, [1.0, 0.1 * twin as f64, 0.2], hold as f64 * 12.0 + twin as f64 * 9.0, &mut rng)
                            .into_iter()
                            .map(|p| add(p, scale(n, shift)))
                            .collect();
                    cal.add(&line, hold as f64 * 10.0 + twin as f64 * gap_s);
                }
            }
            cal.solve(true);
            cal
        };
        let held = build(0.2);
        assert_eq!(held.n_holds(), 12);
        let as_if_independent = build(3.0);
        assert_eq!(as_if_independent.n_holds(), 36);
        let (u_held, u_ind) = (held.last_uncertainty.unwrap(), as_if_independent.last_uncertainty.unwrap());
        // leaving one twin out hid the shared error: about sqrt(3) too small
        assert!(u_held.tilt_deg > 1.4 * u_ind.tilt_deg, "{u_held:?} vs {u_ind:?}");
    }

    #[test]
    fn a_sheet_through_the_optical_axis_has_a_sound_uncertainty() {
        // n.z = 0: leave-one-out normals may come out with either sign
        let n = normalize([1.0, 0.0, 0.0]).unwrap();
        let mut rng = Rng::new(21);
        let mut cal = PlaneCalibrator::new(3);
        for k in 0..20 {
            let line = plane_line(n, 60.0, [0.0, 0.3 * (k % 4) as f64, 1.0], k as f64 * 8.0 - 80.0, &mut rng);
            cal.add(&line, 10.0 * k as f64);
        }
        cal.solve(true).unwrap();
        let u = cal.last_uncertainty.unwrap();
        assert!(u.tilt_deg < 0.1, "{u:?}");
    }

    #[test]
    fn rng_below_stays_in_range() {
        let mut r = Rng::new(42);
        assert!((0..10_000).all(|_| r.below(7) < 7));
    }
}
