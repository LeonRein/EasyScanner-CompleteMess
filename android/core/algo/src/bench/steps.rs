//! The printed step block (cad/models/reference_steps.py): a reference
//! object whose step heights are known, so a real scan has a truth to be
//! measured against.
//!
//! Its tops are horizontal faces, printed as top layers: flat, and as high
//! as the slicer's layers make them, which a caliper's depth rod confirms
//! to about 0.02 mm. The fit finds each top among the scan's points, fits a
//! plane to it, and compares the heights between the tops with the
//! reference. Differences between faces of one object do not depend on
//! where the object stands or how the board is bent under it.

use serde::{Deserialize, Serialize};

use crate::geom::V3;
use crate::linalg::solve_dense;

/// The block's step tops: their heights above its bottom face (mm), as
/// designed or as measured with a caliper.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StepBlock {
    pub heights_mm: Vec<f64>,
}

impl StepBlock {
    /// The block as designed (cad/models/reference_steps.py, `PARAMS`).
    pub fn nominal() -> StepBlock {
        StepBlock { heights_mm: vec![5.0, 10.0, 20.0, 35.0] }
    }
}

/// One top as the scan shows it.
#[derive(Clone, Copy, Debug, Serialize)]
pub struct TopFit {
    /// Its reference height above the block's bottom (mm).
    pub reference_mm: f64,
    /// Its height above the lowest top, at the block's centre (mm), and the
    /// reference for that.
    pub rise_mm: f64,
    pub reference_rise_mm: f64,
    /// Points on the plane, and their distance RMS from it (mm): the flatness the scan shows.
    pub n: usize,
    pub rms_mm: f64,
    /// Tilt against the lowest top (degrees): the tops are parallel.
    pub tilt_deg: f64,
}

impl TopFit {
    pub fn error_mm(&self) -> f64 {
        self.rise_mm - self.reference_rise_mm
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct StepFit {
    pub tops: Vec<TopFit>,
    /// Points of the scan no top took.
    pub unassigned: usize,
}

impl StepFit {
    /// The largest height error of a top against the lowest one (mm).
    pub fn max_error_mm(&self) -> f64 {
        self.tops.iter().map(|t| t.error_mm().abs()).fold(0.0, f64::max)
    }
}

/// Points on the plane need at least this many for a top to count.
const MIN_POINTS: usize = 50;
/// How far a point may be from its top's height to be tried for it (mm),
/// at most: half the smallest gap between tops otherwise.
const MAX_WINDOW_MM: f64 = 2.0;

/// Fit the tops of `block` in `pts` (a scan in the board frame: the board's
/// normal is ±z, the block stands on it). `None` when the lowest top or too
/// few tops are found.
pub fn fit_steps(pts: &[V3], block: &StepBlock) -> Option<StepFit> {
    let mut heights = block.heights_mm.clone();
    heights.sort_by(f64::total_cmp);
    if heights.len() < 2 || pts.len() < MIN_POINTS {
        return None;
    }
    // the side of the board the points are on (the board frame's z points
    // into the table or out of it, depending on the board's face)
    let mut zs: Vec<f64> = pts.iter().map(|p| p[2]).collect();
    zs.sort_by(f64::total_cmp);
    let up = if zs[zs.len() / 2] < 0.0 { -1.0 } else { 1.0 };
    let gap = heights.windows(2).map(|w| w[1] - w[0]).fold(f64::INFINITY, f64::min);
    let window = (gap / 2.0).min(MAX_WINDOW_MM);
    // the block's bottom: below the lowest top by its height, taken from the
    // highest dense layer of points near it
    let base = bottom_level(pts, up, &heights, window)?;
    let mut planes = Vec::new();
    let mut taken = 0;
    for &h in &heights {
        let near: Vec<V3> = pts.iter().filter(|p| (up * p[2] - base - h).abs() <= window).copied().collect();
        let plane = (near.len() >= MIN_POINTS).then(|| fit_height_plane(&near, up)).flatten();
        if let Some(p) = &plane {
            taken += p.n;
        }
        planes.push((h, plane));
    }
    let (h0, lowest) = match &planes[0] {
        (h, Some(p)) => (*h, *p),
        _ => return None,
    };
    // every top's height at one point: the middle of the points on them
    let on_tops: Vec<[f64; 2]> = planes.iter().filter_map(|(_, p)| p.map(|p| p.centre)).collect();
    let at = [
        on_tops.iter().map(|c| c[0]).sum::<f64>() / on_tops.len() as f64,
        on_tops.iter().map(|c| c[1]).sum::<f64>() / on_tops.len() as f64,
    ];
    let tops: Vec<TopFit> = planes
        .iter()
        .filter_map(|(h, p)| {
            let p = (*p)?;
            Some(TopFit {
                reference_mm: *h,
                rise_mm: p.height_at(at) - lowest.height_at(at),
                reference_rise_mm: h - h0,
                n: p.n,
                rms_mm: p.rms,
                tilt_deg: p.tilt_to(&lowest).to_degrees(),
            })
        })
        .collect();
    (tops.len() >= 2).then(|| StepFit { tops, unassigned: pts.len() - taken })
}

/// The block's bottom level (`up`·z, mm): the lowest top's points lie
/// `heights[0]` above it. Tried from the board (0) up to 5 mm, as the board
/// may be bent or the block may stand on a few stray points.
fn bottom_level(pts: &[V3], up: f64, heights: &[f64], window: f64) -> Option<f64> {
    let count =
        |base: f64| heights.iter().map(|h| pts.iter().filter(|p| (up * p[2] - base - h).abs() <= window / 2.0).count()).sum::<usize>();
    let steps = (0..=100).map(|i| -2.5 + i as f64 * 0.05);
    let (best, n) = steps.map(|b| (b, count(b))).max_by_key(|(_, n)| *n)?;
    (n >= MIN_POINTS).then_some(best)
}

/// `up`·z = a·x + b·y + c over the points, with outliers dropped (3 σ, at least 0.05 mm).
#[derive(Clone, Copy, Debug)]
struct HeightPlane {
    a: f64,
    b: f64,
    c: f64,
    centre: [f64; 2],
    n: usize,
    rms: f64,
}

impl HeightPlane {
    fn height_at(&self, p: [f64; 2]) -> f64 {
        self.a * p[0] + self.b * p[1] + self.c
    }

    fn tilt_to(&self, other: &HeightPlane) -> f64 {
        let n = |p: &HeightPlane| {
            let l = (p.a * p.a + p.b * p.b + 1.0).sqrt();
            [-p.a / l, -p.b / l, 1.0 / l]
        };
        let (u, v) = (n(self), n(other));
        (u[0] * v[0] + u[1] * v[1] + u[2] * v[2]).clamp(-1.0, 1.0).acos()
    }
}

/// Half the height band the first fit takes its points from (mm).
const SEED_BAND_MM: f64 = 0.5;

fn fit_height_plane(pts: &[V3], up: f64) -> Option<HeightPlane> {
    // start from the densest band of heights: a riser's or a stray point's
    // lever would tilt a first fit through all of them
    let mut hs: Vec<f64> = pts.iter().map(|p| up * p[2]).collect();
    hs.sort_by(f64::total_cmp);
    let mut best = (0, 0);
    let mut lo = 0;
    for hi in 0..hs.len() {
        while hs[hi] - hs[lo] > 2.0 * SEED_BAND_MM {
            lo += 1;
        }
        if hi - lo > best.1 - best.0 {
            best = (lo, hi);
        }
    }
    let (band_lo, band_hi) = (hs[best.0], hs[best.1]);
    let mut keep: Vec<V3> = pts.iter().filter(|p| (band_lo..=band_hi).contains(&(up * p[2]))).copied().collect();
    let mut fit = None;
    for _ in 0..5 {
        let p = plane_ls(&keep, up)?;
        let res: Vec<f64> = pts.iter().map(|q| up * q[2] - p.height_at([q[0], q[1]])).collect();
        let mut abs: Vec<f64> = res.iter().map(|r| r.abs()).collect();
        abs.sort_by(f64::total_cmp);
        let limit = (3.0 * 1.4826 * abs[abs.len() / 2]).max(0.05);
        let next: Vec<V3> = pts.iter().zip(&res).filter(|(_, r)| r.abs() <= limit).map(|(q, _)| *q).collect();
        let kept: Vec<f64> = res.iter().copied().filter(|r| r.abs() <= limit).collect();
        let rms = (kept.iter().map(|r| r * r).sum::<f64>() / kept.len().max(1) as f64).sqrt();
        fit = Some(HeightPlane { n: next.len(), rms, ..p });
        if next.len() == keep.len() || next.len() < MIN_POINTS {
            break;
        }
        keep = next;
    }
    fit
}

fn plane_ls(pts: &[V3], up: f64) -> Option<HeightPlane> {
    if pts.len() < 3 {
        return None;
    }
    let n = pts.len() as f64;
    let centre = [pts.iter().map(|p| p[0]).sum::<f64>() / n, pts.iter().map(|p| p[1]).sum::<f64>() / n];
    let mut ata = vec![vec![0.0; 3]; 3];
    let mut atb = vec![0.0; 3];
    for p in pts {
        // centred, for conditioning
        let row = [p[0] - centre[0], p[1] - centre[1], 1.0];
        for i in 0..3 {
            for j in 0..3 {
                ata[i][j] += row[i] * row[j];
            }
            atb[i] += row[i] * up * p[2];
        }
    }
    let s = solve_dense(ata, atb)?;
    Some(HeightPlane { a: s[0], b: s[1], c: s[2] - s[0] * centre[0] - s[1] * centre[1], centre, n: pts.len(), rms: 0.0 })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A scan of the block: points on each top of `heights` (strips 14 mm
    /// wide in x, 40 mm deep in y), standing at `lift` on a board tilted by
    /// `slope` (mm per mm in x), z pointing down into the table, with `noise`.
    fn scan(heights: &[f64], lift: f64, slope: f64, noise: f64) -> Vec<V3> {
        let mut pts = Vec::new();
        let mut rng = 12345u64;
        let mut rand = move || {
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((rng >> 33) as f64 / (1u64 << 31) as f64) - 0.5
        };
        for (k, h) in heights.iter().enumerate() {
            for i in 0..30 {
                for j in 0..40 {
                    let x = 100.0 + 14.0 * k as f64 + 0.45 * i as f64;
                    let y = 80.0 + j as f64;
                    let z = -(lift + slope * x + h) + noise * rand();
                    pts.push([x, y, z]);
                }
            }
        }
        // the risers' points, and stray ones
        for i in 0..200 {
            pts.push([114.0, 80.0 + 0.2 * i as f64, -(lift + 7.5)]);
        }
        pts
    }

    #[test]
    fn finds_every_top_and_measures_its_rise() {
        let block = StepBlock::nominal();
        let fit = fit_steps(&scan(&block.heights_mm, 0.3, 0.004, 0.1), &block).unwrap();
        assert_eq!(fit.tops.len(), 4);
        for t in &fit.tops {
            assert!(t.error_mm().abs() < 0.02, "{t:?}");
            assert!(t.tilt_deg < 0.05, "{t:?}");
            assert!((t.rms_mm - 0.1 / 12f64.sqrt()).abs() < 0.01, "{t:?}");
        }
    }

    #[test]
    fn a_scale_error_shows_as_a_rise_error() {
        // a scan 1 % too tall: the 30 mm rise of the top step reads 0.3 mm high
        let block = StepBlock::nominal();
        let tall: Vec<f64> = block.heights_mm.iter().map(|h| h * 1.01).collect();
        let fit = fit_steps(&scan(&tall, 0.0, 0.0, 0.05), &block).unwrap();
        let top = fit.tops.last().unwrap();
        assert!((top.error_mm() - 0.30).abs() < 0.02, "{top:?}");
        assert!((fit.max_error_mm() - 0.30).abs() < 0.02);
    }

    #[test]
    fn too_few_points_is_no_fit() {
        assert!(fit_steps(&[[0.0, 0.0, 1.0]; 10], &StepBlock::nominal()).is_none());
    }
}
