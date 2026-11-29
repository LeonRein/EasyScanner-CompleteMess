//! The finished scan, cleaned for export. The raw cloud holds every point of
//! every kept frame: a surface swept twice is there twice, each copy with its
//! own stripe noise, and a speck of a stray reflection is a point like any
//! other. Two passes turn it into the cloud a user meshes:
//!
//! 1. **Voxel merge.** Points in one cubic voxel become their mean (and
//!    their mean colour): repeated sweeps average out instead of thickening
//!    the surface, and the cloud's size follows the object, not the scan time.
//! 2. **Isolated voxels dropped.** A voxel with fewer than
//!    [`CleanCfg::min_neighbours`] other voxels within
//!    [`CleanCfg::radius_mm`] is not on a surface: a single stray point, a
//!    short stray trace. A surface seen even once is a line of voxels, each
//!    with neighbours along it.

use serde::{Deserialize, Serialize};

use crate::cloud::PointCloud;
use crate::geom::V3;

/// How the exported cloud is cleaned.
#[derive(Deserialize, Clone, Copy, Debug, PartialEq)]
#[serde(default)]
pub struct CleanCfg {
    /// Edge of the merging voxel (mm); 0 (or non-finite) keeps every point.
    pub voxel_mm: f64,
    /// Radius of the neighbourhood a voxel needs neighbours in (mm).
    pub radius_mm: f64,
    /// Fewest other voxels within the radius; 0 keeps every voxel.
    pub min_neighbours: usize,
}

impl Default for CleanCfg {
    fn default() -> Self {
        // The stripe's noise is ~0.2–0.3 mm at scanning distance: a 0.4 mm
        // voxel averages repeated sweeps without blurring the surface. The
        // detector keeps up to 400 points of a line, 1–2 mm apart on a
        // large object (more on a steep one), and a brisk sweep leaves its
        // lines up to ~5 mm apart: three neighbours within 6 mm keep such a
        // surface swept once, and drop specks and short stray traces.
        CleanCfg { voxel_mm: 0.4, radius_mm: 6.0, min_neighbours: 3 }
    }
}

/// Bits of a cell index per axis in a [`cell_key`]: ±2^20 cells, ±400 m at
/// 0.4 mm, far beyond any scan volume.
const AXIS_BITS: u32 = 21;
const AXIS_MAX: i64 = (1 << AXIS_BITS) - 1;
const AXIS_BIAS: i64 = 1 << (AXIS_BITS - 1);

/// One cell's index along an axis, biased to be non-negative.
fn axis_cell(x: f64, size: f64) -> i64 {
    ((x / size).floor() as i64 + AXIS_BIAS).clamp(0, AXIS_MAX)
}

fn pack(cx: i64, cy: i64, cz: i64) -> u64 {
    ((cx as u64) << (2 * AXIS_BITS)) | ((cy as u64) << AXIS_BITS) | cz as u64
}

/// The cube of edge `size` that holds `p`, as one integer ordered by
/// (x, y, z) cell: sorting by it groups each cell's points together, and
/// a column of cells along z is one run of consecutive keys.
fn cell_key(p: V3, size: f64) -> u64 {
    pack(axis_cell(p[0], size), axis_cell(p[1], size), axis_cell(p[2], size))
}

/// What [`clean`] did, for the session's summary.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize)]
pub struct CleanStats {
    pub raw_points: usize,
    /// Voxels after the merge.
    pub merged: usize,
    /// Voxels dropped as isolated.
    pub isolated: usize,
}

/// The cleaned copy of `raw` (see the module docs), with what was done.
///
/// It sorts the points by voxel instead of hashing them: a 6-million-point
/// cloud needs 12 bytes a point beside it, and the output is in voxel order,
/// so the same scan always gives the same file.
pub fn clean(raw: &PointCloud, cfg: &CleanCfg) -> (PointCloud, CleanStats) {
    let mut stats = CleanStats { raw_points: raw.len(), ..CleanStats::default() };
    if !(cfg.voxel_mm.is_finite() && cfg.voxel_mm > 0.0) {
        let mut out = PointCloud::new(raw.len());
        for (p, c) in raw.points() {
            out.push(p, c);
        }
        stats.merged = out.len();
        return (out, stats);
    }
    let mut order: Vec<(u64, u32)> = raw.points().enumerate().map(|(i, (p, _))| (cell_key(p, cfg.voxel_mm), i as u32)).collect();
    order.sort_unstable();
    let mut merged: Vec<(V3, [u8; 3])> = Vec::new();
    for run in order.chunk_by(|a, b| a.0 == b.0) {
        let (mut sum, mut rgb) = ([0.0; 3], [0u32; 3]);
        for &(_, i) in run {
            let (p, c) = raw.get(i as usize);
            sum = [sum[0] + p[0], sum[1] + p[1], sum[2] + p[2]];
            for (acc, &ch) in rgb.iter_mut().zip(&c) {
                *acc += u32::from(ch);
            }
        }
        let n = run.len() as f64;
        let k = run.len() as u32;
        merged.push(([sum[0] / n, sum[1] / n, sum[2] / n], rgb.map(|c| (c / k) as u8)));
    }
    drop(order);
    stats.merged = merged.len();
    let keep = with_neighbours(&merged, cfg);
    let mut out = PointCloud::new(merged.len());
    for (&(p, c), _) in merged.iter().zip(&keep).filter(|(_, k)| **k) {
        out.push(p, c);
    }
    stats.isolated = merged.len() - out.len();
    (out, stats)
}

/// For each point, whether it has [`CleanCfg::min_neighbours`] others
/// within [`CleanCfg::radius_mm`]. The points are found through cells of
/// the radius's size, sorted by key: the 27 cells around a point are nine
/// runs of three consecutive keys.
fn with_neighbours(pts: &[(V3, [u8; 3])], cfg: &CleanCfg) -> Vec<bool> {
    if cfg.min_neighbours == 0 || !(cfg.radius_mm.is_finite() && cfg.radius_mm > 0.0) {
        return vec![true; pts.len()];
    }
    let r = cfg.radius_mm;
    let mut grid: Vec<(u64, u32)> = pts.iter().enumerate().map(|(i, (p, _))| (cell_key(*p, r), i as u32)).collect();
    grid.sort_unstable();
    pts.iter()
        .map(|(p, _)| {
            let (cx, cy, cz) = (axis_cell(p[0], r), axis_cell(p[1], r), axis_cell(p[2], r));
            let mut found = 0usize;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    let (x, y) = (cx + dx, cy + dy);
                    if !(0..=AXIS_MAX).contains(&x) || !(0..=AXIS_MAX).contains(&y) {
                        continue;
                    }
                    let lo = pack(x, y, (cz - 1).max(0));
                    let hi = pack(x, y, (cz + 1).min(AXIS_MAX));
                    let first = grid.partition_point(|&(k, _)| k < lo);
                    for &(k, j) in &grid[first..] {
                        if k > hi {
                            break;
                        }
                        let q = pts[j as usize].0;
                        let d2 = (q[0] - p[0]).powi(2) + (q[1] - p[1]).powi(2) + (q[2] - p[2]).powi(2);
                        // the point itself is at 0 and is not its own neighbour
                        if d2 > 0.0 && d2 <= r * r {
                            found += 1;
                            if found >= cfg.min_neighbours {
                                return true;
                            }
                        }
                    }
                }
            }
            false
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A line of points 0.1 mm apart along x at height `z`, `copies` times
    /// with a deterministic jitter of ±`noise` mm across it.
    fn line(cloud: &mut PointCloud, z: f64, len_mm: f64, copies: usize, noise: f64) {
        for c in 0..copies {
            for i in 0..(len_mm * 10.0) as usize {
                let j = ((i * 7919 + c * 104_729) % 1000) as f64 / 1000.0 - 0.5;
                cloud.push([i as f64 * 0.1, 0.0, z + 2.0 * noise * j], [200, 100, 50]);
            }
        }
    }

    #[test]
    fn repeated_sweeps_merge_and_average() {
        let mut raw = PointCloud::new(100_000);
        line(&mut raw, -10.0, 50.0, 8, 0.15);
        let (out, stats) = clean(&raw, &CleanCfg::default());
        assert_eq!(stats.raw_points, 4000);
        // a 50 mm line in 0.4 mm voxels: ~125 of them, whatever the sweeps
        assert!((120..=260).contains(&out.len()), "{}", out.len());
        assert_eq!(stats.isolated, 0);
        // the jitter averages out: every merged point is near the line
        assert!(out.points().all(|(p, c)| (p[2] + 10.0).abs() < 0.2 && c == [200, 100, 50]));
    }

    #[test]
    fn a_stray_speck_is_dropped_and_the_surface_kept() {
        let mut raw = PointCloud::new(100_000);
        line(&mut raw, -10.0, 30.0, 1, 0.0);
        // three stray points far from anything, close to each other
        for k in 0..3 {
            raw.push([15.0, 40.0, -60.0 - 0.6 * k as f64], [255, 0, 0]);
        }
        let (out, stats) = clean(&raw, &CleanCfg::default());
        assert_eq!(stats.isolated, 3, "{stats:?}");
        assert!(out.points().all(|(p, _)| p[1] == 0.0));
        assert!(out.len() > 60);
    }

    #[test]
    fn switched_off_keeps_every_point() {
        let mut raw = PointCloud::new(10);
        raw.push([0.0, 0.0, 0.0], [1, 2, 3]);
        raw.push([0.0, 0.0, 0.0], [1, 2, 3]);
        let (out, _) = clean(&raw, &CleanCfg { voxel_mm: 0.0, ..CleanCfg::default() });
        assert_eq!(out.len(), 2);
    }

    #[test]
    fn a_surface_swept_once_at_the_detectors_spacing_is_kept_whole() {
        // what a handheld sweep gives on a large object: lines 1.7 mm apart,
        // their points 1.6 mm apart along them; a brisk one on a steep
        // surface: 5 mm and 2.2 mm. The outermost lines included.
        for (along, across) in [(1.6, 1.7), (2.2, 5.0)] {
            let mut raw = PointCloud::new(10_000);
            for l in 0..12 {
                for i in 0..40 {
                    raw.push([f64::from(i) * along, f64::from(l) * across, -20.0], [90, 90, 90]);
                }
            }
            let (out, stats) = clean(&raw, &CleanCfg::default());
            assert_eq!(stats.isolated, 0, "{along} × {across} mm: {stats:?}");
            assert_eq!(out.len(), 480);
        }
    }
}
