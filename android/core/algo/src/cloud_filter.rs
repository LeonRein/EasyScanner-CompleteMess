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
//!    short mirror image of the line. A surface seen even once is a line of
//!    voxels, each with neighbours along it.

use std::collections::HashMap;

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
        // voxel averages repeated sweeps without blurring the surface. A
        // line seen once has a voxel every 0.4 mm along it, ten within 2 mm.
        CleanCfg { voxel_mm: 0.4, radius_mm: 2.0, min_neighbours: 4 }
    }
}

type Cell = (i32, i32, i32);

fn cell_of(p: V3, size: f64) -> Cell {
    ((p[0] / size).floor() as i32, (p[1] / size).floor() as i32, (p[2] / size).floor() as i32)
}

/// Running mean of one voxel's points.
#[derive(Clone, Copy, Default)]
struct Voxel {
    n: u32,
    sum: V3,
    rgb: [u32; 3],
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
    let mut voxels: HashMap<Cell, Voxel> = HashMap::with_capacity(raw.len() / 4 + 1);
    for (p, c) in raw.points() {
        let v = voxels.entry(cell_of(p, cfg.voxel_mm)).or_default();
        v.n += 1;
        v.sum = [v.sum[0] + p[0], v.sum[1] + p[1], v.sum[2] + p[2]];
        for (acc, &ch) in v.rgb.iter_mut().zip(&c) {
            *acc += u32::from(ch);
        }
    }
    // in cell order: the same scan always gives the same file
    let mut cells: Vec<(Cell, Voxel)> = voxels.into_iter().collect();
    cells.sort_unstable_by_key(|&(c, _)| c);
    let merged: Vec<(V3, [u8; 3])> = cells
        .iter()
        .map(|(_, v)| {
            let n = f64::from(v.n);
            let rgb = v.rgb.map(|c| (c / v.n) as u8);
            ([v.sum[0] / n, v.sum[1] / n, v.sum[2] / n], rgb)
        })
        .collect();
    stats.merged = merged.len();
    let keep = isolated_dropped(&merged, cfg);
    let mut out = PointCloud::new(merged.len());
    for (&(p, c), _) in merged.iter().zip(&keep).filter(|(_, k)| **k) {
        out.push(p, c);
    }
    stats.isolated = merged.len() - out.len();
    (out, stats)
}

/// For each point, whether it has enough neighbours to stay.
fn isolated_dropped(pts: &[(V3, [u8; 3])], cfg: &CleanCfg) -> Vec<bool> {
    if cfg.min_neighbours == 0 || !(cfg.radius_mm.is_finite() && cfg.radius_mm > 0.0) {
        return vec![true; pts.len()];
    }
    let r = cfg.radius_mm;
    let mut grid: HashMap<Cell, Vec<u32>> = HashMap::with_capacity(pts.len() / 8 + 1);
    for (i, (p, _)) in pts.iter().enumerate() {
        grid.entry(cell_of(*p, r)).or_default().push(i as u32);
    }
    pts.iter()
        .map(|(p, _)| {
            let (cx, cy, cz) = cell_of(*p, r);
            let mut found = 0usize;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let Some(ids) = grid.get(&(cx + dx, cy + dy, cz + dz)) else { continue };
                        for &j in ids {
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
}
