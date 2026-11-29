//! The working volume: the board footprint plus a margin, extruded toward the
//! camera. It bounds where the laser is searched for (its projected hull is
//! the detection ROI) and which triangulated points count as the object.

use crate::board_surface::BoardSurface;
use crate::geom::{Intrinsics, Pose, V3};
use crate::laser::Roi;

/// Points closer to the board's surface than this (mm) are the board
/// itself, not the object.
pub const BOARD_EPS_MM: f64 = 3.0;

#[derive(Clone, Copy, Debug)]
pub struct Volume {
    pub board_w: f64,
    pub board_h: f64,
    pub margin: f64,
    pub height: f64,
}

impl Volume {
    /// The plane in front of the camera (mm) the volume is cut at for its
    /// image region.
    pub const NEAR_MM: f64 = 10.0;

    /// The 12 cube edges as pairs of [`Volume::corners`] indices.
    pub const EDGES: [(usize, usize); 12] = [
        (0, 1),
        (2, 3),
        (4, 5),
        (6, 7), // vertical (z)
        (0, 2),
        (1, 3),
        (4, 6),
        (5, 7), // along y
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7), // along x
    ];

    /// In-plane bounds `(x0, x1, y0, y1)`, board mm.
    pub fn bounds(&self) -> (f64, f64, f64, f64) {
        (-self.margin, self.board_w + self.margin, -self.margin, self.board_h + self.margin)
    }

    #[inline]
    pub fn in_footprint(&self, p: V3) -> bool {
        let (x0, x1, y0, y1) = self.bounds();
        p[0] >= x0 && p[0] <= x1 && p[1] >= y0 && p[1] <= y1
    }

    /// Board-frame corners, index = `xi·4 + yi·2 + zi`, with the top face on
    /// the camera side of the board.
    pub fn corners(&self, pose: &Pose) -> [V3; 8] {
        let (x0, x1, y0, y1) = self.bounds();
        let ztop = pose.up_sign() * self.height;
        let mut c = [[0.0; 3]; 8];
        for (i, x) in [x0, x1].into_iter().enumerate() {
            for (j, y) in [y0, y1].into_iter().enumerate() {
                for (k, z) in [0.0, ztop].into_iter().enumerate() {
                    c[i * 4 + j * 2 + k] = [x, y, z];
                }
            }
        }
        c
    }

    /// Whether a board-frame point lies inside the volume and above the
    /// board's `surface` — the scan's "object" test. Measured from the
    /// surface, a board that bows or curls more than [`BOARD_EPS_MM`] does
    /// not leak into the scan.
    #[inline]
    pub fn contains(&self, pose: &Pose, p: V3, surface: &BoardSurface) -> bool {
        let up = pose.up_sign() * (p[2] - surface.height(p[0], p[1]));
        up > BOARD_EPS_MM && up <= self.height && self.in_footprint(p)
    }

    /// The image region covered by the volume: the convex hull of the
    /// projected part of it in front of the camera, rasterised to row spans.
    /// A phone held at scanning distance is often inside the volume's
    /// height: the box is cut at a plane just in front of the camera, and
    /// the cut's corners join the corners in front, so the region still
    /// covers all of the volume in view. `None` when too little of the
    /// volume is in front of the camera.
    pub fn roi(&self, pose: &Pose, k: &Intrinsics, w: usize, h: usize) -> Option<Roi> {
        let cam: Vec<V3> = self.corners(pose).iter().map(|&c| pose.to_cam(c)).collect();
        let in_front = cam.iter().copied().filter(|c| c[2] >= Self::NEAR_MM);
        let cut = Self::EDGES.iter().filter_map(|&(i, j)| {
            let (a, b) = (cam[i], cam[j]);
            ((a[2] - Self::NEAR_MM) * (b[2] - Self::NEAR_MM) < 0.0).then(|| {
                let s = (Self::NEAR_MM - a[2]) / (b[2] - a[2]);
                [a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1]), Self::NEAR_MM]
            })
        });
        let mut pts: Vec<[f64; 2]> = in_front
            .chain(cut)
            // a point far outside the picture only bounds the region: the
            // lens model is not meant for it, the pinhole is
            .map(|c| {
                let pin = [k.fx * c[0] / c[2] + k.cx, k.fy * c[1] / c[2] + k.cy];
                let inside = pin[0] >= 0.0 && pin[1] >= 0.0 && pin[0] < k.width && pin[1] < k.height;
                if inside { k.project(c).unwrap_or(pin) } else { pin }
            })
            .filter(|p| p[0].is_finite() && p[1].is_finite())
            .collect();
        if pts.len() < 3 {
            return None;
        }
        let hull = convex_hull(&mut pts);
        if hull.len() < 3 {
            return None;
        }
        Some(rasterize_convex(&hull, w, h))
    }
}

/// Andrew's monotone chain; returns the hull counter-clockwise.
pub fn convex_hull(pts: &mut [[f64; 2]]) -> Vec<[f64; 2]> {
    pts.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let mut hull: Vec<[f64; 2]> = Vec::with_capacity(pts.len() * 2);
    for &p in pts.iter() {
        while hull.len() >= 2 && cross(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0.0 {
            hull.pop();
        }
        hull.push(p);
    }
    let lower = hull.len() + 1;
    for &p in pts.iter().rev().skip(1) {
        while hull.len() >= lower && cross(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0.0 {
            hull.pop();
        }
        hull.push(p);
    }
    hull.pop();
    hull
}

/// Row spans of a convex polygon clipped to a `w`×`h` image (boundary pixels
/// included, like `cv::fillConvexPoly`).
pub fn rasterize_convex(poly: &[[f64; 2]], w: usize, h: usize) -> Roi {
    let ymin = poly.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    let ymax = poly.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
    let y0 = ymin.floor().max(0.0) as usize;
    let y1 = (ymax.ceil() + 1.0).min(h as f64).max(0.0) as usize;
    if y1 <= y0 {
        return Roi::default();
    }
    let mut spans = Vec::with_capacity(y1 - y0);
    for y in y0..y1 {
        let yc = y as f64;
        let (mut xmin, mut xmax) = (f64::INFINITY, f64::NEG_INFINITY);
        for i in 0..poly.len() {
            let a = poly[i];
            let b = poly[(i + 1) % poly.len()];
            let (lo, hi) = if a[1] <= b[1] { (a, b) } else { (b, a) };
            // the row line through the pixel centre, widened by half a pixel
            if yc + 0.5 < lo[1] || yc - 0.5 > hi[1] {
                continue;
            }
            let yy = yc.clamp(lo[1], hi[1]);
            let x = if (hi[1] - lo[1]).abs() < 1e-9 {
                xmin = xmin.min(lo[0].min(hi[0]));
                xmax = xmax.max(lo[0].max(hi[0]));
                continue;
            } else {
                lo[0] + (yy - lo[1]) * (hi[0] - lo[0]) / (hi[1] - lo[1])
            };
            xmin = xmin.min(x);
            xmax = xmax.max(x);
        }
        if xmax < xmin {
            spans.push((0, 0));
            continue;
        }
        let a = xmin.floor().clamp(0.0, w as f64) as u32;
        let b = (xmax.floor() + 1.0).clamp(0.0, w as f64) as u32;
        spans.push((a, b.max(a)));
    }
    Roi { y0, spans }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::rodrigues;

    #[test]
    fn hull_drops_interior_points() {
        let mut pts = vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0], [5.0, 5.0], [2.0, 7.0]];
        let hull = convex_hull(&mut pts);
        assert_eq!(hull.len(), 4);
    }

    #[test]
    fn rasterized_square_covers_expected_pixels() {
        let roi = rasterize_convex(&[[10.0, 20.0], [30.0, 20.0], [30.0, 40.0], [10.0, 40.0]], 100, 100);
        assert_eq!(roi.y0, 20);
        assert_eq!(roi.spans.len(), 21);
        assert!(roi.spans.iter().all(|&s| s == (10, 31)));
    }

    #[test]
    fn rasterization_clips_to_image() {
        let roi = rasterize_convex(&[[-50.0, -50.0], [500.0, -40.0], [480.0, 900.0]], 320, 240);
        assert_eq!(roi.y0, 0);
        assert_eq!(roi.y1(), 240);
        assert!(roi.spans.iter().all(|&(a, b)| a <= b && b <= 320));
    }

    #[test]
    fn the_region_covers_the_volume_in_view_from_inside_its_height() {
        use crate::bench::sim::look_at;
        // the phone's camera 350 mm from an A2 board's centre, 75° up: below
        // the top of a volume as high as the board is long
        let k = Intrinsics { fx: 1380.0, fy: 1380.0, cx: 960.0, cy: 720.0, dist: [0.0; 5], width: 1920.0, height: 1440.0 };
        let vol = Volume { board_w: 360.0, board_h: 450.0, margin: 20.0, height: 450.0 };
        let aim = [180.0, 225.0, 0.0];
        let el = 75f64.to_radians();
        // board +Z points away from the camera side (OpenCV): the camera is at -Z
        let cam = [aim[0] + 350.0 * el.cos(), aim[1], -350.0 * el.sin()];
        let pose = look_at(cam, aim, [0.0, 1.0, 0.0]);
        assert!(cam[2].abs() < vol.height);
        let roi = vol.roi(&pose, &k, 1920, 1440).unwrap();
        let mut seen = 0;
        for i in 0..20 {
            for j in 0..20 {
                for l in 1..10 {
                    let p = [-20.0 + 400.0 * i as f64 / 19.0, -20.0 + 490.0 * j as f64 / 19.0, pose.up_sign() * 30.0 * l as f64];
                    let c = pose.to_cam(p);
                    let Some(q) = k.project(c).filter(|_| c[2] > 0.0) else { continue };
                    if q[0] < 0.0 || q[1] < 0.0 || q[0] >= 1920.0 || q[1] >= 1440.0 {
                        continue;
                    }
                    seen += 1;
                    let (x, y) = (q[0] as usize, q[1] as usize);
                    let inside = y >= roi.y0 && y < roi.y1() && {
                        let (a, b) = roi.spans[y - roi.y0];
                        (a as usize..b as usize).contains(&x)
                    };
                    assert!(inside, "volume point {p:?} at pixel {q:?} is outside the region");
                }
            }
        }
        assert!(seen > 500, "{seen}");
    }

    #[test]
    fn volume_roi_contains_board_centre_and_classifies() {
        let k = Intrinsics { fx: 800.0, fy: 800.0, cx: 320.0, cy: 240.0, dist: [0.0; 5], width: 640.0, height: 480.0 };
        // camera looking straight down at a 288 mm board from 600 mm
        let pose = Pose { r: rodrigues([std::f64::consts::PI, 0.0, 0.0]), t: [-144.0, 144.0, 600.0] };
        let vol = Volume { board_w: 288.0, board_h: 288.0, margin: 20.0, height: 100.0 };
        let roi = vol.roi(&pose, &k, 640, 480).unwrap();
        let centre = k.project(pose.to_cam([144.0, 144.0, 0.0])).unwrap();
        let (cx, cy) = (centre[0] as usize, centre[1] as usize);
        let (a, b) = roi.spans[cy - roi.y0];
        assert!(a as usize <= cx && cx < b as usize);
        // up is toward the camera: board +Z points away from it here
        let up = pose.up_sign();
        let flat = BoardSurface::flat();
        assert!(vol.contains(&pose, [100.0, 100.0, up * 50.0], &flat));
        assert!(!vol.contains(&pose, [100.0, 100.0, -up * 50.0], &flat));
        assert!(!vol.contains(&pose, [100.0, 100.0, up * 1.0], &flat));
        assert!(!vol.contains(&pose, [400.0, 100.0, up * 50.0], &flat));
        // a board curled up by 4 mm at this point is still the board there
        let curled = BoardSurface::for_board(288.0, 288.0, 2).with_coeffs(vec![up * 8.0, 0.0, 0.0]).unwrap();
        let on = curled.point(20.0, 100.0);
        assert!(vol.contains(&pose, [20.0, 100.0, up * 4.0], &flat), "taken as flat, it would be the object");
        assert!(!vol.contains(&pose, [20.0, 100.0, on[2] + up * 1.0], &curled));
        assert!(vol.contains(&pose, [20.0, 100.0, on[2] + up * 10.0], &curled));
    }
}
