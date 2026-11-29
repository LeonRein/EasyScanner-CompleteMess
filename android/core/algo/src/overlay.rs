//! Pose-fitted overlay geometry in image pixels: the board lattice, outline,
//! axes, working-volume wireframe and the accumulated cloud. Every segment is
//! near-plane clipped so geometry behind the camera never streaks across the
//! view, and clipped to the lens's [`Field`]: far outside the picture the
//! distortion polynomial folds back (a phone lens's k2 < 0 turns over at
//! ~50° off axis), and a board seen from close by has most of its edges
//! there. Segments are split into short pieces so lens distortion bends
//! them the way the real board bends.

use crate::geom::{Intrinsics, Pose, V3, add, scale, sub};
use crate::volume::Volume;

/// Near-plane distance (mm) segments are clipped at.
pub const NEAR_MM: f64 = 10.0;

/// Longest piece (px, roughly) a projected segment is drawn with.
const PIECE_PX: f64 = 24.0;
/// Most pieces per segment.
const MAX_PIECES: usize = 24;

/// Where the camera model can be drawn through: a disc of undistorted
/// normalised radius around the axis, a little beyond the picture's corners
/// and short of where the distortion stops growing with the radius.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Field {
    /// Undistorted normalised radius (tan of the angle off axis).
    pub radius: f64,
}

impl Field {
    /// Margin beyond the picture's corners: segments run off the picture's
    /// edge rather than end inside it.
    const BEYOND_CORNERS: f64 = 1.15;

    pub fn of(k: &Intrinsics) -> Field {
        let [k1, k2, _, _, k3] = k.dist;
        // the radial map r ↦ r·(1 + k1 r² + k2 r⁴ + k3 r⁶) must keep growing
        let distorted = |r: f64| {
            let r2 = r * r;
            r * (1.0 + r2 * (k1 + r2 * (k2 + r2 * k3)))
        };
        let step = 0.005;
        let mut monotonic = 2.0;
        let mut r = step;
        while r < 2.0 {
            if distorted(r + step) <= distorted(r) {
                monotonic = 0.95 * r;
                break;
            }
            r += step;
        }
        let corners = [[0.0, 0.0], [k.width, 0.0], [0.0, k.height], [k.width, k.height]]
            .map(|[u, v]| {
                let [x, y] = k.undistort(u, v);
                x.hypot(y)
            })
            .into_iter()
            .filter(|r| r.is_finite())
            .fold(0.0, f64::max);
        // corners the model cannot undistort leave the fold as the bound
        let radius = if corners > 0.0 { (Self::BEYOND_CORNERS * corners).min(monotonic) } else { monotonic };
        Field { radius }
    }

    /// The part `[t0, t1]` of the normalised-plane segment `a → b` inside
    /// the disc, if any.
    fn clip(&self, a: [f64; 2], b: [f64; 2]) -> Option<(f64, f64)> {
        let d = [b[0] - a[0], b[1] - a[1]];
        let (qa, qb) = (d[0] * d[0] + d[1] * d[1], a[0] * d[0] + a[1] * d[1]);
        let qc = a[0] * a[0] + a[1] * a[1] - self.radius * self.radius;
        if qa < 1e-18 {
            return (qc <= 0.0).then_some((0.0, 1.0));
        }
        let disc = qb * qb - qa * qc;
        if disc <= 0.0 {
            return None;
        }
        let root = disc.sqrt();
        let (t0, t1) = (((-qb - root) / qa).max(0.0), ((-qb + root) / qa).min(1.0));
        (t0 < t1).then_some((t0, t1))
    }
}

/// The board-frame segment `a → b` in the camera frame, cut at the near
/// plane; `None` when it lies wholly behind.
fn in_front(pose: &Pose, a: V3, b: V3) -> Option<(V3, V3)> {
    let (mut ca, mut cb) = (pose.to_cam(a), pose.to_cam(b));
    match (ca[2] >= NEAR_MM, cb[2] >= NEAR_MM) {
        (false, false) => return None,
        (true, true) => {}
        (a_in, _) => {
            let s = (NEAR_MM - ca[2]) / (cb[2] - ca[2]);
            let p = add(ca, scale(sub(cb, ca), s));
            if a_in { cb = p } else { ca = p }
        }
    }
    Some((ca, cb))
}

/// The part of `a → b` in front of the camera and inside `field`, in
/// undistorted normalised coordinates.
fn visible(field: &Field, pose: &Pose, a: V3, b: V3) -> Option<([f64; 2], [f64; 2])> {
    let (ca, cb) = in_front(pose, a, b)?;
    // a straight line in space is a straight line on the normalised plane
    let (na, nb) = ([ca[0] / ca[2], ca[1] / ca[2]], [cb[0] / cb[2], cb[1] / cb[2]]);
    let (t0, t1) = field.clip(na, nb)?;
    let at = |t: f64| [na[0] + t * (nb[0] - na[0]), na[1] + t * (nb[1] - na[1])];
    Some((at(t0), at(t1)))
}

/// A point on the normalised plane in pixels.
fn pixel(k: &Intrinsics, n: [f64; 2]) -> Option<[f32; 2]> {
    k.project([n[0], n[1], 1.0]).map(|p| [p[0] as f32, p[1] as f32])
}

/// A board-frame segment as pixel endpoints `[x0, y0, x1, y1]`, the part in
/// front of the camera and inside the lens's field; `None` when no part is.
/// One straight piece: for short segments or where the bend does not matter.
pub fn segment(k: &Intrinsics, pose: &Pose, a: V3, b: V3) -> Option<[f32; 4]> {
    let (na, nb) = visible(&Field::of(k), pose, a, b)?;
    let (pa, pb) = (pixel(k, na)?, pixel(k, nb)?);
    Some([pa[0], pa[1], pb[0], pb[1]])
}

/// The visible part of `a → b` (see [`segment`]) in pieces short enough to
/// follow the lens's bend.
fn curve(k: &Intrinsics, field: &Field, pose: &Pose, a: V3, b: V3, out: &mut Vec<[f32; 4]>) {
    let Some((na, nb)) = visible(field, pose, a, b) else { return };
    let len_px = (nb[0] - na[0]).hypot(nb[1] - na[1]) * k.fx.max(k.fy);
    let n = ((len_px / PIECE_PX).ceil() as usize).clamp(1, MAX_PIECES);
    let at = |i: usize| {
        let t = i as f64 / n as f64;
        [na[0] + t * (nb[0] - na[0]), na[1] + t * (nb[1] - na[1])]
    };
    let mut prev = pixel(k, na);
    for i in 1..=n {
        let next = pixel(k, at(i));
        if let (Some(p), Some(q)) = (prev, next) {
            out.push([p[0], p[1], q[0], q[1]]);
        }
        prev = next;
    }
}

/// `a → b` split into `n` pieces in space (a straight board edge, or a
/// volume edge), each drawn as its visible [`curve`].
fn polyline(k: &Intrinsics, field: &Field, pose: &Pose, a: V3, b: V3, n: usize, out: &mut Vec<[f32; 4]>) {
    let n = n.max(1);
    let step = scale(sub(b, a), 1.0 / n as f64);
    for i in 0..n {
        let p = add(a, scale(step, i as f64));
        curve(k, field, pose, p, add(p, step), out);
    }
}

/// Every square edge of the `nx`×`ny` lattice with `sq`-mm squares.
pub fn board_grid(k: &Intrinsics, pose: &Pose, nx: usize, ny: usize, sq: f64, out: &mut Vec<[f32; 4]>) {
    let field = Field::of(k);
    for j in 0..=ny {
        for i in 0..=nx {
            let p = [i as f64 * sq, j as f64 * sq, 0.0];
            if i < nx {
                curve(k, &field, pose, p, [p[0] + sq, p[1], 0.0], out);
            }
            if j < ny {
                curve(k, &field, pose, p, [p[0], p[1] + sq, 0.0], out);
            }
        }
    }
}

/// The board's outer rectangle, split per square.
pub fn board_outline(k: &Intrinsics, pose: &Pose, nx: usize, ny: usize, sq: f64, out: &mut Vec<[f32; 4]>) {
    let (w, h) = (nx as f64 * sq, ny as f64 * sq);
    let c = [[0.0, 0.0, 0.0], [w, 0.0, 0.0], [w, h, 0.0], [0.0, h, 0.0]];
    let field = Field::of(k);
    for i in 0..4 {
        let n = if i % 2 == 0 { nx } else { ny };
        polyline(k, &field, pose, c[i], c[(i + 1) % 4], n, out);
    }
}

/// X, Y and Z axes of length `len` from the board origin; +Z is drawn toward
/// the camera (up out of the table) so it never points into the floor.
pub fn axes(k: &Intrinsics, pose: &Pose, len: f64) -> [Option<[f32; 4]>; 3] {
    let o = [0.0; 3];
    [segment(k, pose, o, [len, 0.0, 0.0]), segment(k, pose, o, [0.0, len, 0.0]), segment(k, pose, o, [0.0, 0.0, pose.up_sign() * len])]
}

/// The working-volume wireframe, each edge split in `pieces`.
pub fn volume_edges(k: &Intrinsics, pose: &Pose, vol: &Volume, pieces: usize, out: &mut Vec<[f32; 4]>) {
    let c = vol.corners(pose);
    let field = Field::of(k);
    for (a, b) in Volume::EDGES {
        polyline(k, &field, pose, c[a], c[b], pieces, out);
    }
}

/// A flat board-frame polygon (corners in order, convex) as the pixel
/// outline of its part in front of the camera and inside the lens's
/// [`Field`], its edges in pieces that follow the lens's bend; empty when
/// no part of it can be drawn. A filled patch whose corners were projected
/// one by one would, with a corner beyond the distortion's fold, cut
/// across the picture.
pub fn polygon(k: &Intrinsics, pose: &Pose, corners: &[V3]) -> Vec<[f64; 2]> {
    let cam: Vec<V3> = corners.iter().map(|&c| pose.to_cam(c)).collect();
    let front = clip_convex(&cam, |p| p[2] - NEAR_MM);
    let flat: Vec<V3> = front.iter().map(|p| [p[0] / p[2], p[1] / p[2], 0.0]).collect();
    // the field's disc as a polygon inside it, its sides a tenth of a
    // degree of arc short of the circle
    let field = Field::of(k);
    let mut inside = flat;
    for i in 0..FIELD_SIDES {
        let a = std::f64::consts::TAU * i as f64 / FIELD_SIDES as f64;
        let (c, s) = (a.cos(), a.sin());
        let apothem = field.radius * (std::f64::consts::PI / FIELD_SIDES as f64).cos();
        inside = clip_convex(&inside, |p| apothem - (p[0] * c + p[1] * s));
    }
    if inside.len() < 3 {
        return Vec::new();
    }
    let mut out = Vec::new();
    for (i, a) in inside.iter().enumerate() {
        let b = inside[(i + 1) % inside.len()];
        let len_px = (b[0] - a[0]).hypot(b[1] - a[1]) * k.fx.max(k.fy);
        let n = ((len_px / PIECE_PX).ceil() as usize).clamp(1, MAX_PIECES);
        for j in 0..n {
            let t = j as f64 / n as f64;
            if let Some(p) = k.project([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), 1.0]) {
                out.push(p);
            }
        }
    }
    out
}

/// Sides of the polygon [`polygon`] stands in for the field's disc with.
const FIELD_SIDES: usize = 48;

/// One Sutherland–Hodgman pass: the part of the convex polygon `poly`
/// where `side` is not negative.
fn clip_convex(poly: &[V3], side: impl Fn(V3) -> f64) -> Vec<V3> {
    let mut out = Vec::with_capacity(poly.len() + 1);
    for (i, &a) in poly.iter().enumerate() {
        let b = poly[(i + 1) % poly.len()];
        let (sa, sb) = (side(a), side(b));
        if sa >= 0.0 {
            out.push(a);
        }
        if (sa >= 0.0) != (sb >= 0.0) {
            out.push(add(a, scale(sub(b, a), sa / (sa - sb))));
        }
    }
    out
}

/// Project board-frame points (the cloud preview) that are in front of the
/// camera.
pub fn project_points(k: &Intrinsics, pose: &Pose, pts: &[[f32; 3]], out: &mut Vec<[f32; 2]>) {
    let r2 = Field::of(k).radius.powi(2);
    for p in pts {
        let c = pose.to_cam([p[0] as f64, p[1] as f64, p[2] as f64]);
        if c[2] > 1.0
            && (c[0] * c[0] + c[1] * c[1]) <= r2 * c[2] * c[2]
            && let Some(q) = k.project(c)
        {
            out.push([q[0] as f32, q[1] as f32]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::rodrigues;

    fn k() -> Intrinsics {
        Intrinsics { fx: 800.0, fy: 800.0, cx: 320.0, cy: 240.0, dist: [0.0; 5], width: 640.0, height: 480.0 }
    }

    #[test]
    fn segment_clips_at_near_plane() {
        let pose = Pose { r: crate::geom::IDENTITY, t: [0.0, 0.0, 0.0] };
        assert!(segment(&k(), &pose, [0.0, 0.0, -50.0], [0.0, 0.0, -10.0]).is_none());
        let s = segment(&k(), &pose, [2.0, 0.0, -50.0], [2.0, 0.0, 100.0]).unwrap();
        // the clipped end sits on z = NEAR_MM: x = 320 + 800·2/10
        assert!((s[0] - 480.0).abs() < 1e-3, "{s:?}");
        // further out it would leave the lens's field (0.575 here): cut there
        let s = segment(&k(), &pose, [10.0, 0.0, -50.0], [10.0, 0.0, 100.0]).unwrap();
        assert!((s[0] - (320.0 + 800.0 * 0.575)).abs() < 1e-2, "{s:?}");
    }

    #[test]
    fn grid_has_every_square_edge() {
        let pose = Pose { r: rodrigues([std::f64::consts::PI, 0.0, 0.0]), t: [-144.0, 144.0, 600.0] };
        let mut segs = Vec::new();
        board_grid(&k(), &pose, 8, 8, 36.0, &mut segs);
        // every edge, 48 px long, in two pieces
        assert_eq!(segs.len(), 2 * 2 * 8 * 9);
        let mut outline = Vec::new();
        board_outline(&k(), &pose, 8, 8, 36.0, &mut outline);
        assert_eq!(outline.len(), 2 * 32);
        let ax = axes(&k(), &pose, 144.0);
        assert!(ax.iter().all(|a| a.is_some()));
    }

    /// A phone lens: k2 < 0 turns the distortion over at ~50° off axis.
    fn phone() -> Intrinsics {
        Intrinsics { fx: 950.0, fy: 950.0, cx: 641.0, cy: 477.0, dist: [0.06, -0.11, 0.0, 0.0, 0.0], width: 1280.0, height: 960.0 }
    }

    #[test]
    fn the_field_ends_before_the_distortion_turns_over() {
        let f = Field::of(&phone());
        // the picture's corners are ~0.8 off axis; the turn is at ~1.2
        assert!(f.radius > 0.8 && f.radius < 1.2, "{f:?}");
        assert!((Field::of(&k()).radius - 1.15 * 400.0 / 800.0).abs() < 1e-9);
    }

    /// A patch far off to the side, beyond where the phone lens's
    /// distortion turns over: its outer corners projected one by one fold
    /// back into the picture, so a filled quad through them would cut
    /// across it. The outline keeps to the field and to its own side.
    #[test]
    fn a_patch_beyond_the_fold_stays_on_its_side() {
        let k = phone();
        let pose = Pose { r: crate::geom::IDENTITY, t: [0.0, 0.0, 0.0] };
        // at z = 100 mm: x/z from 0.9 to 1.6, the fold is at ~1.2
        let patch = [[90.0, -20.0, 100.0], [160.0, -20.0, 100.0], [160.0, 20.0, 100.0], [90.0, 20.0, 100.0]];
        let folded = k.project(patch[1]).unwrap();
        let near = k.project(patch[0]).unwrap();
        assert!(folded[0] < near[0], "the corner-by-corner projection folds back: {folded:?} left of {near:?}");
        let outline = polygon(&k, &pose, &patch);
        assert!(outline.len() >= 3);
        let field = Field::of(&k);
        for p in &outline {
            let [x, y] = k.undistort(p[0], p[1]);
            assert!(x.hypot(y) <= field.radius * 1.001, "{p:?} outside the field");
            // right of where the patch starts: nothing folded back across
            assert!(p[0] >= near[0] - 1.0, "{p:?} folded back toward the centre");
        }
    }

    #[test]
    fn a_patch_in_view_keeps_its_corners_and_one_behind_is_cut() {
        let k = phone();
        let pose = Pose { r: crate::geom::IDENTITY, t: [0.0, 0.0, 0.0] };
        let patch = [[-20.0, -20.0, 300.0], [20.0, -20.0, 300.0], [20.0, 20.0, 300.0], [-20.0, 20.0, 300.0]];
        let outline = polygon(&k, &pose, &patch);
        for c in patch {
            let q = k.project(c).unwrap();
            assert!(outline.iter().any(|p| (p[0] - q[0]).hypot(p[1] - q[1]) < 1e-6), "corner {q:?} missing");
        }
        // half behind the camera: only the part in front is drawn
        let across = [[-20.0, 10.0, -50.0], [20.0, 10.0, -50.0], [20.0, 10.0, 200.0], [-20.0, 10.0, 200.0]];
        let cut = polygon(&k, &pose, &across);
        assert!(!cut.is_empty());
        let field = Field::of(&k);
        assert!(cut.iter().all(|p| {
            let [x, y] = k.undistort(p[0], p[1]);
            x.hypot(y) <= field.radius * 1.001
        }));
        // wholly behind: nothing
        assert!(polygon(&k, &pose, &patch.map(|c| [c[0], c[1], -c[2]])).is_empty());
    }

    /// An A2 board seen from 160 mm, tilted: most of its edges lie far
    /// outside the picture, where projecting them through the distortion
    /// folds them back across it. Only the part near the picture is drawn,
    /// as short pieces that follow the board.
    #[test]
    fn a_board_seen_from_close_by_draws_only_near_the_picture() {
        let k = phone();
        let pose = Pose { r: rodrigues([2.6, 0.5, 0.2]), t: [-250.0, 150.0, 160.0] };
        let (mut grid, mut outline) = (Vec::new(), Vec::new());
        board_grid(&k, &pose, 10, 7, 60.0, &mut grid);
        board_outline(&k, &pose, 10, 7, 60.0, &mut outline);
        assert!(!grid.is_empty());
        let (mx, my) = (0.6 * k.width, 0.6 * k.height);
        for s in grid.iter().chain(&outline) {
            for p in [[s[0], s[1]], [s[2], s[3]]] {
                assert!(
                    (-mx..k.width + mx).contains(&f64::from(p[0])) && (-my..k.height + my).contains(&f64::from(p[1])),
                    "{s:?} far outside the picture"
                );
            }
            // drawn as the lens bends it: no long straight cuts across the view
            assert!(f64::from((s[2] - s[0]).hypot(s[3] - s[1])) < 4.0 * PIECE_PX, "{s:?}");
        }
        // each piece lies on the board's projection: its middle, taken back
        // through the lens, meets the board plane near a lattice line
        let inv = |u: f64, v: f64| {
            let [x, y] = k.undistort(u, v);
            // ray from the camera centre, intersected with the board plane z = 0
            let c = pose.camera_position();
            let d = crate::geom::mat_t_vec(&pose.r, [x, y, 1.0]);
            let t = -c[2] / d[2];
            [c[0] + t * d[0], c[1] + t * d[1]]
        };
        for s in &grid {
            let m = inv(f64::from(s[0] + s[2]) / 2.0, f64::from(s[1] + s[3]) / 2.0);
            let off = |x: f64| (x / 60.0 - (x / 60.0).round()).abs() * 60.0;
            assert!(off(m[0]).min(off(m[1])) < 1.0, "a grid piece off the lattice by {:.1} mm at {m:?}", off(m[0]).min(off(m[1])));
        }
    }
}
