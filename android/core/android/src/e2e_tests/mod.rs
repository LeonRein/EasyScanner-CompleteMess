//! End-to-end tests of the engine with the real OpenCV: synthetic camera
//! frames are rendered from a known board pose (and a known laser plane), fed
//! through `Engine::process` as YUV 4:2:0, and the recovered pose,
//! intrinsics and laser plane are checked against the truth.
//!
//! They need OpenCV with the objdetect module (4.7 or later): on an Android
//! device or emulator, or on the host against a local build (see README →
//! Toolchain).
//!
//! In CI they run in the *Changed area* tier, when the core or this harness
//! changes, and in *Full* (docs/workflow.md, section 10). A long realistic
//! run (many seeds, tremor, a whole guided session) goes into a module named
//! `full`: those run in *Full* only. `#[ignore]` marks a known deviation of
//! section 11 and nothing else: the CI runs those as strict expected failures.

use std::cell::Cell;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use opencv::core::{self, Mat, Scalar, Size};
use opencv::imgproc;
use opencv::prelude::*;
use scan_algo::board_surface::BoardSurface;
use scan_algo::config::{self, BoardSpec, IntrinsicsFile};
use scan_algo::gate::Reject;
use scan_algo::geom::{Intrinsics, M3, Pose, V3, dot, mat_mul, mat_vec, normalize, rodrigues, sub};
use scan_algo::laser::{YuvFrame, YuvLayout};
use scan_algo::rolling::RowClock;

mod camera;
#[cfg(test)]
mod guided_calibration;
mod hand;
#[cfg(feature = "sim")]
mod sim_jni;
#[cfg(feature = "field-tape")]
mod tape;
#[cfg(test)]
mod workflow;

use crate::board::make_board;
use crate::engine::{Engine, cmd};
use crate::frame_out::{ev, h, laser_state, photo_state, scan_stop};
use scan_algo::surface_monitor::SurfaceState;

const W: usize = 1280;
const H: usize = 960;
/// Width of the board image the tests' frames sample (px).
const BOARD_PX: i32 = 1600;

fn truth_k() -> Intrinsics {
    Intrinsics { fx: 1000.0, fy: 1000.0, cx: 639.5, cy: 479.5, dist: [0.0; 5], width: W as f64, height: H as f64 }
}

/// The laser plane of the desktop prototype's saved calibration.
fn truth_plane() -> (V3, f64) {
    (normalize([0.8635, -0.2199, -0.4538]).unwrap(), -165.636)
}

fn spec() -> BoardSpec {
    BoardSpec::default()
}

/// Board→camera pose looking at the printed face of the board (its +Z points
/// away from the camera, as OpenCV defines it) at the board centre from `dist`
/// mm, tilted by (`ax`, `ay`) rad about the board axes and spun by `spin`
/// about the view axis.
fn pose(dist: f64, ax: f64, ay: f64, spin: f64, off: [f64; 2]) -> Pose {
    let c = [spec().width_mm() / 2.0, spec().height_mm() / 2.0, 0.0];
    let r: M3 = mat_mul(&rodrigues([0.0, 0.0, spin]), &mat_mul(&rodrigues([ax, 0.0, 0.0]), &rodrigues([0.0, ay, 0.0])));
    let t = sub([off[0], off[1], dist], mat_vec(&r, c));
    Pose { r, t }
}

fn inv3(m: &M3) -> M3 {
    let [[a, b, c], [d, e, f], [g, h, i]] = *m;
    let det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
    [
        [(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
        [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
        [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det],
    ]
}

struct Renderer {
    spec: BoardSpec,
    board_img: Mat,
    /// The board image's width (px).
    width_px: i32,
}

impl Renderer {
    fn new() -> Renderer {
        Renderer::for_board(spec())
    }

    /// For another board than [`spec`]; its image is [`BOARD_PX`] wide.
    fn for_board(spec: BoardSpec) -> Renderer {
        Renderer::for_board_at(spec, BOARD_PX)
    }

    /// For `spec`, its image `width_px` wide.
    fn for_board_at(spec: BoardSpec, width_px: i32) -> Renderer {
        let board = make_board(&spec).unwrap();
        let mut board_img = Mat::default();
        let h_px = (f64::from(width_px) * spec.height_mm() / spec.width_mm()).round() as i32;
        board.generate_image(Size::new(width_px, h_px), &mut board_img, 0, 1).unwrap();
        Renderer { spec, board_img, width_px }
    }

    /// RGB frame of the board at `pose`, with the laser stripe where the
    /// plane meets the board.
    fn render(&self, k: &Intrinsics, pose: &Pose, laser: Option<(V3, f64)>) -> Yuv {
        let (w, hh) = (k.width as usize, k.height as usize);
        let s = f64::from(self.width_px) / self.spec.width_mm();
        let kk: M3 = [[k.fx, 0.0, k.cx], [0.0, k.fy, k.cy], [0.0, 0.0, 1.0]];
        let rt: M3 =
            [[pose.r[0][0], pose.r[0][1], pose.t[0]], [pose.r[1][0], pose.r[1][1], pose.t[1]], [pose.r[2][0], pose.r[2][1], pose.t[2]]];
        let hb = mat_mul(&kk, &rt); // board mm → frame px
        let m = mat_mul(&hb, &[[1.0 / s, 0.0, 0.0], [0.0, 1.0 / s, 0.0], [0.0, 0.0, 1.0]]);
        let m_mat = Mat::from_slice_2d(&m).unwrap();
        let mut warped = Mat::default();
        imgproc::warp_perspective(
            &self.board_img,
            &mut warped,
            &m_mat,
            Size::new(w as i32, hh as i32),
            imgproc::INTER_LINEAR,
            core::BORDER_CONSTANT,
            Scalar::all(110.0),
        )
        .unwrap();
        let gray = warped.data_typed::<u8>().unwrap();
        let hinv = inv3(&hb);
        // laser ∩ board: n·(R·[x y 0] + t) = d  →  a·x + b·y = c
        let line = laser.map(|(n, d)| {
            let a = dot(n, [pose.r[0][0], pose.r[1][0], pose.r[2][0]]);
            let b = dot(n, [pose.r[0][1], pose.r[1][1], pose.r[2][1]]);
            (a, b, d - dot(n, pose.t), (a * a + b * b).sqrt())
        });
        let mut rgb = vec![0u8; w * hh * 3];
        for y in 0..hh {
            for x in 0..w {
                let g = gray[y * w + x] as f64;
                let mut px = [g, g, g];
                if let Some((a, b, c, ab)) = line {
                    let q = mat_vec(&hinv, [x as f64, y as f64, 1.0]);
                    let (bx, by) = (q[0] / q[2], q[1] / q[2]);
                    let on_board = (0.0..=self.spec.width_mm()).contains(&bx) && (0.0..=self.spec.height_mm()).contains(&by);
                    if on_board {
                        let dmm = (a * bx + b * by - c).abs() / ab;
                        let kk = (-0.5 * (dmm / 0.45).powi(2)).exp();
                        let laser = [255.0, 40.0, 70.0];
                        for i in 0..3 {
                            px[i] = px[i] * (1.0 - 0.6 * kk) + laser[i] * kk;
                        }
                    }
                }
                for i in 0..3 {
                    rgb[(y * w + x) * 3 + i] = px[i].round().clamp(0.0, 255.0) as u8;
                }
            }
        }
        Yuv::from_rgb(&rgb, w, hh)
    }
}

impl Renderer {
    /// Grey frame of a board bent to `surface` at `pose`: every pixel's ray
    /// is met with the surface and samples the board image there.
    fn render_warped(&self, k: &Intrinsics, pose: &Pose, surface: &BoardSurface) -> Yuv {
        let (w, hh) = (k.width as usize, k.height as usize);
        let s = f64::from(self.width_px) / self.spec.width_mm();
        let mut map_x = Mat::new_rows_cols_with_default(hh as i32, w as i32, core::CV_32FC1, Scalar::all(-1.0)).unwrap();
        let mut map_y = map_x.clone();
        for y in 0..hh {
            for x in 0..w {
                if let Some((_, b)) = surface.intersect(pose, k.ray(x as f64, y as f64)) {
                    *map_x.at_2d_mut::<f32>(y as i32, x as i32).unwrap() = (b[0] * s) as f32;
                    *map_y.at_2d_mut::<f32>(y as i32, x as i32).unwrap() = (b[1] * s) as f32;
                }
            }
        }
        let mut warped = Mat::default();
        imgproc::remap(&self.board_img, &mut warped, &map_x, &map_y, imgproc::INTER_LINEAR, core::BORDER_CONSTANT, Scalar::all(110.0))
            .unwrap();
        let gray = warped.data_typed::<u8>().unwrap();
        let rgb: Vec<u8> = gray.iter().flat_map(|&g| [g, g, g]).collect();
        Yuv::from_rgb(&rgb, w, hh)
    }
}

/// A board that does not lie flat: 1.5 mm of sag in the middle and a twist.
fn bent_board() -> BoardSurface {
    BoardSurface::for_board(spec().width_mm(), spec().height_mm(), 3).with_coeffs(vec![-1.5, 0.5, -1.2, 0.0, 0.15, 0.0, -0.1]).unwrap()
}

/// Camera-ISP-like YUV 4:2:0 (JFIF matrix, 2x2-averaged chroma).
#[derive(Clone)]
struct Yuv {
    w: usize,
    h: usize,
    y: Vec<u8>,
    u: Vec<u8>,
    v: Vec<u8>,
}

impl Yuv {
    fn from_rgb(rgb: &[u8], w: usize, h: usize) -> Yuv {
        let (cw, ch) = (w / 2, h / 2);
        let mut y = vec![0u8; w * h];
        let mut uf = vec![0f64; cw * ch];
        let mut vf = vec![0f64; cw * ch];
        for yy in 0..h {
            for xx in 0..w {
                let i = (yy * w + xx) * 3;
                let (r, g, b) = (rgb[i] as f64, rgb[i + 1] as f64, rgb[i + 2] as f64);
                y[yy * w + xx] = (0.299 * r + 0.587 * g + 0.114 * b).round().clamp(0.0, 255.0) as u8;
                let ci = (yy / 2) * cw + xx / 2;
                uf[ci] += 0.25 * (128.0 - 0.168736 * r - 0.331264 * g + 0.5 * b);
                vf[ci] += 0.25 * (128.0 + 0.5 * r - 0.418688 * g - 0.081312 * b);
            }
        }
        let q = |c: &f64| c.round().clamp(0.0, 255.0) as u8;
        Yuv { w, h, y, u: uf.iter().map(q).collect(), v: vf.iter().map(q).collect() }
    }

    fn frame(&self) -> YuvFrame<'_> {
        YuvFrame::new(YuvLayout::packed_planar(self.w, self.h), &self.y, &self.u, &self.v).unwrap()
    }
}

thread_local! {
    /// Sensor time of the frames a test feeds: 30 fps, never repeating. One
    /// clock per test thread, so tests running in parallel cannot put gaps
    /// into each other's holds.
    static CLOCK_NS: Cell<i64> = const { Cell::new(1_000_000_000) };
}
const FRAME_NS: i64 = 33_333_333;

/// Advances the test's clock by `dt_ns`, returning the time before.
fn advance(dt_ns: i64) -> i64 {
    CLOCK_NS.with(|c| c.replace(c.get() + dt_ns))
}

/// One frame through the engine, as the JNI bridge does it.
fn step(e: &mut Engine, yuv: &Yuv) -> Vec<f32> {
    step_at(e, yuv, advance(FRAME_NS))
}

fn step_at(e: &mut Engine, yuv: &Yuv, ts_ns: i64) -> Vec<f32> {
    // a global shutter: the tests' images are rendered for one instant
    step_clocked(e, yuv, RowClock { start_ns: ts_ns, readout_ns: 0, exposure_ns: 0, height: yuv.frame().height() as f64 })
}

fn step_clocked(e: &mut Engine, yuv: &Yuv, clock: RowClock) -> Vec<f32> {
    let out = e.process(&yuv.frame(), clock).unwrap().to_vec();
    e.clear_events();
    out
}

fn engine(name: &str, guess: Intrinsics) -> (Engine, PathBuf) {
    let dir = PathBuf::from(format!("./e2e_{name}"));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut e = Engine::new(dir.clone()).unwrap();
    configure(&mut e, guess, "");
    (e, dir)
}

/// The test camera with `guess` as its estimate, plus `extra` top-level
/// settings (`,"key":value…`).
fn configure(e: &mut Engine, guess: Intrinsics, extra: &str) {
    configure_camera(e, guess, "", extra);
}

/// [`configure`] with `camera_extra` added to the camera's settings.
fn configure_camera(e: &mut Engine, guess: Intrinsics, camera_extra: &str, extra: &str) {
    e.configure(&configure_json(guess, camera_extra, extra)).unwrap();
}

/// The configuration [`configure_camera`] gives the engine.
fn configure_json(guess: Intrinsics, camera_extra: &str, extra: &str) -> String {
    format!(
        r#"{{"camera":{{"id":"test","guess":{{"fx":{},"fy":{},"cx":{},"cy":{},"dist":[0,0,0,0,0],"width":{},"height":{}}}{camera_extra}}}{extra}}}"#,
        guess.fx, guess.fy, guess.cx, guess.cy, guess.width, guess.height
    )
}

/// A spread of viewpoints: distances, tilts about both board axes, spins.
fn viewpoints(n: usize) -> Vec<Pose> {
    (0..n)
        .map(|i| {
            let f = i as f64;
            pose(
                480.0 + 90.0 * (f * 0.7).sin(),
                0.45 * (f * 1.3).sin(),
                0.45 * (f * 0.9 + 1.0).cos(),
                0.6 * (f * 0.5).sin(),
                [25.0 * (f * 1.7).cos(), 20.0 * (f * 2.3).sin()],
            )
        })
        .collect()
}

#[test]
fn pose_matches_the_rendered_board() {
    let k = truth_k();
    let (mut e, _) = engine("pose", k);
    let r = Renderer::new();
    for (i, p) in viewpoints(6).iter().enumerate() {
        let yuv = r.render(&k, p, None);
        let out = step(&mut e, &yuv);
        if out[h::DETECTED] != 1.0 {
            let _ = std::fs::write(format!("./e2e_pose_view{i}.gray"), &yuv.y);
        }
        assert_eq!(out[h::DETECTED], 1.0, "view {i}: board not found ({} corners)", out[h::N_CORNERS]);
        let truth = p.camera_position();
        let got = [out[h::CAM_X] as f64, out[h::CAM_Y] as f64, out[h::CAM_Z] as f64];
        let err = scan_algo::geom::norm(sub(got, truth));
        eprintln!(
            "view {i}: {} corners, cam err {err:.2} mm, rms {:.3} px, margin {:.1}, {:.1} ms (board {:.1})",
            out[h::N_CORNERS],
            out[h::REPROJ_RMS],
            out[h::POSE_MARGIN],
            out[h::T_TOTAL_MS],
            out[h::T_BOARD_MS]
        );
        assert!(err < 1.5, "view {i}: camera position off by {err:.2} mm ({got:?} vs {truth:?})");
        assert!(out[h::REPROJ_RMS] < 0.5);
    }
}

/// Frames a view is held for: the motion check needs the speed window
/// (200 ms) past the jump to the next view.
const HOLD_FRAMES: usize = 9;

#[test]
fn laser_plane_calibration_recovers_the_plane_and_scan_classifies() {
    let k = truth_k();
    let (n_true, d_true) = truth_plane();
    let (mut e, dir) = engine("plane", k);
    let r = Renderer::new();
    // lines are only met through a calibrated lens
    assert!(e.command(cmd::PLANE_START, "").contains("calibrate the camera"), "{}", e.messages());
    calibrated(&mut e, &dir, k);
    e.command(cmd::PLANE_START, "");
    let mut saved = false;
    // the user holds the line still, then moves to the next height and
    // tilt: lines are taken only from held views, one hold apart
    'holds: for (i, p) in viewpoints(40).iter().enumerate() {
        let yuv = r.render(&k, p, Some((n_true, d_true)));
        advance(1_500_000_000);
        let mut out = Vec::new();
        for _ in 0..HOLD_FRAMES {
            out = step(&mut e, &yuv);
            if out[h::EVENTS] as u32 & ev::PLANE_SAVED != 0 {
                saved = true;
                break 'holds;
            }
        }
        eprintln!("hold {i}: laser {} pts, lines {}, spread {:.0} mm", out[h::LASER_POINTS], out[h::PLANE_LINES], out[h::PLANE_SPREAD]);
    }
    assert!(saved, "plane never saved: {}", e.messages());
    let config::SavedPlane { n, d, k: plane_k } = config::load_plane(&dir, "test").unwrap();
    assert!(plane_k.is_some(), "the plane is saved with the camera model it was fitted with");
    let ang = dot(n, n_true).abs().min(1.0).acos().to_degrees();
    eprintln!("plane: angle err {ang:.3} deg, d {d:.2} vs {d_true:.2}");
    assert!(ang < 0.5, "normal off by {ang} deg");
    assert!((d - d_true).abs() < 1.5, "d {d} vs {d_true}");

    // scanning the board itself: every laser point is ON the board, so none
    // may count as the object
    e.command(cmd::SCAN_START, "");
    let p = pose(500.0, 0.2, -0.3, 0.1, [0.0, 0.0]);
    let yuv = r.render(&k, &p, Some((n_true, d_true)));
    let out = step(&mut e, &yuv);
    assert!(out[h::LASER_POINTS] > 50.0);
    assert_eq!(out[h::IN_VOLUME], 0.0, "board points classified as object");
}

/// The camera calibration runs with the laser off: nothing on the board
/// is a stripe then, so the detector does not look for one and nothing of
/// it is drawn. Even a real stripe in view is left alone, and found again
/// once the calibration is paused.
#[test]
fn the_camera_calibration_looks_for_no_laser_stripe() {
    let k = truth_k();
    let (mut e, _) = engine("calib_no_laser", k);
    let r = Renderer::new();
    let yuv = r.render(&k, &viewpoints(1)[0], Some(truth_plane()));
    let out = step(&mut e, &yuv);
    assert!(out[h::LASER_POINTS] > 20.0, "the stripe is in view: {} points", out[h::LASER_POINTS]);
    e.command(cmd::CALIB_START, "");
    for _ in 0..3 {
        let out = step(&mut e, &yuv);
        assert_eq!(out[h::LASER_POINTS], 0.0, "laser points found while calibrating the camera");
    }
    e.command(cmd::CALIB_STOP, "");
    let out = step(&mut e, &yuv);
    assert!(out[h::LASER_POINTS] > 20.0, "the stripe is looked for again: {} points", out[h::LASER_POINTS]);
}

#[test]
fn the_laser_status_says_off_where_no_stripe_is_looked_for() {
    // deviation 23 (P5): a step without the laser detector reports OFF,
    // never "searching"
    let k = truth_k();
    let (mut e, _) = engine("laser_off", k);
    let yuv = Renderer::new().render(&k, &viewpoints(1)[0], Some(truth_plane()));
    for step_name in ["board", "focus", "calibrate", "saved"] {
        e.command(cmd::STEP, step_name);
        let out = step(&mut e, &yuv);
        assert_eq!(out[h::LASER_STATE], laser_state::OFF as f32, "{step_name}");
        assert_eq!(out[h::LASER_POINTS], 0.0, "{step_name}");
    }
    e.command(cmd::STEP, "laser");
    let out = step(&mut e, &yuv);
    assert_eq!(out[h::LASER_STATE], laser_state::FOUND as f32);
}

#[test]
fn tracking_survives_a_resolution_switch() {
    // board tracked on the right of a 1280x960 frame, then the governor drops
    // to 640x480: the old search window must not be applied to the new frame
    let k = truth_k();
    let (mut e, _) = engine("switch", k);
    let r = Renderer::new();
    let p = pose(520.0, 0.2, 0.25, 0.1, [170.0, 60.0]);
    for _ in 0..3 {
        let out = step(&mut e, &r.render(&k, &p, None));
        assert_eq!(out[h::DETECTED], 1.0);
    }
    let small = k.for_frame(640, 480);
    for i in 0..3 {
        let out = step(&mut e, &r.render(&small, &p, None));
        assert_eq!(out[h::FRAME_W], 640.0);
        assert_eq!(out[h::DETECTED], 1.0, "frame {i} after the switch");
    }
}

#[test]
fn a_corner_counts_only_where_both_its_markers_are_whole() {
    // P11: an object lying over the board hides part of one marker; the
    // corners next to that marker are dropped, the rest of the board stays
    use crate::board::BoardTracker;
    let k = truth_k();
    let p = pose(450.0, 0.15, -0.1, 0.05, [0.0, 0.0]);
    let clean = Renderer::new().render(&k, &p, None);
    let board = make_board(&spec()).unwrap();
    let ids = board.get_ids().unwrap().to_vec();
    let markers = board.get_obj_points().unwrap();
    let nearest = board.get_nearest_marker_idx().unwrap();
    // the marker nearest the board's middle
    let mid = [spec().width_mm() / 2.0, spec().height_mm() / 2.0];
    let centre = |m: usize| {
        let q = markers.get(m).unwrap();
        let (x, y) = q.iter().fold((0.0, 0.0), |(x, y), c| (x + f64::from(c.x) / 4.0, y + f64::from(c.y) / 4.0));
        [x, y]
    };
    let hidden = (0..markers.len())
        .min_by(|&a, &b| {
            let d = |m| (centre(m)[0] - mid[0]).hypot(centre(m)[1] - mid[1]);
            d(a).total_cmp(&d(b))
        })
        .unwrap();
    let px: Vec<[f64; 2]> =
        markers.get(hidden).unwrap().iter().map(|c| k.project(p.to_cam([c.x.into(), c.y.into(), 0.0])).unwrap()).collect();
    let (x0, x1) = px.iter().fold((f64::MAX, f64::MIN), |(a, b), q| (a.min(q[0]), b.max(q[0])));
    let (y0, y1) = px.iter().fold((f64::MAX, f64::MIN), |(a, b), q| (a.min(q[1]), b.max(q[1])));
    // an object's edge runs through it, from a sliver of its border to most of it
    for covered in [0.1, 0.25, 0.5, 0.8] {
        let mut yuv = clean.clone();
        let edge = x1 - covered * (x1 - x0);
        for y in (y0 - 40.0) as usize..(y1 + 40.0) as usize {
            for x in edge as usize..(x1 + 40.0) as usize {
                yuv.y[y * yuv.w + x] = 150;
            }
        }
        let gray = Mat::new_rows_cols_with_data(yuv.h as i32, yuv.w as i32, &yuv.y).unwrap().try_clone().unwrap();
        let mut tracker = BoardTracker::new(spec(), false, false).unwrap();
        let n = tracker.detect(&gray).unwrap();
        let next_to_hidden: Vec<i32> =
            tracker.ids.iter().filter(|&c| nearest.get(c as usize).unwrap().iter().any(|m| m as usize == hidden)).collect();
        eprintln!("marker {} hidden by {covered}: {n} corners, next to it {next_to_hidden:?}", ids[hidden]);
        assert!(next_to_hidden.is_empty(), "{covered} of a marker hidden, its corners are used: {next_to_hidden:?}");
        assert!(n >= 30, "the rest of the board is still found: {n} corners");
    }
    // the whole board loses no corner to the check
    let gray = Mat::new_rows_cols_with_data(clean.h as i32, clean.w as i32, &clean.y).unwrap().try_clone().unwrap();
    let mut tracker = BoardTracker::new(spec(), false, false).unwrap();
    let all = (spec().squares_x - 1) * (spec().squares_y - 1);
    assert_eq!(tracker.detect(&gray).unwrap(), all as usize);
}

#[test]
fn an_object_in_the_middle_leaves_a_pose_to_scan_with() {
    // T-5-pose-points: the object hides the corners around it; the scan
    // poses from the corners of the whole markers further out as well
    let k = truth_k();
    let (mut e, _) = engine("pose_points", k);
    let p = pose(450.0, 0.12, -0.08, 0.05, [0.0, 0.0]);
    let mut yuv = Renderer::new().render(&k, &p, None);
    let mid = k.project(p.to_cam([spec().width_mm() / 2.0, spec().height_mm() / 2.0, 0.0])).unwrap();
    // an object 190 mm across, flat grey, over the board's middle
    let r_px = 95.0 * k.fx / 450.0;
    for y in 0..yuv.h {
        for x in 0..yuv.w {
            if (x as f64 - mid[0]).hypot(y as f64 - mid[1]) < r_px {
                yuv.y[y * yuv.w + x] = 150;
            }
        }
    }
    let gate_in = |e: &mut Engine, step_name: &str| {
        e.command(cmd::STEP, step_name);
        // a few still frames: the camera's speed is known
        let out = (0..6).map(|_| step(e, &yuv)).last().unwrap();
        (out[h::N_CORNERS], out[h::SCAN_GATE])
    };
    let (charuco, verdict) = gate_in(&mut e, "board");
    eprintln!("ChArUco corners {charuco}, gate {verdict} without the markers");
    assert!(charuco < 12.0, "the object must hide most corners: {charuco}");
    assert_eq!(verdict, Reject::FewCorners as i32 as f32, "ChArUco corners alone are too few");
    let (_, verdict) = gate_in(&mut e, "scan");
    assert_eq!(verdict, 0.0, "with the markers' corners the frame is kept");
}

#[test]
fn a_board_blurred_away_reads_as_moving_not_as_gone() {
    // the user-journey gate (2026-11-29): a shaky hand blurs the corners
    // away, and the status said "No board in view". Without corners the
    // picture's speed comes from the gyro, so the app can say hold still.
    let k = truth_k();
    let (mut e, _) = engine("blurred_away", k);
    let mut gyro = camera::Gyro::phone(0.0);
    configure_camera(&mut e, k, &gyro.mount_json(), "");
    let mut blank = Renderer::new().render(&k, &viewpoints(1)[0], None);
    blank.y.fill(110);
    let t0 = advance(0);
    let speed_at = |e: &mut Engine, gyro: &mut camera::Gyro, rate: f64, t: f64| {
        let turning = |t: f64| pose(450.0, 0.0, rate * t, 0.0, [0.0, 0.0]);
        e.push_gyro(&gyro.samples(turning, t + 0.05, t0));
        let clock = RowClock { start_ns: t0 + (t * 1e9) as i64, readout_ns: 20_000_000, exposure_ns: 10_000_000, height: k.height };
        f64::from(step_clocked(e, &blank, clock)[h::VIEW_SPEED])
    };
    let still = speed_at(&mut e, &mut gyro, 0.0, 0.5);
    let turning = speed_at(&mut e, &mut gyro, 0.5, 1.0);
    let expected = 0.5 * k.fx * 1920.0 / k.width;
    eprintln!("no corners: {still:.0} px/s held still, {turning:.0} px/s turning ({expected:.0} expected)");
    assert!(still < 0.1 * expected, "{still}");
    assert!((turning / expected - 1.0).abs() < 0.1, "{turning} vs {expected}");
}

#[test]
fn a_calibration_is_never_scaled_to_another_picture_size() {
    // T-3-size-changed, docs/workflow.md 4.3: K holds only at the size it
    // was measured at
    let k = truth_k();
    let (mut e, dir) = engine("size_changed", k);
    calibrated(&mut e, &dir, k);
    let r = Renderer::new();
    let p = pose(520.0, 0.2, 0.25, 0.1, [0.0, 0.0]);
    assert_eq!(step(&mut e, &r.render(&k, &p, None))[h::K_OK], 1.0, "{}", e.messages());
    let small = k.for_frame(640, 480);
    let out = step(&mut e, &r.render(&small, &p, None));
    assert_eq!(out[h::K_OK], 0.0, "a calibration scaled to 640×480 is not one: {}", e.messages());
    assert!(e.messages().contains("picture size"), "and the user is told why: {}", e.messages());
    // nor can the saved one be adopted at this size
    let msg = e.command(cmd::ADOPT_SAVED, "");
    assert!(msg.contains("not at 640×480"), "{msg}");
    assert_eq!(step(&mut e, &r.render(&small, &p, None))[h::K_OK], 0.0);
}

#[test]
fn photo_keyframes_carry_the_pose_of_their_exposure() {
    use scan_algo::geom::{FaceOutFrame, mat_from_quat, norm, rotation_distance};
    let k = truth_k();
    let (mut e, dir) = engine("photos", k);
    let r = Renderer::new();
    let session = dir.join("session");
    let arg = serde_json::json!({"dir": session, "session_id": "t", "started_utc": "2026-10-19T00:00:00Z"});
    let msg = e.command(cmd::PHOTOS_START, &arg.to_string());
    assert!(msg.starts_with("photos on"), "{msg}");

    // a steady camera: the first keyframe comes once its motion is measured
    let p = pose(480.0, 0.3, -0.25, 0.2, [10.0, -15.0]);
    let yuv = r.render(&k, &p, None);
    let mut t = 5_000_000_000;
    let due = (0..30)
        .find_map(|_| {
            t += FRAME_NS;
            let out = step_at(&mut e, &yuv, t);
            (out[h::EVENTS] as u32 & ev::PHOTO_DUE != 0).then_some(t)
        })
        .expect("no keyframe requested");
    assert!(due - 5_000_000_000 >= 3 * FRAME_NS, "fired before the motion was measured");

    // the app's still: requested now, its own analysis frame processed next
    let still = |tag: &str| {
        let f = session.join("photos").join(format!(".pending_{tag}.jpg"));
        std::fs::write(&f, b"\xff\xd8").unwrap();
        f
    };
    let a = still("a");
    let ts_a = due + FRAME_NS;
    e.command(cmd::PHOTO_ADD, &serde_json::json!({"file": a, "ts": ts_a, "w": 2560, "h": 1920}).to_string());
    assert!(a.exists(), "posed before its frame was processed");
    let out = step_at(&mut e, &yuv, ts_a);
    assert!(!a.exists() && session.join("photos/left_0001.jpg").exists(), "{}", e.messages());
    assert_eq!(out[h::PHOTO_COUNT], 1.0);

    // a still whose frame the processing thread skipped: posed between neighbours
    let b = still("b");
    let ts_b = ts_a + 2 * FRAME_NS;
    step_at(&mut e, &yuv, ts_b + FRAME_NS);
    e.command(cmd::PHOTO_ADD, &serde_json::json!({"file": b, "ts": ts_b - FRAME_NS / 2, "w": 2560, "h": 1920}).to_string());
    assert!(session.join("photos/left_0002.jpg").exists(), "{}", e.messages());

    let msg = e.command(cmd::PHOTOS_STOP, "");
    assert!(msg.contains("2 in") && msg.contains("no laser cloud"), "{msg}");

    let rows: Vec<serde_json::Value> =
        std::fs::read_to_string(session.join("photos.jsonl")).unwrap().lines().map(|l| serde_json::from_str(l).unwrap()).collect();
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[0]["pose_source"], "easyscanner:frame");
    assert_eq!(rows[1]["pose_source"], "easyscanner:interpolated");
    let frame = FaceOutFrame::centred(spec().width_mm(), spec().height_mm());
    let truth = frame.pose(&p);
    for row in &rows {
        let q: Vec<f64> = row["pose"]["q_wxyz"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
        let t: Vec<f64> = row["pose"]["t_mm"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
        let got = Pose { r: mat_from_quat([q[0], q[1], q[2], q[3]]), t: [t[0], t[1], t[2]] };
        let dc = norm(sub(got.camera_position(), truth.camera_position()));
        let da = rotation_distance(&got.r, &truth.r).to_degrees();
        eprintln!("{}: camera {dc:.2} mm, {da:.3} deg off", row["file"]);
        assert!(dc < 1.5 && da < 0.3, "{row}");
    }
    let s: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(session.join("session.json")).unwrap()).unwrap();
    assert_eq!(s["eyes"]["left"]["wh"], serde_json::json!([2560, 1920]));
    assert!((s["eyes"]["left"]["intrinsics"]["fx"].as_f64().unwrap() - 2000.0).abs() < 1e-6);
}

#[test]
fn failing_photos_stop_the_photos_not_the_session() {
    let k = truth_k();
    let (mut e, dir) = engine("photo_fail", k);
    // a recorded session is kept even when it caught nothing (it is the one
    // worth replaying); without a recording it is removed
    configure(&mut e, k, r#","record_sessions":false"#);
    // a directory that already holds a session is never written into
    let taken = dir.join("session");
    std::fs::create_dir_all(&taken).unwrap();
    std::fs::write(taken.join("session.json"), b"{}").unwrap();
    let arg = serde_json::json!({"dir": taken, "session_id": "f", "started_utc": "x", "serial": 7});
    assert!(e.command(cmd::PHOTOS_START, &arg.to_string()).starts_with("photo session failed"));
    assert_eq!(std::fs::read(taken.join("session.json")).unwrap(), b"{}");
    let arg2 = serde_json::json!({"dir": dir.join("session2"), "session_id": "f2", "started_utc": "x", "serial": 8});
    assert!(e.command(cmd::PHOTOS_START, &arg2.to_string()).starts_with("photos on"));
    let r = Renderer::new();
    let out = step(&mut e, &r.render(&k, &pose(480.0, 0.3, -0.25, 0.2, [0.0, 0.0]), None));
    assert_eq!(out[h::PHOTO_SERIAL], 8.0);
    assert_ne!(out[h::PHOTO_STATE] as f64, photo_state::OFF);
    // an in-flight still lands as a pending file, then the camera keeps failing
    std::fs::write(dir.join("session2/photos/.pending_1.jpg"), b"\xff\xd8").unwrap();
    for i in 0..5 {
        let msg = e.command(cmd::PHOTO_FAILED, "still capture failed (reason 0)");
        assert_eq!(msg.contains("photos off"), i == 4, "{i}: {msg}");
    }
    // the session carries on without photos, so a scan in it is still kept
    let out = step(&mut e, &r.render(&k, &pose(480.0, 0.3, -0.25, 0.2, [0.0, 0.0]), None));
    assert_eq!(out[h::PHOTO_STATE] as f64, photo_state::NO_PHOTOS);
    assert!(dir.join("session2").exists());
    // closing it with nothing captured removes it, the unposed pending still with it
    e.command(cmd::PHOTOS_STOP, "");
    let out = step(&mut e, &r.render(&k, &pose(480.0, 0.3, -0.25, 0.2, [0.0, 0.0]), None));
    assert_eq!(out[h::PHOTO_STATE] as f64, photo_state::OFF);
    assert_eq!(out[h::PHOTO_SERIAL], 8.0, "the app tells its own session's close by the serial");
    assert!(!dir.join("session2").exists(), "a session that caught nothing is removed");
}

#[test]
fn opencv_exceptions_become_errors() {
    // the C++ wrapper must share libopencv_java4's C++ runtime, or a
    // cv::Exception would terminate the process instead of returning Err
    let m = Mat::new_rows_cols_with_default(10, 10, core::CV_8UC1, Scalar::all(0.0)).unwrap();
    assert!(Mat::roi(&m, core::Rect::new(5, 5, 20, 20)).is_err());
}

#[test]
fn scan_gate_keeps_steady_frames_and_rejects_fast_motion() {
    let k = truth_k();
    let (n_true, d_true) = truth_plane();
    let (mut e, dir) = engine("gate", k);
    let plane = config::SavedPlane { n: n_true, d: d_true, k: Some(k) };
    config::save_plane(&dir, "test", &plane, 0.3, 1000).unwrap();
    calibrated(&mut e, &dir, k);
    e.configure(&format!(
        r#"{{"camera":{{"id":"test","guess":{{"fx":{},"fy":{},"cx":{},"cy":{},"dist":[0,0,0,0,0],"width":{},"height":{}}}}}}}"#,
        k.fx, k.fy, k.cx, k.cy, k.width, k.height
    ))
    .unwrap();
    assert!(!e.command(cmd::SCAN_START, "").contains("first"), "{}", e.messages());
    let r = Renderer::new();

    // the board just came into view: no speed yet, the frame waits
    let still = r.render(&k, &pose(500.0, 0.3, -0.25, 0.1, [0.0, 0.0]), Some((n_true, d_true)));
    let out = step(&mut e, &still);
    assert_eq!(out[h::DETECTED], 1.0);
    assert_eq!(out[h::SCAN_GATE] as i32, Reject::Settling as i32);
    // held still for a few frames: kept
    let mut out = out;
    for _ in 0..8 {
        out = step(&mut e, &still);
    }
    assert!(out[h::CAM_SPEED] < 5.0, "speed {}", out[h::CAM_SPEED]);
    assert_eq!(out[h::SCAN_GATE], 0.0, "a steady, well-posed frame is kept");

    // a 6 cm jump between frames 33 ms apart: far beyond any hand sweep
    let jumped = r.render(&k, &pose(500.0, 0.3, -0.25, 0.1, [60.0, 0.0]), Some((n_true, d_true)));
    let out = step(&mut e, &jumped);
    assert!(out[h::CAM_SPEED] > 120.0, "speed {}", out[h::CAM_SPEED]);
    assert_eq!(out[h::SCAN_GATE] as i32, Reject::Moving as i32);

    // switched off, the same frame passes
    e.configure(&format!(
        r#"{{"scan_gate":{{"enabled":false}},"camera":{{"id":"test","guess":{{"fx":{},"fy":{},"cx":{},"cy":{},"dist":[0,0,0,0,0],"width":{},"height":{}}}}}}}"#,
        k.fx, k.fy, k.cx, k.cy, k.width, k.height
    ))
    .unwrap();
    let out = step(&mut e, &still);
    assert_eq!(out[h::SCAN_GATE], 0.0);
}

#[test]
fn a_laser_that_left_its_saved_plane_pauses_the_scan() {
    let k = truth_k();
    let (n_true, d_true) = truth_plane();
    let (mut e, dir) = engine("laser_moved", k);
    let save = |d: f64| config::save_plane(&dir, "test", &config::SavedPlane { n: n_true, d, k: Some(k) }, 0.3, 1000).unwrap();
    let r = Renderer::new();
    let still = r.render(&k, &pose(500.0, 0.3, -0.25, 0.1, [0.0, 0.0]), Some((n_true, d_true)));
    let scan_for = |e: &mut Engine, frames: usize| {
        assert!(e.command(cmd::SCAN_START, "").starts_with("scanning"), "{}", e.messages());
        let mut out = Vec::new();
        for _ in 0..frames {
            out = step(e, &still);
        }
        out
    };

    // the saved plane is the laser's: the scan goes on
    save(d_true);
    calibrated(&mut e, &dir, k);
    let out = scan_for(&mut e, 45);
    assert_eq!(out[h::SCAN_ON], 1.0, "{}", e.messages());
    assert!(out[h::PLANE_CHECK_MM] < 1.0, "the stripe is {} mm off its own plane", out[h::PLANE_CHECK_MM]);

    // the laser sits 5 mm off the plane it was calibrated at
    save(d_true + 5.0);
    assert!(e.command(cmd::ADOPT_SAVED, "").contains("laser plane"), "{}", e.messages());
    let out = scan_for(&mut e, 45);
    assert_eq!(out[h::SCAN_ON], 0.0, "{}", e.messages());
    assert_eq!(f64::from(out[h::SCAN_STOP_REASON]), scan_stop::LASER_MOVED);
    assert!(e.messages().contains("off the laser plane"), "{}", e.messages());
}

#[test]
fn a_printed_board_larger_than_the_configured_one_is_noticed() {
    let k = truth_k();
    let (mut e, _dir) = engine("foreign", k);
    let r = Renderer::new();
    let yuv = r.render(&k, &pose(450.0, 0.2, -0.2, 0.1, [0.0, 0.0]), None);
    let out = step(&mut e, &yuv);
    assert_eq!(out[h::DETECTED], 1.0);
    assert_eq!(out[h::FOREIGN_MARKERS], 0.0, "every marker is on the right board");

    // the settings name a board two rows shorter than the print
    let b = spec();
    let smaller = format!(
        r#","board":{{"squares_x":{},"squares_y":{},"square_mm":{},"marker_mm":{},"dict":{}}}"#,
        b.squares_x,
        b.squares_y - 2,
        b.square_mm,
        b.marker_mm,
        b.dict
    );
    configure(&mut e, k, &smaller);
    let out = step(&mut e, &yuv);
    assert!(out[h::FOREIGN_MARKERS] >= 2.0, "{} foreign markers", out[h::FOREIGN_MARKERS]);
}

/// The test camera at lens focus `focus` (diopters).
fn configure_focus(e: &mut Engine, k: Intrinsics, focus: f64) {
    let cfg = format!(
        r#"{{"camera":{{"id":"test","focus_diopters":{focus},"guess":{{"fx":{},"fy":{},"cx":{},"cy":{},"dist":[0,0,0,0,0],"width":{},"height":{}}}}}}}"#,
        k.fx, k.fy, k.cx, k.cy, k.width, k.height
    );
    e.configure(&cfg).unwrap();
}

#[test]
fn another_focus_ends_the_session_calibration_and_the_plane() {
    let k = truth_k();
    let (n_true, d_true) = truth_plane();
    let (mut e, dir) = engine("focus", k);
    save_truth_intrinsics(&dir, k, Some(3.0));
    config::save_plane(&dir, "test", &config::SavedPlane { n: n_true, d: d_true, k: Some(k) }, 0.3, 1000).unwrap();
    configure_focus(&mut e, k, 3.0);
    let r = Renderer::new();
    let yuv = r.render(&k, &pose(500.0, 0.3, -0.25, 0.1, [0.0, 0.0]), Some((n_true, d_true)));

    // files of an earlier session count for nothing by being on disk
    let out = step(&mut e, &yuv);
    assert_eq!((out[h::K_OK], out[h::PLANE_OK]), (0.0, 0.0), "{}", e.messages());
    assert!(e.command(cmd::SCAN_START, "").contains("calibrate the camera"), "{}", e.messages());
    assert!(e.command(cmd::PLANE_START, "").contains("calibrate the camera"), "{}", e.messages());
    assert!(e.command(cmd::ADOPT_SAVED, "").contains("laser plane"), "{}", e.messages());
    let out = step(&mut e, &yuv);
    assert_eq!((out[h::K_OK], out[h::PLANE_OK]), (1.0, 1.0), "{}", e.messages());

    // the lens refocused: its calibration, and the plane met through it, no longer hold
    configure_focus(&mut e, k, 2.0);
    let out = step(&mut e, &yuv);
    assert_eq!((out[h::K_OK], out[h::PLANE_OK]), (0.0, 0.0), "{}", e.messages());
    assert!(e.command(cmd::SCAN_START, "").contains("calibrate the camera"), "{}", e.messages());
    assert!(e.command(cmd::PLANE_START, "").contains("calibrate the camera"), "{}", e.messages());
    assert_eq!(step(&mut e, &yuv)[h::SCAN_ON], 0.0);

    // back at the old focus nothing comes back by itself: the lens was moved
    configure_focus(&mut e, k, 3.0);
    let out = step(&mut e, &yuv);
    assert_eq!((out[h::K_OK], out[h::PLANE_OK]), (0.0, 0.0), "{}", e.messages());
}

#[test]
fn leaving_a_step_stops_what_it_collects() {
    // T-nav-leave-stops: another step pauses the calibration, the laser
    // lines and the scan; they keep what they have and do not resume by
    // themselves on return
    let k = truth_k();
    let (n_true, d_true) = truth_plane();
    let (mut e, dir) = engine("leave_stops", k);
    config::save_plane(&dir, "test", &config::SavedPlane { n: n_true, d: d_true, k: Some(k) }, 0.3, 1000).unwrap();
    calibrated(&mut e, &dir, k);
    let still = Renderer::new().render(&k, &pose(500.0, 0.3, -0.25, 0.1, [0.0, 0.0]), Some((n_true, d_true)));

    e.command(cmd::STEP, "laser");
    e.command(cmd::PLANE_START, "");
    assert_eq!(step(&mut e, &still)[h::PLANE_ACTIVE], 1.0);
    e.command(cmd::STEP, "scan");
    assert_eq!(step(&mut e, &still)[h::PLANE_ACTIVE], 0.0, "the laser lines stop in another step");
    e.command(cmd::STEP, "laser");
    assert_eq!(step(&mut e, &still)[h::PLANE_ACTIVE], 0.0, "and do not resume on return");

    e.command(cmd::STEP, "scan");
    let arg = serde_json::json!({"dir": dir.join("session"), "session_id": "t", "started_utc": "2026-11-29T00:00:00Z"});
    assert!(e.command(cmd::PHOTOS_START, &arg.to_string()).starts_with("photos on"), "{}", e.messages());
    assert!(e.command(cmd::SCAN_START, "").starts_with("scanning"), "{}", e.messages());
    let mut out = Vec::new();
    for _ in 0..10 {
        out = step(&mut e, &still);
    }
    assert_eq!(out[h::SCAN_ON], 1.0);
    // the rendered scene holds no object: a few points stand in for what the scan kept
    for i in 0..5 {
        assert!(e.cloud_mut().push([f64::from(i), 0.0, 10.0], [255, 0, 0]));
    }
    // a pause in the step checkpoints once, and the next frame says so
    let checkpoint = crate::workflow::Row::Checkpoint.bit();
    e.command(cmd::SCAN_STOP, "");
    assert_ne!(step(&mut e, &still)[h::RAN] as u32 & checkpoint, 0, "the pause's checkpoint");
    assert_eq!(step(&mut e, &still)[h::RAN] as u32 & checkpoint, 0, "once");
    assert!(e.command(cmd::SCAN_START, "").starts_with("scanning"), "{}", e.messages());
    for _ in 0..3 {
        out = step(&mut e, &still);
    }
    let points = out[h::CLOUD_POINTS];
    e.command(cmd::STEP, "laser");
    let out = step(&mut e, &still);
    assert_eq!(out[h::SCAN_ON], 0.0, "the scan pauses in another step");
    assert_eq!(out[h::CLOUD_POINTS], points, "and keeps its points");
    e.command(cmd::STEP, "scan");
    assert_eq!(step(&mut e, &still)[h::SCAN_ON], 0.0, "nothing resumes by itself");

    e.command(cmd::STEP, "calibrate");
    e.command(cmd::CALIB_START, "");
    assert_eq!(step(&mut e, &still)[h::CALIB_STATE], 1.0, "collecting");
    e.command(cmd::STEP, "laser");
    e.command(cmd::STEP, "calibrate");
    assert_ne!(step(&mut e, &still)[h::CALIB_STATE], 1.0, "paused, not collecting");
}

#[test]
fn a_scan_without_a_session_ends_when_the_setup_changes() {
    let k = truth_k();
    let (n_true, d_true) = truth_plane();
    let (mut e, dir) = engine("setup_changed", k);
    config::save_plane(&dir, "test", &config::SavedPlane { n: n_true, d: d_true, k: Some(k) }, 0.3, 1000).unwrap();
    calibrated(&mut e, &dir, k);
    let r = Renderer::new();
    let still = r.render(&k, &pose(500.0, 0.3, -0.25, 0.1, [0.0, 0.0]), Some((n_true, d_true)));
    assert!(e.command(cmd::SCAN_START, "").starts_with("scanning"), "{}", e.messages());
    for _ in 0..10 {
        step(&mut e, &still);
    }
    // another board in the settings: the scan stops, and with no session its cloud is dropped
    configure(&mut e, k, r#","board":{"squares_x":6,"squares_y":8,"square_mm":45.0,"marker_mm":33.3,"dict":5}"#);
    let out = step(&mut e, &still);
    assert_eq!(out[h::SCAN_ON], 0.0, "{}", e.messages());
    assert_eq!(f64::from(out[h::SCAN_STOP_REASON]), scan_stop::SETUP_DISCARDED);
    assert_eq!(out[h::CLOUD_POINTS], 0.0);
    assert_eq!(out[h::K_OK], 0.0, "a calibration against the old board's geometry does not carry over");
}

// spec: T-5-setup-changed
#[test]
fn a_scan_in_a_session_ends_with_its_reason_when_the_setup_changes() {
    let k = truth_k();
    let (n_true, d_true) = truth_plane();
    let (mut e, dir) = engine("setup_changed_session", k);
    config::save_plane(&dir, "test", &config::SavedPlane { n: n_true, d: d_true, k: Some(k) }, 0.3, 1000).unwrap();
    calibrated(&mut e, &dir, k);
    let arg = serde_json::json!({"dir": dir.join("session"), "session_id": "s", "started_utc": "x", "serial": 3});
    assert!(e.command(cmd::PHOTOS_START, &arg.to_string()).starts_with("photos on"), "{}", e.messages());
    let r = Renderer::new();
    let still = r.render(&k, &pose(500.0, 0.3, -0.25, 0.1, [0.0, 0.0]), Some((n_true, d_true)));
    assert!(e.command(cmd::SCAN_START, "").starts_with("scanning"), "{}", e.messages());
    for _ in 0..10 {
        step(&mut e, &still);
    }
    // the lens refocused: the session closes with its points, and says why
    configure_focus(&mut e, k, 2.0);
    let out = step(&mut e, &still);
    assert_eq!(out[h::SCAN_ON], 0.0, "{}", e.messages());
    assert_eq!(f64::from(out[h::PHOTO_STATE]), photo_state::OFF);
    assert_eq!(f64::from(out[h::SCAN_STOP_REASON]), scan_stop::SETUP_CHANGED);
}

#[test]
fn a_paused_cloud_without_a_session_is_dropped_with_a_reason() {
    let k = truth_k();
    let (n_true, d_true) = truth_plane();
    let (mut e, dir) = engine("setup_discarded", k);
    config::save_plane(&dir, "test", &config::SavedPlane { n: n_true, d: d_true, k: Some(k) }, 0.3, 1000).unwrap();
    calibrated(&mut e, &dir, k);
    let r = Renderer::new();
    let still = r.render(&k, &pose(500.0, 0.3, -0.25, 0.1, [0.0, 0.0]), Some((n_true, d_true)));
    assert!(e.command(cmd::SCAN_START, "").starts_with("scanning"), "{}", e.messages());
    for _ in 0..10 {
        step(&mut e, &still);
    }
    e.command(cmd::SCAN_STOP, "");
    // the rendered scene holds no object: a few points stand in for what the scan kept
    for i in 0..5 {
        assert!(e.cloud_mut().push([f64::from(i), 0.0, 10.0], [255, 0, 0]));
    }
    let out = step(&mut e, &still);
    assert_eq!(out[h::CLOUD_POINTS], 5.0, "{}", e.messages());
    assert_eq!(f64::from(out[h::SCAN_STOP_REASON]), scan_stop::NONE);
    configure_focus(&mut e, k, 2.0);
    let out = step(&mut e, &still);
    assert_eq!(out[h::CLOUD_POINTS], 0.0);
    assert_eq!(f64::from(out[h::SCAN_STOP_REASON]), scan_stop::SETUP_DISCARDED);
}

/// A session holding `n` points pushed straight into the cloud, and the
/// directory it writes to.
#[cfg(test)]
fn session_with_points(name: &str, n: usize) -> (Engine, PathBuf) {
    let k = truth_k();
    let (mut e, dir) = engine(name, k);
    let session = dir.join("session");
    let arg = serde_json::json!({"dir": session, "session_id": "t", "started_utc": "2026-11-29T00:00:00Z"});
    assert!(e.command(cmd::PHOTOS_START, &arg.to_string()).starts_with("photos on"), "{}", e.messages());
    for i in 0..n {
        assert!(e.cloud_mut().push([i as f64, 0.0, 10.0], [200, 100, 50]));
    }
    (e, session)
}

/// Makes `scan.ply` unwritable: a directory with a file in it stands where it goes.
fn block_scan_ply(session: &Path) -> PathBuf {
    let blocker = session.join("scan.ply");
    std::fs::create_dir_all(&blocker).unwrap();
    std::fs::write(blocker.join("x"), b"x").unwrap();
    blocker
}

fn save_error(e: &Engine) -> serde_json::Value {
    serde_json::from_str::<serde_json::Value>(&e.messages()).unwrap()["save_error"].clone()
}

// spec: T-5-save-failed
#[test]
fn a_finish_that_cannot_write_keeps_the_session_and_finishing_again_saves() {
    let (mut e, session) = session_with_points("finish_fails", 50);
    let blocker = block_scan_ply(&session);
    let msg = e.command(cmd::PHOTOS_STOP, "");
    assert!(msg.contains("NOT saved"), "{msg}");
    assert!(save_error(&e).is_string(), "{}", e.messages());
    let yuv = Renderer::new().render(&truth_k(), &pose(500.0, 0.3, -0.25, 0.1, [0.0, 0.0]), None);
    let out = step(&mut e, &yuv);
    assert_ne!(f64::from(out[h::PHOTO_STATE]), photo_state::OFF, "the session closed on a failed write");
    assert_eq!(out[h::CLOUD_POINTS], 50.0);

    // room again: the same Finish saves and closes, and the error is gone
    std::fs::remove_dir_all(&blocker).unwrap();
    let msg = e.command(cmd::PHOTOS_STOP, "");
    assert!(msg.contains("scan.ply"), "{msg}");
    assert!(session.join("scan.ply").is_file() && session.join("scan.json").is_file());
    assert!(save_error(&e).is_null(), "{}", e.messages());
}

// spec: T-5-save-failed
#[test]
fn a_setup_change_after_a_failed_finish_keeps_the_points_for_finish() {
    let (mut e, session) = session_with_points("finish_fails_then_setup", 50);
    let blocker = block_scan_ply(&session);
    assert!(e.command(cmd::PHOTOS_STOP, "").contains("NOT saved"));
    // the focus moves: the points belong to the old setup, and the disk is still full
    configure_focus(&mut e, truth_k(), 2.0);
    let yuv = Renderer::new().render(&truth_k(), &pose(500.0, 0.3, -0.25, 0.1, [0.0, 0.0]), None);
    let out = step(&mut e, &yuv);
    assert_ne!(f64::from(out[h::PHOTO_STATE]), photo_state::OFF, "the session closed with its points unwritten");
    assert_eq!(out[h::CLOUD_POINTS], 50.0);
    assert_eq!(f64::from(out[h::SCAN_STOP_REASON]), scan_stop::SETUP_CHANGED, "{}", e.messages());
    assert!(save_error(&e).is_string());
    // nothing measured with the new setup joins them
    assert!(e.command(cmd::SCAN_START, "").contains("finish it first"), "{}", e.messages());

    // room again: Finish writes them and closes the session
    std::fs::remove_dir_all(&blocker).unwrap();
    assert!(e.command(cmd::PHOTOS_STOP, "").contains("scan.ply"), "{}", e.messages());
    assert!(session.join("scan.ply").is_file());
    assert!(save_error(&e).is_null());
}

#[test]
fn a_setup_change_after_a_saved_scan_reports_no_loss() {
    let (mut e, _session) = session_with_points("saved_then_setup", 50);
    assert!(e.command(cmd::PHOTOS_STOP, "").contains("scan.ply"), "{}", e.messages());
    // the Saved step: the points are still in memory, and the focus moves
    configure_focus(&mut e, truth_k(), 2.0);
    let yuv = Renderer::new().render(&truth_k(), &pose(500.0, 0.3, -0.25, 0.1, [0.0, 0.0]), None);
    let out = step(&mut e, &yuv);
    assert_eq!(f64::from(out[h::SCAN_STOP_REASON]), scan_stop::NONE, "{}", e.messages());
}

#[test]
fn adopting_the_saved_calibration_ends_a_running_scan() {
    let k = truth_k();
    let (n_true, d_true) = truth_plane();
    let (mut e, dir) = engine("adopt_ends_scan", k);
    config::save_plane(&dir, "test", &config::SavedPlane { n: n_true, d: d_true, k: Some(k) }, 0.3, 1000).unwrap();
    calibrated(&mut e, &dir, k);
    let r = Renderer::new();
    let still = r.render(&k, &pose(500.0, 0.3, -0.25, 0.1, [0.0, 0.0]), Some((n_true, d_true)));
    assert!(e.command(cmd::SCAN_START, "").starts_with("scanning"), "{}", e.messages());
    step(&mut e, &still);
    // the same model again: the plane is replaced all the same, so the scan ends
    assert!(e.command(cmd::ADOPT_SAVED, "").ends_with("in use"), "{}", e.messages());
    let out = step(&mut e, &still);
    assert_eq!(out[h::SCAN_ON], 0.0, "{}", e.messages());
    assert_ne!(out[h::EVENTS] as u32 & ev::CALIBRATION_ADOPTED, 0);
}

#[test]
fn gyro_and_row_timing_reach_the_pose() {
    use scan_algo::imu::GyroSample;
    let k = truth_k();
    let (mut e, _) = engine("gyro", k);
    let p = pose(500.0, 0.3, -0.2, 0.4, [10.0, -5.0]);
    let yuv = Renderer::new().render(&k, &p, None);
    let start = advance(20 * FRAME_NS);
    let mut gyro_t = start - 100_000_000;
    let mut out = Vec::new();
    for i in 0..12 {
        let ts = start + i * FRAME_NS;
        // a phone lying still: 200 Hz of zero rate up to the frame's end
        let samples = std::iter::from_fn(|| {
            (gyro_t <= ts + FRAME_NS).then(|| {
                gyro_t += 5_000_000;
                GyroSample { t_ns: gyro_t, rate: [0.0; 3] }
            })
        });
        e.push_gyro(&samples.collect::<Vec<_>>());
        out = step_clocked(&mut e, &yuv, RowClock { start_ns: ts, readout_ns: 20_000_000, exposure_ns: 2_000_000, height: H as f64 });
        assert_eq!(out[h::DETECTED], 1.0, "frame {i}");
    }
    // still: nothing to calibrate the gyro against, but the motion is known (none)
    assert_eq!(out[h::GYRO_STATE], 1.0, "calibrating");
    assert_eq!(out[h::RS_CORRECTED], 1.0);
    let got = [out[h::CAM_X] as f64, out[h::CAM_Y] as f64, out[h::CAM_Z] as f64];
    let err = scan_algo::geom::norm(sub(got, p.camera_position()));
    assert!(err < 1.5, "a correction for no motion moved the camera by {err:.2} mm");
}

/// The truth K saved as this camera's calibration and adopted as this
/// session's (with a plane saved through it, if there is one), so the
/// engine trusts it.
fn calibrated(e: &mut Engine, dir: &std::path::Path, k: Intrinsics) {
    save_truth_intrinsics(dir, k, None);
    configure(e, k, "");
    let msg = e.command(cmd::ADOPT_SAVED, "");
    assert!(msg.ends_with("in use"), "{msg}");
}

/// `k` saved as this camera's calibration, taken at lens focus `focus`.
fn save_truth_intrinsics(dir: &std::path::Path, k: Intrinsics, focus: Option<f64>) {
    let file = IntrinsicsFile {
        fx: k.fx,
        fy: k.fy,
        cx: k.cx,
        cy: k.cy,
        dist: k.dist.to_vec(),
        calibrated: true,
        width: k.width as u32,
        height: k.height as u32,
        camera_id: Some("test".into()),
        focus_diopters: focus,
        rms_px: Some(0.1),
        sigma_px: None,
    };
    config::save_intrinsics(dir, &file).unwrap();
}

/// Steady views of the board from a ring of directions, each held long
/// enough for the scan gate to call it steady, then the same frame until
/// the shape monitor reaches `until` (its fits run on their own thread).
/// Returns the last frame's result and every shape state seen on the way.
fn hold_views(e: &mut Engine, r: &Renderer, k: &Intrinsics, surface: &BoardSurface, until: SurfaceState) -> (Vec<f32>, Vec<i32>) {
    let mut out = Vec::new();
    let mut seen = Vec::new();
    let note = |out: &[f32], seen: &mut Vec<i32>| {
        let s = out[h::SURFACE_STATE] as i32;
        if seen.last() != Some(&s) {
            seen.push(s);
        }
    };
    for (i, tilt) in [0.3, 0.45, 0.6].into_iter().enumerate() {
        for j in 0..8 {
            let phi = std::f64::consts::TAU * (j as f64 + 0.33 * i as f64) / 8.0;
            let p = pose(520.0, tilt * phi.cos(), tilt * phi.sin(), 0.3 * phi.sin(), [0.0, 0.0]);
            let yuv = r.render_warped(k, &p, surface);
            for _ in 0..10 {
                out = step(e, &yuv);
                note(&out, &mut seen);
            }
        }
    }
    let last = r.render_warped(k, &pose(520.0, 0.3, 0.0, 0.0, [0.0, 0.0]), surface);
    // wall time, not frames: the fit thread competes with the other tests
    let start = Instant::now();
    while !seen.contains(&(until as i32)) && start.elapsed() < Duration::from_secs(30) {
        out = step(e, &last);
        note(&out, &mut seen);
        std::thread::sleep(Duration::from_millis(20));
    }
    (out, seen)
}

#[test]
fn a_bent_board_is_measured_and_a_moved_one_noticed() {
    let k = truth_k();
    let (mut e, dir) = engine("surface", k);
    calibrated(&mut e, &dir, k);
    let r = Renderer::new();
    let bent = bent_board();
    let (bw, bh) = (spec().width_mm(), spec().height_mm());

    // steady frames of the bent board measure it, with nothing to start
    let (out, seen) = hold_views(&mut e, &r, &k, &bent, SurfaceState::Verified);
    assert!(seen.contains(&(SurfaceState::Verified as i32)), "{seen:?}: {}", e.messages());
    let saved = config::load_surface(&dir, &spec()).expect("the shape is saved");
    // where the corners are, which is what the views see; the margin
    // outside them is extrapolated
    let sq = f64::from(spec().square_mm);
    let err = saved.surface.max_difference_within(&bent, [sq, sq], [bw - sq, bh - sq]);
    let err_all = saved.surface.max_difference(&bent, bw, bh);
    eprintln!(
        "measured p-v {:.2} mm (truth {:.2}), off by {err:.3} mm ({err_all:.3} mm with the margin), sigma {:.3} mm",
        out[h::SURFACE_PV_MM],
        bent.peak_to_valley(bw, bh),
        out[h::SURFACE_SIGMA_MM]
    );
    assert!(err < 0.15 && err_all < 0.3, "shape off by {err:.3} mm, {err_all:.3} mm with the margin");
    // the pose is solved on it: the corners fit as well as on a flat board
    assert!(out[h::REPROJ_RMS] < 0.5, "rms {} px", out[h::REPROJ_RMS]);

    // the board laid down anew, flat this time: doubted, then re-measured
    let flat = BoardSurface::flat();
    // The first fit after the move mixes views of both placements and
    // raises the doubt; it drops the views, so later fits see the flat board
    // only. A replacement needs two of them that agree: up to three rounds.
    let mut seen = Vec::new();
    for _ in 0..3 {
        seen.extend(hold_views(&mut e, &r, &k, &flat, SurfaceState::Replaced).1);
        if seen.contains(&(SurfaceState::Replaced as i32)) {
            break;
        }
    }
    eprintln!("states after the move: {seen:?}");
    let doubted = seen.iter().position(|&s| s == SurfaceState::Measuring as i32);
    let replaced = seen.iter().position(|&s| s == SurfaceState::Replaced as i32);
    assert!(matches!((doubted, replaced), (Some(a), Some(b)) if a < b), "{seen:?}: {}", e.messages());
    // flat within the fit's noise (sigma ~0.13 mm), and clearly not the old shape
    let replaced = config::load_surface(&dir, &spec()).unwrap();
    let (pv, from_old) = (replaced.surface.peak_to_valley(bw, bh), replaced.surface.max_difference(&bent, bw, bh));
    eprintln!("replaced: p-v {pv:.3} mm, sigma {:.3} mm, {from_old:.2} mm from the old shape", replaced.height_sigma_mm);
    assert!(pv < 0.3 && from_old > 1.0, "p-v {pv:.3} mm, {from_old:.2} mm from the old shape");
}

/// Views at a close scanning distance, 240–280 mm, where the board never
/// fits the picture whole: the board pushed toward each quadrant in turn,
/// tilted about both axes.
fn partial_viewpoints(n: usize) -> Vec<Pose> {
    (0..n)
        .map(|i| {
            let f = i as f64;
            let phi = std::f64::consts::FRAC_PI_2 * (i % 4) as f64 + 0.4 * (f * 0.7).sin();
            let tilt = 0.25 + 0.15 * (f * 1.3).sin();
            pose(
                280.0 + 45.0 * (f * 0.9).sin(),
                tilt * phi.cos(),
                tilt * phi.sin(),
                0.4 * (f * 0.5).sin(),
                [115.0 * (phi + 0.8).cos().signum() + 25.0 * (f * 1.7).cos(), 85.0 * (phi + 0.8).sin().signum() + 20.0 * (f * 2.3).sin()],
            )
        })
        .collect()
}

#[test]
fn a_board_never_whole_in_view_is_measured_from_partial_views() {
    // with the focus locked at scanning distance the board is only ever
    // seen in parts: the shape is stitched from them, as every corner is
    // named by its marker
    let k = truth_k();
    let (mut e, dir) = engine("surface_partial", k);
    calibrated(&mut e, &dir, k);
    let r = Renderer::new();
    let bent = bent_board();
    let all = (spec().squares_x as usize - 1) * (spec().squares_y as usize - 1);
    let mut out = Vec::new();
    let mut state = Vec::new();
    for p in partial_viewpoints(48) {
        let yuv = r.render_warped(&k, &p, &bent);
        for _ in 0..10 {
            out = step(&mut e, &yuv);
            state.push(out[h::SURFACE_STATE] as i32);
        }
        assert!(out[h::DETECTED] == 1.0 && (out[h::N_CORNERS] as usize) < all, "view not partial: {} corners", out[h::N_CORNERS]);
    }
    let last = r.render_warped(&k, &partial_viewpoints(1)[0], &bent);
    let start = Instant::now();
    while !state.contains(&(SurfaceState::Verified as i32)) && start.elapsed() < Duration::from_secs(30) {
        state.push(step(&mut e, &last)[h::SURFACE_STATE] as i32);
        std::thread::sleep(Duration::from_millis(20));
    }
    let (bw, bh) = (spec().width_mm(), spec().height_mm());
    let saved = config::load_surface(&dir, &spec()).unwrap_or_else(|| panic!("no shape measured: {}", e.messages()));
    let err = saved.surface.max_difference(&bent, bw, bh);
    eprintln!("partial views: shape off by {err:.3} mm, sigma {:.3} mm", saved.height_sigma_mm);
    assert!(err < 0.15, "shape off by {err:.3} mm");
}
