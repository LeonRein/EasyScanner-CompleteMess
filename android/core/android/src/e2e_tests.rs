//! End-to-end tests of the engine with the real OpenCV: synthetic camera
//! frames are rendered from a known board pose (and a known laser plane), fed
//! through `Engine::process` as YUV 4:2:0, and the recovered pose,
//! intrinsics and laser plane are checked against the truth.
//!
//! They need OpenCV with the objdetect module (4.7 or later): on an Android
//! device or emulator, or on the host against a local build (see README →
//! Toolchain).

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

use crate::board::make_board;
use crate::engine::{Engine, cmd};
use crate::frame_out::{ev, h, photo_state, scan_stop};
use scan_algo::surface_monitor::SurfaceState;

const W: usize = 1280;
const H: usize = 960;
/// Board image resolution, px per mm.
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
}

impl Renderer {
    fn new() -> Renderer {
        Renderer::for_board(spec())
    }

    /// For another board than [`spec`]; its image is [`BOARD_PX`] wide.
    fn for_board(spec: BoardSpec) -> Renderer {
        let board = make_board(&spec).unwrap();
        let mut board_img = Mat::default();
        let h_px = (f64::from(BOARD_PX) * spec.height_mm() / spec.width_mm()).round() as i32;
        board.generate_image(Size::new(BOARD_PX, h_px), &mut board_img, 0, 1).unwrap();
        Renderer { spec, board_img }
    }

    /// RGB frame of the board at `pose`, with the laser stripe where the
    /// plane meets the board.
    fn render(&self, k: &Intrinsics, pose: &Pose, laser: Option<(V3, f64)>) -> Yuv {
        let (w, hh) = (k.width as usize, k.height as usize);
        let s = BOARD_PX as f64 / self.spec.width_mm();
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
        let s = BOARD_PX as f64 / self.spec.width_mm();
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
    let cfg = format!(
        r#"{{"camera":{{"id":"test","guess":{{"fx":{},"fy":{},"cx":{},"cy":{},"dist":[0,0,0,0,0],"width":{},"height":{}}}}}{extra}}}"#,
        guess.fx, guess.fy, guess.cx, guess.cy, guess.width, guess.height
    );
    e.configure(&cfg).unwrap();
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

/// Calibration views as the app asks for them: the spread of
/// [`viewpoints`], the board also pushed toward every edge and corner of
/// the picture, partly out of it.
fn calib_viewpoints(n: usize) -> Vec<Pose> {
    (0..n)
        .map(|i| {
            let f = i as f64;
            pose(
                480.0 + 90.0 * (f * 0.7).sin(),
                0.45 * (f * 1.3).sin(),
                0.45 * (f * 0.9 + 1.0).cos(),
                0.6 * (f * 0.5).sin(),
                [150.0 * (f * 1.7).cos(), 110.0 * (f * 2.3).sin()],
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

/// Feed the calibration `frames` until it saves (or two minutes pass), each
/// view held still for a few frames: the calibration takes steady views only.
fn calibrate_from(e: &mut Engine, frames: &[Yuv]) -> bool {
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(120) {
        for yuv in frames {
            for _ in 0..HOLD_FRAMES {
                let out = step(e, yuv);
                if out[h::EVENTS] as u32 & ev::INTRINSICS_SAVED != 0 {
                    return true;
                }
            }
            if e.messages().contains("solving") {
                std::thread::sleep(Duration::from_millis(50));
            }
        }
    }
    false
}

/// Frames a view is held for: the motion check needs the speed window
/// (200 ms) past the jump to the next view.
const HOLD_FRAMES: usize = 9;

#[test]
fn live_calibration_converges_from_a_wrong_guess() {
    let k = truth_k();
    let guess = Intrinsics { fx: k.fx * 1.08, fy: k.fy * 1.08, ..k };
    let (mut e, dir) = engine("calib", guess);
    e.command(cmd::CALIB_START, "");
    let r = Renderer::new();
    let frames: Vec<Yuv> = calib_viewpoints(80).iter().map(|p| r.render(&k, p, None)).collect();
    let start = Instant::now();
    let saved = calibrate_from(&mut e, &frames);
    assert!(saved, "calibration never saved: {}", e.messages());
    // the calibration ends there, and says so
    let out = step(&mut e, &frames[0]);
    assert_eq!(out[h::CALIB_STATE], 3.0, "saved: {}", e.messages());
    assert_eq!(out[h::CALIB_ACTIVE], 0.0);
    assert_eq!(out[h::CALIB_COUNT], 0.0);
    let f = config::load_intrinsics(&dir, "test").unwrap();
    eprintln!(
        "calibrated fx {:.2} fy {:.2} cx {:.2} cy {:.2} rms {:?} in {:.1}s",
        f.fx,
        f.fy,
        f.cx,
        f.cy,
        f.rms_px,
        start.elapsed().as_secs_f64()
    );
    assert!((f.fx / k.fx - 1.0).abs() < 0.005, "fx {}", f.fx);
    assert!((f.fy / k.fy - 1.0).abs() < 0.005, "fy {}", f.fy);
    assert!((f.cx - k.cx).abs() < 3.0 && (f.cy - k.cy).abs() < 3.0);
}

/// Views of a board seen nearly square-on: positions and spins vary, the
/// tilt stays within a few degrees.
fn frontal_viewpoints(n: usize) -> Vec<Pose> {
    (0..n)
        .map(|i| {
            let f = i as f64;
            pose(
                420.0 + 80.0 * (f * 0.7).sin(),
                0.05 * (f * 1.3).sin(),
                0.05 * (f * 0.9).cos(),
                0.6 * (f * 0.5).sin(),
                [60.0 * (f * 1.7).cos(), 45.0 * (f * 2.3).sin()],
            )
        })
        .collect()
}

#[test]
fn square_on_views_wait_for_tilted_ones_instead_of_solving() {
    let k = truth_k();
    let (mut e, _dir) = engine("calib_frontal", k);
    e.command(cmd::CALIB_START, "");
    let r = Renderer::new();
    let frames: Vec<Yuv> = frontal_viewpoints(90).iter().map(|p| r.render(&k, p, None)).collect();
    let mut out = Vec::new();
    for yuv in &frames {
        for _ in 0..HOLD_FRAMES {
            out = step(&mut e, yuv);
        }
    }
    assert_eq!(out[h::CALIB_STATE], 1.0, "still collecting: {}", e.messages());
    assert_eq!(out[h::CALIB_ACTIVE], 1.0);
    // the target is reached; views beyond it only filled image cells, none
    // adds a tilted side
    assert!(out[h::CALIB_COUNT] >= out[h::CALIB_TARGET], "{}", e.messages());
    assert_eq!(out[h::CALIB_MISSING_SIDES], 15.0, "every side missing");
    assert!(e.messages().contains("still missing views"), "{}", e.messages());
    // pausing keeps the views, starting again goes on with them
    e.command(cmd::CALIB_STOP, "");
    let paused = step(&mut e, &frames[0]);
    assert_eq!(paused[h::CALIB_STATE], 5.0);
    assert_eq!(paused[h::CALIB_COUNT], out[h::CALIB_COUNT]);
    e.command(cmd::CALIB_START, "");
    assert_eq!(step(&mut e, &frames[0])[h::CALIB_COUNT], out[h::CALIB_COUNT]);
}

/// Views as a hand takes them: the phone held over the board and turned
/// 26–36° toward one side and another, moving less than half as far out as
/// needed to keep looking at the board's centre, often square-on in
/// between. The camera never stands more than 20° off the centre's
/// normal, but the board's plane is turned against the sensor.
fn hand_tilted_viewpoints(n: usize) -> Vec<Pose> {
    let c = [spec().width_mm() / 2.0, spec().height_mm() / 2.0, 0.0];
    (0..n)
        .map(|i| {
            let f = i as f64;
            let height = 380.0 + 40.0 * (f * 0.7).sin();
            let spin = 0.3 * (f * 0.5).sin();
            let a = if i % 3 == 0 { 0.04 } else { (31.0 + 5.0 * (f * 1.3).sin()).to_radians() };
            let phi = std::f64::consts::FRAC_PI_2 * (i % 4) as f64 + 0.3 * (f * 0.9).cos();
            let r = mat_mul(&rodrigues([0.0, 0.0, spin]), &rodrigues([a * phi.cos(), a * phi.sin(), 0.0]));
            // the optical axis in the board frame, and where it would have to
            // stand to look at the centre
            let d = [r[2][0], r[2][1], r[2][2]];
            let out = [-d[0] * height / d[2], -d[1] * height / d[2]];
            let jitter = [20.0 * (f * 1.7).cos(), 15.0 * (f * 2.3).sin()];
            let cam = [c[0] + 0.4 * out[0] + jitter[0], c[1] + 0.4 * out[1] + jitter[1], -height];
            Pose { r, t: sub([0.0; 3], mat_vec(&r, cam)) }
        })
        .collect()
}

#[test]
fn turning_the_phone_over_the_board_completes_the_calibration() {
    // the first field test: with tilt judged by where the camera stands,
    // these views counted as square-on and the calibration never solved
    let k = truth_k();
    let guess = Intrinsics { fx: k.fx * 1.05, fy: k.fy * 1.05, ..k };
    let (mut e, dir) = engine("calib_hand", guess);
    let views = hand_tilted_viewpoints(120);
    let c = [spec().width_mm() / 2.0, spec().height_mm() / 2.0, 0.0];
    for p in &views {
        let off = sub(p.camera_position(), c);
        let from_normal = (off[2].abs() / dot(off, off).sqrt()).acos().to_degrees();
        assert!(from_normal < 20.0, "camera {from_normal:.1}° off the centre's normal");
    }
    e.command(cmd::CALIB_START, "");
    let r = Renderer::new();
    let frames: Vec<Yuv> = views.iter().map(|p| r.render(&k, p, None)).collect();
    let saved = calibrate_from(&mut e, &frames);
    assert!(saved, "calibration never saved: {}", e.messages());
    let f = config::load_intrinsics(&dir, "test").unwrap();
    eprintln!("hand-tilted: fx {:.2} fy {:.2} cx {:.2} cy {:.2} rms {:?}", f.fx, f.fy, f.cx, f.cy, f.rms_px);
    assert!((f.fx / k.fx - 1.0).abs() < 0.005, "fx {}", f.fx);
    assert!((f.fy / k.fy - 1.0).abs() < 0.005, "fy {}", f.fy);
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
    let err = saved.surface.max_difference(&bent, bw, bh);
    eprintln!(
        "measured p-v {:.2} mm (truth {:.2}), off by {err:.3} mm, sigma {:.3} mm",
        out[h::SURFACE_PV_MM],
        bent.peak_to_valley(bw, bh),
        out[h::SURFACE_SIGMA_MM]
    );
    assert!(err < 0.15, "shape off by {err:.3} mm");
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

#[test]
fn the_camera_is_calibrated_at_scanning_distance_from_partial_views() {
    // the guided flow's camera step: focus locked close, board never whole,
    // the board's shape measured in the same pass
    let k = truth_k();
    let guess = Intrinsics { fx: k.fx * 1.05, fy: k.fy * 1.05, ..k };
    let (mut e, dir) = engine("calib_partial", guess);
    e.command(cmd::CALIB_START, "");
    let r = Renderer::new();
    let bent = bent_board();
    let frames: Vec<Yuv> = partial_viewpoints(120).iter().map(|p| r.render_warped(&k, p, &bent)).collect();
    let saved = calibrate_from(&mut e, &frames);
    assert!(saved, "calibration never saved: {}", e.messages());
    let f = config::load_intrinsics(&dir, "test").unwrap();
    eprintln!("partial views: fx {:.2} fy {:.2} cx {:.2} cy {:.2} rms {:?}", f.fx, f.fy, f.cx, f.cy, f.rms_px);
    assert!((f.fx / k.fx - 1.0).abs() < 0.005 && (f.fy / k.fy - 1.0).abs() < 0.005, "fx {} fy {}", f.fx, f.fy);
    let (bw, bh) = (spec().width_mm(), spec().height_mm());
    let measured = config::load_surface(&dir, &spec()).expect("the calibration measured the board");
    let err = measured.surface.max_difference(&bent, bw, bh);
    eprintln!("partial views: shape off by {err:.3} mm after the calibration");
    // solved along with K it is a stand-in: the views that follow, through
    // the saved K, measure the board again
    let mut states = Vec::new();
    for yuv in frames.iter().take(48) {
        for _ in 0..10 {
            let s = step(&mut e, yuv)[h::SURFACE_STATE] as i32;
            if states.last() != Some(&s) {
                states.push(s);
            }
        }
    }
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(20) {
        let s = step(&mut e, &frames[0])[h::SURFACE_STATE] as i32;
        if states.last() != Some(&s) {
            states.push(s);
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    assert!(states.contains(&(SurfaceState::Verified as i32)), "states {states:?}: {}", e.messages());
    let measured = config::load_surface(&dir, &spec()).unwrap();
    let err = measured.surface.max_difference(&bent, bw, bh);
    eprintln!("partial views: states {states:?}, shape off by {err:.3} mm, dist {:?}", f.dist);
    // Known gap: from close partial views K absorbs part of the warp (k1
    // ~0.006 here), so the shape measured through it is off by ~0.45 mm at
    // its worst point, against 0.05 mm through the true K
    // (a_board_never_whole_in_view_is_measured_from_partial_views). Solving
    // K and the shape in one bundle adjustment closes it; until then this
    // bound guards against it getting worse.
    assert!(err < 0.6, "shape off by {err:.3} mm");
}

#[test]
fn the_camera_calibration_measures_a_bent_board() {
    let k = truth_k();
    let guess = Intrinsics { fx: k.fx * 1.08, fy: k.fy * 1.08, ..k };
    let (mut e, dir) = engine("calib_bent", guess);
    e.command(cmd::CALIB_START, "");
    let r = Renderer::new();
    let bent = bent_board();
    let frames: Vec<Yuv> = calib_viewpoints(96).iter().map(|p| r.render_warped(&k, p, &bent)).collect();
    let saved = calibrate_from(&mut e, &frames);
    assert!(saved, "calibration never saved: {}", e.messages());
    let f = config::load_intrinsics(&dir, "test").unwrap();
    eprintln!("calibrated fx {:.2} fy {:.2} cx {:.2} cy {:.2} rms {:?}", f.fx, f.fy, f.cx, f.cy, f.rms_px);
    assert!((f.fx / k.fx - 1.0).abs() < 0.005 && (f.fy / k.fy - 1.0).abs() < 0.005, "fx {} fy {}", f.fx, f.fy);
    let (bw, bh) = (spec().width_mm(), spec().height_mm());
    let measured = config::load_surface(&dir, &spec()).expect("the calibration measured the board");
    let err = measured.surface.max_difference(&bent, bw, bh);
    eprintln!("shape off by {err:.3} mm, sigma {:.3} mm", measured.height_sigma_mm);
    assert!(err < 0.15, "shape off by {err:.3} mm");
}

/// The A2 preset the app offers, as Leon printed it.
const A2: BoardSpec = BoardSpec { squares_x: 8, squares_y: 10, square_mm: 45.0, marker_mm: 33.3, dict: 5 };

/// A phone's main camera at the analysis size: ~68° across.
fn phone_k() -> Intrinsics {
    Intrinsics { fx: 950.0, fy: 950.0, cx: 639.5, cy: 479.5, dist: [0.0; 5], width: 1280.0, height: 960.0 }
}

/// What a camera adds to a rendered frame: a little optical blur and
/// sensor noise (deterministic).
fn camera_like(mut yuv: Yuv, seed: u64) -> Yuv {
    let src = Mat::new_rows_cols_with_data(yuv.h as i32, yuv.w as i32, &yuv.y).unwrap().try_clone().unwrap();
    let mut blurred = Mat::default();
    imgproc::gaussian_blur_def(&src, &mut blurred, Size::new(0, 0), 0.9).unwrap();
    let mut state = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
    for (dst, &g) in yuv.y.iter_mut().zip(blurred.data_typed::<u8>().unwrap()) {
        state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        let noise = ((state >> 59) as i32) - 16; // −16..15, uniform
        *dst = (i32::from(g) + noise / 3).clamp(0, 255) as u8;
    }
    yuv
}

/// A hand calibrating at 20 cm over the A2 board, as the app asks: turn the
/// phone to a new angle, hold it still for a moment, and again. The camera
/// stays 185–215 mm above the board and turns 0–28° toward every side, so
/// only part of the board is ever in the picture. While held, the hand
/// trembles (0.05° at 10 Hz, peaking near 3 °/s) and drifts (2 mm/s);
/// between holds the phone moves for 0.3 s. Yields (time s, pose).
fn hand_holds(n: usize) -> Vec<(f64, Pose)> {
    let (cx, cy) = (A2.width_mm() / 2.0, A2.height_mm() / 2.0);
    let hold = |i: usize| -> ([f64; 3], [f64; 3]) {
        let f = i as f64;
        let side = std::f64::consts::FRAC_PI_2 * (i % 4) as f64 + 0.5 * (f * 0.7).sin();
        let tilt = [0.0f64, 15.0, 22.0, 28.0][(i / 4) % 4].to_radians() * (1.0 + 0.1 * (f * 1.3).sin());
        let cam = [cx + 110.0 * (f * 1.9).sin(), cy + 140.0 * (f * 1.1).cos(), -(200.0 + 15.0 * (f * 0.8).sin())];
        (cam, [tilt * side.cos(), tilt * side.sin(), 0.4 * (f * 0.6).sin()])
    };
    const FPS: f64 = 30.0;
    let (hold_s, move_s) = (0.6, 0.3);
    let mut out = Vec::new();
    let mut t = 0.0;
    for i in 0..n {
        let (cam0, rot0) = hold(i);
        let (cam1, rot1) = hold(i + 1);
        let frames_hold = (hold_s * FPS) as usize;
        let frames_move = (move_s * FPS) as usize;
        for j in 0..frames_hold + frames_move {
            let (cam, rot) = if j < frames_hold {
                let s = j as f64 / FPS;
                let tremor = 0.05f64.to_radians() * (std::f64::consts::TAU * 10.0 * t).sin();
                ([cam0[0] + 2.0 * s, cam0[1], cam0[2]], [rot0[0] + tremor, rot0[1] + 0.7 * tremor, rot0[2]])
            } else {
                // smooth step to the next hold
                let u = (j - frames_hold) as f64 / frames_move as f64;
                let e = u * u * (3.0 - 2.0 * u);
                let lerp = |a: [f64; 3], b: [f64; 3]| [a[0] + e * (b[0] - a[0]), a[1] + e * (b[1] - a[1]), a[2] + e * (b[2] - a[2])];
                (lerp(cam0, cam1), lerp(rot0, rot1))
            };
            let r = mat_mul(&rodrigues([0.0, 0.0, rot[2]]), &rodrigues([rot[0], rot[1], 0.0]));
            out.push((t, Pose { r, t: sub([0.0; 3], mat_vec(&r, cam)) }));
            t += 1.0 / FPS;
        }
    }
    out
}

#[test]
fn a_hand_calibrates_the_camera_and_measures_the_board_at_20_cm() {
    // Leon's first field test: focus locked at 20 cm over the A2 board, only
    // part of it in view. The views go through the engine as the app's
    // frames do, with the clock, blur and noise of a camera.
    let k = phone_k();
    let guess = Intrinsics { fx: k.fx * 1.06, fy: k.fy * 1.06, ..k };
    let dir = PathBuf::from("./e2e_hand_a2");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut e = Engine::new(dir.clone()).unwrap();
    configure(&mut e, guess, r#","board":{"squares_x":8,"squares_y":10,"square_mm":45,"marker_mm":33.3,"dict":5}"#);
    let r = Renderer::for_board(A2);
    let all = ((A2.squares_x - 1) * (A2.squares_y - 1)) as f32;
    let t0 = advance(1_000_000_000_000);
    let at = |t: f64| t0 + (t * 1e9) as i64;

    // the camera step: views until the calibration saves
    e.command(cmd::CALIB_START, "");
    let path = hand_holds(150);
    let (mut saved_at, mut most_corners) = (None, 0f32);
    for (i, (t, p)) in path.iter().enumerate() {
        let out = step_at(&mut e, &camera_like(r.render(&k, p, None), i as u64), at(*t));
        most_corners = most_corners.max(out[h::N_CORNERS]);
        if out[h::EVENTS] as u32 & ev::INTRINSICS_SAVED != 0 {
            saved_at = Some(*t);
            break;
        }
        if e.messages().contains("solving") {
            // the solve runs on its own thread: wait for it, as a hand would
            std::thread::sleep(Duration::from_millis(30));
        }
    }
    assert!(most_corners < all, "the board was whole in view: {most_corners} corners");
    let saved_at = saved_at.unwrap_or_else(|| panic!("no calibration after {:.0} s of holds: {}", path.last().unwrap().0, e.messages()));
    let f = config::load_intrinsics(&dir, "test").unwrap();
    eprintln!(
        "20 cm, A2: calibrated after {saved_at:.0} s: fx {:.1} fy {:.1} cx {:.1} cy {:.1} rms {:?}",
        f.fx, f.fy, f.cx, f.cy, f.rms_px
    );
    assert!(saved_at < 120.0, "{saved_at:.0} s of holds");
    assert!((f.fx / k.fx - 1.0).abs() < 0.01 && (f.fy / k.fy - 1.0).abs() < 0.01, "fx {} fy {}", f.fx, f.fy);

    // the board-shape step: the same hand, until the shape is measured
    let later = hand_holds(60);
    let mut verified_after = None;
    for (i, (t, p)) in later.iter().enumerate() {
        let out = step_at(&mut e, &camera_like(r.render(&k, p, None), 10_000 + i as u64), at(saved_at + 1.0 + t));
        if out[h::SURFACE_STATE] as i32 == SurfaceState::Verified as i32 {
            verified_after = Some(*t);
            break;
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    let verified_after = verified_after.unwrap_or_else(|| panic!("board never measured: {}", e.messages()));
    let measured = config::load_surface(&dir, &A2).unwrap();
    let pv = measured.surface.peak_to_valley(A2.width_mm(), A2.height_mm());
    eprintln!("20 cm, A2: board measured after {verified_after:.0} s, {pv:.2} mm off flat, sigma {:.3}", measured.height_sigma_mm);
    // the first fit is taken once well determined: its error over the
    // whole board, corners included, is what its uncertainty says
    assert!(verified_after < 60.0 && pv < 4.0 * measured.height_sigma_mm, "{verified_after:.0} s, p-v {pv:.2} mm of a flat board");
}
