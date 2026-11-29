//! The bench a workflow test runs on: the engine fed by a phone camera at a
//! locked focus over the printed A2 board on a table (depth of field,
//! motion blur, rolling shutter, room light, a sagging print), moved by a
//! hand that holds still with a hand's tremor and moves between holds at a
//! hand's speed. Optionally the line laser is plugged in, an object stands
//! on the board, and the phone's gyro reports the hand's motion (with its
//! own mount, clock offset and bias).

use std::path::PathBuf;

use scan_algo::board_surface::BoardSurface;
use scan_algo::calib_guide::{Target, Tilt, target_pose};
use scan_algo::config::{self, BoardSpec};
use scan_algo::geom::{Intrinsics, M3, Pose, V3, add, mat_mul, mat_vec, normalize, rodrigues, rotation_vector, scale, slerp, transpose};
use scan_algo::imu::GyroSample;
use scan_algo::surface_monitor::MeasuredSurface;

use super::super::camera::{A2, BoxObject, LaserLine, Lens, Light, PhoneCamera, phone_k};
use super::super::hand::{Hand, Person, Screen};
use super::super::{Yuv, advance, configure, save_truth_intrinsics, step_clocked};
use super::probe::{Files, Scene, Window};
use crate::engine::{Engine, cmd};

/// Analysis frames per second: the rendering is the slow part, and 15 fps
/// still gives every hold several frames.
const FPS: f64 = 15.0;
/// The scan distance the focus is locked at (mm from the aimed point).
pub(crate) const RANGE_MM: f64 = 200.0;
/// Tremor of a hand holding the phone still: amplitude (°) at ~10 Hz.
const TREMOR_DEG: f64 = 0.06;
/// How fast the hand moves between holds (s per hold change).
const MOVE_S: f64 = 0.8;

/// The phone's gyro: how its axes sit against the camera's (a phone's IMU
/// is turned against the camera), its clock's lead on the camera's, its
/// residual bias, and its rate.
pub(crate) const GYRO_FROM_CAM: M3 = [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]];
pub(crate) const GYRO_OFFSET_NS: i64 = 6_400_000;
const GYRO_BIAS_DEG_S: V3 = [0.1, -0.1, 0.1];
const GYRO_HZ: f64 = 200.0;

/// A printed A2 sheet lying on a table: 1.5 mm of sag and a little twist.
pub(crate) fn printed_a2() -> BoardSurface {
    BoardSurface::for_board(A2.width_mm(), A2.height_mm(), 3).with_coeffs(vec![-1.2, 0.4, -1.0, 0.0, 0.1, 0.0, -0.08]).unwrap()
}

/// The same sheet laid down again straight from its tube: it now bowls up,
/// its edges about 7 mm above its middle. It differs from [`printed_a2`] by
/// about 5 mm over the board and 1.5 mm in its middle, where a scan beside a
/// centred object looks.
pub(crate) fn printed_a2_laid_anew() -> BoardSurface {
    BoardSurface::for_board(A2.width_mm(), A2.height_mm(), 3).with_coeffs(vec![6.0, 0.4, 8.0, 0.0, 0.1, 0.0, -0.08]).unwrap()
}

/// The scanner's laser, 60 mm beside the camera, its plane turned in so the
/// line crosses the middle of the picture at the scan distance.
pub(crate) fn mounted_laser() -> LaserLine {
    let (baseline, range) = (60.0, RANGE_MM);
    // the plane holds the camera's y axis and the points (baseline, 0, 0) and (0, 0, range)
    let n = normalize([range, 0.0, baseline]).unwrap();
    LaserLine::red((n, n[2] * range))
}

/// A 60 × 60 × 40 mm box in the middle of the board, under the laser line.
pub(crate) fn object_in_the_middle() -> BoxObject {
    let (cx, cy) = (0.5 * A2.width_mm(), 0.5 * A2.height_mm());
    BoxObject { min_mm: [cx - 30.0, cy - 30.0], max_mm: [cx + 30.0, cy + 30.0], height_mm: 40.0 }
}

/// One hold: the board's aimed point, the phone's tilt and distance, and
/// how long it is held.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Hold {
    pub aim_mm: [f64; 2],
    pub tilt: Tilt,
    pub seconds: f64,
    /// The camera's distance from the aimed point.
    pub range_mm: f64,
    /// A hand over the lens during the hold: from (s into the hold), for (s).
    pub cover: Option<(f64, f64)>,
}

impl Hold {
    /// Tilted by `tilt` over `aim_mm` (board mm from its origin corner), at
    /// the scan distance.
    pub(crate) fn tilted(aim_mm: [f64; 2], tilt: Tilt, seconds: f64) -> Hold {
        Hold { aim_mm, tilt, seconds, range_mm: RANGE_MM, cover: None }
    }

    /// Square-on over `aim_mm`, at the scan distance.
    pub(crate) fn over(aim_mm: [f64; 2], seconds: f64) -> Hold {
        Hold::tilted(aim_mm, Tilt { deg: 0.0, toward_deg: 0.0 }, seconds)
    }

    /// The same hold with the lens covered `from` s into it, for `seconds`.
    pub(crate) fn covered(self, from: f64, seconds: f64) -> Hold {
        Hold { cover: Some((from, seconds)), ..self }
    }

    /// The same hold at another distance.
    pub(crate) fn at_range(self, range_mm: f64) -> Hold {
        Hold { range_mm, ..self }
    }

    fn pose(&self) -> Pose {
        target_pose(&Target { aim_mm: self.aim_mm, tilt: self.tilt }, self.range_mm, 0.0)
    }
}

/// Holds around the board's middle: square-on, then tilted 25° toward
/// eight sides, each held `seconds` — the views a user makes in any step.
pub(crate) fn ring_of_holds(seconds: f64) -> Vec<Hold> {
    ring_of_holds_at([0.5 * A2.width_mm(), 0.5 * A2.height_mm()], seconds)
}

/// [`ring_of_holds`] around `aim` (board mm).
pub(crate) fn ring_of_holds_at(aim: [f64; 2], seconds: f64) -> Vec<Hold> {
    std::iter::once(Hold::over(aim, seconds))
        .chain((0..8).map(|i| Hold::tilted(aim, Tilt { deg: 25.0, toward_deg: 45.0 * f64::from(i) }, seconds)))
        .collect()
}

/// The engine on the bench.
pub(crate) struct Rig {
    pub engine: Engine,
    dir: PathBuf,
    pub camera: PhoneCamera,
    /// Seconds since the rig started, and the frames shot.
    t: f64,
    frame: u64,
    t0_ns: i64,
    /// Where the hand is: the last hold's pose.
    at: Pose,
    /// The settings beyond the camera (`configure`'s `extra`).
    settings: String,
    scene: Scene,
    /// Rig time (s) up to which gyro samples were sent.
    gyro_until: f64,
    /// The board turned on the table while the person kept the phone over
    /// it: from rig time `.0` to `.1` (s), by the rotation vector `.2`
    /// (board axes, rad). Only the gyro notices: the picture stays the same.
    board_turn: Option<(f64, f64, V3)>,
    /// The last frame's result.
    last: Option<Vec<f32>>,
}

impl Rig {
    /// A fresh engine (as at an app start) in `./e2e_workflow_{name}`, in
    /// front of `scene`.
    pub(crate) fn new(name: &str, scene: Scene) -> Rig {
        Rig::start(name, scene, A2, false)
    }

    /// As [`Rig::new`], over another board printed on the A2 sheet.
    pub(crate) fn with_board(name: &str, scene: Scene, board: BoardSpec) -> Rig {
        assert!(board.width_mm() <= A2.width_mm() && board.height_mm() <= A2.height_mm(), "the bench's holds are laid out on an A2 sheet");
        Rig::start(name, scene, board, false)
    }

    /// As [`Rig::new`], with the board's shape saved by an earlier session:
    /// the steps after CALIBRATE start from it, as they do when CALIBRATE
    /// measured it (docs/workflow.md 4.4, Entry).
    pub(crate) fn after_earlier_session(name: &str, scene: Scene) -> Rig {
        Rig::start(name, scene, A2, true)
    }

    fn start(name: &str, scene: Scene, board: BoardSpec, shape_known: bool) -> Rig {
        let dir = PathBuf::from(format!("./e2e_workflow_{name}"));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        if shape_known {
            let measured = MeasuredSurface { surface: printed_a2(), rms_px: 0.3, flat_rms_px: 1.2, height_sigma_mm: 0.1, covered_mm: None };
            config::save_surface(&dir, &board, &measured).unwrap();
        }
        let mut engine = Engine::new(dir.clone()).unwrap();
        let k = phone_k();
        // the camera's own estimate: a few per cent off, no distortion
        let guess = Intrinsics { fx: k.fx * 1.04, fy: k.fy * 1.04, cx: k.width / 2.0, cy: k.height / 2.0, dist: [0.0; 5], ..k };
        let settings = format!(
            r#","board":{{"squares_x":{},"squares_y":{},"square_mm":{},"marker_mm":{},"dict":{}}},"sessions_root":{:?}"#,
            board.squares_x,
            board.squares_y,
            board.square_mm,
            board.marker_mm,
            board.dict,
            dir.join("sessions")
        );
        configure(&mut engine, guess, &settings);
        let mut camera = PhoneCamera::new(board, k, Lens::PHONE_20CM, 0.016, Light::ROOM, printed_a2());
        if scene.laser {
            camera = camera.with_laser(mounted_laser());
        }
        if scene.object {
            camera = camera.with_object(object_in_the_middle());
        }
        let at = Hold::over([0.5 * A2.width_mm(), 0.5 * A2.height_mm()], 0.0).pose();
        Rig {
            engine,
            dir,
            camera,
            t: 0.0,
            frame: 0,
            t0_ns: advance(10_000_000_000_000),
            at,
            settings,
            scene,
            gyro_until: 0.0,
            board_turn: None,
            last: None,
        }
    }

    /// The camera's true model saved as its calibration, with the laser's
    /// true plane when `plane`, and adopted as this session's (expert
    /// mode's shortcut): the steps after the calibration, without running it.
    pub(crate) fn adopt_truth(&mut self, plane: bool) {
        let k = self.camera.k;
        save_truth_intrinsics(&self.dir, k, None);
        if let (true, Some(l)) = (plane, self.camera.laser) {
            config::save_plane(&self.dir, "test", &config::SavedPlane { n: l.n, d: l.d, k: Some(k) }, 0.3, 1000).unwrap();
        }
        configure(&mut self.engine, k, &self.settings);
        let msg = self.engine.command(cmd::ADOPT_SAVED, "");
        assert!(msg.ends_with("in use"), "{msg}");
    }

    /// Open a scan session without photos, as the guided Scan step does.
    pub(crate) fn open_session(&mut self) {
        let arg = serde_json::json!({
            "dir": self.dir.join("sessions").join("s1"),
            "session_id": "s1",
            "started_utc": "2026-11-29T00:00:00Z",
            "serial": 1,
            "photos": false,
            "fresh": true,
        });
        let msg = self.engine.command(cmd::PHOTOS_START, &arg.to_string());
        assert!(!msg.contains("failed"), "{msg}");
    }

    /// The result of the last frame shot.
    /// What is in front of the camera.
    pub(crate) fn scene(&self) -> Scene {
        self.scene
    }

    pub(crate) fn last_frame(&self) -> Option<&[f32]> {
        self.last.as_deref()
    }

    /// Frames shot so far.
    pub(crate) fn frames_shot(&self) -> u64 {
        self.frame
    }

    /// More settings (`configure`'s `extra`, from its leading comma), from
    /// the next configuration on: [`Rig::adopt_truth`] configures.
    pub(crate) fn add_settings(&mut self, extra: &str) {
        self.settings.push_str(extra);
    }

    /// The laser plane the engine saved, if any.
    pub(crate) fn saved_plane(&self) -> Option<config::SavedPlane> {
        config::load_plane(&self.dir, "test")
    }

    /// The engine's directory: settings, calibration, sessions.
    pub(crate) fn dir(&self) -> &std::path::Path {
        &self.dir
    }

    /// The files under the rig's directory now.
    pub(crate) fn files(&self) -> Files {
        Files::under(&self.dir)
    }

    /// The hand moves to each hold in turn and keeps the phone there: the
    /// frames, and the files the engine wrote meanwhile.
    pub(crate) fn window(&mut self, holds: &[Hold]) -> Window {
        let before = Files::under(&self.dir);
        let frames = self.run(holds);
        let written = before.written_by(&Files::under(&self.dir));
        Window { frames, written, scene: self.scene }
    }

    /// The phone kept where it is for at most `seconds`, until `done` says
    /// so of a frame (that frame included): the frames, and the files written.
    pub(crate) fn hold_until(&mut self, seconds: f64, done: impl Fn(&[f32]) -> bool) -> Window {
        let before = Files::under(&self.dir);
        let (start, at) = (self.t, self.at);
        let mut frames = Vec::new();
        while self.t - start < seconds {
            let o = self.shoot_for(0.5 / FPS, |_| at, |_| false);
            let stop = o.iter().any(|f| done(f));
            frames.extend(o);
            if stop {
                break;
            }
        }
        let written = before.written_by(&Files::under(&self.dir));
        Window { frames, written, scene: self.scene }
    }

    /// The hand moves to each hold in turn and keeps the phone there; the
    /// frame results of the whole run, in order.
    pub(crate) fn run(&mut self, holds: &[Hold]) -> Vec<Vec<f32>> {
        let mut out = Vec::new();
        for hold in holds {
            let (from, to) = (self.at, hold.pose());
            out.extend(self.shoot_for(MOVE_S, |s| blend(&from, &to, smoothstep(s / MOVE_S)), |_| false));
            let covered = |s: f64| hold.cover.is_some_and(|(from, seconds)| (from..from + seconds).contains(&s));
            out.extend(self.shoot_for(hold.seconds, |_| to, covered));
            self.at = to;
        }
        out
    }

    /// A person follows the calibration's guidance on screen (as in the
    /// guided calibration's own e2e test) from where the phone is, for at
    /// most `seconds` or until `done` says so of a frame; the frames, and the
    /// files written meanwhile. `script` is what the test does to the person
    /// meanwhile.
    pub(crate) fn follow(&mut self, person: Person, seconds: f64, script: &mut dyn Script, done: impl Fn(&[f32]) -> bool) -> Window {
        let before = Files::under(&self.dir);
        let dt = 1.0 / FPS;
        let start = self.t;
        let mut hand = Hand::new(person, self.at, self.frame | 1);
        let mut frames = Vec::new();
        while self.t - start < seconds {
            script.before(self, self.t - start);
            let t = self.t;
            let pose = |tau: f64| {
                let p = hand.pose_at(t, tau);
                Pose { r: mat_mul(&rodrigues(script.jolt(tau - start)), &p.r), t: p.t }
            };
            if self.scene.gyro {
                self.feed_gyro(&pose, t + dt);
            }
            let yuv = if script.covered(t - start) { covered_frame(&self.camera) } else { self.camera.shoot(pose, t, self.frame) };
            let out = step_clocked(&mut self.engine, &yuv, self.camera.clock(self.t0_ns + (t * 1e9) as i64));
            hand.see(t, Screen::read(&out));
            hand.advance(t, dt);
            self.t += dt;
            self.frame += 1;
            let stop = done(&out);
            self.last = Some(out.clone());
            frames.push(out);
            if stop {
                break;
            }
        }
        self.at = hand.pose_at(self.t, self.t);
        let written = before.written_by(&Files::under(&self.dir));
        Window { frames, written, scene: self.scene }
    }

    /// Frames for `seconds` with the phone at `pose_at(s)` (s since the
    /// start of this stretch), plus the hand's tremor; the lens covered
    /// while `covered(s)`.
    fn shoot_for(&mut self, seconds: f64, pose_at: impl Fn(f64) -> Pose, covered: impl Fn(f64) -> bool) -> Vec<Vec<f32>> {
        let (start, dt) = (self.t, 1.0 / FPS);
        let mut out = Vec::new();
        let pose = |tau: f64| with_tremor(&pose_at((tau - start).clamp(0.0, seconds)), tau);
        while self.t - start < seconds {
            if self.scene.gyro {
                self.feed_gyro(&pose, self.t + dt);
            }
            let yuv = if covered(self.t - start) { covered_frame(&self.camera) } else { self.camera.shoot(pose, self.t, self.frame) };
            let clock = self.camera.clock(self.t0_ns + (self.t * 1e9) as i64);
            let o = step_clocked(&mut self.engine, &yuv, clock);
            self.last = Some(o.clone());
            out.push(o);
            self.t += dt;
            self.frame += 1;
        }
        out
    }

    /// The board is turned about its normal by `deg` over `seconds`,
    /// starting `after` seconds from now, and the person keeps the phone
    /// over it as it turns.
    pub(crate) fn turn_board(&mut self, deg: f64, after: f64, seconds: f64) {
        self.board_turn = Some((self.t + after, self.t + after + seconds, [0.0, 0.0, deg.to_radians()]));
    }

    /// How the board lies in the world at rig time `tau`: world → board.
    fn board_in_world(&self, tau: f64) -> M3 {
        let Some((from, to, turn)) = self.board_turn else { return rodrigues([0.0; 3]) };
        let share = ((tau - from) / (to - from)).clamp(0.0, 1.0);
        rodrigues(scale(turn, share))
    }

    /// The gyro's samples up to rig time `until` (s), the phone at `pose(τ)`:
    /// the camera's turn rate (`Ṙ = −[ω]ₓ·R`, board→camera) in the gyro's
    /// axes, biased, stamped by the gyro's clock.
    fn feed_gyro(&mut self, pose: &impl Fn(f64) -> Pose, until: f64) {
        let (dt, h) = (1.0 / GYRO_HZ, 1e-4);
        let bias = GYRO_BIAS_DEG_S.map(f64::to_radians);
        let mut samples = Vec::new();
        while self.gyro_until + dt <= until {
            self.gyro_until += dt;
            let tau = self.gyro_until;
            // the camera in the world: board → camera after world → board
            let world = |t: f64| mat_mul(&pose(t).r, &self.board_in_world(t));
            let turn = mat_mul(&world(tau + h), &transpose(&world(tau - h)));
            let w_cam = scale(rotation_vector(&turn), -1.0 / (2.0 * h));
            let rate = add(mat_vec(&GYRO_FROM_CAM, w_cam), bias);
            samples.push(GyroSample { t_ns: self.t0_ns + (tau * 1e9) as i64 + GYRO_OFFSET_NS, rate });
        }
        self.engine.push_gyro(&samples);
    }
}

/// What a test does to the person following the guidance, frame by frame
/// (`t`: seconds since [`Rig::follow`] began).
pub(crate) trait Script {
    /// Change the scene or the engine before the frame at `t`.
    fn before(&mut self, _rig: &mut Rig, _t: f64) {}
    /// A turn of the phone on top of the person's (rotation vector, rad): a jolt.
    fn jolt(&self, _t: f64) -> V3 {
        [0.0; 3]
    }
    /// Whether something covers the lens at `t` (the board is out of view).
    fn covered(&self, _t: f64) -> bool {
        false
    }
}

/// The person left alone.
impl Script for () {}

/// A frame with a hand over the lens: a dim, even grey.
fn covered_frame(camera: &PhoneCamera) -> Yuv {
    let (w, h) = (camera.k.width as usize, camera.k.height as usize);
    Yuv { w, h, y: vec![40; w * h], u: vec![128; (w / 2) * (h / 2)], v: vec![128; (w / 2) * (h / 2)] }
}

/// `pose` shaken by a hand's tremor at time `t` (s).
fn with_tremor(pose: &Pose, t: f64) -> Pose {
    let a = TREMOR_DEG.to_radians();
    let tau = std::f64::consts::TAU;
    let shake: M3 = rodrigues([a * (tau * 9.1 * t).sin(), a * (tau * 10.7 * t + 1.1).sin(), 0.5 * a * (tau * 8.3 * t + 2.3).sin()]);
    Pose { r: mat_mul(&shake, &pose.r), t: pose.t }
}

/// From `a` to `b` by `s` (0–1): the camera's position on a straight line,
/// its orientation along the shortest turn.
fn blend(a: &Pose, b: &Pose, s: f64) -> Pose {
    let (ca, cb) = (a.camera_position(), b.camera_position());
    let c: V3 = std::array::from_fn(|i| ca[i] + s * (cb[i] - ca[i]));
    let r = slerp(&a.r, &b.r, s);
    Pose { r, t: scale(mat_vec(&r, c), -1.0) }
}

fn smoothstep(s: f64) -> f64 {
    let s = s.clamp(0.0, 1.0);
    s * s * (3.0 - 2.0 * s)
}
