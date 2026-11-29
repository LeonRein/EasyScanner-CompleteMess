//! The guided camera calibration end to end, as a person does it: the
//! frames come from a phone camera ([`super::camera`]) over the A2 board
//! at a locked focus, the person ([`super::hand`]) sees only what the
//! screen shows and moves the phone accordingly, and the engine guides,
//! takes the views and solves.

use std::path::PathBuf;
use std::time::Duration;

use scan_algo::board_surface::BoardSurface;
use scan_algo::calib_guide::{Target, Tilt, target_pose};
use scan_algo::config;
use scan_algo::geom::{Intrinsics, V3, add, cross, determinant, norm, scale, sub};
use scan_algo::surface_monitor::SurfaceState;

use super::camera::{A2, Gyro, Lens, Light, PhoneCamera, phone_k};
use super::hand::{Hand, Person, Screen};
use super::{advance, configure, configure_camera, step_at, step_clocked};
use crate::engine::{Engine, cmd};
use crate::frame_out::{calib_fit, calib_phase, ev, h};

/// Analysis frames per second the simulation runs at.
const FPS: f64 = 15.0;

/// A printed A2 sheet lying on a table: 1.5 mm of sag and a little twist.
fn printed_a2() -> BoardSurface {
    BoardSurface::for_board(A2.width_mm(), A2.height_mm(), 3).with_coeffs(vec![-1.2, 0.4, -1.0, 0.0, 0.1, 0.0, -0.08]).unwrap()
}

/// How one guided calibration went.
#[derive(Debug, Default)]
struct Run {
    /// Seconds from start to the saved calibration.
    saved_after_s: Option<f64>,
    /// When each view was taken (s).
    captures: Vec<f64>,
    /// Times the target on screen changed without a view taken: must be 0.
    target_jumps: usize,
    /// Times "fits" (the hold) was left again before the view was taken.
    holds_broken: usize,
    /// Frames the board was out of view.
    no_board: usize,
    /// The board's shape was measured with the calibration: nothing more
    /// to do for it once the camera is saved.
    shape_measured: bool,
}

/// What the calibration measures.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Pass {
    /// The camera and the board's shape together.
    Full,
    /// The board's shape only, through the camera calibrated before (the
    /// board was moved, the lens was not).
    ShapeOnly,
}

/// Run the calibration with `person` until it saves or `limit_s` pass.
fn calibrate(name: &str, person: Person, cam: &PhoneCamera, start_range_mm: f64, limit_s: f64) -> (Run, PathBuf, Engine) {
    calibrate_pass(name, Pass::Full, person, cam, start_range_mm, limit_s)
}

/// Run `pass` with `person` until it ends or `limit_s` pass.
fn calibrate_pass(name: &str, pass: Pass, person: Person, cam: &PhoneCamera, start_range_mm: f64, limit_s: f64) -> (Run, PathBuf, Engine) {
    let dir = PathBuf::from(format!("./e2e_guided_{name}"));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut e = Engine::new(dir.clone()).unwrap();
    // the camera's own estimate: a few per cent off, no distortion
    let k = cam.k;
    let guess = Intrinsics { fx: k.fx * 1.04, fy: k.fy * 1.04, cx: k.width / 2.0, cy: k.height / 2.0, dist: [0.0; 5], ..k };
    let sessions = dir.join("sessions");
    let extra = format!(
        r#","board":{{"squares_x":{},"squares_y":{},"square_mm":{},"marker_mm":{},"dict":{}}},"sessions_root":{:?},"record_sessions":true"#,
        A2.squares_x, A2.squares_y, A2.square_mm, A2.marker_mm, A2.dict, sessions
    );
    if pass == Pass::ShapeOnly {
        // the camera calibrated before, exactly
        super::save_truth_intrinsics(&dir, k, None);
    }
    let mut gyro = Gyro::phone(0.0);
    configure_camera(&mut e, guess, &gyro.mount_json(), &extra);
    if pass == Pass::ShapeOnly {
        assert!(e.command(cmd::ADOPT_SAVED, "").contains("in use"), "{}", e.messages());
    }
    // the guided flow: the app runs the core for the Calibrate step
    e.command(cmd::STEP, "calibrate");
    match pass {
        Pass::Full => e.command(cmd::CALIB_START, ""),
        Pass::ShapeOnly => e.command(cmd::CALIB_REMEASURE, ""),
    };

    // the person starts over the middle of the board, roughly square-on
    let start = target_pose(
        &Target { aim_mm: [0.5 * A2.width_mm() + 25.0, 0.5 * A2.height_mm() - 30.0], tilt: Tilt { deg: 6.0, toward_deg: 40.0 } },
        start_range_mm,
        25.0,
    );
    let mut hand = Hand::new(person, start, 7);
    let t0 = advance(10_000_000_000_000);
    let mut run = Run::default();
    let (mut last_target, mut was_holding) = (None, false);
    let dt = 1.0 / FPS;
    let mut t = 0.0;
    let mut frame = 0u64;
    // with EASYSCANNER_SCREENS set, the frames and results of a few moments
    // are saved there, for the app's screenshot tests
    let screens = std::env::var_os("EASYSCANNER_SCREENS").map(PathBuf::from);
    let mut screens_taken = SCREENS.to_vec();
    let mut target_since = 0.0;
    while t < limit_s {
        let yuv = cam.shoot(|tau| hand.pose_at(t, tau), t, frame);
        // the gyro's samples reach the engine up to the frame's last row
        e.push_gyro(&gyro.samples(|tau| hand.pose_at(t, tau), t + 0.5 * (cam.exposure_s + cam.readout_s), t0));
        let out = step_clocked(&mut e, &yuv, cam.clock(t0 + (t * 1e9) as i64));
        let s = Screen::read(&out);
        if s.target != last_target {
            target_since = t;
        }
        if let Some(dir) = &screens {
            screens_taken.retain(|&(label, wanted)| {
                let now = wanted(&s, t - target_since, out[h::CALIB_HOLD]);
                if now {
                    save_screen(dir, &format!("{name}-{label}"), &yuv, &out);
                }
                !now
            });
        }
        let events = out[h::EVENTS] as u32;
        assert_tilt_drawn_as_it_counts(&out, t);
        if frame.is_multiple_of(75) {
            // where the phone really is: its height over the board, its tilt and the spot it looks at
            let pose = hand.pose_at(t, t);
            let c = pose.camera_position();
            let axis = pose.r[2];
            let hit = [c[0] - axis[0] * c[2] / axis[2], c[1] - axis[1] * c[2] / axis[2]];
            eprintln!(
                "{name} {t:5.1} s: target {:?} phase {} fit {:#b} | phone {:.0} mm up, tilt {:.0}°, looks at ({:.0}, {:.0}) mm, corners {} | range {:.0} of {:.0}, aim {:?} hint {}",
                s.target,
                s.phase,
                out[h::CALIB_FIT] as u32,
                -c[2],
                axis[2].abs().acos().to_degrees(),
                hit[0],
                hit[1],
                out[h::N_CORNERS],
                pose.to_cam(target_aim(&e)).iter().map(|v| v * v).sum::<f64>().sqrt(),
                out[h::CALIB_RANGE_MM],
                s.aim.map(|a| [(a[0] - s.centre[0]).round(), (a[1] - s.centre[1]).round()]),
                s.range_hint,
            );
        }
        if events & ev::CALIB_CAPTURED != 0 {
            eprintln!("{name} {t:5.1} s: took target {:?} at {:.0} px/s", last_target, out[h::VIEW_SPEED]);
            run.captures.push(t);
        } else if s.target != last_target && last_target.is_some() && s.target.is_some() {
            run.target_jumps += 1;
        }
        let holding = s.phase == calib_phase::HOLDING;
        if was_holding && s.phase == calib_phase::ALIGNING {
            run.holds_broken += 1;
        }
        if s.phase == calib_phase::NO_BOARD {
            run.no_board += 1;
        }
        was_holding = holding;
        last_target = s.target;
        let shape_state = out[h::SURFACE_STATE] as i32;
        let shape_verified = shape_state == SurfaceState::Verified as i32;
        let ended = match pass {
            Pass::Full => events & ev::INTRINSICS_SAVED != 0,
            // an approximate shape ends the pass too: it does not block
            Pass::ShapeOnly => shape_verified || shape_state == SurfaceState::Approximate as i32,
        };
        if ended {
            run.saved_after_s = Some(t);
            run.shape_measured = shape_verified;
            break;
        }
        if out[h::CALIB_STATE] == 2.0 {
            // the solve runs on its own thread: the person waits
            std::thread::sleep(Duration::from_millis(40));
        }
        hand.see(t, s);
        hand.advance(t, dt);
        t += dt;
        frame += 1;
    }
    if let (Some(saved), Some(dir)) = (run.saved_after_s, &screens) {
        // the picture right after: the board's outline and grid are drawn
        // again, through the new K, also where the board runs far outside
        // the picture
        let mut t = saved;
        for _ in 0..(0.5 * FPS) as usize {
            hand.advance(t, dt);
            t += dt;
            frame += 1;
            let yuv = cam.shoot(|tau| hand.pose_at(t, tau), t, frame);
            e.push_gyro(&gyro.samples(|tau| hand.pose_at(t, tau), t + 0.5 * (cam.exposure_s + cam.readout_s), t0));
            let out = step_clocked(&mut e, &yuv, cam.clock(t0 + (t * 1e9) as i64));
            hand.see(t, Screen::read(&out));
            if (t - saved) >= 0.45 {
                save_screen(dir, &format!("{name}-saved"), &yuv, &out);
                break;
            }
        }
    }
    eprintln!("{name}: {run:?}\n{}", e.messages());
    (run, dir, e)
}

/// The current target's aimed point on the board (mm), for the log.
fn target_aim(e: &Engine) -> [f64; 3] {
    e.calibrator().guide().current().map_or([0.0; 3], |t| [t.aim_mm[0], t.aim_mm[1], 0.0])
}

/// The small turn `ω` (rad) that best brings the first rays of `pairs`
/// onto the second ones: least squares of `s + ω × s − t`.
fn best_turn(pairs: &[(V3, V3)]) -> V3 {
    // ω × s = −[s]× ω: normal equations of the 3×3 system
    let mut a = [[0.0; 3]; 3];
    let mut b = [0.0; 3];
    for &(s, t) in pairs {
        let m = [[0.0, s[2], -s[1]], [-s[2], 0.0, s[0]], [s[1], -s[0], 0.0]];
        let e = sub(t, s);
        for r in 0..3 {
            for c in 0..3 {
                a[r][c] += (0..3).map(|k| m[k][r] * m[k][c]).sum::<f64>();
            }
            b[r] += (0..3).map(|k| m[k][r] * e[k]).sum::<f64>();
        }
    }
    let d = determinant(&a);
    // Cramer's rule
    std::array::from_fn(|i| {
        let mut ai = a;
        for (row, bv) in ai.iter_mut().zip(b) {
            row[i] = bv;
        }
        determinant(&ai) / d
    })
}

/// When a screen is saved: on the target's screen, `since` seconds after it
/// came, with the hold at `hold`.
type ScreenMoment = fn(&Screen, f64, f32) -> bool;

/// The moments [`calibrate`] saves with `EASYSCANNER_SCREENS`.
const SCREENS: [(&str, ScreenMoment); 4] = [
    ("first", |s, since, _| s.target == Some(0) && since >= 0.6),
    ("flat", |s, since, _| s.target == Some(2) && since >= 0.8),
    ("tilted", |s, since, _| s.target == Some(6) && since >= 1.0),
    ("holding", |s, _, hold| s.target == Some(6) && s.phase == calib_phase::HOLDING && hold >= 0.5),
];

/// The frame (its luma, as a PGM) and the engine's result (little-endian f32).
fn save_screen(dir: &std::path::Path, name: &str, yuv: &super::Yuv, out: &[f32]) {
    std::fs::create_dir_all(dir).unwrap();
    let mut pgm = format!("P5\n{} {}\n255\n", yuv.w, yuv.h).into_bytes();
    pgm.extend_from_slice(&yuv.y);
    std::fs::write(dir.join(format!("{name}.pgm")), pgm).unwrap();
    let bytes: Vec<u8> = out.iter().flat_map(|v| v.to_le_bytes()).collect();
    std::fs::write(dir.join(format!("{name}.bin")), bytes).unwrap();
}

/// docs/workflow.md 4.3, Screen: the tilt's tick and the level's green are
/// one state, and the ball is inside its ring exactly while the tilt counts.
/// The screen draws the ball at `CALIB_BALL_*` and the ring of radius
/// `CALIB_BALL_RING` at `CALIB_BALL_TARGET_*`: a fitted tilt must be one
/// that this drawing shows inside the ring.
fn assert_tilt_drawn_as_it_counts(out: &[f32], t: f64) {
    if (out[h::CALIB_FIT] as u32) & calib_fit::TILT == 0 {
        return;
    }
    let (bx, by) = (out[h::CALIB_BALL_X], out[h::CALIB_BALL_Y]);
    let (tx, ty) = (out[h::CALIB_BALL_TARGET_X], out[h::CALIB_BALL_TARGET_Y]);
    assert!(bx.is_finite() && by.is_finite(), "{t:.2} s: the tilt counts without a ball to draw");
    let err = (bx - tx).hypot(by - ty);
    assert!(
        err <= out[h::CALIB_BALL_RING] + 1e-4,
        "{t:.2} s: the tilt counts with the ball {err:.3} from its target, ring {:.3}",
        out[h::CALIB_BALL_RING]
    );
}

fn check_k(dir: &std::path::Path, truth: &Intrinsics) -> config::IntrinsicsFile {
    let f = config::load_intrinsics(dir, "test").unwrap();
    eprintln!(
        "calibrated fx {:.1} fy {:.1} cx {:.1} cy {:.1} dist {:?} rms {:?} (truth fx {} cx {} cy {} dist {:?})",
        f.fx, f.fy, f.cx, f.cy, f.dist, f.rms_px, truth.fx, truth.cx, truth.cy, truth.dist
    );
    assert!((f.fx / truth.fx - 1.0).abs() < 0.004 && (f.fy / truth.fy - 1.0).abs() < 0.004, "fx {} fy {}", f.fx, f.fy);
    assert!((f.cx - truth.cx).abs() < 6.0 && (f.cy - truth.cy).abs() < 6.0, "cx {} cy {}", f.cx, f.cy);
    // the camera's rays, which the scan triangulates along: compared after
    // the small turn that the board's pose takes up anyway, as angles (px
    // at the focal length). 1 px is 0.2 mm across at 20 cm. Over the middle
    // of the picture, where the laser line is measured, they must agree to
    // 1.5 px (0.3 mm); in the very corners, which the board reaches least
    // often, to 4 px
    let solved =
        Intrinsics { fx: f.fx, fy: f.fy, cx: f.cx, cy: f.cy, dist: [f.dist[0], f.dist[1], f.dist[2], f.dist[3], f.dist[4]], ..*truth };
    let unit = |r: V3| scale(r, 1.0 / norm(r));
    let (w, h) = (truth.width - 1.0, truth.height - 1.0);
    let grid: Vec<(V3, V3)> = (0..=8)
        .flat_map(|i| (0..=8).map(move |j| (0.1 + 0.1 * f64::from(i), 0.1 + 0.1 * f64::from(j))))
        .map(|(u, v)| (unit(solved.ray(u * w, v * h)), unit(truth.ray(u * w, v * h))))
        .collect();
    let turn = best_turn(&grid);
    let off = |u: f64, v: f64| {
        let (s, t) = (unit(solved.ray(u, v)), unit(truth.ray(u, v)));
        norm(sub(add(s, cross(turn, s)), t)) * truth.fx
    };
    let mut worst_middle: f64 = 0.0;
    for i in 0..=6 {
        for j in 0..=6 {
            worst_middle = worst_middle.max(off((0.2 + 0.1 * f64::from(i)) * w, (0.2 + 0.1 * f64::from(j)) * h));
        }
    }
    let worst_corner = [(0.0, 0.0), (w, 0.0), (0.0, h), (w, h)].map(|(u, v)| off(u, v)).into_iter().fold(0.0, f64::max);
    eprintln!("rays off by {worst_middle:.2} px in the middle, {worst_corner:.2} px in the corners");
    assert!(worst_middle < 1.5, "rays off by {worst_middle:.2} px in the middle of the picture");
    assert!(worst_corner < 4.0, "rays off by {worst_corner:.2} px in the picture's corners");
    f
}

#[test]
fn a_careful_person_calibrates_at_20_cm_by_following_the_screen() {
    let k = phone_k();
    let cam = PhoneCamera::new(A2, k, Lens::PHONE_20CM, 0.016, Light::ROOM, printed_a2());
    let (run, dir, e) = calibrate("careful", Person::CAREFUL, &cam, 215.0, 240.0);
    let saved = run.saved_after_s.unwrap_or_else(|| panic!("no calibration after 240 s: {run:?}"));
    // the screen never changed its instruction under the person's hand
    assert_eq!(run.target_jumps, 0);
    // every target was reached: no skip needed, and the hold seldom broke
    assert!(run.captures.len() >= 13, "{run:?}");
    // the board's shape came with the camera: no separate step for it
    assert!(run.shape_measured, "{run:?}\n{}", e.messages());
    assert!(run.holds_broken <= 6, "{run:?}");
    // two minutes, as a calibration wizard takes (pose_calib: ~1.5 min)
    assert!(saved < 150.0, "{saved:.0} s");
    check_k(&dir, &k);
    // the board's shape came with it, measured through the new K
    let measured = config::load_surface(&dir, &A2).expect("the calibration measured the board");
    let err = measured.surface.max_difference(&printed_a2(), A2.width_mm(), A2.height_mm());
    eprintln!("shape off by {err:.2} mm (sigma {:.2})", measured.height_sigma_mm);
    assert!(err < 0.8, "shape off by {err:.2} mm");
    // the calibration was recorded for replays, in a debug build only (P12)
    #[cfg(feature = "recording")]
    {
        let rec = std::fs::read_dir(dir.join("sessions")).unwrap().map(|d| d.unwrap().path()).find(|p| p.is_dir()).expect("a record");
        let lines = std::fs::read_to_string(rec.join(crate::calib::record::FILE_NAME)).unwrap();
        assert!(lines.contains("\"captured\"") && lines.contains("\"outcome\""));
    }
    // a release build writes no record, even when asked to
    #[cfg(not(feature = "recording"))]
    assert!(std::fs::read_dir(dir.join("sessions")).map_or(true, |mut d| d.next().is_none()), "a release build recorded the calibration");
}

#[test]
fn a_moved_board_is_measured_again_without_the_camera() {
    // the camera was calibrated at this focus before; the board was moved:
    // only its shape is measured again, from a few square-on views
    let k = phone_k();
    let cam = PhoneCamera::new(A2, k, Lens::PHONE_20CM, 0.016, Light::ROOM, printed_a2());
    let (run, dir, e) = calibrate_pass("remeasure", Pass::ShapeOnly, Person::CAREFUL, &cam, 215.0, 120.0);
    let done = run.saved_after_s.unwrap_or_else(|| panic!("no shape after 120 s: {run:?}\n{}", e.messages()));
    assert_eq!(run.target_jumps, 0);
    // the square-on poses and a few next best ones: fewer than a full calibration
    assert!((5..13).contains(&run.captures.len()), "{run:?}");
    assert!(done < 60.0, "{done:.0} s");
    // the camera stayed as it was
    let f = config::load_intrinsics(&dir, "test").unwrap();
    assert_eq!((f.fx, f.cx), (k.fx, k.cx));
    // the shape in use, verified or (after every round of poses) approximate
    let err = e.board_shape().max_difference(&printed_a2(), A2.width_mm(), A2.height_mm());
    eprintln!("shape off by {err:.2} mm, verified: {}", run.shape_measured);
    assert!(err < 0.8, "shape off by {err:.2} mm");
}

#[test]
fn a_shaky_hand_in_dim_light_still_gets_there() {
    // a longer exposure (dim room, ~1/30 s) blurs every movement, the hand
    // trembles more and the light is poorer
    let k = phone_k();
    let dim = Light { black: 30.0, white: 150.0, noise: 4.0, ..Light::ROOM };
    let cam = PhoneCamera::new(A2, k, Lens::PHONE_20CM, 0.033, dim, printed_a2());
    let (run, dir, _e) = calibrate("shaky", Person::SHAKY, &cam, 240.0, 300.0);
    let saved = run.saved_after_s.unwrap_or_else(|| panic!("no calibration after 300 s: {run:?}"));
    assert_eq!(run.target_jumps, 0);
    // slower, but every pose taken all the same
    assert!(run.captures.len() >= 13, "{run:?}");
    assert!(saved < 240.0, "{saved:.0} s");
    check_k(&dir, &k);
}

#[test]
fn every_planned_pose_shows_a_sharp_board_at_20_cm() {
    // held exactly at each target at the distance of the first view, turned
    // as a person may hold the phone: the board must be found, with most of
    // enough of it sharp to be taken, or the screen would ask for a pose
    // the camera cannot see
    let k = phone_k();
    let cam = PhoneCamera::new(A2, k, Lens::PHONE_20CM, 0.0, Light::ROOM, printed_a2());
    let dir = PathBuf::from("./e2e_guided_poses");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut e = Engine::new(dir.clone()).unwrap();
    configure(&mut e, k, "");
    let t0 = advance(10_000_000_000_000);
    let targets = scan_algo::calib_guide::plan::plan(&A2, &scan_algo::calib_guide::plan::PlanCfg::default());
    let mut failures = Vec::new();
    for (i, target) in targets.iter().enumerate() {
        for spin in [0.0, 30.0, -30.0] {
            let pose = target_pose(target, 215.0, spin);
            let yuv = cam.shoot(|_| pose, 0.0, i as u64);
            let out = step_at(&mut e, &yuv, t0 + (i as i64 * 3 + (spin as i64 / 30 + 1)) * 100_000_000);
            let (found, corners, sharp) = (out[h::DETECTED] > 0.5, out[h::N_CORNERS], out[h::CALIB_SHARP_CORNERS]);
            eprintln!("target {i} {:?} spin {spin}: found {found} corners {corners} sharp {sharp}", target.tilt);
            // the capture takes at least the calibration's minimum of sharp corners
            if !found || sharp < 8.0 {
                failures.push((i, spin, sharp));
            }
        }
    }
    assert!(failures.is_empty(), "poses without enough sharp corners: {failures:?}");
}
