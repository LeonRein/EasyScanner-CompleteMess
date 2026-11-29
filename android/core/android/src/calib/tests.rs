use super::*;
use scan_algo::calib_guide::target_pose;

fn a2() -> BoardSpec {
    BoardSpec { squares_x: 8, squares_y: 10, square_mm: 45.0, marker_mm: 33.3, dict: 5 }
}

fn k() -> Intrinsics {
    Intrinsics { fx: 920.0, fy: 920.0, cx: 640.0, cy: 480.0, dist: [0.0; 5], width: 1280.0, height: 960.0 }
}

fn corners(n: usize) -> (Vector<Point2f>, Vector<i32>) {
    ((0..n).map(|i| Point2f::new(100.0 + 20.0 * i as f32, 300.0)).collect(), (0..n as i32).collect())
}

/// Hold every open target until it is taken; the views taken.
fn walk(c: &mut LiveCalibrator, t: &mut i64, sharp: usize, of: usize) -> usize {
    let (sc, si) = corners(sharp);
    let mut taken = 0;
    for _ in 0..2000 {
        let Some(target) = c.guide().current().copied() else { break };
        let pose = target_pose(&target, 200.0, 10.0);
        let cam = k();
        *t += 33_000_000;
        let f = Frame {
            ts_ns: *t,
            wh: (1280, 960),
            pose: Some((&pose, &cam)),
            sharp_corners: &sc,
            sharp_ids: &si,
            measured_corners: of,
            image_speed: Some(0.0),
            lens_moving: false,
        };
        match c.step(&f) {
            Step::Guided(Phase::Capture) => taken += 1,
            Step::Idle => break,
            _ => {}
        }
    }
    taken
}

#[test]
fn views_are_taken_only_at_the_targets_and_while_collecting() {
    let mut c = LiveCalibrator::new(a2());
    let (sc, si) = corners(20);
    let pose = target_pose(c.guide().current().unwrap(), 200.0, 0.0);
    let cam = k();
    let f = Frame {
        ts_ns: 0,
        wh: (1280, 960),
        pose: Some((&pose, &cam)),
        sharp_corners: &sc,
        sharp_ids: &si,
        measured_corners: 20,
        image_speed: Some(0.0),
        lens_moving: false,
    };
    assert_eq!(c.step(&f), Step::Idle);
    assert_eq!(c.start(), Some(Start::Fresh));
    let mut t = 0;
    let n = c.guide().targets().len();
    assert_eq!(walk(&mut c, &mut t, 20, 20), n);
    assert_eq!(c.count(), n);
    assert!(c.guide().finished());
}

#[test]
fn the_first_view_waits_for_a_mostly_sharp_board() {
    let mut c = LiveCalibrator::new(a2());
    c.start();
    let mut t = 0;
    // 10 of 30 corners sharp: enough for a view, but the distance would be
    // taken out of focus
    let (sc, si) = corners(10);
    let pose = target_pose(c.guide().current().unwrap(), 200.0, 0.0);
    let cam = k();
    for _ in 0..60 {
        t += 33_000_000;
        let f = Frame {
            ts_ns: t,
            wh: (1280, 960),
            pose: Some((&pose, &cam)),
            sharp_corners: &sc,
            sharp_ids: &si,
            measured_corners: 30,
            image_speed: Some(0.0),
            lens_moving: false,
        };
        assert!(matches!(c.step(&f), Step::Guided(Phase::Holding { sharp: false, .. })));
    }
    assert_eq!(c.count(), 0);
}

#[test]
fn pause_keeps_the_views_and_reset_drops_them() {
    let mut c = LiveCalibrator::new(a2());
    c.start();
    let mut t = 0;
    c.skip();
    c.pause();
    assert_eq!(c.state(), CalibState::Paused);
    assert_eq!(c.start(), Some(Start::Resumed));
    assert_eq!(c.guide().skipped(), 1);
    c.reset();
    assert_eq!(c.state(), CalibState::Idle);
    assert_eq!(c.start(), Some(Start::Fresh));
    assert_eq!(c.guide().skipped(), 0);
    assert!(walk(&mut c, &mut t, 20, 20) > 0);
}

#[test]
fn too_few_views_add_targets_instead_of_a_dead_end() {
    let mut c = LiveCalibrator::new(a2());
    c.start();
    let n = c.guide().targets().len();
    for _ in 0..n {
        c.skip();
    }
    assert!(!c.maybe_solve(k(), None, false));
    assert_eq!(c.state(), CalibState::Collecting);
    assert!(matches!(c.rejection(), Some(Rejection::TooFewViews { .. })));
    // the skipped targets come back first, once
    assert_eq!((c.guide().targets().len(), c.guide().open()), (n, n));
    while c.guide().current().is_some() {
        c.skip();
    }
    assert!(!c.maybe_solve(k(), None, false));
    // then steeper ones are added
    assert_eq!((c.guide().targets().len(), c.guide().open()), (n + 4, 4));
    // skipping everything again ends with a stop that needs a fresh start
    for _ in 0..MAX_EXTRA_ROUNDS {
        while c.guide().current().is_some() {
            c.skip();
        }
        c.maybe_solve(k(), None, false);
    }
    assert_eq!(c.state(), CalibState::Rejected);
    assert!(c.exhausted());
    assert_eq!(c.start(), Some(Start::Fresh));
    assert_eq!(c.guide().targets().len(), n);
}

#[test]
fn a_new_board_starts_over() {
    let mut c = LiveCalibrator::new(a2());
    c.start();
    c.skip();
    c.set_board(BoardSpec::default());
    assert_eq!(c.state(), CalibState::Idle);
    assert_eq!(c.guide().skipped(), 0);
}

#[test]
fn a_resumed_calibration_holds_the_pose_anew() {
    let mut c = LiveCalibrator::new(a2());
    c.start();
    let (sc, si) = corners(20);
    let pose = target_pose(c.guide().current().unwrap(), 200.0, 0.0);
    let cam = k();
    let frame = |t| Frame {
        ts_ns: t,
        wh: (1280, 960),
        pose: Some((&pose, &cam)),
        sharp_corners: &sc,
        sharp_ids: &si,
        measured_corners: 20,
        image_speed: Some(0.0),
        lens_moving: false,
    };
    // most of the hold, then a pause
    let mut t = 0;
    for _ in 0..10 {
        t += 33_000_000;
        assert!(!matches!(c.step(&frame(t)), Step::Guided(Phase::Capture)));
    }
    c.pause();
    assert_eq!(c.start(), Some(Start::Resumed));
    // a minute later: the first frames start the hold over, they take nothing
    t += 60_000_000_000;
    for _ in 0..3 {
        t += 33_000_000;
        assert!(!matches!(c.step(&frame(t)), Step::Guided(Phase::Capture)));
    }
    assert_eq!(c.count(), 0);
}

#[test]
fn a_frame_without_the_board_keeps_the_guidance_on_screen() {
    let mut c = LiveCalibrator::new(a2());
    c.start();
    let (sc, si) = corners(20);
    let pose = target_pose(c.guide().current().unwrap(), 200.0, 0.0);
    let cam = k();
    let seen = Frame {
        ts_ns: 33_000_000,
        wh: (1280, 960),
        pose: Some((&pose, &cam)),
        sharp_corners: &sc,
        sharp_ids: &si,
        measured_corners: 20,
        image_speed: Some(0.0),
        lens_moving: false,
    };
    let before = c.step(&seen);
    let (no_corners, no_ids) = (Vector::new(), Vector::new());
    let lost = |t| Frame {
        ts_ns: t,
        wh: (1280, 960),
        pose: None,
        sharp_corners: &no_corners,
        sharp_ids: &no_ids,
        measured_corners: 0,
        image_speed: None,
        lens_moving: false,
    };
    // one dropped detection: the same guidance
    assert_eq!(c.step(&lost(66_000_000)), before);
    // the board gone for a while: said so
    assert_eq!(c.step(&lost(300_000_000)), Step::Guided(Phase::NoBoard));
}

// spec: T-3-too-few-corners
#[test]
fn a_board_too_coarse_for_the_picture_stops_after_three_views_until_continued() {
    let mut c = LiveCalibrator::new(a2());
    c.start();
    let mut t = 0;
    let n = c.guide().targets().len();
    // ten sharp corners of ten in view: sharp, but far too few
    assert_eq!(walk(&mut c, &mut t, 10, 10), EARLY_CHECK_VIEWS);
    assert_eq!(c.state(), CalibState::Paused, "the views are kept");
    assert_eq!(c.count(), EARLY_CHECK_VIEWS);
    let Some(Rejection::TooFewCorners { corners, max_square_mm, .. }) = c.rejection().cloned() else {
        panic!("{:?}", c.rejection());
    };
    assert_eq!(corners, 10);
    // 7 squares across 1280 px at the 200 mm the views were held at, f 920 px
    let expected = 200.0 * 1280.0 / (7.0 * 920.0);
    assert!((max_square_mm - expected).abs() < 0.05 * expected, "{max_square_mm:.1} mm");
    assert!(!c.exhausted());
    // *Continue anyway*: the rest of the pass, and the check does not return
    assert_eq!(c.start(), Some(Start::Resumed));
    assert_eq!(walk(&mut c, &mut t, 10, 10), n - EARLY_CHECK_VIEWS);
    assert!(c.guide().finished());
}

#[test]
fn enough_sharp_corners_pass_the_early_check() {
    let mut c = LiveCalibrator::new(a2());
    c.start();
    let mut t = 0;
    let n = c.guide().targets().len();
    assert_eq!(walk(&mut c, &mut t, EARLY_MIN_CORNERS, EARLY_MIN_CORNERS), n);
    assert_eq!(c.rejection(), None);
}

#[test]
fn a_hold_with_too_few_corners_in_view_is_told_apart_from_a_blurred_one() {
    let mut c = LiveCalibrator::new(a2());
    c.start();
    let pose = target_pose(c.guide().current().unwrap(), 200.0, 0.0);
    let cam = k();
    let frame = |c: &mut LiveCalibrator, sharp: usize, of: usize| {
        let (sc, si) = corners(sharp);
        let f = Frame {
            ts_ns: 0,
            wh: (1280, 960),
            pose: Some((&pose, &cam)),
            sharp_corners: &sc,
            sharp_ids: &si,
            measured_corners: of,
            image_speed: Some(0.0),
            lens_moving: false,
        };
        c.step(&f);
        c.few_corners()
    };
    // six corners in view, all sharp: too few, not blurred
    assert!(frame(&mut c, 6, 6));
    // twenty in view, six sharp: blurred
    assert!(!frame(&mut c, 6, 20));
}

/// Leon's second calibration: the frames the phone called blurred while
/// holding mostly had fewer than 8 corners in view at all.
#[test]
fn recorded_blurred_holds_are_mostly_too_few_corners() {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/field-calib/2026-11-29-a2-45mm-17cm.json");
    let v: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(p).unwrap()).unwrap();
    let holds = v["blurred_holds"].as_array().unwrap();
    let mut c = LiveCalibrator::new(a2());
    c.start();
    let pose = target_pose(c.guide().current().unwrap(), 200.0, 0.0);
    let cam = k();
    let few = holds
        .iter()
        .filter(|h| {
            let (measured, sharp) = (h[0].as_u64().unwrap() as usize, h[1].as_u64().unwrap() as usize);
            let (sc, si) = corners(sharp);
            let f = Frame {
                ts_ns: 0,
                wh: (1280, 960),
                pose: Some((&pose, &cam)),
                sharp_corners: &sc,
                sharp_ids: &si,
                measured_corners: measured,
                image_speed: Some(0.0),
                lens_moving: false,
            };
            c.step(&f);
            c.few_corners()
        })
        .count();
    assert!(10 * few >= 9 * holds.len(), "{few} of {} told too few corners", holds.len());
}
