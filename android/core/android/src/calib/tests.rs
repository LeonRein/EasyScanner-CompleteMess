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
        let f =
            Frame { ts_ns: *t, wh: (1280, 960), pose: Some((&pose, &cam)), sharp_corners: &sc, sharp_ids: &si, n_corners: of, still: true };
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
    let f = Frame { ts_ns: 0, wh: (1280, 960), pose: Some((&pose, &cam)), sharp_corners: &sc, sharp_ids: &si, n_corners: 20, still: true };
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
        let f =
            Frame { ts_ns: t, wh: (1280, 960), pose: Some((&pose, &cam)), sharp_corners: &sc, sharp_ids: &si, n_corners: 30, still: true };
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
    assert!(!c.maybe_solve(k(), None));
    assert_eq!(c.state(), CalibState::Collecting);
    assert!(matches!(c.rejection(), Some(Rejection::TooFewViews { .. })));
    assert_eq!(c.guide().targets().len(), n + 4);
    // skipping everything again, twice, ends with a stop that needs a fresh start
    for _ in 0..MAX_EXTRA_ROUNDS {
        while c.guide().current().is_some() {
            c.skip();
        }
        c.maybe_solve(k(), None);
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
