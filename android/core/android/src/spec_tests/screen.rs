//! The calibration screen's pose count (docs/workflow.md, 4.3 *Screen*):
//! a pass starts with 13 poses, a round of 35° poses adds 4, and at most
//! four rounds follow, so the count *m* of *Pose n of m* never passes 29.

use scan_algo::calib_guide::{Guide, GuideCfg, PlanCfg};
use scan_algo::config::BoardSpec;

use crate::calib::MAX_EXTRA_ROUNDS;

/// The A2 board of the bench: 8 × 10 squares of 45 mm.
fn a2() -> BoardSpec {
    BoardSpec { squares_x: 8, squares_y: 10, square_mm: 45.0, marker_mm: 33.3, dict: 5 }
}

const FIRST_POSES: usize = 13;
const STEEP_ROUND: usize = 4;
const MOST_POSES: usize = 29;

#[test]
fn a_pass_starts_with_thirteen_poses() {
    let g = Guide::new(a2(), GuideCfg::default(), PlanCfg::default());
    assert_eq!(g.targets().len(), FIRST_POSES);
}

#[test]
fn a_round_of_steep_poses_adds_four_at_35_degrees_and_the_count_stays_within_29() {
    let mut g = Guide::new(a2(), GuideCfg::default(), PlanCfg::default());
    for round in 1..=MAX_EXTRA_ROUNDS {
        let before = g.targets().len();
        assert_eq!(g.add_targets(), STEEP_ROUND, "round {round}");
        let added: Vec<_> = g.targets().skip(before).map(|(t, _)| t.tilt.deg).collect();
        assert!(added.iter().all(|&deg| (deg - 35.0).abs() < 1e-9), "round {round} tilts {added:?}");
    }
    assert_eq!(g.targets().len(), FIRST_POSES + MAX_EXTRA_ROUNDS * STEEP_ROUND);
    assert!(g.targets().len() <= MOST_POSES, "m = {}", g.targets().len());
}
