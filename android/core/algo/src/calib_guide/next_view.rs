//! The next best poses: where more views help a calibration most.
//!
//! The camera and the board's shape are estimated together
//! ([`fit_with_camera`](crate::board_surface::fit_with_camera)), and so is
//! their uncertainty: the joint covariance says whether the focal length or
//! the board's height somewhere is what is not pinned down yet. Every pose
//! the user could hold (an aimed point and a tilt, at the calibration's
//! distance) is scored by what its view would leave open: the corners it
//! would see sharp are predicted, their information added to the fit's,
//! and the worst remaining uncertainty, of the focal lengths and of the
//! height anywhere over the board, each against what it must reach, is the
//! score. The best poses are taken one after another, each scored with the
//! ones before it, so a second pose fills what the first leaves.

use super::align::target_pose;
use super::plan::{PlanCfg, Target, Tilt, aim};
use crate::board_surface::{CameraFit, view_information};
use crate::config::BoardSpec;
use crate::geom::Pose;

/// What a calibration must reach.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Goal {
    /// The board's height, one sigma, anywhere over the covered area (mm).
    pub max_height_sigma_mm: f64,
    /// The focal lengths, one sigma, as a fraction of them.
    pub max_focal_sigma_rel: f64,
}

/// Where the views are taken: at the calibration's distance, with the
/// phone turned about its axis as the user has held it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Viewing {
    pub range_mm: f64,
    pub spin_deg: f64,
    /// The board's area the shape must hold over (mm, min and max corner).
    pub area_mm: [[f64; 2]; 2],
}

/// A predicted view keeps the corners within this fraction of the focus
/// distance, as a locked focus at ~20 cm is sharp over about ±10 %.
const DEPTH_OF_FIELD: f64 = 0.1;
/// … and inside the picture by this margin (px).
const PICTURE_MARGIN_PX: f64 = 16.0;
/// A view needs this many sharp corners to be taken.
const MIN_CORNERS: usize = 8;

/// How far short of its prediction a round of views leaves the fit: the
/// shortfall reached over the one predicted for the round's poses.
///
/// The prediction assumes each view taken exactly at its target, with the
/// fit's present residuals; a hand-held view lands only near it, sees
/// fewer sharp corners and is solved with a still unsettled shape. Taken
/// at its word, the prediction asked for one pose a round, each falling
/// short, and a shape-only pass ran out of rounds before its shape was
/// verified. So the poses are planned to the goal over this factor,
/// learnt from every round a calibration takes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Optimism(f64);

impl Optimism {
    /// Before the first round is measured: the guided e2e passes (careful
    /// and shaky hands, with and without the gyro's tremor correction)
    /// reached 2.4 to 2.7 times the predicted shortfall.
    pub const PRIOR: Optimism = Optimism(2.5);
    /// A prediction taken at its word.
    pub const NONE: Optimism = Optimism(1.0);
    /// At most this: beyond it a round is not short of its prediction but
    /// wrong (a view far off its target), and planning on it would ask
    /// for every pose there is.
    pub const MAX: f64 = 4.0;

    /// The factor, learnt from a round: `predicted` was the shortfall
    /// planned for its poses, `reached` the one their views gave. A round
    /// that did better than planned never lowers it below [`Self::NONE`].
    pub fn learnt(self, predicted: f64, reached: f64) -> Optimism {
        let ratio = reached / predicted;
        if ratio.is_finite() && predicted > 0.0 { Optimism(ratio.clamp(1.0, Self::MAX)) } else { self }
    }

    pub fn factor(self) -> f64 {
        self.0
    }
}

/// What the next poses are asked for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Want {
    /// The fit's [`Goal`], each prediction discounted by the optimism
    /// learnt so far: fewer poses when it is reached with them.
    Goal(Optimism),
    /// The gyro's fit, which needs the phone turned: tilted poses only,
    /// all `n` of them, those that help the fit most (the goal may be
    /// reached already).
    Turns,
}

/// The poses [`next_targets`] asks for, with the shortfall the fit has now
/// and the one predicted with their views (before [`Optimism`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NextPoses {
    pub targets: Vec<Target>,
    pub open: f64,
    pub predicted: f64,
}

impl Viewing {
    /// The spin of a view's pose: the board's x axis in the picture (deg).
    pub fn spin_of(pose: &Pose) -> f64 {
        pose.r[1][0].atan2(pose.r[0][0]).to_degrees()
    }
}

/// How far a fit is from its [`Goal`] (see [`shortfall`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shortfall {
    /// The focal lengths' sigma over what they must reach (≤ 1 when reached).
    pub focal: f64,
    /// The worst height sigma over what it must reach (≤ 1 when reached) …
    pub height: f64,
    /// … and where on the board it is (mm).
    pub least_certain_mm: [f64; 2],
}

impl Shortfall {
    /// The worse of the two: the goal is reached when it is ≤ 1.
    pub fn worst(&self) -> f64 {
        self.focal.max(self.height)
    }

    /// Ordering of two shortfalls: the worse term first, the other one on
    /// a tie, so a pose that helps the term not binding yet still counts.
    fn rank(&self) -> (f64, f64) {
        (self.worst(), self.focal + self.height)
    }
}

/// How far the fit is from `goal` over `area_mm`, with the information of
/// `extra` views added; `None` when the terms are not determined.
pub fn shortfall(fit: &CameraFit, goal: &Goal, area_mm: [[f64; 2]; 2], extra: &[Vec<Vec<f64>>]) -> Option<Shortfall> {
    let cov = fit.covariance_with(extra)?;
    let k_sigma = fit.camera_sigma_of(&cov);
    let focal = (k_sigma[0] / fit.k.fx).max(k_sigma[1] / fit.k.fy) / goal.max_focal_sigma_rel;
    let [lo, hi] = area_mm;
    const N: usize = 9;
    let samples = (0..N).flat_map(|i| (0..N).map(move |j| (i, j))).map(|(i, j)| {
        let (s, t) = (i as f64 / (N - 1) as f64, j as f64 / (N - 1) as f64);
        [lo[0] + s * (hi[0] - lo[0]), lo[1] + t * (hi[1] - lo[1])]
    });
    let (height, least_certain_mm) = fit.height_sigma_of(&cov, samples);
    Some(Shortfall { focal, height: height / goal.max_height_sigma_mm, least_certain_mm })
}

/// `area` grown to take in `corners` (mm): the area the shape must then
/// hold over, as the next solve covers what the new views see.
fn grown(area: [[f64; 2]; 2], corners: &[[f64; 2]]) -> [[f64; 2]; 2] {
    corners.iter().fold(area, |[lo, hi], p| [[lo[0].min(p[0]), lo[1].min(p[1])], [hi[0].max(p[0]), hi[1].max(p[1])]])
}

/// The poses the user could hold: the plan's aimed points over the board,
/// square-on and tilted by the plan's tilts toward eight sides.
fn candidates(spec: &BoardSpec, cfg: &PlanCfg) -> Vec<Target> {
    let fractions = [cfg.inset, 0.5, 1.0 - cfg.inset];
    let mut aims: Vec<[f64; 2]> =
        fractions.iter().flat_map(|&x| fractions.iter().map(move |&y| (x, y))).map(|(x, y)| aim(spec, cfg, x, y)).collect();
    aims.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    aims.dedup();
    let tilts = std::iter::once(Tilt::SQUARE_ON).chain(
        [cfg.tilt_deg, cfg.extra_tilt_deg].into_iter().flat_map(|deg| (0..8).map(move |i| Tilt { deg, toward_deg: 45.0 * f64::from(i) })),
    );
    let tilts: Vec<Tilt> = tilts.collect();
    aims.iter().flat_map(|&aim_mm| tilts.iter().map(move |&tilt| Target { aim_mm, tilt })).collect()
}

/// The inner corners `target` would show sharp, held at `viewing`.
fn predicted_corners(fit: &CameraFit, spec: &BoardSpec, target: &Target, viewing: &Viewing) -> (Pose, Vec<[f64; 2]>) {
    let pose = target_pose(target, viewing.range_mm, viewing.spin_deg);
    let s = f64::from(spec.square_mm);
    let k = &fit.k;
    let corners = (1..spec.squares_x)
        .flat_map(|i| (1..spec.squares_y).map(move |j| [f64::from(i) * s, f64::from(j) * s]))
        .filter(|&[x, y]| {
            let c = pose.to_cam(fit.surface.surface.point(x, y));
            if (c[2] / viewing.range_mm - 1.0).abs() > DEPTH_OF_FIELD {
                return false;
            }
            k.project(c).is_some_and(|[u, v]| {
                (PICTURE_MARGIN_PX..k.width - PICTURE_MARGIN_PX).contains(&u)
                    && (PICTURE_MARGIN_PX..k.height - PICTURE_MARGIN_PX).contains(&v)
            })
        })
        .collect();
    (pose, corners)
}

/// Up to `n` poses that bring the fit closest to `goal`, best first, for
/// what is `want`ed. Poses in `taken` are not offered again. No targets
/// when no pose would help.
#[allow(clippy::too_many_arguments)]
pub fn next_targets(
    fit: &CameraFit,
    spec: &BoardSpec,
    cfg: &PlanCfg,
    viewing: &Viewing,
    goal: &Goal,
    taken: &[Target],
    want: Want,
    n: usize,
) -> NextPoses {
    struct Candidate {
        target: Target,
        corners: Vec<[f64; 2]>,
        info: Vec<Vec<f64>>,
    }
    let options: Vec<Candidate> = candidates(spec, cfg)
        .into_iter()
        .filter(|t| !taken.contains(t))
        .filter(|t| want != Want::Turns || t.tilt.deg > 0.0)
        .filter_map(|target| {
            let (pose, corners) = predicted_corners(fit, spec, &target, viewing);
            (corners.len() >= MIN_CORNERS).then_some(())?;
            let info = view_information(fit, pose, &corners)?;
            Some(Candidate { target, corners, info })
        })
        .collect();
    let mut chosen: Vec<usize> = Vec::new();
    let mut infos: Vec<Vec<Vec<f64>>> = Vec::new();
    let mut area = viewing.area_mm;
    let Some(mut now) = shortfall(fit, goal, area, &infos) else { return NextPoses::default() };
    let open = now.worst();
    let open_for = |now: &Shortfall| match want {
        Want::Goal(optimism) => now.worst() * optimism.factor() > 1.0,
        Want::Turns => true,
    };
    while chosen.len() < n && open_for(&now) {
        let best = options
            .iter()
            .enumerate()
            .filter(|(i, _)| !chosen.contains(i))
            .filter_map(|(i, o)| {
                infos.push(o.info.clone());
                let score = shortfall(fit, goal, grown(area, &o.corners), &infos);
                infos.pop();
                Some((i, score?))
            })
            .min_by(|a, b| a.1.rank().partial_cmp(&b.1.rank()).unwrap_or(std::cmp::Ordering::Equal));
        let Some((i, score)) = best.filter(|(_, s)| s.rank() < now.rank()) else { break };
        chosen.push(i);
        infos.push(options[i].info.clone());
        area = grown(area, &options[i].corners);
        now = score;
    }
    NextPoses { targets: chosen.into_iter().map(|i| options[i].target).collect(), open, predicted: now.worst() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bench::sim::gauss;
    use crate::board_surface::{BoardSurface, SurfaceView, fit_with_camera};
    use crate::calib_guide::plan::plan;
    use crate::geom::{Intrinsics, add, mat_mul, rodrigues};
    use crate::plane::Rng;

    fn a2() -> BoardSpec {
        BoardSpec { squares_x: 10, squares_y: 14, square_mm: 40.0, marker_mm: 30.0, dict: 5 }
    }

    fn phone() -> Intrinsics {
        Intrinsics { fx: 950.0, fy: 950.0, cx: 641.0, cy: 477.0, dist: [0.06, -0.12, 0.0, 0.0, 0.0], width: 1280.0, height: 960.0 }
    }

    /// A bowed A2 sheet: 1.5 mm sag plus a twist.
    fn bowed(spec: &BoardSpec) -> BoardSurface {
        let s = BoardSurface::for_board(spec.width_mm(), spec.height_mm(), 2);
        s.with_coeffs(vec![-1.5, 0.5, -1.0]).unwrap()
    }

    /// The views of `targets` as a calibration takes them, with 0.2 px of
    /// noise and the start poses a flat solve gives.
    fn take(targets: &[Target], truth: &BoardSurface, spec: &BoardSpec) -> Vec<SurfaceView> {
        let mut rng = Rng::new(5);
        let k = phone();
        let fake = CameraFit {
            k,
            camera_solved: true,
            k_sigma: [0.0; 6],
            surface: crate::board_surface::SurfaceFit {
                surface: truth.clone(),
                poses: Vec::new(),
                rms_px: 0.0,
                flat_rms_px: 0.0,
                height_sigma_mm: 0.0,
                least_certain_mm: [0.0; 2],
                covered_mm: [[0.0; 2]; 2],
            },
            information: Vec::new(),
            variance: 1.0,
        };
        let viewing = Viewing { range_mm: 215.0, spin_deg: 10.0, area_mm: [[0.0; 2], [spec.width_mm(), spec.height_mm()]] };
        targets
            .iter()
            .map(|t| {
                let (pose, xy) = predicted_corners(&fake, spec, t, &viewing);
                let px = xy
                    .iter()
                    .map(|&[x, y]| {
                        let q = k.project(pose.to_cam(truth.point(x, y))).unwrap();
                        [q[0] + 0.2 * gauss(&mut rng), q[1] + 0.2 * gauss(&mut rng)]
                    })
                    .collect();
                let start = Pose { r: mat_mul(&rodrigues([0.003, -0.002, 0.002]), &pose.r), t: add(pose.t, [0.6, -0.5, 1.0]) };
                SurfaceView { xy, px, pose: start }
            })
            .collect()
    }

    const GOAL: Goal = Goal { max_height_sigma_mm: 0.25, max_focal_sigma_rel: 0.002 };

    /// Only the square-on half of the plan: the focal length and the shape
    /// are both open. The poses picked fill them in, and lower the shortfall
    /// far more than the plan's next poses would.
    #[test]
    fn the_next_poses_fill_in_what_the_views_leave_open() {
        let spec = a2();
        let truth = bowed(&spec);
        let cfg = PlanCfg::default();
        let all = plan(&spec, &cfg);
        let few = take(&all[..6], &truth, &spec);
        let start = Intrinsics { fx: 960.0, fy: 960.0, ..phone() };
        let fit = fit_with_camera(
            &start,
            &BoardSurface::for_board(spec.width_mm(), spec.height_mm(), 2),
            &few,
            spec.width_mm(),
            spec.height_mm(),
        )
        .unwrap();
        let area = [[spec.square_mm as f64; 2], [spec.width_mm() - spec.square_mm as f64, spec.height_mm() - spec.square_mm as f64]];
        let viewing = Viewing { range_mm: 215.0, spin_deg: 10.0, area_mm: area };
        let open = shortfall(&fit, &GOAL, area, &[]).unwrap().worst();
        assert!(open > 1.0, "{open:.2}: the test needs a calibration that falls short");
        let next = next_targets(&fit, &spec, &cfg, &viewing, &GOAL, &all[..6], Want::Goal(Optimism::NONE), 2);
        assert_eq!(next.open, open);
        let next = next.targets;
        assert!(!next.is_empty(), "no pose would help");
        let info = |ts: &[Target]| -> Vec<Vec<Vec<f64>>> {
            ts.iter()
                .map(|t| {
                    let (pose, xy) = predicted_corners(&fit, &spec, t, &viewing);
                    view_information(&fit, pose, &xy).unwrap()
                })
                .collect()
        };
        let picked = shortfall(&fit, &GOAL, area, &info(&next)).unwrap().worst();
        let planned = shortfall(&fit, &GOAL, area, &info(&all[6..6 + next.len()])).unwrap().worst();
        eprintln!("shortfall {open:.2}: with {next:?} {picked:.2}, with the plan's next {planned:.2}");
        assert!(picked <= 1.0, "picked {picked:.2}: the goal is not reached");
        assert!(picked < 0.8 * planned, "picked {picked:.2}, the plan's next {planned:.2}, from {open:.2}");
        // and taken for real, the views do what was predicted
        let more: Vec<SurfaceView> = few.iter().cloned().chain(take(&next, &truth, &spec)).collect();
        let again = fit_with_camera(
            &start,
            &BoardSurface::for_board(spec.width_mm(), spec.height_mm(), 2),
            &more,
            spec.width_mm(),
            spec.height_mm(),
        )
        .unwrap();
        let got = shortfall(&again, &GOAL, area, &[]).unwrap().worst();
        assert!(got < 1.5 * picked, "predicted {picked:.2}, got {got:.2}");
    }

    #[test]
    fn a_round_short_of_its_prediction_plans_the_next_for_more_and_the_gyro_for_turns() {
        let o = Optimism::PRIOR;
        assert_eq!(o.learnt(0.6, 1.5).factor(), 2.5);
        // better than predicted: the prediction is taken at its word
        assert_eq!(o.learnt(0.6, 0.3), Optimism::NONE);
        // a round far off is not learnt as is
        assert_eq!(o.learnt(0.2, 5.0).factor(), Optimism::MAX);
        assert_eq!(o.learnt(0.0, 1.0), o);
        assert_eq!(o.learnt(f64::NAN, 1.0), o);

        let spec = a2();
        let truth = bowed(&spec);
        let cfg = PlanCfg::default();
        let all = plan(&spec, &cfg);
        let start = Intrinsics { fx: 960.0, fy: 960.0, ..phone() };
        let fit = fit_with_camera(
            &start,
            &BoardSurface::for_board(spec.width_mm(), spec.height_mm(), 2),
            &take(&all[..6], &truth, &spec),
            spec.width_mm(),
            spec.height_mm(),
        )
        .unwrap();
        let area = [[spec.square_mm as f64; 2], [spec.width_mm() - spec.square_mm as f64, spec.height_mm() - spec.square_mm as f64]];
        let viewing = Viewing { range_mm: 215.0, spin_deg: 10.0, area_mm: area };
        let ask = |o: Optimism| next_targets(&fit, &spec, &cfg, &viewing, &GOAL, &all[..6], Want::Goal(o), 4);
        let (exact, wary) = (ask(Optimism::NONE), ask(Optimism::PRIOR));
        eprintln!("taken at its word {exact:?}\nwary {wary:?}");
        assert!(exact.predicted <= 1.0, "{exact:?}");
        // the wary plan goes on where the exact one stops, to its own goal
        assert!(wary.targets.len() > exact.targets.len(), "{wary:?}");
        assert_eq!(wary.targets[..exact.targets.len()], exact.targets[..]);
        assert!(wary.predicted * Optimism::PRIOR.factor() <= 1.0 || wary.targets.len() == 4, "{wary:?}");

        // the gyro wants the phone turned, even where the goal is reached
        let turns = next_targets(&fit, &spec, &cfg, &viewing, &GOAL, &all[..6], Want::Turns, 2);
        assert_eq!(turns.targets.len(), 2, "{turns:?}");
        assert!(turns.targets.iter().all(|t| t.tilt.deg > 0.0), "{turns:?}");
        assert!(turns.predicted < turns.open, "{turns:?}");
    }
}
