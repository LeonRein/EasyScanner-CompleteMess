//! A person holding the phone and following the calibration's guidance.
//!
//! The person sees only what the screen shows (the header fields the app
//! draws: the aimed patch against the ring, the tilt ball against its
//! ring, the distance hint and the phase), reacts to it a reaction time
//! late, and moves the phone as a hand does: never faster than a hand
//! moves a phone it watches, through the lag of the arm, with the tremor
//! of a hand held still and a slow drift.

use scan_algo::geom::{Pose, V3, add, cross, mat_mul, mat_t_vec, mat_vec, norm, rodrigues, scale, sub, transpose};

use crate::frame_out::{calib_phase, h};

/// What the calibration's screen shows, read from one frame's header.
#[derive(Clone, Copy, Debug)]
pub(super) struct Screen {
    pub phase: f64,
    pub target: Option<usize>,
    /// The aimed point and the ring's centre and radius (px).
    pub aim: Option<[f64; 2]>,
    pub centre: [f64; 2],
    pub ring_px: f64,
    pub ball: [f64; 2],
    pub ball_target: [f64; 2],
    /// −1 too close, 0 right, 1 too far.
    pub range_hint: f64,
}

impl Screen {
    pub fn read(out: &[f32]) -> Screen {
        let f = |i: usize| f64::from(out[i]);
        let finite = |v: f64| v.is_finite().then_some(v);
        Screen {
            phase: f(h::CALIB_PHASE),
            target: finite(f(h::CALIB_TARGET_INDEX)).map(|v| v as usize),
            aim: finite(f(h::CALIB_AIM_X)).zip(finite(f(h::CALIB_AIM_Y))).map(|(x, y)| [x, y]),
            centre: [0.5 * f(h::FRAME_W), 0.5 * f(h::FRAME_H)],
            ring_px: f(h::CALIB_RING_PX),
            ball: [f(h::CALIB_BALL_X), f(h::CALIB_BALL_Y)],
            ball_target: [f(h::CALIB_BALL_TARGET_X), f(h::CALIB_BALL_TARGET_Y)],
            range_hint: finite(f(h::CALIB_RANGE_HINT)).unwrap_or(0.0),
        }
    }
}

/// How a person moves the phone.
#[derive(Clone, Copy, Debug)]
pub(super) struct Person {
    /// From seeing the screen to moving accordingly (s).
    pub reaction_s: f64,
    /// Time to read a new target before moving toward it (s).
    pub read_s: f64,
    /// Fastest the phone is moved while watching the screen (mm/s, °/s).
    pub max_speed_mm_s: f64,
    pub max_turn_deg_s: f64,
    /// How hard the person corrects: velocity per error (1/s).
    pub gain: f64,
    /// Lag of the arm (s).
    pub lag_s: f64,
    /// Physiological tremor while holding: rotation amplitude (°) at ~10 Hz.
    pub tremor_deg: f64,
    /// Slow drift of a hand held still (mm/s, °/s, 1 σ).
    pub drift_mm_s: f64,
    pub drift_deg_s: f64,
    /// How well the person turns the phone about the aimed spot rather
    /// than about the phone itself, 0–1.
    pub pivot: f64,
    /// On every other target, the person first tilts the wrong way
    /// round for this long (s) before seeing the ball run off and turning
    /// back: the screen-to-hand mapping is learnt, not known.
    pub wrong_way_s: f64,
    /// Every this many seconds (0: never) the person takes the phone off
    /// the target for a moment, as people do while they read the panel,
    /// glance at the board or shift their grip: it turns by up to
    /// [`Self::wander_deg`] and slides by up to [`Self::wander_mm`], so
    /// the target can leave the picture or swing behind the camera.
    pub wander_every_s: f64,
    pub wander_deg: f64,
    pub wander_mm: f64,
    /// How closely the person keeps the distance the screen asks for, 0–1:
    /// below 1 they settle where the phone is comfortable to hold and
    /// only correct a part of what the hint asks.
    pub range_care: f64,
}

impl Person {
    /// An ordinary, careful adult.
    pub const CAREFUL: Person = Person {
        reaction_s: 0.25,
        read_s: 0.8,
        max_speed_mm_s: 120.0,
        max_turn_deg_s: 40.0,
        gain: 2.0,
        lag_s: 0.15,
        tremor_deg: 0.06,
        drift_mm_s: 3.0,
        drift_deg_s: 0.8,
        pivot: 0.6,
        wrong_way_s: 0.0,
        wander_every_s: 0.0,
        wander_deg: 0.0,
        wander_mm: 0.0,
        range_care: 1.0,
    };

    /// Someone with a shakier hand who corrects less well.
    pub const SHAKY: Person = Person {
        reaction_s: 0.35,
        read_s: 1.2,
        max_speed_mm_s: 150.0,
        max_turn_deg_s: 50.0,
        // slower to react, so correcting as hard would overshoot every time
        gain: 1.4,
        lag_s: 0.2,
        tremor_deg: 0.15,
        drift_mm_s: 6.0,
        drift_deg_s: 1.8,
        pivot: 0.3,
        wrong_way_s: 1.0,
        wander_every_s: 0.0,
        wander_deg: 0.0,
        wander_mm: 0.0,
        range_care: 1.0,
    };

    /// Someone who does not hold the phone on the target all along: they
    /// look away to read, swing the phone off the board now and then,
    /// overshoot, and keep a distance they find comfortable rather than
    /// the one asked for. Steady enough otherwise.
    pub const WANDERING: Person = Person {
        reaction_s: 0.4,
        read_s: 1.5,
        max_speed_mm_s: 180.0,
        max_turn_deg_s: 60.0,
        // a strong correction through a slow arm: overshoot
        gain: 2.4,
        lag_s: 0.3,
        tremor_deg: 0.1,
        drift_mm_s: 5.0,
        drift_deg_s: 1.5,
        pivot: 0.2,
        wrong_way_s: 1.5,
        wander_every_s: 15.0,
        wander_deg: 45.0,
        wander_mm: 200.0,
        range_care: 0.5,
    };
}

/// How long one look away lasts (s): moving off, then a moment there.
const WANDER_S: f64 = 2.0;

/// How hard a person still corrects while holding a fitting pose still,
/// against their usual effort.
const HOLD_EFFORT: f64 = 0.2;

/// The phone in the person's hand.
pub(super) struct Hand {
    person: Person,
    /// The camera's orientation (board → camera) and position (board frame, mm).
    r: [[f64; 3]; 3],
    c: V3,
    /// Velocities in the camera frame, after the arm's lag (mm/s, rad/s).
    v: V3,
    w: V3,
    drift_v: V3,
    drift_w: V3,
    /// What the person saw, oldest first, with when.
    seen: Vec<(f64, Screen)>,
    /// The target on screen when the person last noticed a change, and since when.
    target: (Option<usize>, f64),
    /// Where the phone was when a pose last fitted (orientation,
    /// position): the person goes back there when the board is lost.
    last_good: Option<([[f64; 3]; 3], V3)>,
    rng: u64,
    tremor_phase: [f64; 3],
    /// The look away going on (since when, turn and slide rates), and when the next begins.
    wander: Option<(f64, V3, V3)>,
    next_wander: f64,
}

impl Hand {
    pub fn new(person: Person, start: Pose, seed: u64) -> Hand {
        Hand {
            person,
            r: start.r,
            c: start.camera_position(),
            v: [0.0; 3],
            w: [0.0; 3],
            drift_v: [0.0; 3],
            drift_w: [0.0; 3],
            seen: Vec::new(),
            target: (None, 0.0),
            last_good: None,
            rng: seed | 1,
            tremor_phase: [0.3 * seed as f64, 1.1 * seed as f64, 2.3 * seed as f64],
            wander: None,
            next_wander: person.wander_every_s,
        }
    }

    fn pose_of(r: &[[f64; 3]; 3], c: V3) -> Pose {
        Pose { r: *r, t: scale(mat_vec(r, c), -1.0) }
    }

    /// The phone's pose at `t`, a moment (within an exposure) after the
    /// last [`Self::advance`] at `t0`: moving on at its velocity, with the
    /// tremor of the hand.
    pub fn pose_at(&self, t0: f64, t: f64) -> Pose {
        let dt = t - t0;
        let rot = rodrigues(scale(add(self.w, self.drift_w), -dt));
        let r = mat_mul(&rot, &self.r);
        let c = add(self.c, mat_t_vec(&self.r, scale(add(self.v, self.drift_v), dt)));
        // tremor: a few hundredths of a degree at 8–12 Hz about every axis
        let a = self.person.tremor_deg.to_radians();
        let tau = std::f64::consts::TAU;
        let tremor = [
            a * (tau * 9.1 * t + self.tremor_phase[0]).sin(),
            a * (tau * 10.7 * t + self.tremor_phase[1]).sin(),
            0.5 * a * (tau * 8.3 * t + self.tremor_phase[2]).sin(),
        ];
        Self::pose_of(&mat_mul(&rodrigues(tremor), &r), c)
    }

    /// The phone's turn rate at `t` (rad/s, camera axes), as a gyroscope
    /// fixed to the camera measures it: the hand's turn, its drift, and the
    /// tremor's rate.
    pub fn turn_rate(&self, t: f64) -> V3 {
        let a = self.person.tremor_deg.to_radians();
        let tau = std::f64::consts::TAU;
        // the tremor turns the camera by `tremor(t)` on top: its rate turns the other way round
        let tremor_rate = [
            a * tau * 9.1 * (tau * 9.1 * t + self.tremor_phase[0]).cos(),
            a * tau * 10.7 * (tau * 10.7 * t + self.tremor_phase[1]).cos(),
            0.5 * a * tau * 8.3 * (tau * 8.3 * t + self.tremor_phase[2]).cos(),
        ];
        sub(add(self.w, self.drift_w), tremor_rate)
    }

    /// The person looks at the screen at `t`.
    pub fn see(&mut self, t: f64, screen: Screen) {
        self.seen.push((t, screen));
    }

    /// Move the phone on by `dt` from `t`: the person acts on what they saw
    /// a reaction time ago.
    pub fn advance(&mut self, t: f64, dt: f64) {
        let p = self.person;
        let screen = self.seen.iter().rev().find(|(ts, _)| *ts <= t - p.reaction_s).map(|(_, s)| *s);
        self.seen.retain(|(ts, _)| *ts > t - 2.0);
        let (v_cmd, w_cmd) = match screen {
            Some(s) => self.intent(t, &s),
            None => ([0.0; 3], [0.0; 3]),
        };
        // the arm follows the intent with a lag
        let a = (dt / p.lag_s).min(1.0);
        self.v = add(self.v, scale(sub(v_cmd, self.v), a));
        self.w = add(self.w, scale(sub(w_cmd, self.w), a));
        // drift: a slow random wander
        let decay = (-dt / 1.5f64).exp();
        let mut g = || self.gauss() * (1.0 - decay * decay).sqrt();
        let dv = [g(), g(), g()];
        let dw = [g(), g(), g()];
        self.drift_v = add(scale(self.drift_v, decay), scale(dv, p.drift_mm_s));
        self.drift_w = add(scale(self.drift_w, decay), scale(dw, p.drift_deg_s.to_radians()));
        let pose = self.pose_at(t, t + dt);
        // without the tremor, which pose_at adds afresh each time
        let rot = rodrigues(scale(add(self.w, self.drift_w), -dt));
        self.c = pose.camera_position();
        self.r = mat_mul(&rot, &self.r);
    }

    /// The velocity the person means to move the phone at, from `s`.
    fn intent(&mut self, t: f64, s: &Screen) -> (V3, V3) {
        let p = self.person;
        if self.target.0 != s.target {
            self.target = (s.target, t);
        }
        if s.phase == calib_phase::HOLDING {
            self.last_good = Some((self.r, self.c));
        }
        if let Some(wander) = self.wandering(t) {
            return wander;
        }
        // reading a new target, or the view just taken
        if t - self.target.1 < p.read_s || s.phase == calib_phase::CAPTURED {
            return ([0.0; 3], [0.0; 3]);
        }
        if s.phase == calib_phase::HOLDING {
            // green: hold still, only nudging the drift back now and then
            let (v, w) = self.toward(s);
            return (scale(v, HOLD_EFFORT), scale(w, HOLD_EFFORT));
        }
        if s.phase == calib_phase::NO_BOARD {
            // the board is not found: as the panel says, the person goes
            // back to where it was, at the distance of the poses before
            return self.last_good.map_or(([0.0; 3], [0.0; 3]), |(r, c)| self.back_to(r, c));
        }
        if s.phase != calib_phase::ALIGNING {
            return ([0.0; 3], [0.0; 3]);
        }
        // the ball read mirrored at first: the phone tilts away from its ring
        let confused = s.target.is_some_and(|i| i % 2 == 1) && t - self.target.1 < p.read_s + p.wrong_way_s;
        self.toward_tilting(s, if confused { -1.0 } else { 1.0 })
    }

    /// The phone taken off the target at `t`, if the person is looking
    /// away: a turn and a slide in a random direction, at rates that reach
    /// the person's wander angle and distance within [`WANDER_S`].
    fn wandering(&mut self, t: f64) -> Option<(V3, V3)> {
        let p = self.person;
        if p.wander_every_s <= 0.0 {
            return None;
        }
        if let Some((since, w, v)) = self.wander {
            if t - since < WANDER_S {
                return Some((v, w));
            }
            self.wander = None;
            let jitter = 0.5 + 0.25 * (self.gauss() + 2.0);
            self.next_wander = t + p.wander_every_s * jitter;
            return None;
        }
        if t < self.next_wander {
            return None;
        }
        let rate = 1.0 / WANDER_S;
        let w = [self.gauss(), self.gauss(), 0.3 * self.gauss()];
        let v = [self.gauss(), self.gauss(), 0.5 * self.gauss()];
        let (wn, vn) = (norm(w).max(1e-9), norm(v).max(1e-9));
        let w = scale(w, p.wander_deg.to_radians() * rate / wn);
        let v = scale(v, p.wander_mm * rate / vn);
        self.wander = Some((t, w, v));
        Some((v, w))
    }

    /// Move the phone back toward orientation `r` and position `c`.
    fn back_to(&self, r: [[f64; 3]; 3], c: V3) -> (V3, V3) {
        let p = self.person;
        // the turn from here to there, in the camera frame (small angles)
        let e = mat_mul(&r, &transpose(&self.r));
        let turn = [0.5 * (e[2][1] - e[1][2]), 0.5 * (e[0][2] - e[2][0]), 0.5 * (e[1][0] - e[0][1])];
        let w = limit(scale(turn, -p.gain), p.max_turn_deg_s.to_radians());
        let v = limit(scale(mat_vec(&self.r, sub(c, self.c)), p.gain), p.max_speed_mm_s);
        (v, w)
    }

    /// Move so `s`'s patch goes to its ring and its ball to its ring.
    fn toward(&self, s: &Screen) -> (V3, V3) {
        self.toward_tilting(s, 1.0)
    }

    /// [`Self::toward`], tilting `sense` (1, or −1 the wrong way round).
    fn toward_tilting(&self, s: &Screen, sense: f64) -> (V3, V3) {
        let p = self.person;
        let Some(aim) = s.aim else { return ([0.0; 3], [0.0; 3]) };
        // tilt: turn so the ball rolls toward its ring; the ball is the
        // board's normal in the camera, which a turn ω moves by (−ω_y, ω_x)
        let e = [s.ball_target[0] - s.ball[0], s.ball_target[1] - s.ball[1]];
        let w = limit(scale([p.gain * e[1], -p.gain * e[0], 0.0], sense), p.max_turn_deg_s.to_radians());
        // aim: slide so the patch moves to the ring; the ring's size tells
        // how many millimetres a pixel is at the board
        let mm_per_px = 45.0 / s.ring_px.max(1.0);
        let range = s.ring_px.max(1.0).recip() * 45.0 * 950.0;
        let e_px = [aim[0] - s.centre[0], aim[1] - s.centre[1]];
        // turning about the aimed spot instead of the phone keeps the patch in place
        let pivot = scale(cross(w, [0.0, 0.0, range]), -p.pivot);
        let v = add([p.gain * e_px[0] * mm_per_px, p.gain * e_px[1] * mm_per_px, 0.0], pivot);
        // distance: the person sees the square larger or smaller than the
        // circle (and, once it is in the circle, the panel says so in words);
        // sliding sideways while tilted changes the distance, so this goes on all along
        let mut v = limit(v, p.max_speed_mm_s);
        v[2] = 0.6 * p.max_speed_mm_s * s.range_hint * p.range_care;
        (v, w)
    }

    fn gauss(&mut self) -> f64 {
        let mut u = || {
            self.rng = self.rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (self.rng >> 11) as f64 / (1u64 << 53) as f64
        };
        ((0..4).map(|_| u()).sum::<f64>() - 2.0) * 3f64.sqrt()
    }
}

/// `v`, shortened to at most `max` long.
fn limit(v: V3, max: f64) -> V3 {
    let n = norm(v);
    if n > max { scale(v, max / n) } else { v }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scan_algo::calib_guide::{Target, Tilt, target_pose};

    #[test]
    fn turning_about_the_aimed_spot_keeps_its_distance() {
        let aim = [180.0, 225.0, 0.0];
        let start = target_pose(&Target { aim_mm: [aim[0], aim[1]], tilt: Tilt { deg: 0.0, toward_deg: 0.0 } }, 224.0, 0.0);
        let still = Person { tremor_deg: 0.0, drift_mm_s: 0.0, drift_deg_s: 0.0, lag_s: 0.001, ..Person::CAREFUL };
        let mut hand = Hand::new(still, start, 1);
        let w = [0.3, 0.2, 0.0];
        let v = scale(cross(w, [0.0, 0.0, 224.0]), -1.0);
        for _ in 0..100 {
            hand.v = v;
            hand.w = w;
            let pose = hand.pose_at(0.0, 0.01);
            hand.c = pose.camera_position();
            hand.r = mat_mul(&rodrigues(scale(w, -0.01)), &hand.r);
        }
        let pose = Hand::pose_of(&hand.r, hand.c);
        let d = pose.to_cam(aim);
        eprintln!("aim in camera after the turn: {d:?}");
        assert!((norm(d) - 224.0).abs() < 3.0 && d[0].abs() < 5.0 && d[1].abs() < 5.0, "{d:?}");
    }

    #[test]
    fn the_turn_rate_is_what_a_gyroscope_on_the_camera_measures() {
        // a turning, trembling, drifting hand: the rate must match the
        // change of its pose, R(t + h)·R(t)ᵀ = I − [ω]× h
        let start = target_pose(&Target { aim_mm: [180.0, 225.0], tilt: Tilt { deg: 10.0, toward_deg: 30.0 } }, 250.0, 15.0);
        let mut hand = Hand::new(Person::SHAKY, start, 5);
        hand.w = [0.3, -0.2, 0.1];
        hand.drift_w = [0.01, 0.02, -0.01];
        let (t0, h) = (2.0, 1e-5);
        for t in [2.0, 2.013, 2.047] {
            let (a, b) = (hand.pose_at(t0, t), hand.pose_at(t0, t + h));
            let d = mat_mul(&b.r, &transpose(&a.r));
            let measured = [0.5 * (d[2][1] - d[1][2]) / -h, 0.5 * (d[0][2] - d[2][0]) / -h, 0.5 * (d[1][0] - d[0][1]) / -h];
            let rate = hand.turn_rate(t);
            assert!(norm(sub(measured, rate)) < 2e-3, "at {t} s: pose turns at {measured:?}, rate says {rate:?}");
        }
    }

    #[test]
    fn a_wandering_person_takes_the_phone_off_the_target_now_and_then() {
        // the screen shows the pose as fitting all along: whatever turns the
        // phone away is the person looking away, not a correction
        let start = target_pose(&Target { aim_mm: [180.0, 225.0], tilt: Tilt { deg: 0.0, toward_deg: 0.0 } }, 250.0, 0.0);
        let mut hand = Hand::new(Person::WANDERING, start, 3);
        let screen = Screen {
            phase: calib_phase::HOLDING,
            target: Some(0),
            aim: Some([640.0, 480.0]),
            centre: [640.0, 480.0],
            ring_px: 100.0,
            ball: [0.0, 0.0],
            ball_target: [0.0, 0.0],
            range_hint: 0.0,
        };
        let (dt, mut t, mut widest) = (1.0 / 15.0, 0.0, 0.0f64);
        while t < 2.0 * Person::WANDERING.wander_every_s {
            hand.see(t, screen);
            hand.advance(t, dt);
            let turned = mat_mul(&hand.r, &transpose(&start.r));
            let deg = ((turned[0][0] + turned[1][1] + turned[2][2] - 1.0) / 2.0).clamp(-1.0, 1.0).acos().to_degrees();
            widest = widest.max(deg);
            t += dt;
        }
        assert!(widest > 0.5 * Person::WANDERING.wander_deg, "turned at most {widest:.1}°");
    }
}
