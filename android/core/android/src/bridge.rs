//! What the JNI handle points to: the engine, and the tap that hands every
//! call into it to the field tape. Without the `field-tape` feature (release
//! builds) the tap is empty and every call to it compiles to nothing.

use std::path::PathBuf;
use std::time::Instant;

use scan_algo::imu::GyroSample;
use scan_algo::laser::YuvFrame;
use scan_algo::rolling::RowClock;

use crate::engine::Engine;
#[cfg(feature = "field-tape")]
pub use crate::tape::Tap;

pub struct Bridge {
    engine: Engine,
    tap: Tap,
}

impl Bridge {
    pub fn new(dir: PathBuf) -> opencv::Result<Bridge> {
        let tap = Tap::new(&dir);
        Ok(Bridge { engine: Engine::new(dir)?, tap })
    }

    pub fn configure(&mut self, json: &str) -> Result<(), String> {
        let outcome = self.engine.configure(json);
        self.tap.configure(json, outcome.as_ref().map(drop).map_err(String::as_str));
        outcome
    }

    pub fn command(&mut self, code: i32, arg: &str) -> String {
        let reply = self.engine.command(code, arg);
        self.tap.command(code, arg, &reply);
        reply
    }

    pub fn messages(&mut self) -> String {
        let json = self.engine.messages();
        self.tap.messages(&json);
        json
    }

    pub fn push_gyro(&mut self, samples: &[GyroSample]) {
        self.engine.push_gyro(samples);
        self.tap.gyro(samples);
    }

    /// One frame through the engine (`Engine::process`).
    pub fn process(&mut self, f: &YuvFrame, clock: RowClock) -> Result<&[f32], String> {
        let t0 = Instant::now();
        let out = self.engine.process(f, clock).map_err(|e| e.to_string());
        self.tap.frame(f, &clock, out.as_deref().map_err(String::as_str), t0.elapsed());
        out
    }

    pub fn clear_events(&mut self) {
        self.engine.clear_events();
    }

    #[cfg(feature = "field-tape")]
    pub fn tap(&mut self) -> &mut Tap {
        &mut self.tap
    }
}

/// The tap of a build without the field tape: nothing.
#[cfg(not(feature = "field-tape"))]
pub struct Tap;

#[cfg(not(feature = "field-tape"))]
impl Tap {
    fn new(_dir: &std::path::Path) -> Tap {
        Tap
    }

    #[inline(always)]
    fn configure(&mut self, _json: &str, _outcome: Result<(), &str>) {}

    #[inline(always)]
    fn command(&mut self, _code: i32, _arg: &str, _reply: &str) {}

    #[inline(always)]
    fn messages(&mut self, _json: &str) {}

    #[inline(always)]
    fn gyro(&mut self, _samples: &[GyroSample]) {}

    #[inline(always)]
    fn frame(&mut self, _f: &YuvFrame, _clock: &RowClock, _out: Result<&[f32], &str>, _took: std::time::Duration) {}
}
