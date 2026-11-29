//! The field tape on the engine's side (docs/field-tape.md): the recorder
//! the JNI bridge feeds, the app's controls for it, and the replay of a tape
//! through the engine on a computer.
//!
//! Built only with the `field-tape` feature: debug builds of the app and the
//! host tools. A release build has the empty [`crate::bridge`] tap instead.

pub mod corpus;
mod images;
mod jni;
pub mod names;
mod recorder;
pub mod replay;

use std::path::{Path, PathBuf};
use std::time::Duration;

use scan_algo::imu::GyroSample;
use scan_algo::laser::YuvFrame;
use scan_algo::rolling::RowClock;
use scan_algo::tape::{AppEvent, MarkCause};

pub use recorder::{EngineState, StartArgs, TapeRecorder, recover};

/// What the bridge hands the tape: every call into the engine, and the
/// recorder while one runs. It remembers the configuration and the frame
/// count, so a tape started later says what state the engine was in.
pub struct Tap {
    engine_dir: PathBuf,
    config: Option<String>,
    frames: u64,
    recorder: Option<TapeRecorder>,
}

impl Tap {
    pub fn new(engine_dir: &Path) -> Tap {
        Tap { engine_dir: engine_dir.to_path_buf(), config: None, frames: 0, recorder: None }
    }

    /// Start a tape under `root` (`args`: the app's JSON, [`StartArgs`]).
    /// A running tape is finished first, and tapes a killed app left open
    /// are closed ([`recover`]). Returns the new tape's directory.
    pub fn start(&mut self, root: &Path, args: &str) -> Result<PathBuf, String> {
        let args: StartArgs = serde_json::from_str(args).map_err(|e| format!("bad tape settings: {e}"))?;
        self.finish("a new tape started");
        for dir in recover(root, None) {
            log::info!("tape {} recovered: the app had ended without closing it", dir.display());
        }
        let engine = EngineState { dir: &self.engine_dir, config: self.config.as_deref(), frames_before: self.frames };
        let rec = TapeRecorder::start(root, args, engine).map_err(|e| format!("tape not started: {e}"))?;
        let dir = rec.dir().to_path_buf();
        self.recorder = Some(rec);
        Ok(dir)
    }

    /// Finish the running tape; its directory, `None` when none ran.
    pub fn finish(&mut self, reason: &str) -> Option<PathBuf> {
        let rec = self.recorder.take()?;
        let dir = rec.dir().to_path_buf();
        match rec.finish(reason) {
            Ok(_) => Some(dir),
            Err(e) => {
                log::warn!("tape {} not finished cleanly: {e}", dir.display());
                Some(dir)
            }
        }
    }

    pub fn recording(&self) -> bool {
        self.recorder.is_some()
    }

    pub fn mark(&mut self, cause: MarkCause) -> Result<String, String> {
        let rec = self.recorder.as_mut().ok_or("no tape is recording")?;
        let done = rec.mark(cause);
        self.check(done).ok_or_else(|| "the tape stopped: it could not be written".to_string())
    }

    /// An app event (JSON with a `type`). A step change also brings the
    /// summary up to date ([`TapeRecorder::checkpoint`]).
    pub fn note(&mut self, json: &str) -> Result<(), String> {
        let event: AppEvent = serde_json::from_str(json).map_err(|e| format!("bad app event: {e}"))?;
        let step = event.kind == "step";
        self.with(|r| {
            r.app(event)?;
            if step { r.checkpoint() } else { Ok(()) }
        });
        Ok(())
    }

    pub fn configure(&mut self, json: &str, outcome: Result<(), &str>) {
        if outcome.is_ok() {
            self.config = Some(json.to_string());
        }
        self.with(|r| {
            r.configure(json)?;
            match outcome {
                Ok(()) => Ok(()),
                Err(msg) => r.error("configure", msg),
            }
        });
    }

    pub fn command(&mut self, code: i32, arg: &str, reply: &str) {
        self.with(|r| r.command(code, arg, reply));
    }

    pub fn gyro(&mut self, samples: &[GyroSample]) {
        self.with(|r| r.gyro(samples));
    }

    pub fn messages(&mut self, json: &str) {
        self.with(|r| r.messages(json));
    }

    pub fn frame(&mut self, f: &YuvFrame, clock: &RowClock, out: Result<&[f32], &str>, took: Duration) {
        self.frames += 1;
        self.with(|r| r.frame(f, clock, out, took));
    }

    /// Run `f` on the recorder; a failed write ends the tape (it is
    /// finished as far as it can be), the app carries on without it.
    fn with(&mut self, f: impl FnOnce(&mut TapeRecorder) -> std::io::Result<()>) {
        if let Some(rec) = self.recorder.as_mut() {
            let done = f(rec);
            self.check(done);
        }
    }

    fn check<T>(&mut self, done: std::io::Result<T>) -> Option<T> {
        match done {
            Ok(v) => Some(v),
            Err(e) => {
                log::warn!("tape ended: {e}");
                self.finish(&format!("write failed: {e}"));
                None
            }
        }
    }
}

impl Drop for Tap {
    fn drop(&mut self) {
        self.finish("the engine closed");
    }
}
