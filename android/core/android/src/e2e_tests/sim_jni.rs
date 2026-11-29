//! The end-to-end simulation as a JNI library for the app's user-journey
//! harness (`app/src/test/.../journey`): the app's real screen runs under
//! Robolectric on the host, this phone camera ([`PhoneCamera`]) renders
//! its frames, and the simulated person ([`Hand`]) moves the phone by what
//! that screen's frame results show. Built only with the `sim` feature.
//!
//! One handle is one simulated phone over Leon's printed A2 board. Every
//! call for a handle comes from the same thread.

use jni::JNIEnv;
use jni::objects::{JByteBuffer, JClass, JFloatArray, JString};
use jni::sys::{jdouble, jfloatArray, jint, jlong, jlongArray};
use scan_algo::calib_guide::{Target, Tilt, target_pose};
use scan_algo::geom::{Pose, V3, norm};

use super::camera::{A2, Lens, Light, PhoneCamera, phone_k, printed_a2};
use super::hand::{Hand, Person, Screen};
use crate::guard;

/// A phone in a simulated person's hand over the board.
struct Sim {
    cam: PhoneCamera,
    hand: Hand,
    /// The lens follows the board on its own (autofocus) until a focus is locked.
    autofocus: bool,
}

/// What a journey simulates, as the harness passes it (JSON).
#[derive(serde::Deserialize)]
struct Scenario {
    /// "careful", "shaky" or "wandering".
    person: String,
    /// The phone's starting height over the middle of the board (mm).
    start_range_mm: f64,
    /// Exposure time of a frame (s).
    exposure_s: f64,
    /// "room" or "dim".
    light: String,
    seed: u64,
}

impl Sim {
    fn new(s: &Scenario) -> Result<Sim, String> {
        let person = match s.person.as_str() {
            "careful" => Person::CAREFUL,
            "shaky" => Person::SHAKY,
            "wandering" => Person::WANDERING,
            other => return Err(format!("unknown person {other:?}")),
        };
        let light = match s.light.as_str() {
            "room" => Light::ROOM,
            "dim" => Light { black: 30.0, white: 150.0, noise: 4.0, ..Light::ROOM },
            other => return Err(format!("unknown light {other:?}")),
        };
        let lens = Lens { focus_mm: s.start_range_mm, ..Lens::PHONE_20CM };
        let cam = PhoneCamera::new(A2, phone_k(), lens, s.exposure_s, light, printed_a2());
        // over the middle of the board, roughly square-on, as a person starts
        let start = target_pose(
            &Target { aim_mm: [0.5 * A2.width_mm() + 25.0, 0.5 * A2.height_mm() - 30.0], tilt: Tilt { deg: 6.0, toward_deg: 40.0 } },
            s.start_range_mm,
            25.0,
        );
        Ok(Sim { cam, hand: Hand::new(person, start, s.seed), autofocus: true })
    }

    /// The distance from the lens to the board along the optical axis
    /// (mm), at the middle of the picture; `None` when it misses the board.
    fn range_mm(&self, t: f64) -> Option<f64> {
        let pose = self.hand.pose_at(t, t);
        self.cam.surface.intersect(&pose, [0.0, 0.0, 1.0]).map(|(cam, _)| cam[2])
    }

    /// Render the frame centred on `t` into the YUV planes `y`, `u`, `v`.
    fn shoot(&mut self, t: f64, seed: u64, y: &mut [u8], u: &mut [u8], v: &mut [u8]) -> Result<(), String> {
        if self.autofocus
            && let Some(range) = self.range_mm(t)
        {
            self.cam.lens.focus_mm = range;
        }
        let yuv = self.cam.shoot(|tau| self.hand.pose_at(t, tau), t, seed);
        for (dst, src, name) in [(y, &yuv.y, "Y"), (u, &yuv.u, "U"), (v, &yuv.v, "V")] {
            if dst.len() < src.len() {
                return Err(format!("{name} buffer holds {} bytes, the frame needs {}", dst.len(), src.len()));
            }
            dst[..src.len()].copy_from_slice(src);
        }
        Ok(())
    }

    /// The board's outline in the picture at `t` (x, y pairs, px), through
    /// the true lens: what an overlay of the board must lie on.
    fn outline(&self, t: f64) -> Vec<f32> {
        let pose = self.hand.pose_at(t, t);
        let (w, h) = (A2.width_mm(), A2.height_mm());
        const STEPS: usize = 40;
        let edge = |a: [f64; 2], b: [f64; 2]| {
            (0..STEPS).map(move |i| {
                let s = i as f64 / STEPS as f64;
                [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s]
            })
        };
        edge([0.0, 0.0], [w, 0.0])
            .chain(edge([w, 0.0], [w, h]))
            .chain(edge([w, h], [0.0, h]))
            .chain(edge([0.0, h], [0.0, 0.0]))
            .flat_map(|[x, y]| {
                let p = self.cam.k.project(pose.to_cam(self.cam.surface.point(x, y)));
                p.map_or([f32::NAN; 2], |[u, v]| [u as f32, v as f32])
            })
            .collect()
    }
}

/// # Safety
/// `handle` must come from `create` and not yet be destroyed.
unsafe fn sim<'a>(handle: jlong) -> Result<&'a mut Sim, String> {
    unsafe { (handle as *mut Sim).as_mut() }.ok_or_else(|| "sim handle is null".to_string())
}

fn buffer_mut<'b>(env: &mut JNIEnv, buf: &'b mut JByteBuffer) -> Result<&'b mut [u8], String> {
    let ptr = env.get_direct_buffer_address(buf).map_err(|e| e.to_string())?;
    let len = env.get_direct_buffer_capacity(buf).map_err(|e| e.to_string())?;
    // SAFETY: the harness owns the direct buffer and does not touch it during the call
    Ok(unsafe { std::slice::from_raw_parts_mut(ptr, len) })
}

fn float_array(env: &mut JNIEnv, values: &[f32]) -> Result<jfloatArray, String> {
    let len = jint::try_from(values.len()).map_err(|e| e.to_string())?;
    let arr = env.new_float_array(len).map_err(|e| e.to_string())?;
    env.set_float_array_region(&arr, 0, values).map_err(|e| e.to_string())?;
    Ok(arr.into_raw())
}

/// A simulated phone for `scenario` (JSON, see [`Scenario`]).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_journey_SimNative_create<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    scenario: JString<'l>,
) -> jlong {
    guard(&mut env, 0, |env| {
        let json: String = env.get_string(&scenario).map_err(|e| e.to_string())?.into();
        let s: Scenario = serde_json::from_str(&json).map_err(|e| format!("scenario: {e}"))?;
        Ok(Box::into_raw(Box::new(Sim::new(&s)?)) as jlong)
    })
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_journey_SimNative_destroy<'l>(
    _env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
) {
    if handle != 0 {
        // SAFETY: the handle came from Box::into_raw in create.
        drop(unsafe { Box::from_raw(handle as *mut Sim) });
    }
}

/// The camera's frame size and true intrinsics: width, height, fx, fy, cx, cy.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_journey_SimNative_camera<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
) -> jfloatArray {
    guard(&mut env, std::ptr::null_mut(), |env| {
        let k = unsafe { sim(handle) }?.cam.k;
        float_array(env, &[k.width, k.height, k.fx, k.fy, k.cx, k.cy].map(|v| v as f32))
    })
}

/// Lock the lens at `focus_mm`, or (0) let it follow the board again.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_journey_SimNative_focus<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
    focus_mm: jdouble,
) {
    guard(&mut env, (), |_| {
        let s = unsafe { sim(handle) }?;
        s.autofocus = focus_mm <= 0.0;
        if !s.autofocus {
            s.cam.lens.focus_mm = focus_mm;
        }
        Ok(())
    })
}

/// Where the lens is focused (mm).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_journey_SimNative_focusMm<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
) -> jdouble {
    guard(&mut env, f64::NAN, |_| Ok(unsafe { sim(handle) }?.cam.lens.focus_mm))
}

/// Render the frame centred on `t` (s) into the direct buffers `y`, `u`,
/// `v` (planar 4:2:0, unpadded).
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_journey_SimNative_shoot<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
    t: jdouble,
    seed: jlong,
    mut y: JByteBuffer<'l>,
    mut u: JByteBuffer<'l>,
    mut v: JByteBuffer<'l>,
) {
    guard(&mut env, (), |env| {
        let (y, u, v) = (buffer_mut(env, &mut y)?, buffer_mut(env, &mut u)?, buffer_mut(env, &mut v)?);
        unsafe { sim(handle) }?.shoot(t, seed as u64, y, u, v)
    })
}

/// When the rows of the frame centred on `t_ns` were exposed: start,
/// readout and exposure (ns), as the camera reports them.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_journey_SimNative_rowTiming<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
    t_ns: jlong,
) -> jlongArray {
    guard(&mut env, std::ptr::null_mut(), |env| {
        let c = unsafe { sim(handle) }?.cam.clock(t_ns);
        let arr = env.new_long_array(3).map_err(|e| e.to_string())?;
        env.set_long_array_region(&arr, 0, &[c.start_ns, c.readout_ns, c.exposure_ns]).map_err(|e| e.to_string())?;
        Ok(arr.into_raw())
    })
}

/// The person looks at the screen at `t`: the first `n` floats of `out`
/// are the frame result it shows.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_journey_SimNative_see<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
    t: jdouble,
    out: JFloatArray<'l>,
    n: jint,
) {
    guard(&mut env, (), |env| {
        let mut data = vec![0f32; usize::try_from(n).map_err(|e| e.to_string())?];
        env.get_float_array_region(&out, 0, &mut data).map_err(|e| e.to_string())?;
        unsafe { sim(handle) }?.hand.see(t, Screen::read(&data));
        Ok(())
    })
}

/// Move the phone on by `dt` from `t` (s).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_journey_SimNative_advance<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
    t: jdouble,
    dt: jdouble,
) {
    guard(&mut env, (), |_| {
        unsafe { sim(handle) }?.hand.advance(t, dt);
        Ok(())
    })
}

/// The phone's turn rate at `t` (rad/s, camera axes: x right, y down, z
/// along the view), as a gyroscope fixed to the camera measures it.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_journey_SimNative_turnRate<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
    t: jdouble,
) -> jfloatArray {
    guard(&mut env, std::ptr::null_mut(), |env| {
        let rate = unsafe { sim(handle) }?.hand.turn_rate(t);
        float_array(env, &rate.map(|v| v as f32))
    })
}

/// The board's outline in the picture at `t` (x, y pairs, px; NaN where
/// a point cannot be seen).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_journey_SimNative_outline<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
    t: jdouble,
) -> jfloatArray {
    guard(&mut env, std::ptr::null_mut(), |env| {
        let outline = unsafe { sim(handle) }?.outline(t);
        float_array(env, &outline)
    })
}

/// Where the phone is at `t`: height over the board (mm), tilt from
/// square-on (degrees), and the board point at the middle of the picture
/// (mm, NaN off the board), for the journey's log.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_journey_SimNative_where<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
    t: jdouble,
) -> jfloatArray {
    guard(&mut env, std::ptr::null_mut(), |env| {
        let s = unsafe { sim(handle) }?;
        let pose: Pose = s.hand.pose_at(t, t);
        let c = pose.camera_position();
        let axis: V3 = pose.r[2];
        let tilt = (axis[2].abs() / norm(axis)).acos().to_degrees();
        let at = s.cam.surface.intersect(&pose, [0.0, 0.0, 1.0]).map_or([f64::NAN; 2], |(_, b)| [b[0], b[1]]);
        float_array(env, &[-c[2], tilt, at[0], at[1]].map(|v| v as f32))
    })
}
