//! The app's controls of the tape: `com.rawmechatronics.easyscanner.TapeNative`,
//! which only debug builds of the app have. Like every engine call, these run
//! on the frame processing thread.

use std::path::PathBuf;

use jni::JNIEnv;
use jni::objects::{JClass, JString};
use jni::sys::{jboolean, jlong, jstring};
use scan_algo::tape::MarkCause;

use crate::{bridge, guard, new_string, string_arg};

/// Start a tape under `root`; `args` is the JSON of `StartArgs`. Returns the
/// tape's directory.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_TapeNative_nativeStart<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
    root: JString<'l>,
    args: JString<'l>,
) -> jstring {
    guard(&mut env, std::ptr::null_mut(), |env| {
        let (root, args) = (string_arg(env, &root)?, string_arg(env, &args)?);
        let dir = unsafe { bridge(handle) }?.tap().start(&PathBuf::from(root), &args)?;
        new_string(env, &dir.to_string_lossy())
    })
}

/// Finish the running tape; its directory, or "" when none ran.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_TapeNative_nativeFinish<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
    reason: JString<'l>,
) -> jstring {
    guard(&mut env, std::ptr::null_mut(), |env| {
        let reason = string_arg(env, &reason)?;
        let dir = unsafe { bridge(handle) }?.tap().finish(&reason);
        new_string(env, &dir.map(|d| d.to_string_lossy().into_owned()).unwrap_or_default())
    })
}

/// Mark the moment (`auto`: the app saw trouble, `note` says what); returns
/// what was saved, for the app to show.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_TapeNative_nativeMark<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
    note: JString<'l>,
    auto: jboolean,
) -> jstring {
    guard(&mut env, std::ptr::null_mut(), |env| {
        let note = string_arg(env, &note)?;
        let cause = if auto != 0 { MarkCause::Auto { reason: note } } else { MarkCause::User { note } };
        let msg = unsafe { bridge(handle) }?.tap().mark(cause)?;
        new_string(env, &msg)
    })
}

/// Something the app did or showed: JSON with a `type` (docs/field-tape.md).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_TapeNative_nativeNote<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
    json: JString<'l>,
) {
    guard(&mut env, (), |env| {
        let json = string_arg(env, &json)?;
        unsafe { bridge(handle) }?.tap().note(&json)
    })
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_com_rawmechatronics_easyscanner_TapeNative_nativeRecording<'l>(
    mut env: JNIEnv<'l>,
    _cls: JClass<'l>,
    handle: jlong,
) -> jboolean {
    guard(&mut env, 0, |_| Ok(unsafe { bridge(handle) }?.tap().recording() as jboolean))
}
