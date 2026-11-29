package com.rawmechatronics.easyscanner

/**
 * JNI surface of the field tape (`core/android/src/tape/jni.rs`): only the
 * debug build's core has it. Like [NativeLib], every call must come from
 * [FrameProcessor]'s processing thread ([FrameProcessor.withCore]).
 */
internal object TapeNative {
    /** Start a tape under [root] ([args]: app info and settings, JSON); returns its directory. */
    @JvmStatic external fun nativeStart(handle: Long, root: String, args: String): String

    /** Finish the running tape; its directory, or "" when none ran. */
    @JvmStatic external fun nativeFinish(handle: Long, reason: String): String

    /** Mark the moment ([auto]: the app saw trouble); returns what was saved. */
    @JvmStatic external fun nativeMark(handle: Long, note: String, auto: Boolean): String

    /** Something the app did or showed: JSON with a `type`. */
    @JvmStatic external fun nativeNote(handle: Long, json: String)

    @JvmStatic external fun nativeRecording(handle: Long): Boolean
}
