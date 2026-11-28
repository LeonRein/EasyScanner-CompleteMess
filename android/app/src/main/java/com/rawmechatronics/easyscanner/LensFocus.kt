package com.rawmechatronics.easyscanner

/** How the camera drives the lens. Pure logic, no Android calls. */
sealed interface LensFocus {
    /** Continuous autofocus. */
    data object Auto : LensFocus

    /** The lens held at [diopters]. */
    data class Locked(val diopters: Float) : LensFocus

    companion object {
        /**
         * A lock at [diopters] where one is asked for ([lockRequested]) and the
         * camera can hold one ([lockable], down to [maxDiopters]); autofocus otherwise.
         */
        fun of(lockRequested: Boolean, diopters: Float, lockable: Boolean, maxDiopters: Float): LensFocus =
            if (lockRequested && lockable) Locked(diopters.coerceIn(0f, maxDiopters)) else Auto
    }
}
