package com.rawmechatronics.easyscanner

import com.rawmechatronics.easyscanner.FrameResult.Calib
import com.rawmechatronics.easyscanner.FrameResult.H

/**
 * The camera calibration as the core reports it (`calib::LiveCalibrator`),
 * read from one frame's header.
 */
data class CalibrationStatus(
    /** A [Calib] state. */
    val state: Int,
    val count: Int,
    val target: Int,
    /** A [Calib] `REJECT_*` reason, 0 unless [state] is [Calib.REJECTED]. */
    val rejection: Int,
    /** [Calib] `SIDE_*` bits: the sides still short of tilted views. */
    val missingSides: Int,
    /** The set is full: a rejection can only start over. */
    val exhausted: Boolean,
    /** Tilted views per side, in the order of [Calib.SIDES]. */
    val sideViews: List<Int> = List(Calib.SIDES.size) { 0 },
    /** Tilted views each side needs. */
    val sideNeed: Int = 0,
    /** The image cells still short of views, bits row by row from the frame's top left. */
    val missingCells: Int = 0,
    val gridCols: Int = 0,
    val gridRows: Int = 0,
    /** The board moves too fast in the picture: views wait for the phone to be held still. */
    val moving: Boolean = false,
    /** Corners detected in this frame, and how many of them are sharp enough to count. */
    val corners: Int = 0,
    val sharpCorners: Int = 0,
) {
    val collecting get() = state == Calib.COLLECTING

    /** Views are held for a solve to come: the frame size must not change. */
    val holdsViews get() = count > 0 && state in listOf(Calib.COLLECTING, Calib.SOLVING, Calib.PAUSED, Calib.REJECTED)

    /** Collecting, past the target, and tilted views are still missing. */
    val needsTilt get() = collecting && count >= target && missingSides != 0 && !exhausted

    /** Collecting, past the target, and parts of the picture have not seen the board. */
    val needsCells get() = collecting && count >= target && missingCells != 0 && !exhausted

    /** The parts of the picture still to visit are worth showing: views are being or were collected. */
    val showsCells get() = missingCells != 0 && gridCols > 0 && gridRows > 0 && state in listOf(Calib.COLLECTING, Calib.PAUSED)

    /** The board is in view, but too little of it is in focus for a view. */
    val blurred get() = collecting && !moving && corners >= MIN_CORNERS && sharpCorners < MIN_CORNERS

    /** Tilted views from `side`, a [Calib] `SIDE_*` bit. */
    fun viewsFrom(side: Int) = sideViews.getOrElse(Calib.SIDES.indexOf(side)) { 0 }

    /** What the main button does now. */
    val action: Action
        get() = when (state) {
            Calib.COLLECTING -> Action.PAUSE
            Calib.SOLVING -> Action.WAIT
            Calib.PAUSED -> Action.RESUME
            Calib.REJECTED -> if (exhausted) Action.START_OVER else Action.ADD_VIEWS
            Calib.SAVED -> Action.START_AGAIN
            else -> Action.START
        }

    /** The main button's choices; every one but [WAIT] sends a command. */
    enum class Action { START, PAUSE, WAIT, RESUME, ADD_VIEWS, START_OVER, START_AGAIN }

    companion object {
        fun of(r: FrameResult) = CalibrationStatus(
            state = r[H.CALIB_STATE].toInt(),
            count = r[H.CALIB_COUNT].toInt(),
            target = r[H.CALIB_TARGET].toInt(),
            rejection = r[H.CALIB_REJECTION].toInt(),
            missingSides = r[H.CALIB_MISSING_SIDES].toInt(),
            exhausted = r.flag(H.CALIB_EXHAUSTED),
            sideViews = r[H.CALIB_SIDE_VIEWS].toIntOrZero().let { packed -> List(Calib.SIDES.size) { i -> packed shr (4 * i) and 0xF } },
            sideNeed = r[H.CALIB_SIDE_NEED].toIntOrZero(),
            missingCells = r[H.CALIB_CELLS_MISSING].toIntOrZero(),
            gridCols = r[H.CALIB_GRID].toIntOrZero() and 0xF,
            gridRows = r[H.CALIB_GRID].toIntOrZero() shr 4,
            moving = r.viewMoving,
            corners = r[H.N_CORNERS].toIntOrZero(),
            sharpCorners = r[H.CALIB_SHARP_CORNERS].toIntOrZero(),
        )

        /** Sharp corners a view needs (`calib::LiveCalibrator::min_corners`). */
        const val MIN_CORNERS = 8

        private fun Float.toIntOrZero() = if (isNaN()) 0 else toInt()
    }
}
