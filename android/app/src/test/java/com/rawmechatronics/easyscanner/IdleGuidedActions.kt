package com.rawmechatronics.easyscanner

import android.net.Uri

/** Guided actions that do nothing: for panel tests that only read what a panel shows. */
internal object IdleGuidedActions : GuidedActions {
    override fun openStep(step: Step) = Unit
    override fun confirmBoard() = Unit
    override fun chooseBoard() = Unit
    override fun lockFocus(diopters: Float) = Unit
    override fun keepFocusLock() = Unit
    override fun unlockFocus(confirm: Boolean) = Unit
    override fun calibration(cmd: Cmd) = Unit
    override fun togglePlane() = Unit
    override fun forcePlane() = Unit
    override fun toggleScan() = Unit
    override fun finishScan() = Unit
    override fun discardScan() = Unit
    override fun snapPhoto() = Unit
    override fun newScan() = Unit
    override fun sharePly(uri: Uri) = Unit
    override fun next() = Unit
}
