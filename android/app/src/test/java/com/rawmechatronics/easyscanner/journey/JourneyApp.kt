package com.rawmechatronics.easyscanner.journey

import android.app.Application
import com.rawmechatronics.easyscanner.CameraSource
import com.rawmechatronics.easyscanner.CameraSourceProvider

/**
 * The application of the user-journey harness: the scanner screen gets the
 * simulated phone of [scenario] as its camera.
 */
class JourneyApp : Application(), CameraSourceProvider {
    internal var scenario: SimCamera.Scenario? = null

    /** The camera the screen opened, once it did. */
    internal var camera: SimCamera? = null
        private set

    override fun cameraSource(callbacks: CameraSource.Callbacks): CameraSource {
        val s = checkNotNull(scenario) { "no journey scenario set before the screen opened" }
        return SimCamera(callbacks, s).also { camera = it }
    }
}
