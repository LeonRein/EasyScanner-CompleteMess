package com.rawmechatronics.easyscanner.journey

import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * The guided flow as a person goes through it (see [Journey]), on a Pixel
 * 10 Pro's screen. It needs the core built for the host with the `sim`
 * feature, so it runs only when asked for:
 *
 *     ./gradlew testDebugUnitTest --tests '*UserJourneyTest*' -Peasyscanner.journeyLib=<dir of libeasyscanner_core.so>
 *
 * (CI: the "User journey" job). Its pictures, video frames, timeline and
 * report land in `app/build/journey/`. It fails on any blocking finding.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
@Config(sdk = [34], qualifiers = "w410dp-h838dp-port-xxhdpi", application = JourneyApp::class)
class UserJourneyTest {

    @Before
    fun simulationBuilt() = assumeTrue(
        "the user journey needs -Peasyscanner.journeyLib (the core built with the sim feature)",
        System.getProperty("easyscanner.journey") == "true",
    )

    @Test
    fun aCarefulPersonGetsThroughTheCalibration() = journey(SimCamera.Scenario("careful"))

    @Test
    fun aShakyPersonInDimLightGetsThroughTheCalibration() =
        journey(SimCamera.Scenario("shaky-dim", person = "shaky", exposureS = 0.033, light = "dim", seed = 8))

    private fun journey(s: SimCamera.Scenario) {
        val o = Journey(RuntimeEnvironment.getApplication() as JourneyApp, s, LIMIT_S).run()
        val blocking = o.findings.filter { it.blocking }
        println(o.dir.resolve("report.md").readText())
        assertTrue("${s.name}: ${blocking.size} blocking findings, see ${o.dir}/report.md:\n" + blocking.joinToString("\n") { it.text }, blocking.isEmpty())
    }

    private companion object {
        /** Long enough for a slow but successful calibration (s). */
        const val LIMIT_S = 420.0
    }
}
