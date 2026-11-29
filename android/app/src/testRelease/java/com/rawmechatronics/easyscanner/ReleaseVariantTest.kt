package com.rawmechatronics.easyscanner

import androidx.preference.Preference
import androidx.preference.PreferenceFragmentCompat
import androidx.preference.PreferenceGroup
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.experimental.categories.Category
import org.junit.runner.RunWith
import org.robolectric.Robolectric
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config

/**
 * The release build offers no development aid (docs/workflow.md, `P12`):
 * no recording, diagnostic, debug HUD, field tape or expert setting. It runs
 * on the release variant only (src/testRelease), in the CI's Full tier. That
 * the release APK contains none of their code, and so writes none of their
 * files, is checked on the APK itself (.github/scripts/release-has-no-dev-aids.sh).
 */
// spec: P12
// deviation: §11.8, §11.20
@Category(KnownDeviation::class)
@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34])
class ReleaseVariantTest {
    @Test
    fun theSettingsOfferNoDevelopmentAid() {
        val activity = Robolectric.buildActivity(SettingsActivity::class.java).setup().get()
        val fragment = activity.supportFragmentManager.fragments.filterIsInstance<PreferenceFragmentCompat>().single()
        val aids = everyPreference(fragment.preferenceScreen).filter { p ->
            listOfNotNull(p.key, p.title?.toString()).any(DEVELOPMENT_AID::containsMatchIn)
        }
        assertTrue(
            "the release build's settings offer development aids: ${aids.map { "${it.key} (${it.title})" }}",
            aids.isEmpty(),
        )
    }

    private fun everyPreference(group: PreferenceGroup): List<Preference> =
        (0 until group.preferenceCount).map(group::getPreference).flatMap { p ->
            listOf(p) + if (p is PreferenceGroup) everyPreference(p) else emptyList()
        }

    private companion object {
        /** What names a development aid, by its key or its title. */
        val DEVELOPMENT_AID = Regex("record|debug|diagnos|hud|field.?tape|expert|frame.?dump", RegexOption.IGNORE_CASE)
    }
}
