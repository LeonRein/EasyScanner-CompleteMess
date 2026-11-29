package com.rawmechatronics.easyscanner

/**
 * A JUnit category for tests that fail until the code catches up with a
 * known deviation of docs/workflow.md, section 11. Such a test carries a
 * `// deviation: §11.N` comment above its `@Category(KnownDeviation::class)`.
 *
 * The normal unit test runs leave them out; `-PknownDeviations=true` runs
 * only them, and CI holds them as strict expected failures
 * (.github/scripts/known-deviations-junit.py): one that passes means the
 * deviation is fixed and its category goes.
 */
interface KnownDeviation
