import java.util.Properties

plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

/** One version for both the packaged runtime and the headers/libs Rust links against. */
val opencvVersion = "4.14.0"
val ndkVersionPinned = "28.2.13676358"
/** Android API level the Rust core is compiled for (= minSdk). */
val rustApi = 29

val rustAbis = (findProperty("easyscanner.abis") as String? ?: "arm64-v8a")
    .split(",").map { it.trim() }.filter { it.isNotEmpty() }
/**
 * The Rust core's cargo features per build type. The development aids
 * (Record sessions: calibration.jsonl, recording.jsonl, frame dumps; the
 * field tape, docs/field-tape.md) exist only in the debug build
 * (docs/workflow.md, P12): the release core is built without them.
 */
val rustVariants = mapOf(
    "debug" to listOf("recording", "expert", "field-tape"),
    "release" to emptyList(),
)
val abiTriples = mapOf(
    "arm64-v8a" to "aarch64-linux-android",
    "x86_64" to "x86_64-linux-android",
)

val localProps = Properties().apply {
    rootProject.file("local.properties").takeIf { it.exists() }?.inputStream()?.use { load(it) }
}

/** Whether the unit tests include the panels rendered by Robolectric (PanelLayoutTest). */
val renderedPanels = providers.gradleProperty("renderedPanels").map(String::toBoolean).getOrElse(true)

/**
 * Whether the unit tests are the known deviations (docs/workflow.md, section
 * 11; the `KnownDeviation` category) instead of the others.
 */
val knownDeviations = providers.gradleProperty("knownDeviations").map(String::toBoolean).getOrElse(false)

/**
 * The Android runtimes of the Robolectric layout tests, one per line of
 * robolectric-sdks.txt: the SDK they run on (34, see PanelLayoutTest) and
 * Robolectric's newest, which it reads the app's resources with. One
 * configuration each: in one, Gradle would keep only the higher version of
 * the same module.
 */
val robolectricSdks = file("robolectric-sdks.txt").readLines().map(String::trim).filter { it.isNotEmpty() && !it.startsWith("#") }
val robolectricRuntimes = robolectricSdks.map { sdk ->
    configurations.create("robolectricRuntime$sdk".filter(Char::isLetterOrDigit)) {
        isTransitive = false
        dependencies.add(project.dependencies.create("org.robolectric:android-all-instrumented:$sdk"))
    }
}

/**
 * Where the runtimes are kept: the build directory, or -ProbolectricRuntimeDir
 * (the CI keeps them in a cache of its own: Maven Central answers repeated
 * downloads with HTTP 429). A directory that holds them all is used as it is.
 */
val robolectricRuntimeDir: File =
    providers.gradleProperty("robolectricRuntimeDir").map { file(it) }.getOrElse(layout.buildDirectory.dir("robolectric-runtime").get().asFile)
val collectRobolectricRuntime by tasks.registering(Copy::class) {
    from(robolectricRuntimes)
    into(robolectricRuntimeDir)
    onlyIf("a runtime is missing") {
        robolectricSdks.any { !robolectricRuntimeDir.resolve("android-all-instrumented-$it.jar").isFile }
    }
}

android {
    namespace = "com.rawmechatronics.easyscanner"
    compileSdk = 36
    // Pinned so AGP does not download its own default build-tools version.
    buildToolsVersion = "36.1.0"
    ndkVersion = ndkVersionPinned

    defaultConfig {
        applicationId = "com.rawmechatronics.easyscanner"
        minSdk = rustApi
        targetSdk = 36
        versionCode = 5
        versionName = "0.3.1"
        ndk { abiFilters += rustAbis }
    }

    signingConfigs {
        // One debug key for every machine and CI run (android/debug.keystore),
        // so a newer build installs over an older one instead of needing an
        // uninstall, which would wipe the calibrations and scans in the app's
        // storage. A debug key cannot publish anything; it is not a secret.
        getByName("debug") {
            storeFile = rootProject.file("debug.keystore")
            storePassword = "android"
            keyAlias = "androiddebugkey"
            keyPassword = "android"
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            // installable for on-device performance runs without a release key
            signingConfig = signingConfigs.getByName("debug")
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    kotlinOptions {
        jvmTarget = "17"
    }

    buildFeatures {
        viewBinding = true
    }

    testOptions {
        // the layout tests inflate the real screens with their resources
        unitTests.isIncludeAndroidResources = true
        unitTests.all {
            // the CI's fast tier leaves out the rendered panels (docs/workflow.md,
            // section 10): -PrenderedPanels=false
            if (!renderedPanels) it.exclude("**/*PanelLayoutTest*")
            it.useJUnit {
                val category = "com.rawmechatronics.easyscanner.KnownDeviation"
                if (knownDeviations) includeCategories(category) else excludeCategories(category)
            }
            // Robolectric's Android runtime comes from Gradle's cache, not from a
            // download of its own in every test worker (Maven Central answers
            // those parallel fetches with HTTP 429)
            it.dependsOn(collectRobolectricRuntime)
            it.systemProperty("robolectric.offline", "true")
            it.systemProperty("robolectric.dependency.dir", robolectricRuntimeDir.absolutePath)
            // the user journey (journey/UserJourneyTest) runs the core and the simulated
            // phone from a host build of the core with the sim feature, when given one
            (findProperty("easyscanner.journeyLib") as String?)?.let { lib ->
                it.systemProperty("easyscanner.journey", "true")
                it.systemProperty("easyscanner.journeyStrict", (findProperty("easyscanner.journeyStrict") ?: "false").toString())
                it.systemProperty("java.library.path", file(lib).absolutePath)
                // a journey simulates minutes of camera frames
                it.maxHeapSize = "3g"
            }
            // a failure's whole message and cause in the CI log, not only its type
            it.testLogging {
                events("failed")
                exceptionFormat = org.gradle.api.tasks.testing.logging.TestExceptionFormat.FULL
            }
        }
    }

    // each build type packages its own core: only debug has the development recordings
    rustVariants.keys.forEach { variant ->
        sourceSets[variant].jniLibs.srcDir(layout.buildDirectory.dir("rustJniLibs/$variant"))
    }
}

/** The OpenCV AAR itself, for the headers and per-ABI .so the Rust core links to. */
val opencvAar: Configuration by configurations.creating

dependencies {
    implementation("org.opencv:opencv:$opencvVersion")
    opencvAar("org.opencv:opencv:$opencvVersion@aar")

    implementation("androidx.core:core-ktx:1.13.1")
    implementation("androidx.appcompat:appcompat:1.7.0")
    implementation("com.google.android.material:material:1.12.0")
    implementation("androidx.constraintlayout:constraintlayout:2.2.0")
    implementation("androidx.lifecycle:lifecycle-runtime-ktx:2.8.7")
    implementation("androidx.preference:preference-ktx:1.2.1")

    testImplementation("junit:junit:4.13.2")
    // the panel layout tests (PanelLayoutTest): real layouts, measured and drawn on the JVM
    testImplementation("org.robolectric:robolectric:4.14.1")
}

// ── Rust core (../core) ─────────────────────────────────────────────────────
// cargo builds libeasyscanner_core.so per ABI against OpenCV's prefab headers
// and libopencv_java4.so; the opencv crate generates its bindings with
// libclang at build time (see README → Toolchain).

val coreDir = rootProject.file("core")
val opencvPrefab = layout.buildDirectory.dir("opencv-prefab")

val extractOpenCvPrefab by tasks.registering(Copy::class) {
    from({ zipTree(opencvAar.singleFile) }) {
        include("prefab/modules/opencv_java4/**")
        eachFile { path = path.removePrefix("prefab/modules/opencv_java4/") }
        includeEmptyDirs = false
    }
    into(opencvPrefab)
}

fun hostTag(): String {
    val os = System.getProperty("os.name").lowercase()
    return when {
        os.contains("win") -> "windows-x86_64"
        os.contains("mac") -> "darwin-x86_64"
        else -> "linux-x86_64"
    }
}

/** Where cargo builds the core for one build type: features differ, so the outputs must not share a directory. */
fun rustTargetDir(variant: String) = coreDir.resolve("target/app-$variant")

fun cargoTask(variant: String, abi: String): TaskProvider<Exec> {
    val triple = abiTriples[abi] ?: error("no Rust target for ABI $abi")
    val features = rustVariants.getValue(variant)
    return tasks.register<Exec>("cargoBuild-$variant-$abi") {
        group = "rust"
        description = "Build the Rust core for $abi, $variant build"
        dependsOn(extractOpenCvPrefab)
        workingDir = coreDir
        inputs.files(fileTree(coreDir) {
            include("**/*.rs", "**/Cargo.toml", "Cargo.lock")
            exclude("target/**")
        })
        inputs.property("opencv", opencvVersion)
        inputs.property("features", features)
        outputs.file(rustTargetDir(variant).resolve("$triple/release/libeasyscanner_core.so"))
        val featureArgs = if (features.isEmpty()) emptyList() else listOf("--features", features.joinToString(","))
        commandLine(
            listOf("cargo", "build", "--release", "--target", triple, "-p", "easyscanner-core") +
                listOf("--target-dir", rustTargetDir(variant).absolutePath) + featureArgs,
        )
        doFirst {
            val ndk = androidComponents.sdkComponents.ndkDirectory.get().asFile
            val tc = ndk.resolve("toolchains/llvm/prebuilt/${hostTag()}")
            val win = hostTag().startsWith("windows")
            val exe = if (win) ".exe" else ""
            val clangTarget = "$triple$rustApi"
            val libclang = localProps.getProperty("libclang.dir") ?: System.getenv("LIBCLANG_PATH")
                ?: throw GradleException(
                    "libclang not found: set libclang.dir in local.properties or LIBCLANG_PATH (README → Toolchain)"
                )
            val prefab = opencvPrefab.get().asFile
            val envTriple = triple.replace('-', '_')
            val cargoTriple = envTriple.uppercase()
            // forward slashes: OPENCV_CLANG_ARGS is shell-split, backslashes would be escapes
            fun p(f: File) = f.absolutePath.replace('\\', '/')
            environment("CC_$envTriple", p(tc.resolve("bin/clang$exe")))
            environment("CXX_$envTriple", p(tc.resolve("bin/clang++$exe")))
            environment("AR_$envTriple", p(tc.resolve("bin/llvm-ar$exe")))
            environment("CFLAGS_$envTriple", "--target=$clangTarget")
            environment("CXXFLAGS_$envTriple", "--target=$clangTarget")
            environment("CARGO_TARGET_${cargoTriple}_LINKER", p(tc.resolve("bin/clang$exe")))
            environment("CARGO_TARGET_${cargoTriple}_RUSTFLAGS", "-C link-arg=--target=$clangTarget")
            // the binding generator asks this compiler for its system include
            // order; the NDK's target wrapper reports the Android one
            environment("CLANG_PATH", p(tc.resolve(if (win) "bin/$clangTarget-clang++.cmd" else "bin/$clangTarget-clang++")))
            environment("LIBCLANG_PATH", libclang)
            environment("OPENCV_INCLUDE_PATHS", p(prefab.resolve("include")))
            environment("OPENCV_LINK_PATHS", p(prefab.resolve("libs/android.$abi")))
            environment("OPENCV_LINK_LIBS", "opencv_java4")
            environment("OPENCV_DISABLE_PROBES", "pkg_config,cmake,vcpkg_cmake,vcpkg")
            environment(
                "OPENCV_CLANG_ARGS",
                "--target=$clangTarget --sysroot=${p(tc.resolve("sysroot"))} -resource-dir ${p(tc.resolve("lib/clang").listFiles()!!.first())}",
            )
        }
    }
}

rustVariants.keys.forEach { variant ->
    val name = variant.replaceFirstChar { it.uppercase() }
    val builds = rustAbis.map { abi -> cargoTask(variant, abi) }
    val copy = tasks.register<Copy>("copyRustLibs$name") {
        dependsOn(builds)
        rustAbis.forEach { abi ->
            from(rustTargetDir(variant).resolve("${abiTriples.getValue(abi)}/release/libeasyscanner_core.so")) { into(abi) }
        }
        into(layout.buildDirectory.dir("rustJniLibs/$variant"))
    }
    // AGP creates pre<Variant>Build once the variants exist
    tasks.matching { it.name == "pre${name}Build" }.configureEach { dependsOn(copy) }
}
