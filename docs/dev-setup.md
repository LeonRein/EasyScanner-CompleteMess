# Local Android setup (Arch Linux)

Everything comes from pacman/the AUR, so the SDK lives in `/opt/android-sdk`
and is updated with the rest of the system.

```sh
sudo pacman -S --needed jdk17-openjdk android-udev
paru -S --needed android-sdk-cmdline-tools-latest android-sdk-platform-tools \
  android-platform-36 android-ndk-28 android-sdk-build-tools
# optional, for the emulator
paru -S --needed android-emulator android-google-apis-x86-64-system-image
rustup target add aarch64-linux-android
```

`android-ndk-28` is r28c (28.2.13676358, the version `app/build.gradle.kts`
pins); it installs to `/opt/android-ndk` and links it as
`/opt/android-sdk/ndk-bundle`, where AGP finds it. `android-udev` lets adb
reach a phone over USB without root (replug it once after installing).

`android/local.properties` (git-ignored):

```properties
sdk.dir=/opt/android-sdk
libclang.dir=/usr/lib
```

`libclang.dir` points the opencv crate at the system clang (`clang` package).

## Build and install

The system's default Java may be older than 17, so pass `JAVA_HOME` for the build:

```sh
cd android
JAVA_HOME=/usr/lib/jvm/java-17-openjdk ./gradlew assembleDebug
adb install -r app/build/outputs/apk/debug/app-debug.apk
adb logcat --pid=$(adb shell pidof com.rawmechatronics.easyscanner)
```

## Emulator

The SDK under `/opt` is read-only; AVDs live in `~/.android/avd`.

```sh
avdmanager create avd -n easyscanner-api36 \
  -k "system-images;android-36;google_apis;x86_64" -d pixel_9_pro
emulator -avd easyscanner-api36 -no-snapshot-save
```

The x86_64 image runs the arm64-v8a APK through its ARM translation, so the
debug APK installs unchanged. There is no camera, so the emulator is for UI
work; scanning needs a real phone.
