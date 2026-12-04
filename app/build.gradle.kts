plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

android {
    namespace = "jp.chaoscorp.pixeldepth"
    compileSdk = 35

    defaultConfig {
        applicationId = "jp.chaoscorp.pixeldepth"
        minSdk = 24
        targetSdk = 35
        versionCode = 1
        versionName = "0.2.0"
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
    kotlinOptions {
        jvmTarget = "17"
    }
}

dependencies {
    implementation("com.google.ar:core:1.57.0")
    implementation("androidx.core:core-ktx:1.15.0")
    // OpenCV 5 Java bindings with ArUco-capable objdetect module. Pixel (arm64-v8a) supported.
    implementation("dev.ffmpegkit-maintained:opencv-contrib-android:5.0.0")
    // WebSocket link to the Raspberry Pi (PHONE_PI_INTERFACE.md).
    implementation("com.squareup.okhttp3:okhttp:4.12.0")
}
