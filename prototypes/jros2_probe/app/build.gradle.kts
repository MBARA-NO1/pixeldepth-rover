plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

android {
    namespace = "jp.chaoscorp.jros2probe"
    compileSdk = 35

    defaultConfig {
        applicationId = "jp.chaoscorp.jros2probe"
        minSdk = 26
        targetSdk = 35
        versionCode = 1
        versionName = "0.1.0"
        ndk { abiFilters += "arm64-v8a" }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
        isCoreLibraryDesugaringEnabled = true
    }
    kotlinOptions { jvmTarget = "17" }

    packaging {
        resources {
            excludes += "/META-INF/LICENSE.md"
            excludes += "/META-INF/NOTICE.md"
        }
    }

    sourceSets["main"].java.srcDir(project(":msgs").layout.buildDirectory.dir("generated/jros2"))
}

tasks.named("preBuild") { dependsOn(":msgs:generatePhoneInterfaces") }

dependencies {
    coreLibraryDesugaring("com.android.tools:desugar_jdk_libs:2.1.4")
    implementation("us.ihmc:jros2-android:1.5.1")
}
