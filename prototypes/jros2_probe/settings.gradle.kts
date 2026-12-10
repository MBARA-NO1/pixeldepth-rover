// Standalone prototype: checks that jros2 (ROS 2 for Java, Fast-DDS) can talk from the
// Pixel 6a to the Pi's ROS 2 Jazzy. The main app (../../app) is not touched.
pluginManagement {
    repositories {
        google()
        mavenCentral()
        gradlePluginPortal()
        maven { url = uri("https://robotlabfiles.ihmc.us/repository/") }
    }
}
dependencyResolutionManagement {
    repositoriesMode.set(RepositoriesMode.FAIL_ON_PROJECT_REPOS)
    repositories {
        google()
        mavenCentral()
        maven { url = uri("https://robotlabfiles.ihmc.us/repository/") }
    }
}
rootProject.name = "jros2_probe"
include(":app", ":msgs")
