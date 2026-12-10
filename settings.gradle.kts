pluginManagement {
    repositories {
        google()
        mavenCentral()
        gradlePluginPortal()
        // jros2 (ROS 2 for Java/Android) and its message generator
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
rootProject.name = "PixelDepthEstimator"
include(":app", ":rosmsgs")
