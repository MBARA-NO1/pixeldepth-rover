// Generates Java classes for pi/ros2_ws/src/phone_interfaces with the jros2 generator.
// Only generates sources; :app compiles them together with jros2-android.
import us.ihmc.jros2.generator.jros2GenTask

plugins {
    id("java")
    id("us.ihmc.jros2.generator")
}

val generatedDir = layout.buildDirectory.dir("generated/jros2").get().asFile

tasks.register<jros2GenTask>("generatePhoneInterfaces") {
    packagePaths = listOf(rootDir.resolve("../../pi/ros2_ws/src/phone_interfaces").canonicalPath)
    outputDir = generatedDir.absolutePath
}
