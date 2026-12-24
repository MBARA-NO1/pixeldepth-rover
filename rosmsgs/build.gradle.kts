// Java classes for the ROS 2 messages of pi/ros2_ws/src/phone_interfaces (jros2 generator).
// Only generates sources; :app compiles them together with jros2-android.
import us.ihmc.jros2.generator.jros2GenTask

plugins {
    id("java")
    id("us.ihmc.jros2.generator")
}

val interfaces = rootDir.resolve("pi/ros2_ws/src/phone_interfaces")
val generatedDir = layout.buildDirectory.dir("generated/jros2").get().asFile

tasks.register<jros2GenTask>("generatePhoneInterfaces") {
    packagePaths = listOf(interfaces.absolutePath)
    outputDir = generatedDir.absolutePath
    doFirst { generatedDir.deleteRecursively() } // no stale classes for removed messages
    inputs.dir(interfaces.resolve("msg"))
    outputs.dir(generatedDir)
}
