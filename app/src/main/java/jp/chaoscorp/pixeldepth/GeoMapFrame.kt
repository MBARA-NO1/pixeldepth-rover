package jp.chaoscorp.pixeldepth

import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * Latest usable /phone/geo_transform from the Pi (GeoTransform.msg): places the local map in ENU
 * with the GNSS position and heading.
 */
internal data class GeoMapFrame(
    val thetaDeg: Double, val thetaSigmaDeg: Double, val headingFromGnss: Boolean, val headingSource: String,
    val eastM: Double, val northM: Double, val positionSigmaM: Double, val rtk: String,
    val datumLat: Double, val datumLon: Double, val cameraLat: Double, val cameraLon: Double,
    val mapEpoch: Int, val receivedMonoMs: Long
) {
    private val c = cos(Math.toRadians(thetaDeg))
    private val s = sin(Math.toRadians(thetaDeg))

    fun east(xMeters: Float, forwardMeters: Float): Double = xMeters * c + forwardMeters * s + eastM
    fun north(xMeters: Float, forwardMeters: Float): Double = -xMeters * s + forwardMeters * c + northM

    /** True heading (0-360, clockwise from north) of a local yaw. */
    fun headingDeg(yawRad: Float): Double = ((thetaDeg + Math.toDegrees(yawRad.toDouble())) % 360.0 + 360.0) % 360.0

    val headingLabel: String get() = if (headingFromGnss) "GPS" else "仮:コンパス"
    val rtkLabel: String get() = when (rtk) { "fixed" -> "FIX"; "float" -> "FLOAT"; "single" -> "単独"; else -> "測位なし" }
}

/** Travelled GNSS track in ENU, for the map display. Main thread. */
internal class GeoTrail {
    private val points = ArrayDeque<DoubleArray>()
    private var datumLat = Double.NaN
    private var datumLon = Double.NaN

    fun add(frame: GeoMapFrame, east: Double, north: Double) {
        if (frame.datumLat != datumLat || frame.datumLon != datumLon) { // the Pi restarted with another origin
            points.clear(); datumLat = frame.datumLat; datumLon = frame.datumLon
        }
        if (!(frame.positionSigmaM <= MAX_SIGMA_M)) return
        val last = points.lastOrNull()
        if (last != null && hypot(east - last[0], north - last[1]) < MIN_STEP_M) return
        points.addLast(doubleArrayOf(east, north))
        if (points.size > MAX_POINTS) points.removeFirst()
    }

    fun clear() = points.clear()
    fun forEach(action: (Double, Double) -> Unit) { for (p in points) action(p[0], p[1]) }

    private companion object {
        const val MAX_SIGMA_M = 1.0 // like geo_mapper's max_hacc_m
        const val MIN_STEP_M = 0.10
        const val MAX_POINTS = 5000
    }
}
