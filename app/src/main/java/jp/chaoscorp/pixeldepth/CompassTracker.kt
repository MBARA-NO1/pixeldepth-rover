package jp.chaoscorp.pixeldepth

import android.annotation.SuppressLint
import android.content.Context
import android.hardware.GeomagneticField
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.Location
import android.location.LocationManager
import android.os.Build
import android.os.Handler
import android.os.HandlerThread
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/** Compass state of the camera's line of sight, as sent in the Pi link `pose.compass` object. */
internal data class CompassReading(
    val magneticHeadingDeg: Float,
    /** Null when no recent location is known for the declination; the Pi then corrects with RTK. */
    val declinationDeg: Float?,
    val trueHeadingDeg: Float?,
    val accuracyDeg: Float?,
    /** Android SensorManager.SENSOR_STATUS_* (0..3). */
    val status: Int,
    val pitchDeg: Float
)

/**
 * Camera-heading compass for the Pi link, independent of [GeoEnvironmentRecorder].
 * Same definition as the recorder: heading of the camera's line of sight (device −Z), smoothed as a unit vector.
 * Declination uses the device's last known location if location permission was granted; it changes
 * slowly over kilometres, so an old fix is good enough.
 */
internal class CompassTracker(context: Context) {
    private val appContext = context.applicationContext
    private val sensorManager = appContext.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val locationManager = appContext.getSystemService(Context.LOCATION_SERVICE) as LocationManager
    private val rotationSensor: Sensor? = sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)
        ?: sensorManager.getDefaultSensor(Sensor.TYPE_GEOMAGNETIC_ROTATION_VECTOR)

    private var thread: HandlerThread? = null
    private val rotationMatrix = FloatArray(9)
    private var headSin = 0.0
    private var headCos = 0.0
    private var headInit = false

    @Volatile private var magneticHeadingDeg: Float? = null
    @Volatile private var accuracyDeg: Float? = null
    @Volatile private var pitchDeg: Float = 0f
    @Volatile private var status: Int = SensorManager.SENSOR_STATUS_UNRELIABLE
    @Volatile private var declinationDeg: Float? = null

    val available: Boolean get() = rotationSensor != null

    /** Main thread. [locationPermitted]: whether a last known location may be read for the declination. */
    fun start(locationPermitted: Boolean) {
        if (thread != null || rotationSensor == null) return
        val t = HandlerThread("compass-tracker").also { it.start() }
        thread = t
        headInit = false; magneticHeadingDeg = null; accuracyDeg = null
        sensorManager.registerListener(listener, rotationSensor, SensorManager.SENSOR_DELAY_GAME, Handler(t.looper))
        if (locationPermitted) declinationDeg = lastKnownLocation()?.let { declinationAt(it) }
    }

    fun stop() {
        val t = thread ?: return
        thread = null
        sensorManager.unregisterListener(listener)
        t.quitSafely()
    }

    /** Latest reading, or null if the compass has not produced a usable heading (or the camera points straight up/down). */
    fun reading(): CompassReading? {
        val mag = magneticHeadingDeg ?: return null
        val decl = declinationDeg
        return CompassReading(
            magneticHeadingDeg = mag, declinationDeg = decl,
            trueHeadingDeg = decl?.let { normalize360(mag + it) },
            accuracyDeg = accuracyDeg, status = status, pitchDeg = pitchDeg
        )
    }

    @SuppressLint("MissingPermission")
    private fun lastKnownLocation(): Location? {
        val providers = ArrayList<String>()
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) providers.add(LocationManager.FUSED_PROVIDER)
        providers.add(LocationManager.GPS_PROVIDER); providers.add(LocationManager.NETWORK_PROVIDER)
        return providers.mapNotNull { p ->
            try { locationManager.getLastKnownLocation(p) } catch (_: Exception) { null }
        }.maxByOrNull { it.time }
    }

    private fun declinationAt(loc: Location): Float =
        GeomagneticField(loc.latitude.toFloat(), loc.longitude.toFloat(), loc.altitude.toFloat(), System.currentTimeMillis()).declination

    private val listener = object : SensorEventListener {
        override fun onSensorChanged(event: SensorEvent) {
            SensorManager.getRotationMatrixFromVector(rotationMatrix, event.values)
            // World frame is East-North-Up; camera looks along device −Z: d = R·(0,0,−1).
            val east = -rotationMatrix[2].toDouble(); val north = -rotationMatrix[5].toDouble(); val up = -rotationMatrix[8].toDouble()
            val horiz = hypot(east, north)
            pitchDeg = Math.toDegrees(atan2(up, horiz)).toFloat()
            if (horiz < 0.3) { magneticHeadingDeg = null; return } // camera nearly vertical: heading undefined
            val h = atan2(east, north)
            if (!headInit) { headSin = sin(h); headCos = cos(h); headInit = true }
            else { headSin += HEADING_ALPHA * (sin(h) - headSin); headCos += HEADING_ALPHA * (cos(h) - headCos) }
            magneticHeadingDeg = normalize360(Math.toDegrees(atan2(headSin, headCos)).toFloat())
            if (event.values.size >= 5 && event.values[4] >= 0f) accuracyDeg = Math.toDegrees(event.values[4].toDouble()).toFloat()
        }
        override fun onAccuracyChanged(sensor: Sensor, accuracy: Int) { status = accuracy }
    }

    companion object {
        /** Per-sample EMA weight at SENSOR_DELAY_GAME (~50 Hz): about 0.4 s time constant. */
        private const val HEADING_ALPHA = 0.05
        private fun normalize360(deg: Float): Float { var v = deg % 360f; if (v < 0f) v += 360f; return v }
    }
}
