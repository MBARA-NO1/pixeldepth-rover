package jp.chaoscorp.pixeldepth

import android.annotation.SuppressLint
import android.content.Context
import android.hardware.GeomagneticField
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.HandlerThread
import android.os.SystemClock
import android.util.Log
import java.io.BufferedWriter
import java.io.File
import java.util.Locale
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt

/** Files written by one GPS/compass environment log. */
internal data class GeoRecordingFiles(val track: File, val obstacles: File, val geoJson: File) {
    fun all(): List<File> = listOf(track, obstacles, geoJson)
}

/**
 * Optional GPS + compass environment log, toggled independently of the ARCore recording.
 *
 * - GPS: LocationManager GPS_PROVIDER (no Play Services dependency), 1 Hz.
 * - Compass: TYPE_ROTATION_VECTOR. The heading is that of the *camera's line of sight* (device −Z),
 *   not the top edge of the phone, so it is correct for a vertically mounted phone. Magnetic north is
 *   converted to true north with the WMM declination at the current GPS fix.
 * - Ground obstacles from the occupancy map are geo-referenced: map yaw (ARCore VIO, smooth) is tied to
 *   true north by a slowly averaged compass offset, then each obstacle centroid is projected from the
 *   GPS fix. Absolute accuracy is bounded by the GPS horizontal accuracy (typically several metres).
 *
 * All sensor callbacks and file writes run on one private HandlerThread. Public methods are thread-safe.
 */
internal class GeoEnvironmentRecorder(context: Context) {
    private val appContext = context.applicationContext
    private val sensorManager = appContext.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val locationManager = appContext.getSystemService(Context.LOCATION_SERVICE) as LocationManager
    private val rotationSensor: Sensor? = sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)
        ?: sensorManager.getDefaultSensor(Sensor.TYPE_GEOMAGNETIC_ROTATION_VECTOR)

    private var thread: HandlerThread? = null
    private var handler: Handler? = null
    @Volatile var isActive: Boolean = false
        private set

    // --- Latest state (written on the worker thread, read by the UI) ---
    @Volatile private var location: Location? = null
    @Volatile private var gpsStatus: String = "GPS待機"
    @Volatile private var activeProviders: String = ""
    @Volatile private var satellitesUsed: Int = -1
    @Volatile private var satellitesVisible: Int = -1
    @Volatile private var magneticHeadingDeg: Float? = null
    @Volatile private var headingAccuracyDeg: Float? = null
    @Volatile private var compassStatus: Int = SensorManager.SENSOR_STATUS_UNRELIABLE
    @Volatile private var cameraPitchDeg: Float? = null
    @Volatile private var headingUndefined = false
    /** Circular EMA of (true heading − VIO yaw), as a unit vector. */
    @Volatile private var offsetSin = 0.0
    @Volatile private var offsetCos = 0.0
    @Volatile private var offsetSamples = 0
    @Volatile private var latestMetrics: DistanceMetrics? = null

    // Heading smoothing (unit vector EMA, avoids the 359°→0° wrap problem).
    private var headSin = 0.0
    private var headCos = 0.0
    private var headInit = false
    private val rotationMatrix = FloatArray(9)

    private var files: GeoRecordingFiles? = null
    private var trackWriter: BufferedWriter? = null
    private var obstacleWriter: BufferedWriter? = null
    private val trackPoints = ArrayList<DoubleArray>()          // lon, lat
    private val obstacleClusters = ArrayList<ObstacleCluster>()
    private var rowsSinceFlush = 0

    private class ObstacleCluster(var lat: Double, var lon: Double, var maxHeight: Float, var maxWidth: Float, var count: Int, var lastMs: Long)

    val compassAvailable: Boolean get() = rotationSensor != null

    /** Starts logging. Location updates are requested only if [locationPermitted]. Main thread. */
    @SuppressLint("MissingPermission")
    fun start(target: GeoRecordingFiles, locationPermitted: Boolean) {
        if (isActive) return
        val t = HandlerThread("geo-recorder").also { it.start() }
        val h = Handler(t.looper)
        thread = t; handler = h
        isActive = true
        location = null; satellitesUsed = -1; satellitesVisible = -1; activeProviders = ""
        magneticHeadingDeg = null; headingAccuracyDeg = null; cameraPitchDeg = null
        offsetSin = 0.0; offsetCos = 0.0; offsetSamples = 0; headInit = false
        h.post {
            try {
                files = target
                target.track.parentFile?.mkdirs()
                trackWriter = target.track.bufferedWriter().apply {
                    write("utc_ms,elapsed_ms,lat,lon,alt_m,h_acc_m,v_acc_m,speed_mps,gps_bearing_deg,fix_age_ms," +
                        "camera_heading_mag_deg,declination_deg,camera_heading_true_deg,heading_acc_deg,compass_status,camera_pitch_deg," +
                        "vio_tracking,vio_x_m,vio_forward_m,vio_yaw_deg,map_to_true_offset_deg,offset_samples," +
                        "left_m,center_m,right_m,final_distance_m,ground_obstacles,floor_height_m,provider,satellites_used,satellites_visible\n")
                }
                obstacleWriter = target.obstacles.bufferedWriter().apply {
                    write("utc_ms,obstacle_id,distance_m,relative_bearing_deg,true_bearing_deg,centroid_range_m,lat,lon,gps_h_acc_m," +
                        "height_m,width_m,length_m,cells,map_x_m,map_forward_m\n")
                }
                trackPoints.clear(); obstacleClusters.clear(); rowsSinceFlush = 0
            } catch (e: Exception) {
                Log.e(TAG, "geo log open failed", e)
                gpsStatus = "記録ファイル作成失敗: ${e.javaClass.simpleName}"
            }
            rotationSensor?.let { sensorManager.registerListener(sensorListener, it, SensorManager.SENSOR_DELAY_UI, h) }
            if (!locationPermitted) {
                gpsStatus = "位置権限なし (コンパスのみ記録)"
            } else {
                // GPS alone gets no fix indoors, so also subscribe to the fused provider (GPS + Wi-Fi + cell,
                // API 31+) or, on older devices, the network provider. The best recent fix wins (onLocation).
                val providers = ArrayList<String>()
                providers.add(LocationManager.GPS_PROVIDER)
                if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) providers.add(LocationManager.FUSED_PROVIDER)
                else providers.add(LocationManager.NETWORK_PROVIDER)
                val started = ArrayList<String>()
                for (p in providers) {
                    try {
                        if (!locationManager.allProviders.contains(p) || !locationManager.isProviderEnabled(p)) continue
                        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
                            // The legacy overload is treated as BALANCED by the fused provider, which then
                            // rarely refreshes indoors. Ask explicitly for high accuracy at 1 Hz.
                            val request = android.location.LocationRequest.Builder(1000L)
                                .setQuality(android.location.LocationRequest.QUALITY_HIGH_ACCURACY)
                                .setMinUpdateIntervalMillis(500L)
                                .build()
                            locationManager.requestLocationUpdates(p, request, { r -> h.post(r) }, locationListener)
                        } else {
                            locationManager.requestLocationUpdates(p, 1000L, 0f, locationListener, t.looper)
                        }
                        started.add(p)
                        // Show the device's last known position at once; it is flagged as stale by its age.
                        locationManager.getLastKnownLocation(p)?.let { onLocation(it) }
                    } catch (e: Exception) {
                        Log.w(TAG, "location provider $p failed", e)
                    }
                }
                try {
                    if (started.contains(LocationManager.GPS_PROVIDER)) locationManager.registerGnssStatusCallback(gnssCallback, h)
                } catch (e: Exception) {
                    Log.w(TAG, "GNSS status callback failed", e)
                }
                activeProviders = started.joinToString("+")
                gpsStatus = if (started.isEmpty()) "端末の位置情報がOFF (設定→位置情報をON)" else "測位中… ($activeProviders)"
            }
            h.postDelayed(tick, TICK_MS)
        }
    }

    /** Stops logging, finishes the files and returns them via [onDone] on the worker thread. Main thread. */
    fun stop(onDone: (GeoRecordingFiles?) -> Unit) {
        if (!isActive) { onDone(null); return }
        isActive = false
        val h = handler ?: run { onDone(null); return }
        val t = thread
        thread = null; handler = null
        h.removeCallbacks(tick)
        h.post {
            sensorManager.unregisterListener(sensorListener)
            try { locationManager.removeUpdates(locationListener) } catch (_: Exception) {}
            try { locationManager.unregisterGnssStatusCallback(gnssCallback) } catch (_: Exception) {}
            val done = files
            try {
                trackWriter?.close(); obstacleWriter?.close()
                done?.let { writeGeoJson(it.geoJson) }
            } catch (e: Exception) {
                Log.e(TAG, "geo log close failed", e)
            }
            trackWriter = null; obstacleWriter = null; files = null
            onDone(done)
            t?.quitSafely()
        }
    }

    /** Latest ARCore/map state; called from the UI thread at the metrics rate. */
    fun submitMetrics(metrics: DistanceMetrics) {
        if (!isActive) return
        latestMetrics = metrics
        // Tie the VIO map yaw to true north. VIO is smooth but has an arbitrary origin; the compass is
        // absolute but noisy, so the offset between them is averaged slowly.
        val pose = metrics.localPose ?: return
        val trueHeading = trueHeadingDeg() ?: return
        if (compassStatus < SensorManager.SENSOR_STATUS_ACCURACY_MEDIUM) return
        val vioYawDeg = Math.toDegrees(pose.yawRad.toDouble())
        val off = Math.toRadians(trueHeading - vioYawDeg)
        val alpha = if (offsetSamples < 20) 1.0 / (offsetSamples + 1) else OFFSET_ALPHA
        offsetSin += alpha * (sin(off) - offsetSin)
        offsetCos += alpha * (cos(off) - offsetCos)
        offsetSamples++
    }

    /** One-line status for the UI. */
    fun statusLine(): String {
        if (!isActive) return "GPS/コンパス記録: OFF"
        val loc = location
        val sats = if (satellitesVisible >= 0) " 衛星$satellitesUsed/$satellitesVisible" else ""
        val gps = if (loc != null) {
            val age = ageMs(loc)
            val src = when (loc.provider) { LocationManager.GPS_PROVIDER -> "GPS"; "fused" -> "統合"; LocationManager.NETWORK_PROVIDER -> "NW"; else -> loc.provider ?: "?" }
            val freshness = if (age > STALE_FIX_MS) String.format(Locale.JAPAN, " 前回位置%s", formatAge(age)) else ""
            String.format(Locale.JAPAN, "緯度 %.6f 経度 %.6f ±%.0fm [%s%s]%s", loc.latitude, loc.longitude, loc.accuracy, src, freshness, sats)
        } else gpsStatus + sats
        val heading = trueHeadingDeg()?.let { String.format(Locale.JAPAN, "方位 %.0f°(真北)", it) }
            ?: magneticHeadingDeg?.let { String.format(Locale.JAPAN, "方位 %.0f°(磁北)", it) }
            ?: if (!compassAvailable) "コンパスなし" else if (headingUndefined) "方位 算出不可(カメラが真上/真下向き)" else "方位 取得中"
        val quality = when (compassStatus) {
            SensorManager.SENSOR_STATUS_ACCURACY_HIGH -> "高"
            SensorManager.SENSOR_STATUS_ACCURACY_MEDIUM -> "中"
            SensorManager.SENSOR_STATUS_ACCURACY_LOW -> "低·8の字補正推奨"
            else -> "不安定·8の字補正推奨"
        }
        return "● GPS/コンパス記録中 · $gps · $heading 精度$quality"
    }

    private fun declinationDeg(): Float? {
        val loc = location ?: return null
        return GeomagneticField(loc.latitude.toFloat(), loc.longitude.toFloat(), loc.altitude.toFloat(), System.currentTimeMillis()).declination
    }

    private fun trueHeadingDeg(): Double? {
        val mag = magneticHeadingDeg ?: return null
        val decl = declinationDeg() ?: return null
        return normalize360(mag + decl.toDouble())
    }

    /** Camera true heading from VIO yaw + averaged offset (smoother than the raw compass). */
    private fun cameraTrueHeadingFromVio(yawRad: Float): Double? {
        if (offsetSamples < MIN_OFFSET_SAMPLES) return null
        val off = Math.toDegrees(atan2(offsetSin, offsetCos))
        return normalize360(Math.toDegrees(yawRad.toDouble()) + off)
    }

    private val sensorListener = object : SensorEventListener {
        override fun onSensorChanged(event: SensorEvent) {
            SensorManager.getRotationMatrixFromVector(rotationMatrix, event.values)
            // World frame is East-North-Up; camera looks along device −Z: d = R·(0,0,−1).
            val east = -rotationMatrix[2].toDouble(); val north = -rotationMatrix[5].toDouble(); val up = -rotationMatrix[8].toDouble()
            val horiz = hypot(east, north)
            cameraPitchDeg = Math.toDegrees(atan2(up, horiz)).toFloat()
            headingUndefined = horiz < 0.3
            if (headingUndefined) return // camera points almost straight up/down: heading undefined
            val h = atan2(east, north)
            if (!headInit) { headSin = sin(h); headCos = cos(h); headInit = true }
            else { headSin += HEADING_ALPHA * (sin(h) - headSin); headCos += HEADING_ALPHA * (cos(h) - headCos) }
            magneticHeadingDeg = normalize360(Math.toDegrees(atan2(headSin, headCos))).toFloat()
            if (event.values.size >= 5 && event.values[4] >= 0f) headingAccuracyDeg = Math.toDegrees(event.values[4].toDouble()).toFloat()
        }
        override fun onAccuracyChanged(sensor: Sensor, accuracy: Int) { compassStatus = accuracy }
    }

    private fun ageMs(loc: Location): Long = (SystemClock.elapsedRealtimeNanos() - loc.elapsedRealtimeNanos) / 1_000_000L

    /** Keeps the best fix: a fresh one replaces a stale one; among fresh fixes the more accurate wins. */
    private fun onLocation(loc: Location) {
        val cur = location
        val better = cur == null || loc.provider == cur.provider || ageMs(cur) > STALE_FIX_MS ||
            (loc.hasAccuracy() && (!cur.hasAccuracy() || loc.accuracy <= cur.accuracy))
        if (better) location = loc
    }

    private val gnssCallback = object : android.location.GnssStatus.Callback() {
        override fun onSatelliteStatusChanged(status: android.location.GnssStatus) {
            var used = 0
            for (i in 0 until status.satelliteCount) if (status.usedInFix(i)) used++
            satellitesUsed = used; satellitesVisible = status.satelliteCount
        }
    }

    private val locationListener = object : LocationListener {
        override fun onLocationChanged(loc: Location) { onLocation(loc) }
        override fun onProviderDisabled(provider: String) { gpsStatus = "$provider が無効化されました" }
        override fun onProviderEnabled(provider: String) { gpsStatus = "測位中… ($activeProviders)" }
        @Deprecated("Deprecated in Java")
        override fun onStatusChanged(provider: String?, status: Int, extras: Bundle?) {}
    }

    private val tick: Runnable = object : Runnable {
        override fun run() {
            if (!isActive) return
            try { writeRows() } catch (e: Exception) { Log.e(TAG, "geo log write failed", e) }
            handler?.postDelayed(this, TICK_MS)
        }
    }

    private fun writeRows() {
        val w = trackWriter ?: return
        val now = System.currentTimeMillis()
        val loc = location
        val m = latestMetrics
        val pose = m?.localPose
        val snap = m?.occupancySnapshot
        val fixAge = loc?.let { (SystemClock.elapsedRealtimeNanos() - it.elapsedRealtimeNanos) / 1_000_000L }
        val offsetDeg = if (offsetSamples >= MIN_OFFSET_SAMPLES) Math.toDegrees(atan2(offsetSin, offsetCos)) else null
        w.write(listOf(
            now.toString(), SystemClock.elapsedRealtime().toString(),
            d(loc?.latitude, 7), d(loc?.longitude, 7), d(loc?.altitude, 1), f(loc?.accuracy),
            f(if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O) loc?.takeIf { it.hasVerticalAccuracy() }?.verticalAccuracyMeters else null),
            f(loc?.takeIf { it.hasSpeed() }?.speed), f(loc?.takeIf { it.hasBearing() }?.bearing), fixAge?.toString() ?: "",
            f(magneticHeadingDeg), f(declinationDeg()), d(trueHeadingDeg(), 1), f(headingAccuracyDeg), compassStatus.toString(), f(cameraPitchDeg),
            if (m?.tracking == true) "1" else "0", f(pose?.xMeters), f(pose?.forwardMeters),
            d(pose?.let { Math.toDegrees(it.yawRad.toDouble()) }, 1), d(offsetDeg, 1), offsetSamples.toString(),
            f(m?.leftDistanceMeters), f(m?.centerDistanceMeters), f(m?.rightDistanceMeters), f(m?.distanceMeters),
            snap?.obstacles?.size?.toString() ?: "", f(snap?.ground?.cameraHeightMeters),
            loc?.provider ?: "", satellitesUsed.takeIf { it >= 0 }?.toString() ?: "", satellitesVisible.takeIf { it >= 0 }?.toString() ?: ""
        ).joinToString(",") + "\n")
        if (loc != null && (fixAge ?: Long.MAX_VALUE) < 5000L && trackPoints.size < MAX_POINTS) {
            val last = trackPoints.lastOrNull()
            if (last == null || last[0] != loc.longitude || last[1] != loc.latitude) trackPoints.add(doubleArrayOf(loc.longitude, loc.latitude))
        }

        // Geo-referenced ground obstacles (needs a recent fix, VIO tracking and a settled compass offset).
        val ow = obstacleWriter
        if (ow != null && loc != null && pose != null && snap != null && m?.tracking == true &&(fixAge ?: Long.MAX_VALUE) < 5000L) {
            val camHeading = cameraTrueHeadingFromVio(pose.yawRad)
            if (camHeading != null) {
                for (o in snap.obstacles) {
                    val dx = (o.mapXMeters - pose.xMeters).toDouble(); val df = (o.forwardMeters - pose.forwardMeters).toDouble()
                    val range = sqrt(dx * dx + df * df)
                    val trueBearing = normalize360(camHeading + o.bearingDeg)
                    val (lat, lon) = offsetLatLon(loc.latitude, loc.longitude, range, trueBearing)
                    ow.write(listOf(
                        now.toString(), o.id.toString(), f(o.distanceMeters), f(o.bearingDeg), d(trueBearing, 1), d(range, 2),
                        d(lat, 7), d(lon, 7), f(loc.accuracy), f(o.heightMeters), f(o.widthMeters), f(o.lengthMeters),
                        o.cells.toString(), f(o.mapXMeters), f(o.forwardMeters)
                    ).joinToString(",") + "\n")
                    addCluster(lat, lon, o.heightMeters, o.widthMeters, now)
                }
            }
        }
        if (++rowsSinceFlush >= 5) { w.flush(); ow?.flush(); rowsSinceFlush = 0 }
    }

    /** Merges repeated sightings of the same obstacle (within 0.5 m) for the GeoJSON summary. */
    private fun addCluster(lat: Double, lon: Double, height: Float, width: Float, nowMs: Long) {
        for (c in obstacleClusters) {
            if (distanceMeters(c.lat, c.lon, lat, lon) <= CLUSTER_RADIUS_M) {
                c.lat += (lat - c.lat) / (c.count + 1); c.lon += (lon - c.lon) / (c.count + 1)
                c.count++; c.maxHeight = maxOf(c.maxHeight, height); c.maxWidth = maxOf(c.maxWidth, width); c.lastMs = nowMs
                return
            }
        }
        if (obstacleClusters.size < MAX_CLUSTERS) obstacleClusters.add(ObstacleCluster(lat, lon, height, width, 1, nowMs))
    }

    private fun writeGeoJson(file: File) {
        val features = ArrayList<String>()
        if (trackPoints.size >= 2) {
            val coords = trackPoints.joinToString(",") { "[${d(it[0], 7)},${d(it[1], 7)}]" }
            features.add("{\"type\":\"Feature\",\"properties\":{\"kind\":\"track\"},\"geometry\":{\"type\":\"LineString\",\"coordinates\":[$coords]}}")
        } else if (trackPoints.size == 1) {
            val p = trackPoints[0]
            features.add("{\"type\":\"Feature\",\"properties\":{\"kind\":\"position\"},\"geometry\":{\"type\":\"Point\",\"coordinates\":[${d(p[0], 7)},${d(p[1], 7)}]}}")
        }
        obstacleClusters.filter { it.count >= MIN_CLUSTER_SIGHTINGS }.forEachIndexed { i, c ->
            features.add("{\"type\":\"Feature\",\"properties\":{\"kind\":\"ground_obstacle\",\"id\":${i + 1},\"sightings\":${c.count}," +
                "\"max_height_m\":${f(c.maxHeight)},\"max_width_m\":${f(c.maxWidth)},\"last_seen_utc_ms\":${c.lastMs}}," +
                "\"geometry\":{\"type\":\"Point\",\"coordinates\":[${d(c.lon, 7)},${d(c.lat, 7)}]}}")
        }
        file.writeText("{\"type\":\"FeatureCollection\",\"features\":[${features.joinToString(",")}]}\n")
    }

    companion object {
        private const val TAG = "GeoEnvironmentRecorder"
        private const val TICK_MS = 1000L
        private const val HEADING_ALPHA = 0.15
        private const val OFFSET_ALPHA = 0.02
        private const val MIN_OFFSET_SAMPLES = 10
        private const val MAX_POINTS = 50_000
        private const val MAX_CLUSTERS = 2_000
        private const val CLUSTER_RADIUS_M = 0.5
        private const val MIN_CLUSTER_SIGHTINGS = 3
        private const val EARTH_RADIUS_M = 6_378_137.0

        private const val STALE_FIX_MS = 10_000L

        private fun formatAge(ms: Long): String = when {
            ms < 60_000L -> "${ms / 1000}秒前"
            ms < 3_600_000L -> "${ms / 60_000}分前"
            ms < 86_400_000L -> "${ms / 3_600_000}時間前"
            else -> "${ms / 86_400_000}日前"
        }

        private fun normalize360(deg: Double): Double { var v = deg % 360.0; if (v < 0) v += 360.0; return v }

        /** Local flat-earth offset; error is negligible at the few-metre ranges of the depth map. */
        private fun offsetLatLon(lat: Double, lon: Double, rangeM: Double, bearingDeg: Double): Pair<Double, Double> {
            val b = Math.toRadians(bearingDeg)
            val dLat = rangeM * cos(b) / EARTH_RADIUS_M
            val dLon = rangeM * sin(b) / (EARTH_RADIUS_M * cos(Math.toRadians(lat)))
            return Pair(lat + Math.toDegrees(dLat), lon + Math.toDegrees(dLon))
        }

        private fun distanceMeters(lat1: Double, lon1: Double, lat2: Double, lon2: Double): Double {
            val dn = Math.toRadians(lat2 - lat1) * EARTH_RADIUS_M
            val de = Math.toRadians(lon2 - lon1) * EARTH_RADIUS_M * cos(Math.toRadians(lat1))
            return hypot(dn, de)
        }

        private fun f(v: Float?): String = if (v == null || !v.isFinite()) "" else String.format(Locale.US, "%.3f", v)
        private fun d(v: Double?, digits: Int): String = if (v == null || !v.isFinite()) "" else String.format(Locale.US, "%.${digits}f", v)
    }
}
