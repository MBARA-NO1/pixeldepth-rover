package jp.chaoscorp.pixeldepth

import android.content.Context
import android.net.ConnectivityManager
import android.net.Network
import android.net.NetworkCapabilities
import android.net.NetworkRequest
import android.os.Build
import android.os.SystemClock
import android.util.Log
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.Response
import okhttp3.WebSocket
import okhttp3.WebSocketListener
import org.json.JSONArray
import org.json.JSONObject
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.ScheduledFuture
import java.util.concurrent.TimeUnit
import kotlin.math.roundToLong

/** Latest `pi_status` from the Pi. */
internal data class PiStatus(
    val rtk: String?, val hAccM: Double?, val sats: Int?, val headingSource: String?,
    val mappedObstacles: Int?, val mappedMarkers: Int?, val receivedMonoMs: Long
)

/**
 * WebSocket client that streams the local observations to the Raspberry Pi (PHONE_PI_INTERFACE.md, protocol v1).
 *
 * - [submit] is called from the GL thread; all JSON building and sending runs on one private executor.
 * - Reconnects automatically with 1→2→4…10 s back-off while enabled.
 * - `time_sync_req` is answered directly on OkHttp's reader thread, with the receive time taken first.
 * - If the socket's send queue grows (slow Wi-Fi), poses are dropped first; obstacles/markers are kept.
 * - The socket is bound to the Wi-Fi network. The Pi's access point has no internet, and Android then keeps
 *   mobile data as the default network, so an unbound socket to 192.168.4.1 would go out over mobile data.
 */
internal class PiLink(
    context: Context,
    private val compass: CompassTracker,
    private val appVersion: String
) {
    private val connectivity = context.applicationContext.getSystemService(ConnectivityManager::class.java)
    @Volatile private var wifiNetwork: Network? = null
    private var wifiCallbackRegistered = false
    private val wifiCallback = object : ConnectivityManager.NetworkCallback() {
        override fun onAvailable(network: Network) {
            wifiNetwork = network
            // Joined the Pi's Wi-Fi: connect now instead of waiting out the back-off.
            executor.execute {
                if (enabled && !connected && socket == null) {
                    reconnectFuture?.cancel(false); reconnectFuture = null
                    reconnectDelayMs = MIN_RETRY_MS
                    connect()
                }
            }
        }
        override fun onLost(network: Network) {
            if (wifiNetwork == network) wifiNetwork = null
        }
    }

    private val executor = Executors.newSingleThreadScheduledExecutor { r -> Thread(r, "pi-link") }
    private val client = OkHttpClient.Builder()
        .connectTimeout(3, TimeUnit.SECONDS)
        .readTimeout(0, TimeUnit.MILLISECONDS)
        .pingInterval(2, TimeUnit.SECONDS) // detects a dead Wi-Fi link; the Pi answers pings automatically
        .build()

    @Volatile var enabled = false
        private set
    @Volatile var url: String = DEFAULT_URL
        private set
    @Volatile private var connected = false
    @Volatile private var lastError: String? = null
    @Volatile private var nextRetryAtMs = 0L
    @Volatile private var piStatus: PiStatus? = null
    @Volatile private var latestEpoch = 0
    @Volatile private var sentMessages = 0L
    @Volatile private var droppedPoses = 0L

    // Executor-thread state.
    private var socket: WebSocket? = null
    private var seq = 0L
    private var lastSentEpoch = -1
    private var lastSnapshotSentNs = 0L
    private var lastObstacleSentNs = 0L
    private var lastPoseMonoNs = 0L
    private var reconnectDelayMs = MIN_RETRY_MS
    private var reconnectFuture: ScheduledFuture<*>? = null

    /** Starts (or restarts with a new URL). Main thread. */
    fun start(targetUrl: String) {
        enabled = true
        registerWifiCallback()
        url = targetUrl
        executor.execute {
            reconnectFuture?.cancel(false); reconnectFuture = null
            socket?.close(1000, "restart"); socket = null; connected = false
            reconnectDelayMs = MIN_RETRY_MS
            connect()
        }
    }

    fun stop() {
        enabled = false
        unregisterWifiCallback()
        executor.execute {
            reconnectFuture?.cancel(false); reconnectFuture = null
            socket?.close(1000, "stopped by user"); socket = null
            connected = false; lastError = null
        }
    }

    /** GL thread; must not block. */
    fun submit(sample: LinkSample) {
        latestEpoch = sample.mapEpoch
        if (!enabled) return
        executor.execute {
            val ws = socket
            if (connected && ws != null) {
                try { send(ws, sample) } catch (e: Exception) { Log.w(TAG, "send failed", e) }
            }
        }
    }

    /** One-line status for the UI. */
    fun statusLine(): String {
        if (!enabled) return "Pi連携: OFF"
        if (!connected) {
            val wait = ((nextRetryAtMs - SystemClock.elapsedRealtime()) / 1000L).coerceAtLeast(0L)
            val err = lastError?.let { " · $it" } ?: ""
            return "Pi連携: 未接続 $url · 再接続まで${wait}秒$err"
        }
        val s = piStatus
        val pi = if (s == null || SystemClock.elapsedRealtime() - s.receivedMonoMs > 3000L) "Pi状態 受信なし"
        else {
            val rtk = when (s.rtk) { "fixed" -> "RTK FIX"; "float" -> "RTK FLOAT"; "single" -> "単独測位"; "none" -> "測位なし"; else -> s.rtk ?: "?" }
            val acc = s.hAccM?.let { String.format(Locale.JAPAN, " ±%.3fm", it) } ?: ""
            val sats = s.sats?.let { " 衛星$it" } ?: ""
            val map = if (s.mappedObstacles != null || s.mappedMarkers != null) " · 地図 障害物${s.mappedObstacles ?: 0} マーカー${s.mappedMarkers ?: 0}" else ""
            "$rtk$acc$sats · 方位:${s.headingSource ?: "?"}$map"
        }
        val drop = if (droppedPoses > 0) " · pose破棄$droppedPoses" else ""
        return "● Pi接続中 · $pi · 送信$sentMessages$drop"
    }

    // ---------------------------------------------------------------- connection (executor thread)

    private fun connect() {
        if (!enabled) return
        val request = try { Request.Builder().url(url).build() } catch (e: IllegalArgumentException) {
            lastError = "URLが不正"; scheduleReconnect(); return
        }
        val host = request.url.host
        val loopback = host == "localhost" || host.startsWith("127.") || host == "::1" || host == "[::1]"
        val wifi = wifiNetwork
        // Loopback (adb reverse tests) must not be bound to Wi-Fi; anything else goes over Wi-Fi when there is one.
        val c = if (!loopback && wifi != null) client.newBuilder().socketFactory(wifi.socketFactory).build() else client
        if (!loopback && wifi == null) lastError = "Wi-Fi未接続"
        socket = c.newWebSocket(request, Listener())
    }

    private fun registerWifiCallback() {
        if (wifiCallbackRegistered) return
        val request = NetworkRequest.Builder()
            .addTransportType(NetworkCapabilities.TRANSPORT_WIFI)
            .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET) // the Pi's AP has no internet
            .build()
        try {
            connectivity.registerNetworkCallback(request, wifiCallback)
            wifiCallbackRegistered = true
        } catch (e: RuntimeException) {
            Log.w(TAG, "cannot watch Wi-Fi; using the default network", e)
        }
    }

    private fun unregisterWifiCallback() {
        if (!wifiCallbackRegistered) return
        try { connectivity.unregisterNetworkCallback(wifiCallback) } catch (_: RuntimeException) {}
        wifiCallbackRegistered = false
        wifiNetwork = null
    }

    private fun scheduleReconnect() {
        if (!enabled || reconnectFuture != null) return
        val delay = reconnectDelayMs
        reconnectDelayMs = (reconnectDelayMs * 2).coerceAtMost(MAX_RETRY_MS)
        nextRetryAtMs = SystemClock.elapsedRealtime() + delay
        reconnectFuture = executor.schedule({ reconnectFuture = null; connect() }, delay, TimeUnit.MILLISECONDS)
    }

    private inner class Listener : WebSocketListener() {
        override fun onOpen(webSocket: WebSocket, response: Response) {
            executor.execute {
                if (socket !== webSocket) return@execute
                connected = true; lastError = null
                seq = 0; reconnectDelayMs = MIN_RETRY_MS
                lastSnapshotSentNs = 0L; lastObstacleSentNs = 0L; lastPoseMonoNs = 0L
                lastSentEpoch = latestEpoch
                sendHello(webSocket)
            }
        }

        override fun onMessage(webSocket: WebSocket, text: String) {
            val rxMonoNs = SystemClock.elapsedRealtimeNanos()
            val rxUnixMs = System.currentTimeMillis()
            val msg = try { JSONObject(text) } catch (_: Exception) { return }
            when (msg.optString("type")) {
                "time_sync_req" -> {
                    val resp = JSONObject()
                        .put("v", PROTOCOL_VERSION).put("type", "time_sync_resp")
                        .put("id", msg.opt("id") ?: JSONObject.NULL)
                        .put("pi_t1_ns", msg.opt("pi_t1_ns") ?: JSONObject.NULL)
                        .put("phone_mono_ns", rxMonoNs)
                        .put("phone_unix_ms", rxUnixMs)
                    webSocket.send(resp.toString())
                }
                "pi_status" -> piStatus = PiStatus(
                    rtk = msg.optStringOrNull("rtk"),
                    hAccM = if (msg.isNull("h_acc_m")) null else msg.optDouble("h_acc_m"),
                    sats = if (msg.isNull("sats")) null else msg.optInt("sats"),
                    headingSource = msg.optStringOrNull("heading_source"),
                    mappedObstacles = if (msg.isNull("mapped_obstacles")) null else msg.optInt("mapped_obstacles"),
                    mappedMarkers = if (msg.isNull("mapped_markers")) null else msg.optInt("mapped_markers"),
                    receivedMonoMs = SystemClock.elapsedRealtime()
                )
                // Unknown types are ignored (forward compatibility).
            }
        }

        override fun onClosing(webSocket: WebSocket, code: Int, reason: String) {
            webSocket.close(1000, null)
        }

        override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
            lost(webSocket, if (reason.isNotEmpty()) "切断: $reason" else "切断されました")
        }

        override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
            lost(webSocket, t.javaClass.simpleName + (t.message?.let { ": ${it.take(60)}" } ?: ""))
        }

        private fun lost(webSocket: WebSocket, why: String) {
            executor.execute {
                if (socket !== webSocket) return@execute
                socket = null; connected = false; lastError = why
                scheduleReconnect()
            }
        }
    }

    // ---------------------------------------------------------------- messages (executor thread)

    private fun header(type: String, monoNs: Long, unixMs: Long, epoch: Int): JSONObject = JSONObject()
        .put("v", PROTOCOL_VERSION).put("type", type).put("seq", seq++)
        .put("t_unix_ms", unixMs).put("t_mono_ns", monoNs).put("map_epoch", epoch)

    private fun emit(ws: WebSocket, msg: JSONObject) {
        if (ws.send(msg.toString())) sentMessages++
    }

    private fun sendHello(ws: WebSocket) {
        val msg = header("hello", SystemClock.elapsedRealtimeNanos(), System.currentTimeMillis(), latestEpoch)
            .put("device", Build.MODEL)
            .put("app_version", appVersion)
            .put("config", JSONObject()
                .put("mount_height_m", r3(GroundConfig.MOUNT_HEIGHT_M))
                .put("map_cell_m", MAP_CELL_M)
                .put("aruco_dictionary", "DICT_7X7_1000")
                .put("aruco_side_m", ARUCO_SIDE_M)
                .put("max_mapping_range_m", r3(GroundConfig.MAX_MAPPING_RANGE_M)))
        emit(ws, msg)
    }

    private fun send(ws: WebSocket, s: LinkSample) {
        if (s.mapEpoch != lastSentEpoch) {
            emit(ws, header("map_reset", s.monoNs, s.unixMs, s.mapEpoch).put("reason", s.mapEpochReason))
            lastSentEpoch = s.mapEpoch
            lastSnapshotSentNs = 0L
        }

        // When t_source switches from "update" to "arcore" the observation time steps back (~150 ms);
        // never send a pose whose time does not move forward, so the Pi can assume pose times increase.
        if (s.monoNs > lastPoseMonoNs) {
            if (ws.queueSize() <= MAX_QUEUE_BYTES) { emit(ws, poseMessage(s)); lastPoseMonoNs = s.monoNs } else droppedPoses++
        }

        val snap = s.snapshot ?: return
        if (s.snapshotMonoNs == lastSnapshotSentNs || s.monoNs - lastObstacleSentNs < SNAPSHOT_SEND_INTERVAL_NS) return
        lastSnapshotSentNs = s.snapshotMonoNs; lastObstacleSentNs = s.monoNs
        val camera = JSONObject()
            .put("x_m", r3(snap.cameraXMeters)).put("forward_m", r3(snap.cameraForwardMeters))
            .put("yaw_deg", r2(Math.toDegrees(snap.cameraYawRad.toDouble())))
        val obstacles = JSONArray()
        for (o in snap.obstacles) obstacles.put(JSONObject()
            .put("x_m", r3(o.mapXMeters)).put("forward_m", r3(o.forwardMeters))
            .put("width_m", r3(o.widthMeters)).put("length_m", r3(o.lengthMeters)).put("height_m", r3(o.heightMeters))
            .put("cells", o.cells).put("distance_m", r3(o.distanceMeters)).put("bearing_deg", r2(o.bearingDeg.toDouble())))
        emit(ws, header("obstacles", s.snapshotMonoNs, s.snapshotUnixMs, s.mapEpoch).put("camera", camera).put("items", obstacles))

        if (snap.markers.isNotEmpty()) {
            val markers = JSONArray()
            for (m in snap.markers) markers.put(JSONObject()
                .put("id", m.id).put("x_m", r3(m.mapXMeters)).put("forward_m", r3(m.forwardMeters)).put("height_m", r3(m.heightMeters))
                .put("observations", m.observations).put("spread_m", r3(m.spreadMeters)).put("last_seen_ago_ms", m.lastSeenAgoMs))
            emit(ws, header("markers", s.snapshotMonoNs, s.snapshotUnixMs, s.mapEpoch).put("camera", camera).put("items", markers))
        }
    }

    private fun poseMessage(s: LinkSample): JSONObject {
        val msg = header("pose", s.monoNs, s.unixMs, s.mapEpoch)
            .put("arcore_ts_ns", s.arcoreTimestampNs)
            .put("t_source", s.timeSource)
            .put("tracking", s.tracking)
        val p = s.pose
        msg.put("local", if (p == null) JSONObject.NULL else JSONObject()
            .put("x_m", r3(p.xMeters)).put("forward_m", r3(p.forwardMeters)).put("height_m", r3(p.heightMeters))
            .put("yaw_deg", r2(Math.toDegrees(p.yawRad.toDouble()))))
        val c = compass.reading()
        msg.put("compass", if (c == null) JSONObject.NULL else JSONObject()
            .put("true_heading_deg", c.trueHeadingDeg?.let { r2(it.toDouble()) } ?: JSONObject.NULL)
            .put("magnetic_heading_deg", r2(c.magneticHeadingDeg.toDouble()))
            .put("declination_deg", c.declinationDeg?.let { r2(it.toDouble()) } ?: JSONObject.NULL)
            .put("accuracy_deg", c.accuracyDeg?.let { r2(it.toDouble()) } ?: JSONObject.NULL)
            .put("status", c.status)
            .put("pitch_deg", r2(c.pitchDeg.toDouble())))
        val g = s.ground
        msg.put("ground", if (g == null) JSONObject.NULL else JSONObject()
            .put("fit_valid", g.fitValid).put("camera_height_m", r3(g.cameraHeightMeters))
            .put("slope_deg", r2(g.slopeDeg.toDouble())).put("fit_age_ms", g.fitAgeMs)
            .put("source", if (g.fitValid) GROUND_SOURCE_RANSAC else GROUND_SOURCE_MOUNT_PRIOR))
        return msg
    }

    companion object {
        private const val TAG = "PiLink"
        const val PROTOCOL_VERSION = 1
        // ground.source values (machine-readable; the on-screen text is GroundEstimate.source).
        const val GROUND_SOURCE_RANSAC = "RANSAC"
        const val GROUND_SOURCE_MOUNT_PRIOR = "MOUNT_PRIOR"
        const val DEFAULT_URL = "ws://192.168.4.1:8765/phone"
        private const val MIN_RETRY_MS = 1000L
        private const val MAX_RETRY_MS = 10_000L
        private const val MAX_QUEUE_BYTES = 256L * 1024L
        private const val SNAPSHOT_SEND_INTERVAL_NS = 500_000_000L // obstacles/markers at 2 Hz
        /** Must match OccupancyGridMapper's defaults and the ArucoVerifier constructed in DistanceRenderer. */
        private const val MAP_CELL_M = 0.10
        private const val ARUCO_SIDE_M = 0.20

        /** Millimetre / centi-degree rounding keeps the JSON short and free of float artefacts. */
        /** Non-finite values become JSON null (JSON has no NaN). */
        private fun r3(v: Float): Any = if (v.isFinite()) (v * 1000.0).roundToLong() / 1000.0 else JSONObject.NULL
        private fun r2(v: Double): Any = if (v.isFinite()) (v * 100.0).roundToLong() / 100.0 else JSONObject.NULL
        private fun JSONObject.optStringOrNull(key: String): String? = if (isNull(key)) null else optString(key)
    }
}
