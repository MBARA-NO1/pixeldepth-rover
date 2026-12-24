package jp.chaoscorp.pixeldepth

import android.content.Context
import android.net.ConnectivityManager
import android.net.Network
import android.net.NetworkCapabilities
import android.net.NetworkRequest
import android.net.wifi.WifiManager
import android.os.Build
import android.os.SystemClock
import android.util.Log
import org.json.JSONObject
import us.ihmc.fastddsjava.profiles.TransportDescriptorTypeTools
import us.ihmc.jros2.ROS2Node
import us.ihmc.jros2.ROS2Publisher
import us.ihmc.jros2.ROS2QoSProfile
import us.ihmc.jros2.ROS2Topic
import java.net.Inet4Address
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.ScheduledFuture
import java.util.concurrent.TimeUnit
import kotlin.math.cos
import kotlin.math.sin

/** Latest /pi/status from the Pi. */
internal data class PiStatus(
    val rtk: String?, val hAccM: Double?, val sats: Int?, val headingSource: String?,
    val mappedObstacles: Int?, val mappedMarkers: Int?, val receivedMonoMs: Long
)

/**
 * ROS 2 link to the Raspberry Pi (PHONE_PI_INTERFACE.md, since v0.8). The phone is a ROS 2 node (jros2 / Fast-DDS)
 * and publishes the /phone/... topics itself; the Pi's phone_bridge only does the time sync.
 *
 * - [submit] is called from the GL thread; all message building and publishing runs on one private executor.
 * - /phone/time_sync_req is answered on the Fast-DDS listener thread, with the receive time taken first.
 * - Stamps: observation time on the Pi clock (phone mono + the latest /phone/time_offset) once the Pi has
 *   estimated the offset, otherwise the phone wall clock with `time_synced = false`.
 * - Fast-DDS opens its sockets in native code, so per-socket binding is impossible. The Pi's access point has no
 *   internet and Android then keeps mobile data as the default network, so the whole process is bound to the
 *   Wi-Fi network while the link is on (this app talks to nothing else), and DDS only uses the Wi-Fi address.
 *   The node is rebuilt when the Wi-Fi network or its address changes.
 */
internal class PiLink(
    context: Context,
    private val compass: CompassTracker,
    private val appVersion: String
) {
    private val appContext = context.applicationContext
    private val connectivity = appContext.getSystemService(ConnectivityManager::class.java)
    private val wifiManager = appContext.getSystemService(WifiManager::class.java)
    private var multicastLock: WifiManager.MulticastLock? = null
    private var wifiLock: WifiManager.WifiLock? = null
    @Volatile private var wifiNetwork: Network? = null
    private var wifiCallbackRegistered = false
    private val wifiCallback = object : ConnectivityManager.NetworkCallback() {
        override fun onAvailable(network: Network) {
            wifiNetwork = network
            executor.execute { if (enabled) ensureNode() }
        }
        override fun onLinkPropertiesChanged(network: Network, lp: android.net.LinkProperties) {
            executor.execute { if (enabled && network == wifiNetwork) ensureNode() }
        }
        override fun onLost(network: Network) {
            if (wifiNetwork != network) return
            wifiNetwork = null
            executor.execute { if (node != null) { closeNode(); lastError = "Wi-Fi切断" } }
        }
    }

    private val executor = Executors.newSingleThreadScheduledExecutor { r -> Thread(r, "pi-link") }

    @Volatile var enabled = false
        private set
    @Volatile var domainId: Int = DEFAULT_DOMAIN_ID
        private set
    @Volatile private var lastError: String? = null
    @Volatile private var nodeAddress: String? = null
    @Volatile private var piStatus: PiStatus? = null
    @Volatile private var geoFrame: GeoMapFrame? = null
    /** Lines of /pi/monitor_url: the Pi's web page on each of its addresses. */
    @Volatile private var monitorUrls: List<String> = emptyList()
    @Volatile private var latestEpoch = 0
    @Volatile private var sentMessages = 0L
    /** Last /phone/time_sync_req: proves the Pi's phone_bridge is running and reaches us. */
    @Volatile private var lastRequestMonoMs = 0L
    /** Latest valid /phone/time_offset and when it arrived (elapsedRealtime ms; 0 = none). */
    @Volatile private var offsetNs = 0L
    @Volatile private var offsetSpreadNs = 0L
    @Volatile private var offsetMonoMs = 0L

    // Executor-thread state.
    private var node: ROS2Node? = null
    private var nodeNetwork: Network? = null
    private var pubs: Publishers? = null
    private var retryFuture: ScheduledFuture<*>? = null
    private var seq = 0L
    private var lastSentEpoch = -1
    private var lastSnapshotSentNs = 0L
    private var lastObstacleSentNs = 0L
    private var lastPoseMonoNs = 0L

    // Reused messages (executor thread only).
    private val poseMsg = geometry_msgs.PoseStamped()
    private val compassMsg = phone_interfaces.CompassHeading()
    private val groundMsg = phone_interfaces.GroundEstimate()
    private val obstaclesMsg = phone_interfaces.ObstacleArray()
    private val markersMsg = phone_interfaces.MarkerArray()

    private class Publishers(
        val hello: ROS2Publisher<phone_interfaces.PhoneHello>,
        val mapEpoch: ROS2Publisher<phone_interfaces.MapEpoch>,
        val pose: ROS2Publisher<geometry_msgs.PoseStamped>,
        val compass: ROS2Publisher<phone_interfaces.CompassHeading>,
        val ground: ROS2Publisher<phone_interfaces.GroundEstimate>,
        val obstacles: ROS2Publisher<phone_interfaces.ObstacleArray>,
        val markers: ROS2Publisher<phone_interfaces.MarkerArray>,
        val syncResp: ROS2Publisher<phone_interfaces.TimeSyncResponse>
    )

    /** Starts (or restarts on another ROS domain). Main thread. */
    fun start(targetDomainId: Int) {
        enabled = true
        domainId = targetDomainId
        acquireMulticastLock()
        registerWifiCallback()
        executor.execute { closeNode(); ensureNode() }
    }

    fun stop() {
        enabled = false
        unregisterWifiCallback()
        executor.execute {
            closeNode()
            lastError = null
            try { connectivity.bindProcessToNetwork(null) } catch (_: RuntimeException) {}
        }
        releaseMulticastLock()
    }

    /** GL thread; must not block. */
    fun submit(sample: LinkSample) {
        latestEpoch = sample.mapEpoch
        if (!enabled) return
        executor.execute {
            val p = pubs ?: return@execute
            try { send(p, sample) } catch (e: Exception) { Log.w(TAG, "publish failed", e) }
        }
    }

    /** GNSS placement of the current local map, or null when the Pi has none (or it is old / for another epoch). */
    fun geoMapFrame(): GeoMapFrame? = geoFrame?.takeIf {
        enabled && it.mapEpoch == latestEpoch && SystemClock.elapsedRealtime() - it.receivedMonoMs <= PI_TIMEOUT_MS
    }

    /** The Pi's monitor page, on the Pi address closest to ours (same subnet). Null until the Pi has sent it. */
    fun monitorUrl(): String? {
        val own = nodeAddress?.let(::ipv4Bits) ?: return null
        return monitorUrls.filter { MONITOR_URL.matches(it) }.maxByOrNull { url ->
            java.lang.Long.numberOfLeadingZeros((ipv4Bits(url.substringAfter("//").substringBefore(":")) ?: own.inv()) xor own)
        }
    }

    private fun ipv4Bits(address: String): Long? =
        address.split(".").mapNotNull { it.toLongOrNull() }.takeIf { it.size == 4 }?.fold(0L) { acc, v -> (acc shl 8) or (v and 0xFF) }

    fun uiState(): PiUiState {
        val now = SystemClock.elapsedRealtime()
        val connected = enabled && nodeAddress != null && now - lastRequestMonoMs <= PI_TIMEOUT_MS
        val s = piStatus?.takeIf { connected && now - it.receivedMonoMs <= PI_TIMEOUT_MS }
        return PiUiState(enabled, connected, lastError, s?.rtk, s?.hAccM?.toDouble())
    }

    /** One-line status for the detail panel. */
    fun statusLine(): String {
        if (!enabled) return "Pi連携: OFF"
        val addr = nodeAddress
        if (addr == null) return "Pi連携: 待機中 · ドメイン$domainId" + (lastError?.let { " · $it" } ?: "")
        val now = SystemClock.elapsedRealtime()
        if (now - lastRequestMonoMs > PI_TIMEOUT_MS) {
            return "Pi連携: Pi応答なし · ドメイン$domainId · $addr · 送信$sentMessages"
        }
        val s = piStatus
        val pi = if (s == null || now - s.receivedMonoMs > PI_TIMEOUT_MS) "Pi状態 受信なし"
        else {
            val rtk = when (s.rtk) { "fixed" -> "RTK FIX"; "float" -> "RTK FLOAT"; "single" -> "単独測位"; "none" -> "測位なし"; else -> s.rtk ?: "?" }
            val acc = s.hAccM?.let { String.format(Locale.JAPAN, " ±%.3fm", it) } ?: ""
            val sats = s.sats?.let { " 衛星$it" } ?: ""
            val map = if (s.mappedObstacles != null || s.mappedMarkers != null) " · 地図 障害物${s.mappedObstacles ?: 0} マーカー${s.mappedMarkers ?: 0}" else ""
            "$rtk$acc$sats · 方位:${s.headingSource ?: "?"}$map"
        }
        val sync = if (offsetUsable(now)) String.format(Locale.JAPAN, " · 時刻同期±%.0fms", offsetSpreadNs / 2e6) else " · 時刻同期待ち"
        return "● Pi接続中 · $pi$sync · 送信$sentMessages"
    }

    // ---------------------------------------------------------------- node (executor thread)

    /** Creates the node on the current Wi-Fi address, or keeps it if nothing changed. */
    private fun ensureNode() {
        if (!enabled) return
        val wifi = wifiNetwork
        if (wifi == null) { closeNode(); lastError = "Wi-Fi未接続"; return }
        val address = connectivity.getLinkProperties(wifi)?.linkAddresses
            ?.map { it.address }?.firstOrNull { it is Inet4Address }?.hostAddress
        if (address == null) { closeNode(); lastError = "Wi-FiのIPv4アドレスなし"; return }
        if (node != null && nodeNetwork == wifi && nodeAddress == address && node?.domainId == domainId) return
        closeNode()
        try {
            connectivity.bindProcessToNetwork(wifi)
            val n = ROS2Node(NODE_NAME, domainId, TransportDescriptorTypeTools.createUDPv4Transport(address))
            node = n; nodeNetwork = wifi
            pubs = createEndpoints(n)
            nodeAddress = address
            lastError = null
            seq = 0
            lastSnapshotSentNs = 0L; lastObstacleSentNs = 0L; lastPoseMonoNs = 0L
            lastSentEpoch = latestEpoch
            publishHello(pubs!!)
            Log.i(TAG, "ROS 2 node on domain $domainId, $address")
        } catch (e: Throwable) { // native errors surface as RuntimeException or Error
            Log.e(TAG, "cannot create the ROS 2 node", e)
            closeNode()
            lastError = "ROS 2初期化失敗: ${e.javaClass.simpleName}"
            retryFuture = executor.schedule({ retryFuture = null; ensureNode() }, RETRY_MS, TimeUnit.MILLISECONDS)
        }
    }

    private fun closeNode() {
        retryFuture?.cancel(false); retryFuture = null
        pubs = null
        nodeAddress = null; nodeNetwork = null
        lastRequestMonoMs = 0L; offsetMonoMs = 0L; geoFrame = null; monitorUrls = emptyList()
        val n = node ?: return
        node = null
        try { n.close() } catch (e: Throwable) { Log.w(TAG, "node close failed", e) }
    }

    private fun createEndpoints(n: ROS2Node): Publishers {
        val p = Publishers(
            hello = n.createPublisher(ROS2Topic("/phone/hello", phone_interfaces.PhoneHello::class.java), latchedQoS()),
            mapEpoch = n.createPublisher(ROS2Topic("/phone/map_epoch", phone_interfaces.MapEpoch::class.java), latchedQoS()),
            pose = n.createPublisher(ROS2Topic("/phone/pose", geometry_msgs.PoseStamped::class.java), streamQoS()),
            compass = n.createPublisher(ROS2Topic("/phone/compass_heading", phone_interfaces.CompassHeading::class.java), streamQoS()),
            ground = n.createPublisher(ROS2Topic("/phone/ground", phone_interfaces.GroundEstimate::class.java), streamQoS()),
            obstacles = n.createPublisher(ROS2Topic("/phone/obstacles", phone_interfaces.ObstacleArray::class.java), streamQoS()),
            markers = n.createPublisher(ROS2Topic("/phone/markers", phone_interfaces.MarkerArray::class.java), streamQoS()),
            syncResp = n.createPublisher(ROS2Topic("/phone/time_sync_resp", phone_interfaces.TimeSyncResponse::class.java), streamQoS())
        )
        val resp = phone_interfaces.TimeSyncResponse()
        n.createSubscription(ROS2Topic("/phone/time_sync_req", phone_interfaces.TimeSyncRequest::class.java), { reader ->
            // Fast-DDS listener thread. Take the receive time before anything else (section 5).
            val rxMonoNs = SystemClock.elapsedRealtimeNanos()
            val rxUnixMs = System.currentTimeMillis()
            val req = reader.read()
            lastRequestMonoMs = SystemClock.elapsedRealtime()
            synchronized(resp) {
                resp.setId(req.getId()); resp.setPiT1Ns(req.getPiT1Ns())
                resp.setPhoneMonoNs(rxMonoNs); resp.setPhoneUnixMs(rxUnixMs)
                try { p.syncResp.publish(resp) } catch (e: Exception) { Log.w(TAG, "time_sync_resp failed", e) }
            }
        }, streamQoS())
        n.createSubscription(ROS2Topic("/phone/time_offset", phone_interfaces.TimeOffset::class.java), { reader ->
            val o = reader.read()
            if (o.getValid()) {
                offsetNs = o.getOffsetNs(); offsetSpreadNs = o.getSpreadNs()
                offsetMonoMs = SystemClock.elapsedRealtime()
            }
        }, streamQoS())
        n.createSubscription(ROS2Topic("/pi/status", phone_interfaces.PiStatus::class.java), { reader ->
            val s = reader.read()
            piStatus = PiStatus(
                rtk = s.getRtkAsString().ifEmpty { null },
                hAccM = s.getHAccM().takeIf { it.isFinite() },
                sats = s.getSats().takeIf { it >= 0 },
                headingSource = s.getHeadingSourceAsString().ifEmpty { null },
                mappedObstacles = s.getMappedObstacles().takeIf { it >= 0 },
                mappedMarkers = s.getMappedMarkers().takeIf { it >= 0 },
                receivedMonoMs = SystemClock.elapsedRealtime()
            )
        }, streamQoS())
        n.createSubscription(ROS2Topic("/pi/monitor_url", std_msgs.String_::class.java), { reader ->
            monitorUrls = reader.read().getDataAsString().lines().filter { it.isNotBlank() }
        }, latchedQoS())
        n.createSubscription(ROS2Topic("/phone/geo_transform", phone_interfaces.GeoTransform::class.java), { reader ->
            val g = reader.read()
            geoFrame = if (!g.getValid()) null else GeoMapFrame(
                thetaDeg = g.getThetaDeg(), thetaSigmaDeg = g.getThetaSigmaDeg(),
                headingFromGnss = g.getHeadingFromGnss(), headingSource = g.getHeadingSourceAsString(),
                eastM = g.getEastM(), northM = g.getNorthM(),
                positionSigmaM = g.getPositionSigmaM(), rtk = g.getRtkAsString(),
                datumLat = g.getDatumLatDeg(), datumLon = g.getDatumLonDeg(),
                cameraLat = g.getCameraLatDeg(), cameraLon = g.getCameraLonDeg(),
                mapEpoch = g.getMapEpoch().toInt(), receivedMonoMs = SystemClock.elapsedRealtime()
            )
        }, streamQoS())
        return p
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
            Log.w(TAG, "cannot watch Wi-Fi", e)
            lastError = "Wi-Fiを監視できません"
        }
    }

    private fun unregisterWifiCallback() {
        if (!wifiCallbackRegistered) return
        try { connectivity.unregisterNetworkCallback(wifiCallback) } catch (_: RuntimeException) {}
        wifiCallbackRegistered = false
        wifiNetwork = null
    }

    /** Android drops multicast on Wi-Fi to save power; DDS discovery needs it. */
    private fun acquireMulticastLock() {
        if (multicastLock?.isHeld == true) return
        multicastLock = wifiManager.createMulticastLock("pixeldepth-dds").apply { setReferenceCounted(false); acquire() }
        // Wi-Fi power save delays the Pi's packets; this mode works while the app is on screen.
        @Suppress("DEPRECATION")
        val mode = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) WifiManager.WIFI_MODE_FULL_LOW_LATENCY else WifiManager.WIFI_MODE_FULL_HIGH_PERF
        wifiLock = wifiManager.createWifiLock(mode, "pixeldepth-dds").apply { setReferenceCounted(false); acquire() }
    }

    private fun releaseMulticastLock() {
        wifiLock?.let { if (it.isHeld) it.release() }
        wifiLock = null
        try { multicastLock?.release() } catch (_: RuntimeException) {}
        multicastLock = null
    }

    // ---------------------------------------------------------------- messages (executor thread)

    private fun offsetUsable(nowMonoMs: Long): Boolean =
        offsetMonoMs != 0L && nowMonoMs - offsetMonoMs <= OFFSET_MAX_AGE_MS

    /** Fills [header] and [stamp] for an observation; see PhoneStamp.msg. */
    private fun stamp(header: std_msgs.Header, stamp: phone_interfaces.PhoneStamp?, monoNs: Long, unixMs: Long, epoch: Int, seqNo: Long) {
        val synced = offsetUsable(SystemClock.elapsedRealtime())
        val ns = if (synced) monoNs + offsetNs else unixMs * 1_000_000L
        header.getStamp().setSec((ns / 1_000_000_000L).toInt())
        header.getStamp().setNanosec((ns % 1_000_000_000L).toInt())
        header.setFrameId(FRAME_ID)
        if (stamp != null) {
            stamp.setMapEpoch(epoch); stamp.setSeq(seqNo)
            stamp.setPhoneMonoNs(monoNs); stamp.setPhoneUnixMs(unixMs)
            stamp.setTimeSynced(synced)
        }
    }

    private fun <T : us.ihmc.jros2.ROS2Message<T>> emit(pub: ROS2Publisher<T>, msg: T) {
        pub.publish(msg)
        sentMessages++
    }

    private fun publishHello(p: Publishers) {
        val monoNs = SystemClock.elapsedRealtimeNanos()
        val unixMs = System.currentTimeMillis()
        val mountHeightM = mm(GroundConfig.MOUNT_HEIGHT_M)
        val maxRangeM = mm(GroundConfig.MAX_MAPPING_RANGE_M)
        val config = JSONObject()
            .put("mount_height_m", mountHeightM)
            .put("map_cell_m", MAP_CELL_M)
            .put("aruco_dictionary", ARUCO_DICTIONARY)
            .put("aruco_side_m", ARUCO_SIDE_M)
            .put("max_mapping_range_m", maxRangeM)
        val hello = phone_interfaces.PhoneHello()
        stamp(hello.getHeader(), hello.getPhone(), monoNs, unixMs, latestEpoch, seq++)
        hello.getHeader().setFrameId("")
        hello.setDevice(Build.MODEL)
        hello.setAppVersion(appVersion)
        hello.setMountHeightM(mountHeightM)
        hello.setMapCellM(MAP_CELL_M)
        hello.setArucoDictionary(ARUCO_DICTIONARY)
        hello.setArucoSideM(ARUCO_SIDE_M)
        hello.setMaxMappingRangeM(maxRangeM)
        hello.setConfigJson(config.toString())
        emit(p.hello, hello)
        publishEpoch(p, latestEpoch, "hello", monoNs, unixMs)
    }

    private fun publishEpoch(p: Publishers, epoch: Int, reason: String, monoNs: Long, unixMs: Long) {
        val m = phone_interfaces.MapEpoch()
        stamp(m.getHeader(), null, monoNs, unixMs, epoch, 0L)
        m.getHeader().setFrameId("")
        m.setMapEpoch(epoch)
        m.setReason(reason)
        emit(p.mapEpoch, m)
    }

    private fun send(p: Publishers, s: LinkSample) {
        if (s.mapEpoch != lastSentEpoch) {
            publishEpoch(p, s.mapEpoch, s.mapEpochReason, s.monoNs, s.unixMs)
            lastSentEpoch = s.mapEpoch
            lastSnapshotSentNs = 0L
        }

        // When t_source switches from "update" to "arcore" the observation time steps back (~150 ms);
        // never send a pose whose time does not move forward, so the Pi can assume pose times increase.
        if (s.monoNs > lastPoseMonoNs) {
            lastPoseMonoNs = s.monoNs
            sendPose(p, s, seq++)
        }

        val snap = s.snapshot ?: return
        if (s.snapshotMonoNs == lastSnapshotSentNs || s.monoNs - lastObstacleSentNs < SNAPSHOT_SEND_INTERVAL_NS) return
        lastSnapshotSentNs = s.snapshotMonoNs; lastObstacleSentNs = s.monoNs
        val snapSeq = seq++

        val o = obstaclesMsg
        stamp(o.getHeader(), o.getPhone(), s.snapshotMonoNs, s.snapshotUnixMs, s.mapEpoch, snapSeq)
        setCameraPose(o.getCamera(), snap.cameraXMeters, snap.cameraForwardMeters, 0f, snap.cameraYawRad)
        o.getObstacles().clear()
        for (ob in snap.obstacles) {
            val m = o.getObstacles().add()
            setRosPoint(m.getPosition(), ob.mapXMeters, ob.forwardMeters, 0f)
            m.setLengthM(d(ob.lengthMeters)); m.setWidthM(d(ob.widthMeters)); m.setHeightM(d(ob.heightMeters))
            m.setCells(ob.cells)
            m.setDistanceM(d(ob.distanceMeters)); m.setBearingDeg(d(ob.bearingDeg))
        }
        emit(p.obstacles, o)

        if (snap.markers.isNotEmpty()) {
            val mk = markersMsg
            stamp(mk.getHeader(), mk.getPhone(), s.snapshotMonoNs, s.snapshotUnixMs, s.mapEpoch, snapSeq)
            setCameraPose(mk.getCamera(), snap.cameraXMeters, snap.cameraForwardMeters, 0f, snap.cameraYawRad)
            mk.getMarkers().clear()
            for (m in snap.markers) {
                val r = mk.getMarkers().add()
                r.setId(m.id)
                setRosPoint(r.getPosition(), m.mapXMeters, m.forwardMeters, if (m.heightMeters.isFinite()) m.heightMeters else 0f)
                r.setObservations(m.observations)
                r.setSpreadM(d(m.spreadMeters))
                r.setLastSeenAgoMs(m.lastSeenAgoMs)
            }
            emit(p.markers, mk)
        }
    }

    private fun sendPose(p: Publishers, s: LinkSample, seqNo: Long) {
        val pose = s.pose
        val tracking = s.tracking && pose != null
        val c = compass.reading()
        if (c != null) {
            val m = compassMsg
            stamp(m.getHeader(), m.getPhone(), s.monoNs, s.unixMs, s.mapEpoch, seqNo)
            m.setTrueHeadingDeg(d(c.trueHeadingDeg))
            m.setMagneticHeadingDeg(d(c.magneticHeadingDeg))
            m.setDeclinationDeg(d(c.declinationDeg))
            m.setAccuracyDeg(d(c.accuracyDeg))
            m.setStatus(c.status.toByte())
            m.setPitchDeg(d(c.pitchDeg))
            m.setTracking(tracking)
            m.setVioYawDeg(if (tracking) Math.toDegrees(pose!!.yawRad.toDouble()) else Double.NaN)
            emit(p.compass, m)
        }
        if (!tracking) return
        val m = poseMsg
        stamp(m.getHeader(), null, s.monoNs, s.unixMs, s.mapEpoch, seqNo)
        setCameraPose(m.getPose(), pose!!.xMeters, pose.forwardMeters, if (pose.heightMeters.isFinite()) pose.heightMeters else 0f, pose.yawRad)
        emit(p.pose, m)

        val g = s.ground ?: return
        val gm = groundMsg
        stamp(gm.getHeader(), gm.getPhone(), s.monoNs, s.unixMs, s.mapEpoch, seqNo)
        gm.setFitValid(g.fitValid)
        gm.setCameraHeightM(d(g.cameraHeightMeters))
        gm.setSlopeDeg(d(g.slopeDeg))
        gm.setFitAgeMs(g.fitAgeMs)
        gm.setSource(if (g.fitValid) GROUND_SOURCE_RANSAC else GROUND_SOURCE_MOUNT_PRIOR)
        emit(p.ground, gm)
    }

    companion object {
        private const val TAG = "PiLink"
        const val DEFAULT_DOMAIN_ID = 0
        private const val NODE_NAME = "pixel_phone"
        private const val FRAME_ID = "phone_map"
        // ground.source values (machine-readable; the on-screen text is GroundEstimate.source).
        const val GROUND_SOURCE_RANSAC = "RANSAC"
        const val GROUND_SOURCE_MOUNT_PRIOR = "MOUNT_PRIOR"
        private const val RETRY_MS = 5_000L
        private const val PI_TIMEOUT_MS = 3_000L
        /** The Pi re-estimates the offset every second; an older one is not trusted (it resets on reconnect). */
        private const val OFFSET_MAX_AGE_MS = 30_000L
        private const val SNAPSHOT_SEND_INTERVAL_NS = 500_000_000L // obstacles/markers at 2 Hz
        /** Must match OccupancyGridMapper's defaults and the ArucoVerifier constructed in DistanceRenderer. */
        private const val MAP_CELL_M = 0.10
        private const val ARUCO_SIDE_M = 0.20
        private const val ARUCO_DICTIONARY = "DICT_7X7_1000"

        /** Like rclpy's default: reliable, volatile, keep last 10. */
        private val MONITOR_URL = Regex("""http://\d{1,3}(\.\d{1,3}){3}:\d{1,5}/""")

        private fun streamQoS() = ROS2QoSProfile().apply {
            reliability(ROS2QoSProfile.Reliability.RELIABLE)
            durability(ROS2QoSProfile.Durability.VOLATILE)
            history(ROS2QoSProfile.History.KEEP_LAST)
            depth(10)
        }

        /** Latched: late subscribers on the Pi still get the last hello / map_epoch. */
        private fun latchedQoS() = ROS2QoSProfile().apply {
            reliability(ROS2QoSProfile.Reliability.RELIABLE)
            durability(ROS2QoSProfile.Durability.TRANSIENT_LOCAL)
            history(ROS2QoSProfile.History.KEEP_LAST)
            depth(1)
        }

        /** Float settings to a clean double (0.4f would otherwise show as 0.4000000059604645). */
        private fun mm(v: Float): Double = Math.round(v * 1000.0) / 1000.0

        /** null (and non-finite) -> NaN: "no value" in the messages (3.1). */
        private fun d(v: Float?): Double = v?.toDouble() ?: Double.NaN

        /** Phone local map (x = right, forward) -> phone_map in REP-103 (x forward, y left, z up). Same as protocol.py. */
        private fun setRosPoint(p: geometry_msgs.Point, xMeters: Float, forwardMeters: Float, zMeters: Float) {
            p.setX(forwardMeters.toDouble()); p.setY(-xMeters.toDouble()); p.setZ(zMeters.toDouble())
        }

        /** Camera pose, yaw only. Phone yaw is clockwise seen from above; ROS yaw is counter-clockwise. */
        private fun setCameraPose(pose: geometry_msgs.Pose, xMeters: Float, forwardMeters: Float, zMeters: Float, yawRadClockwise: Float) {
            setRosPoint(pose.getPosition(), xMeters, forwardMeters, zMeters)
            val half = -yawRadClockwise.toDouble() / 2.0
            val q = pose.getOrientation()
            q.setX(0.0); q.setY(0.0); q.setZ(sin(half)); q.setW(cos(half))
        }
    }
}
