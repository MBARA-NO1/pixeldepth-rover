package jp.chaoscorp.pixeldepth

import android.net.Uri
import android.opengl.GLES20
import android.opengl.GLSurfaceView
import android.os.SystemClock
import android.util.Log
import android.view.Surface
import com.google.ar.core.Coordinates2d
import com.google.ar.core.DepthPoint
import com.google.ar.core.RecordingConfig
import com.google.ar.core.Session
import com.google.ar.core.TrackingState
import com.google.ar.core.exceptions.CameraNotAvailableException
import com.google.ar.core.exceptions.RecordingFailedException
import java.io.File
import java.util.ArrayDeque
import java.util.Locale
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10
import kotlin.math.sqrt

internal enum class CorrectionModelType { LINEAR, QUADRATIC }

internal data class DistanceMetrics(
    val distanceMeters: Float?, val rawDistanceMeters: Float?, val deviationMeters: Float?,
    val rawConfidence: Float?, val validDepthPixels: Int, val rawStrictPixels: Int, val method: String, val sampleCount: Int,
    val tracking: Boolean, val status: String,
    val leftDistanceMeters: Float?, val centerDistanceMeters: Float?, val rightDistanceMeters: Float?,
    val leftValidPixels: Int, val centerValidPixels: Int, val rightValidPixels: Int,
    val stage1Passed: Boolean, val correctedDistanceMeters: Float?, val stage2Passed: Boolean,
    val finalSource: String, val arucoId: Int?, val arucoRangeMeters: Float?, val arucoZMeters: Float?,
    val calibrationCount: Int, val correctionA: Float?, val correctionB: Float?, val correctionC: Float?,
    val correctionModelType: String?, val inlierRatio: Float?, val validationRms: Float?,
    val calibrationMode: Boolean, val rawSampleReason: String, val calibrationPairsAddedThisFrame: Int,
    val arucoMarkers: List<ArucoMarkerMeasurement>, val pointCloud: PointCloudStats?,
    val occupancySnapshot: OccupancyMapSnapshot?, val localPose: LocalCameraPose?, val trackingFailureReason: String
)

/** All files written by one recording. */
internal data class RecordingFiles(
    val video: File, val csv: File, val pointCloud: File, val occupancyCsv: File,
    val occupancyPng: File, val trajectory: File, val obstacles: File, val markers: File
) {
    fun all(): List<File> = listOf(video, csv, pointCloud, occupancyCsv, occupancyPng, trajectory, obstacles, markers)
}

internal interface DistanceRendererListener {
    fun onMetrics(metrics: DistanceMetrics)
    fun onRecordingStarted()
    fun onRecordingFinished(files: RecordingFiles)
    fun onRendererError(message: String)
    /** Called on the GL thread at about [DistanceRenderer.LINK_SAMPLE_INTERVAL_MS]. Must not block. */
    fun onLinkSample(sample: LinkSample) {}
}

/**
 * State for the phone→Pi link (PHONE_PI_INTERFACE.md). [monoNs] is on the SystemClock.elapsedRealtimeNanos() clock:
 * the ARCore capture timestamp when it is plausible on that clock, otherwise the time Session.update() returned.
 */
internal data class LinkSample(
    val monoNs: Long,
    val unixMs: Long,
    val arcoreTimestampNs: Long,
    /** "arcore" if [monoNs] is the ARCore capture timestamp, "update" if it is the time update() returned. */
    val timeSource: String,
    val mapEpoch: Int,
    val mapEpochReason: String,
    val tracking: Boolean,
    val pose: LocalCameraPose?,
    val ground: GroundEstimate?,
    val snapshot: OccupancyMapSnapshot?,
    val snapshotMonoNs: Long,
    val snapshotUnixMs: Long
)

private data class RawDepthSample(
    val rangeMeters: Float, val meanConfidence: Float, val validPixels: Int,
    val strictPixels: Int, val depthImageTimestamp: Long, val reason: String,
    /** Optical-axis depth (what the sensor actually reports); range = zMeters * rayFactor. */
    val zMeters: Float = rangeMeters, val rayFactor: Float = 1f,
    /** Marker samples only: PnP-plane depth over the same pixels, and the MAD of per-pixel residuals. */
    val refZMeters: Float? = null, val residualMadMeters: Float? = null
)
private data class SectorDepthResult(
    val leftMeters: Float?, val centerMeters: Float?, val rightMeters: Float?,
    val leftCount: Int, val centerCount: Int, val rightCount: Int
)
internal data class ArucoMarkerMeasurement(
    val observation: ArucoObservation,
    val rawDistanceMeters: Float?,
    val rawConfidenceMean: Float?,
    val rawValidPixels: Int,
    val rawStrictPixels: Int,
    val rawStatus: String,
    /** Raw optical-axis depth (median of strict pixels) and the PnP-plane depth over the same pixels. */
    val rawZMeters: Float? = null,
    val refZMeters: Float? = null,
    val residualMadMeters: Float? = null
)

/** Calibration pair in the optical-axis Z domain: raw = Raw Depth Z, aruco = PnP-plane Z. */
private data class CalibrationPair(val raw: Float, val aruco: Float, val seq: Long) {
    val bin: Int get() = (aruco / CALIBRATION_BIN_M).toInt()
}
private const val CALIBRATION_BIN_M = 0.25f

private data class CorrectionModel(
    val type: CorrectionModelType,
    val a: Float,
    val b: Float,
    val c: Float = 0f,
    val trainMin: Float,
    val trainMax: Float,
    val testRms: Float,
    val testMaxError: Float,
    val trainCount: Int,
    val testCount: Int,
    val inlierRatio: Float = 1.0f
) {
    /** Maps Raw Depth optical-axis Z to corrected Z. Multiply by the ray factor to get range. */
    fun correct(raw: Float): Float {
        return when (type) {
            CorrectionModelType.LINEAR -> a * raw + b
            CorrectionModelType.QUADRATIC -> c * raw * raw + a * raw + b
        }
    }
    /** Quadratics extrapolate badly, so they get a much smaller margin outside the training range. */
    fun covers(raw: Float): Boolean {
        val margin = if (type == CorrectionModelType.LINEAR) 0.25f else 0.10f
        return raw in (trainMin - margin)..(trainMax + margin)
    }
}

/**
 * ARCore loop: raw-only first-stage validation, ArUco-calibrated correction, and the
 * ground-obstacle map. All public mutators must be called on the GL thread (use queueEvent).
 */
internal class DistanceRenderer(private val listener: DistanceRendererListener) : GLSurfaceView.Renderer {
    private val background = CameraBackgroundRenderer()
    private val pointCloudProcessor = PointCloudProcessor()
    private val occupancyMapper = OccupancyGridMapper()
    private val aruco = ArucoVerifier(0.20f)
    val arucoAvailable: Boolean get() = aruco.available
    val arucoDiagnostic: String get() = aruco.diagnostic
    val arucoRuntimeDiagnostic: String get() = aruco.runtimeDiagnostic
    @Volatile private var session: Session? = null
    @Volatile private var displayRotation: Int = Surface.ROTATION_0
    private var targetX: Float = 0f
    private var targetY: Float = 0f
    private var viewWidth = 1
    private var viewHeight = 1
    private val rawHistory = ArrayDeque<Float>()
    private val correctedHistory = ArrayDeque<Float>()
    private val historyLimit = 9
    private var lastUiUpdateMs = 0L
    private val lastPairByIdNs = HashMap<Int, Long>()
    /** Camera-image timestamp of the observation last turned into a pair, per marker ID. */
    private val lastPairObservationTsById = HashMap<Int, Long>()
    private var pairSeq = 0L
    private val calibrationPairs = ArrayList<CalibrationPair>()
    private var correctionModel: CorrectionModel? = null
    @Volatile var calibrationMode: Boolean = false
        private set
    @Volatile var isRecording: Boolean = false
        private set
    private var recordingFiles: RecordingFiles? = null
    private val pointCloudRows = ArrayList<String>(20000)
    private var lastPointCloudExportNs = 0L
    private val csvRows = ArrayList<String>(4096)
    private val trajectoryRows = ArrayList<String>(8192)
    private val obstacleRows = ArrayList<String>(4096)
    private var lastObstacleExportMs = 0L
    private var lastAcceptedDepthTimestamp = Long.MIN_VALUE
    private var lastRawSampleFailure = "未取得"
    private var latestSnapshot: OccupancyMapSnapshot? = null
    private var lastSnapshotMs = 0L
    private var lastErrorReportMs = 0L

    // Local map generation for the Pi link: bumped whenever the map origin may have changed.
    @Volatile private var mapEpoch = 0
    @Volatile private var mapEpochReason = "start"
    private var nextLinkSampleMs = 0L
    private var latestSnapshotMonoNs = 0L
    private var latestSnapshotUnixMs = 0L

    private fun bumpMapEpoch(reason: String) { mapEpochReason = reason; mapEpoch++ }

    fun attachSession(newSession: Session) {
        // ARCore may not restore the same world origin after pause/resume, so the Pi re-aligns.
        if (session != null) bumpMapEpoch("arcore_session_resumed")
        session = newSession
        if (background.textureId != 0) background.attachSession(newSession)
        if (viewWidth > 1 && viewHeight > 1) newSession.setDisplayGeometry(displayRotation, viewWidth, viewHeight)
    }
    fun setDisplayRotation(rotation: Int) { displayRotation = rotation }
    /** GL thread only. */
    fun setTargetPoint(x: Float, y: Float) {
        targetX = x.coerceIn(0f, viewWidth.toFloat()); targetY = y.coerceIn(0f, viewHeight.toFloat())
        rawHistory.clear(); correctedHistory.clear()
    }
    /** GL thread only. */
    fun setCalibrationMode(enabled: Boolean) {
        calibrationMode = enabled
        if (enabled) clearCalibration()
    }
    fun clearCalibration() {
        calibrationPairs.clear(); correctionModel = null; correctedHistory.clear()
        lastPairByIdNs.clear(); lastPairObservationTsById.clear()
    }
    /** GL thread only. */
    fun resetOccupancyMap() {
        occupancyMapper.reset(); pointCloudProcessor.reset(); lastAcceptedDepthTimestamp = Long.MIN_VALUE; latestSnapshot = null
        bumpMapEpoch("map_reset_by_user")
    }

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES20.glClearColor(0f, 0f, 0f, 1f); background.createOnGlThread(); session?.let { background.attachSession(it) }
    }
    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        viewWidth = width.coerceAtLeast(1); viewHeight = height.coerceAtLeast(1)
        targetX = viewWidth / 2f; targetY = viewHeight / 2f
        GLES20.glViewport(0, 0, width, height); session?.setDisplayGeometry(displayRotation, width, height)
    }

    override fun onDrawFrame(gl: GL10?) {
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)
        val activeSession = session ?: return
        try {
            val frame = activeSession.update()
            val updateMonoNs = SystemClock.elapsedRealtimeNanos(); val updateUnixMs = System.currentTimeMillis()
            // Observation time for the Pi link. On Pixel 6a the ARCore frame timestamp is on the elapsedRealtime
            // clock and ~150-180 ms before update() returns (measured 2026-12-04); use it when it is plausible.
            val captureLagNs = updateMonoNs - frame.timestamp
            val captureTimeValid = frame.timestamp > 0L && captureLagNs in 0L..MAX_CAPTURE_LAG_NS
            val frameMonoNs = if (captureTimeValid) frame.timestamp else updateMonoNs
            val frameUnixMs = if (captureTimeValid) updateUnixMs - captureLagNs / 1_000_000L else updateUnixMs
            background.draw(frame)
            val nowMs = SystemClock.elapsedRealtime()
            val tracking = frame.camera.trackingState == TrackingState.TRACKING
            // Raw Depth is acquired once per frame and shared by every sampler below.
            val depth = if (tracking) RawDepthFrame.acquire(frame) { lastRawSampleFailure = it } else null
            var pointCloudFrame: PointCloudFrame? = null
            if (tracking) {
                val pose = frame.camera.pose
                pointCloudFrame = depth?.let { pointCloudProcessor.process(it, pose, nowMs) }
                occupancyMapper.update(pointCloudFrame?.points ?: emptyList(), pose, nowMs)
                if (nowMs - lastSnapshotMs >= SNAPSHOT_INTERVAL_MS) {
                    lastSnapshotMs = nowMs
                    latestSnapshot = occupancyMapper.getSnapshot()
                    latestSnapshotMonoNs = frameMonoNs; latestSnapshotUnixMs = frameUnixMs
                    if (isRecording && nowMs - lastObstacleExportMs >= OBSTACLE_EXPORT_INTERVAL_MS) {
                        lastObstacleExportMs = nowMs; appendObstacleRows(frame.timestamp, latestSnapshot!!)
                    }
                }
            }
            val pointCloudStats = pointCloudFrame?.stats ?: if (tracking) pointCloudProcessor.latestFrame()?.stats else null
            val localPose = if (tracking) occupancyMapper.cameraLocalPose(frame.camera.pose) else null
            var raw: RawDepthSample? = null
            var rawRange: Float? = null
            var rawConf: Float? = null
            var rawPixels = 0
            var rawStrictPixels = 0
            var rawReason = "tracking待機"
            var stage1 = false
            var corrected: Float? = null
            var stage2 = false
            var finalDistance: Float? = null
            var finalSource = "NONE"
            var deviation: Float? = null
            var status = "深度を取得中"
            var sectors: SectorDepthResult? = null
            var marker: ArucoObservation? = null
            var markerMeasurements: List<ArucoMarkerMeasurement> = emptyList()
            var pairsAddedThisFrame = 0

            if (tracking) {
                sectors = depth?.let { sampleDepthSectors(frame, it) }
                raw = depth?.let { sampleRawDepthAt(frame, it, targetX, targetY) }
                rawRange = raw?.rangeMeters
                rawConf = raw?.meanConfidence
                rawPixels = raw?.validPixels ?: 0
                rawStrictPixels = raw?.strictPixels ?: 0
                rawReason = raw?.reason ?: lastRawSampleFailure

                val observations = aruco.detect(frame)
                marker = observations.firstOrNull()
                // Register each marker's PnP position in the map (pose captured with the camera image).
                observations.forEach { occupancyMapper.addMarkerObservation(it, nowMs) }
                markerMeasurements = observations.map { observation ->
                    // Never pair a delayed asynchronous marker detection with unrelated current depth.
                    // The camera image and the *depth image* timestamps must be close enough for the ROI to be
                    // valid. (The depth image can be older than the ARCore frame, so compare with its own stamp.)
                    val ageNs = if (depth != null) kotlin.math.abs(depth.timestampNs - observation.timestampNs) else Long.MAX_VALUE
                    val sample = if (ageNs <= MAX_MARKER_DEPTH_AGE_NS && depth != null) sampleRawDepthInMarker(frame, depth, observation) else null
                    ArucoMarkerMeasurement(
                        observation, sample?.rangeMeters, sample?.meanConfidence, sample?.validPixels ?: 0,
                        sample?.strictPixels ?: 0, sample?.reason ?: lastRawSampleFailure,
                        rawZMeters = sample?.zMeters, refZMeters = sample?.refZMeters, residualMadMeters = sample?.residualMadMeters
                    )
                }
                if (calibrationMode) {
                    val now = System.nanoTime()
                    for (measurement in markerMeasurements) {
                        if (tryAddCalibrationPair(measurement, now)) pairsAddedThisFrame++
                    }
                    if (pairsAddedThisFrame > 0) correctionModel = fitCorrection(calibrationPairs)
                }

                raw?.let { sample ->
                    if (sample.validPixels > 0) {
                        // Only a new depth image is an independent sample; re-rendered frames must not
                        // inflate the stability count of either history.
                        val isNewDepth = sample.depthImageTimestamp != lastAcceptedDepthTimestamp
                        if (isNewDepth) {
                            rawHistory.addLast(sample.rangeMeters)
                            while (rawHistory.size > historyLimit) rawHistory.removeFirst()
                            lastAcceptedDepthTimestamp = sample.depthImageTimestamp
                        }
                        deviation = standardDeviation(rawHistory)
                        // Stage 1 intentionally uses Raw Depth metrics only. ArUco is not consulted here.
                        stage1 = sample.strictPixels >= MIN_STRICT_PIXELS && sample.meanConfidence >= MIN_MEAN_CONFIDENCE &&
                            rawHistory.size >= MIN_STABLE_FRAMES && (deviation ?: Float.MAX_VALUE) <= MAX_TEMPORAL_STD
                        if (stage1) {
                            finalDistance = median(rawHistory); finalSource = "RAW_ACCEPTED"
                        } else {
                            val model = correctionModel
                            // The model works in the optical-axis Z domain; convert back to range afterwards.
                            if (model != null && model.covers(sample.zMeters)) {
                                val c = model.correct(sample.zMeters) * sample.rayFactor
                                corrected = c
                                if (c.isFinite() && c in 0.12f..8.0f) {
                                    if (isNewDepth || correctedHistory.isEmpty()) {
                                        correctedHistory.addLast(c); while (correctedHistory.size > historyLimit) correctedHistory.removeFirst()
                                    }
                                    val correctedStd = standardDeviation(correctedHistory)
                                    stage2 = model.testCount >= MIN_TEST_PAIRS && model.testRms <= MAX_MODEL_RMS &&
                                        model.testMaxError <= MAX_MODEL_MAX_ERROR && correctedHistory.size >= MIN_STABLE_FRAMES &&
                                        (correctedStd ?: Float.MAX_VALUE) <= MAX_TEMPORAL_STD
                                    if (stage2) { finalDistance = median(correctedHistory); finalSource = "ARUCO_CORRECTED" }
                                }
                            }
                        }
                    }
                }

                if (finalDistance == null) {
                    // Legacy Depth Point fallback, labelled separately and never used as Raw Depth validation.
                    val hit = frame.hitTest(targetX, targetY).firstOrNull { it.trackable is DepthPoint }?.distance
                    if (hit != null && hit.isFinite() && hit in 0.12f..8.0f) {
                        finalDistance = hit; finalSource = "DEPTH_POINT_FALLBACK"
                    }
                }
                status = when {
                    stage1 -> "第1段階合格 · Raw Depth採用"
                    stage2 -> "第1段階不合格 → 補正 → 第2段階合格"
                    finalSource == "DEPTH_POINT_FALLBACK" -> "Raw Depth検証不合格 · Depth Point補完 (別系統)"
                    raw == null -> "Raw Depth取得不可 · $rawReason"
                    correctionModel == null -> "Raw Depth第1段階不合格 · ArUco校正データ不足 (${calibrationProgressText()})"
                    else -> "Raw Depth不合格 · 補正後も再検証不合格"
                }
                status += " · $rawReason"
                if (calibrationMode) status += " · 校正 ${calibrationProgressText()}"
            } else {
                rawHistory.clear(); correctedHistory.clear(); status = "ARトラッキング待機中"
            }

            val model = correctionModel
            val metrics = DistanceMetrics(
                distanceMeters = finalDistance, rawDistanceMeters = rawRange, deviationMeters = deviation,
                rawConfidence = rawConf, validDepthPixels = rawPixels, rawStrictPixels = rawStrictPixels,
                method = when (finalSource) { "RAW_ACCEPTED" -> "RAW"; "ARUCO_CORRECTED" -> "RAW+ARUCO"; "DEPTH_POINT_FALLBACK" -> "HIT"; else -> "NONE" },
                sampleCount = rawHistory.size, tracking = tracking, status = status,
                leftDistanceMeters = sectors?.leftMeters, centerDistanceMeters = sectors?.centerMeters, rightDistanceMeters = sectors?.rightMeters,
                leftValidPixels = sectors?.leftCount ?: 0, centerValidPixels = sectors?.centerCount ?: 0, rightValidPixels = sectors?.rightCount ?: 0,
                stage1Passed = stage1, correctedDistanceMeters = corrected, stage2Passed = stage2, finalSource = finalSource,
                arucoId = marker?.id, arucoRangeMeters = marker?.rangeMeters, arucoZMeters = marker?.zMeters,
                calibrationCount = calibrationPairs.size, correctionA = model?.a, correctionB = model?.b, correctionC = model?.c,
                correctionModelType = model?.type?.name, inlierRatio = model?.inlierRatio, validationRms = model?.testRms,
                calibrationMode = calibrationMode, rawSampleReason = rawReason,
                calibrationPairsAddedThisFrame = pairsAddedThisFrame, arucoMarkers = markerMeasurements, pointCloud = pointCloudStats,
                occupancySnapshot = if (tracking) latestSnapshot else null,
                localPose = localPose, trackingFailureReason = frame.camera.trackingFailureReason.name
            )
            if (isRecording && frame.timestamp > 0L) { appendCsvRow(frame.timestamp, metrics); appendPointCloudCsv(frame.timestamp, pointCloudFrame); appendTrajectoryRow(frame.timestamp, frame.camera.pose, metrics) }
            if (nowMs - lastUiUpdateMs >= 120L) { lastUiUpdateMs = nowMs; listener.onMetrics(metrics) }
            if (nowMs >= nextLinkSampleMs) {
                // Fixed schedule rather than "interval since last": at ~30 fps the latter rounds up to every 4th frame (7.5 Hz).
                nextLinkSampleMs = if (nowMs - nextLinkSampleMs > LINK_SAMPLE_INTERVAL_MS) nowMs + LINK_SAMPLE_INTERVAL_MS
                    else nextLinkSampleMs + LINK_SAMPLE_INTERVAL_MS
                listener.onLinkSample(LinkSample(
                    monoNs = frameMonoNs, unixMs = frameUnixMs, arcoreTimestampNs = frame.timestamp,
                    timeSource = if (captureTimeValid) "arcore" else "update",
                    mapEpoch = mapEpoch, mapEpochReason = mapEpochReason, tracking = tracking,
                    pose = localPose, ground = if (tracking) occupancyMapper.groundEstimate(nowMs) else null,
                    snapshot = if (tracking) latestSnapshot else null,
                    snapshotMonoNs = latestSnapshotMonoNs, snapshotUnixMs = latestSnapshotUnixMs
                ))
            }
        } catch (e: CameraNotAvailableException) {
            listener.onRendererError("カメラを利用できません。ほかのカメラアプリを終了してください。")
        } catch (e: Exception) {
            // Never swallow silently: always log, and surface to the UI at most every 2 s.
            Log.e(TAG, "onDrawFrame failed", e)
            val nowMs = SystemClock.elapsedRealtime()
            if (nowMs - lastErrorReportMs >= 2000L) {
                lastErrorReportMs = nowMs
                listener.onRendererError("フレーム処理エラー: ${e.javaClass.simpleName}: ${e.message ?: "詳細なし"}")
            }
        }
    }

    /**
     * Left / centre / right thirds of the *screen*. The depth image is in sensor orientation, so each
     * depth pixel is mapped to normalized view coordinates before being assigned to a sector.
     * Only the middle 60 % of the screen height is used for this forward-distance indicator.
     */
    private fun sampleDepthSectors(frame: com.google.ar.core.Frame, depth: RawDepthFrame): SectorDepthResult? {
        val tex = floatArrayOf(0f, 0f, 1f, 0f, 0f, 1f)
        val v = FloatArray(6)
        frame.transformCoordinates2d(Coordinates2d.TEXTURE_NORMALIZED, tex, Coordinates2d.VIEW_NORMALIZED, v)
        val ux = v[2] - v[0]; val uy = v[3] - v[1]; val tx = v[4] - v[0]; val ty = v[5] - v[1]
        val w = depth.width; val h = depth.height
        val vals = arrayOf(ArrayList<Float>(), ArrayList<Float>(), ArrayList<Float>())
        val step = (minOf(w, h) / 80).coerceAtLeast(1)
        for (y in 0 until h step step) for (x in 0 until w step step) {
            val u = (x + 0.5f) / w; val t = (y + 0.5f) / h
            val vx = v[0] + ux * u + tx * t
            val vy = v[1] + uy * u + ty * t
            if (vx !in 0f..1f || vy !in 0.2f..0.8f) continue
            val mm = depth.depthMmAt(x, y); val conf = depth.confidenceAt(x, y)
            if (mm !in 120..8000 || conf < MIN_RAW_CONFIDENCE) continue
            val z = mm / 1000f; val nx = (x - depth.cx) / depth.fx; val ny = (y - depth.cy) / depth.fy
            vals[when { vx < 1f / 3f -> 0; vx < 2f / 3f -> 1; else -> 2 }].add(z * sqrt(1f + nx * nx + ny * ny))
        }
        return SectorDepthResult(median(vals[0], 5), median(vals[1], 5), median(vals[2], 5), vals[0].size, vals[1].size, vals[2].size)
    }

    /** Samples valid Raw Depth pixels from the inner polygon of a detected marker. */
    private fun sampleRawDepthInMarker(frame: com.google.ar.core.Frame, depth: RawDepthFrame, observation: ArucoObservation): RawDepthSample? {
        return try {
            val imageCorners = observation.cornersImage
            if (imageCorners.size != 8) {
                lastRawSampleFailure = "マーカー四隅データ不正"
                return null
            }
            val uv = FloatArray(8)
            frame.transformCoordinates2d(Coordinates2d.IMAGE_PIXELS, imageCorners, Coordinates2d.TEXTURE_NORMALIZED, uv)
            val polygon = ArrayList<Point2fLocal>(4)
            for (i in 0 until 4) {
                val u = uv[i * 2]; val v = uv[i * 2 + 1]
                if (!u.isFinite() || !v.isFinite() || u !in 0f..1f || v !in 0f..1f) {
                    lastRawSampleFailure = "マーカーがDepth画像の対応領域外"
                    return null
                }
                polygon.add(Point2fLocal(u * depth.width, v * depth.height))
            }
            // Erode toward the centroid to reduce background contamination at marker edges.
            val cx = polygon.map { it.x }.average().toFloat()
            val cy = polygon.map { it.y }.average().toFloat()
            val inner = polygon.map { Point2fLocal(cx + (it.x - cx) * 0.68f, cy + (it.y - cy) * 0.68f) }
            val minX = inner.minOf { it.x }.toInt().coerceIn(0, depth.width - 1)
            val maxX = inner.maxOf { it.x }.toInt().coerceIn(0, depth.width - 1)
            val minY = inner.minOf { it.y }.toInt().coerceIn(0, depth.height - 1)
            val maxY = inner.maxOf { it.y }.toInt().coerceIn(0, depth.height - 1)
            if (maxX < minX || maxY < minY) {
                lastRawSampleFailure = "Depth画像上のROIが小さすぎます"
                return null
            }
            // PnP marker plane n·X = n·t (OpenCV camera frame). For a depth pixel with ray d = (u, v, 1)
            // the plane depth is Z = (n·t) / (n·d). This compares each Raw Depth pixel with the PnP depth of
            // the *same* pixel, so a tilted marker no longer biases the pair the way a single centre range did.
            val nX = observation.normalX; val nY = observation.normalY; val nZ = observation.normalZ
            val tX = observation.tvecX; val tY = observation.tvecY; val tZ = observation.zMeters
            val planeD = if (nX != null && nY != null && nZ != null && tX != null && tY != null && tZ != null)
                nX * tX + nY * tY + nZ * tZ else null
            val values = ArrayList<Float>(); val confValues = ArrayList<Int>()
            val strictValues = ArrayList<Float>(); val strictConfValues = ArrayList<Int>()
            val strictResiduals = ArrayList<Float>()
            val roiW = maxX - minX + 1; val roiH = maxY - minY + 1
            val stride = maxOf(1, minOf(roiW, roiH) / 12)
            for (y in minY..maxY step stride) for (x in minX..maxX step stride) {
                if (!pointInPolygon(x + 0.5f, y + 0.5f, inner)) continue
                val mm = depth.depthMmAt(x, y); val c = depth.confidenceAt(x, y)
                if (mm in 120..8000) {
                    val zRaw = mm / 1000f
                    values.add(zRaw); confValues.add(c)
                    if (c >= MIN_RAW_CONFIDENCE) {
                        strictValues.add(zRaw); strictConfValues.add(c)
                        if (planeD != null) {
                            val denom = nX!! * ((x - depth.cx) / depth.fx) + nY!! * ((y - depth.cy) / depth.fy) + nZ!!
                            if (kotlin.math.abs(denom) > 1e-3f) {
                                val zPlane = planeD / denom
                                if (zPlane.isFinite() && zPlane in 0.10f..10f) strictResiduals.add(zRaw - zPlane)
                            }
                        }
                    }
                }
            }
            if (values.isEmpty()) {
                lastRawSampleFailure = "マーカー内部ROIに有効Depth画素なし"
                return null
            }
            // Prefer the high-confidence subset. Fall back to all valid pixels only for
            // diagnostic display; such a sample cannot pass calibration quality gates.
            val selectedValues = if (strictValues.size >= MIN_STRICT_PIXELS) strictValues else values
            val z = median(selectedValues, 1) ?: return null
            val nx = (cx - depth.cx) / depth.fx; val ny = (cy - depth.cy) / depth.fy
            val factor = sqrt(1f + nx * nx + ny * ny)
            val confidenceForQuality = if (strictConfValues.isNotEmpty()) strictConfValues else confValues
            val mean = confidenceForQuality.average().toFloat() / 255f
            // Reference Z = raw Z minus the median paired residual (robust to edge/background pixels).
            // The MAD of the residuals measures how well Raw Depth agrees with a flat marker plane.
            var refZ: Float? = null; var mad: Float? = null
            if (strictResiduals.size >= MIN_STRICT_PIXELS && strictValues.size >= MIN_STRICT_PIXELS) {
                val medRes = median(strictResiduals, 1)!!
                refZ = z - medRes
                mad = median(strictResiduals.map { kotlin.math.abs(it - medRes) }, 1)
            }
            val reason = "ROI ${values.size}px strict=${strictValues.size} strictConf=${String.format(Locale.US, "%.2f", mean)}" +
                (if (mad != null) " planeMAD=${String.format(Locale.US, "%.3f", mad)}" else "") + " depthTs=${depth.timestampNs}"
            lastRawSampleFailure = reason
            RawDepthSample(z * factor, mean, values.size, strictValues.size, depth.timestampNs, reason,
                zMeters = z, rayFactor = factor, refZMeters = refZ, residualMadMeters = mad)
        } catch (t: Throwable) {
            lastRawSampleFailure = "マーカーRawDepth例外: ${t.javaClass.simpleName}"
            null
        }
    }

    private data class Point2fLocal(val x: Float, val y: Float)
    private fun pointInPolygon(x: Float, y: Float, polygon: List<Point2fLocal>): Boolean {
        var inside = false; var j = polygon.size - 1
        for (i in polygon.indices) {
            val xi = polygon[i].x; val yi = polygon[i].y; val xj = polygon[j].x; val yj = polygon[j].y
            if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi + 1e-9f) + xi) inside = !inside
            j = i
        }
        return inside
    }

    /** 5x5 Raw Depth sample at a view point. Low-confidence pixels are kept for diagnostics only. */
    private fun sampleRawDepthAt(frame: com.google.ar.core.Frame, depth: RawDepthFrame, sampleViewX: Float, sampleViewY: Float): RawDepthSample? {
        val view = floatArrayOf(sampleViewX, sampleViewY); val uv = FloatArray(2)
        frame.transformCoordinates2d(Coordinates2d.VIEW, view, Coordinates2d.TEXTURE_NORMALIZED, uv)
        if (!uv[0].isFinite() || !uv[1].isFinite() || uv[0] !in 0f..1f || uv[1] !in 0f..1f) {
            lastRawSampleFailure = "View→Depth画像座標変換が範囲外"
            return null
        }
        val w = depth.width; val h = depth.height
        val x0 = (uv[0] * w).toInt().coerceIn(0, w - 1); val y0 = (uv[1] * h).toInt().coerceIn(0, h - 1)
        val values = ArrayList<Float>(25); val confidences = ArrayList<Int>(25)
        val strictValues = ArrayList<Float>(25); val strictConfidences = ArrayList<Int>(25)
        for (dy in -2..2) for (dx in -2..2) {
            val x = x0 + dx; val y = y0 + dy; if (x !in 0 until w || y !in 0 until h) continue
            val mm = depth.depthMmAt(x, y); val c = depth.confidenceAt(x, y)
            if (mm in 120..8000) {
                values.add(mm / 1000f); confidences.add(c)
                if (c >= MIN_RAW_CONFIDENCE) { strictValues.add(mm / 1000f); strictConfidences.add(c) }
            }
        }
        if (values.isEmpty()) {
            lastRawSampleFailure = "サンプル5x5に有効Depth画素なし"
            return null
        }
        val selectedValues = if (strictValues.size >= MIN_STRICT_PIXELS) strictValues else values
        val z = median(selectedValues, 1) ?: return null
        val nx = (x0 - depth.cx) / depth.fx; val ny = (y0 - depth.cy) / depth.fy
        val factor = sqrt(1f + nx * nx + ny * ny)
        val qualityConfidences = if (strictConfidences.isNotEmpty()) strictConfidences else confidences
        val mean = qualityConfidences.average().toFloat() / 255f
        lastRawSampleFailure = "OK"
        return RawDepthSample(z * factor, mean, values.size, strictValues.size, depth.timestampNs,
            "${values.size}/25画素・strict=${strictValues.size}・strictConf=${String.format(Locale.US, "%.2f", mean)}・depthTs=${depth.timestampNs}",
            zMeters = z, rayFactor = factor)
    }

    private fun median(values: Collection<Float>, minCount: Int = 1): Float? {
        if (values.size < minCount) return null
        val s = values.sorted(); return if (s.size % 2 == 1) s[s.size / 2] else (s[s.size / 2 - 1] + s[s.size / 2]) / 2f
    }
    private fun standardDeviation(values: Collection<Float>): Float? {
        if (values.size < 2) return null
        val mean = values.average().toFloat(); return sqrt(values.map { (it - mean) * (it - mean) }.average().toFloat())
    }

    /**
     * Quality gates for one marker measurement; stores the pair in its 0.25 m distance band.
     * Returns true if a pair was added.
     */
    private fun tryAddCalibrationPair(m: ArucoMarkerMeasurement, nowNs: Long): Boolean {
        val obs = m.observation
        val rawZ = m.rawZMeters ?: return false
        val refZ = m.refZMeters ?: return false
        // Cached detections are re-delivered on every GL frame: one pair per camera image per marker.
        if (lastPairObservationTsById[obs.id] == obs.timestampNs) return false
        val last = lastPairByIdNs[obs.id]
        if (last != null && nowNs - last < MIN_PAIR_INTERVAL_NS) return false
        if (m.rawValidPixels < MIN_MARKER_VALID_PIXELS || m.rawStrictPixels < MIN_STRICT_PIXELS ||
            (m.rawConfidenceMean ?: 0f) < MIN_STRICT_MEAN_CONFIDENCE) return false
        if (rawZ !in 0.20f..5.0f || refZ !in 0.20f..5.0f) return false
        // Small or strongly tilted markers give unstable PnP; reject them instead of letting RANSAC cope.
        if (obs.cornerAreaPixels < MIN_MARKER_AREA_PX) return false
        if ((obs.viewAngleCos() ?: 0f) < MIN_MARKER_VIEW_COS) return false
        // Raw Depth must look like a flat plane over the ROI (no background bleed / mixed surfaces).
        val mad = m.residualMadMeters ?: return false
        if (mad > maxOf(MAX_PLANE_MAD_M, MAX_PLANE_MAD_REL * refZ)) return false
        // A >50 % disagreement is a mismatch (wrong surface, stale depth), not a calibratable error.
        if (kotlin.math.abs(rawZ - refZ) > 0.5f * refZ) return false

        val pair = CalibrationPair(rawZ, refZ, pairSeq++)
        calibrationPairs.add(pair)
        // Per-band cap: a fixed mount sees the same distance for minutes and must not swamp the fit.
        val sameBin = calibrationPairs.filter { it.bin == pair.bin }
        if (sameBin.size > MAX_PAIRS_PER_BIN) calibrationPairs.remove(sameBin.minByOrNull { it.seq }!!)
        if (calibrationPairs.size > MAX_CALIBRATION_PAIRS) {
            // Evict the oldest pair of the most populated band, keeping the distance coverage.
            val fullest = calibrationPairs.groupBy { it.bin }.maxByOrNull { it.value.size }!!.value
            calibrationPairs.remove(fullest.minByOrNull { it.seq }!!)
        }
        lastPairByIdNs[obs.id] = nowNs
        lastPairObservationTsById[obs.id] = obs.timestampNs
        return true
    }

    private fun calibrationBinCount(): Int = calibrationPairs.map { it.bin }.distinct().size
    private fun calibrationProgressText(): String =
        "${calibrationPairs.size}/${MIN_CALIBRATION_PAIRS}組 距離帯${calibrationBinCount()}/$MIN_CALIBRATION_BINS"

    /** Each distance band gets equal total weight, so one heavily sampled distance cannot dominate. */
    private fun binWeights(pairs: List<CalibrationPair>): DoubleArray {
        val counts = pairs.groupingBy { it.bin }.eachCount()
        return DoubleArray(pairs.size) { 1.0 / counts.getValue(pairs[it].bin) }
    }

    private fun inlierTolerance(z: Float): Float = maxOf(RANSAC_MIN_TOL_M, RANSAC_REL_TOL * z)

    /**
     * Calibration in the optical-axis Z domain:
     * 1. deterministic exhaustive RANSAC (all pair hypotheses, distance-proportional tolerance,
     *    band-weighted scoring) + least-squares refinement,
     * 2. band-weighted least squares for linear / quadratic models fitted on all inliers,
     * 3. leave-one-out cross-validation for the error estimate and the model choice.
     */
    private fun fitCorrection(pairs: List<CalibrationPair>): CorrectionModel? {
        if (pairs.size < MIN_CALIBRATION_PAIRS) return null
        val inliers = robustInliers(pairs)
        if (inliers.size < MIN_CALIBRATION_PAIRS) return null
        val inlierRatio = inliers.size.toFloat() / pairs.size.toFloat()
        if (inlierRatio < MIN_INLIER_RATIO) return null
        val rawSpan = inliers.maxOf { it.raw } - inliers.minOf { it.raw }
        if (rawSpan < MIN_CALIBRATION_RAW_SPAN) return null
        val bins = inliers.map { it.bin }.distinct().size
        if (bins < MIN_CALIBRATION_BINS) return null

        val weights = binWeights(inliers)
        val linear = buildModel(inliers, weights, 1, inlierRatio)?.takeIf { it.a in MIN_SLOPE..MAX_SLOPE }
        val quadratic = if (bins >= 4 && rawSpan >= 1.0f && inliers.size >= 12) {
            buildModel(inliers, weights, 2, inlierRatio)?.takeIf { q ->
                // Must stay monotonic and near-unit slope over the whole training range.
                val d0 = q.a + 2f * q.c * q.trainMin; val d1 = q.a + 2f * q.c * q.trainMax
                d0 in MIN_SLOPE..MAX_SLOPE && d1 in MIN_SLOPE..MAX_SLOPE
            }
        } else null
        // Prefer the simpler model unless the quadratic clearly wins out-of-sample.
        return when {
            linear != null && quadratic != null -> if (quadratic.testRms < linear.testRms * 0.85f) quadratic else linear
            else -> linear ?: quadratic
        }
    }

    private fun robustInliers(pairs: List<CalibrationPair>): List<CalibrationPair> {
        val w = binWeights(pairs)
        fun select(a: Double, b: Double) = pairs.filter { kotlin.math.abs(a * it.raw + b - it.aruco) <= inlierTolerance(it.aruco) }
        var bestScore = -1.0; var bestA = 1.0; var bestB = 0.0
        // n ≤ MAX_CALIBRATION_PAIRS, so all n(n−1)/2 hypotheses are affordable and the result is deterministic.
        for (i in pairs.indices) for (j in i + 1 until pairs.size) {
            val dx = (pairs[j].raw - pairs[i].raw).toDouble()
            if (kotlin.math.abs(dx) < 0.15) continue
            val a = (pairs[j].aruco - pairs[i].aruco) / dx
            if (a !in MIN_SLOPE.toDouble()..MAX_SLOPE.toDouble()) continue
            val b = pairs[i].aruco - a * pairs[i].raw
            var score = 0.0
            for (k in pairs.indices) {
                val p = pairs[k]
                if (kotlin.math.abs(a * p.raw + b - p.aruco) <= inlierTolerance(p.aruco)) score += w[k]
            }
            if (score > bestScore) { bestScore = score; bestA = a; bestB = b }
        }
        if (bestScore < 0) return pairs // no usable hypothesis (narrow span); the span/band gates reject later
        var inliers = select(bestA, bestB)
        repeat(2) {
            if (inliers.size < 3) return@repeat
            val coef = polyFit(inliers, binWeights(inliers), 1) ?: return@repeat
            val next = select(coef[1], coef[0])
            if (next.size >= 3) inliers = next
        }
        return inliers
    }

    private fun buildModel(pairs: List<CalibrationPair>, weights: DoubleArray, degree: Int, inlierRatio: Float): CorrectionModel? {
        val coef = polyFit(pairs, weights, degree) ?: return null
        // Leave-one-out: every pair is validated by a model that never saw it, and the final model
        // still uses all pairs (no 25 % of the data thrown away as a fixed hold-out).
        var se = 0.0; var sw = 0.0; var maxErr = 0.0
        for (i in pairs.indices) {
            val c = polyFit(pairs, weights, degree, skip = i) ?: return null
            val e = evalPoly(c, pairs[i].raw.toDouble()) - pairs[i].aruco
            se += weights[i] * e * e; sw += weights[i]
            maxErr = maxOf(maxErr, kotlin.math.abs(e))
        }
        if (sw <= 0.0) return null
        val a = coef[1].toFloat(); val b = coef[0].toFloat(); val c = if (degree >= 2) coef[2].toFloat() else 0f
        if (!a.isFinite() || !b.isFinite() || !c.isFinite()) return null
        return CorrectionModel(
            type = if (degree >= 2) CorrectionModelType.QUADRATIC else CorrectionModelType.LINEAR,
            a = a, b = b, c = c,
            trainMin = pairs.minOf { it.raw }, trainMax = pairs.maxOf { it.raw },
            testRms = sqrt(se / sw).toFloat(), testMaxError = maxErr.toFloat(),
            trainCount = pairs.size, testCount = pairs.size,
            inlierRatio = inlierRatio
        )
    }

    private fun evalPoly(c: DoubleArray, x: Double): Double {
        var y = 0.0; var p = 1.0
        for (k in c.indices) { y += c[k] * p; p *= x }
        return y
    }

    /** Weighted least-squares polynomial (coefficients low→high order), optionally leaving out one pair. */
    private fun polyFit(pairs: List<CalibrationPair>, weights: DoubleArray, degree: Int, skip: Int = -1): DoubleArray? {
        val m = degree + 1
        val ata = Array(m) { DoubleArray(m) }; val atb = DoubleArray(m)
        val pw = DoubleArray(2 * m - 1)
        for (i in pairs.indices) {
            if (i == skip) continue
            val x = pairs[i].raw.toDouble(); val y = pairs[i].aruco.toDouble(); val w = weights[i]
            pw[0] = 1.0
            for (k in 1 until pw.size) pw[k] = pw[k - 1] * x
            for (r in 0 until m) {
                atb[r] += w * y * pw[r]
                for (col in 0 until m) ata[r][col] += w * pw[r + col]
            }
        }
        // Gaussian elimination with partial pivoting.
        for (col in 0 until m) {
            var piv = col
            for (r in col + 1 until m) if (kotlin.math.abs(ata[r][col]) > kotlin.math.abs(ata[piv][col])) piv = r
            if (kotlin.math.abs(ata[piv][col]) < 1e-12) return null
            if (piv != col) {
                val tr = ata[piv]; ata[piv] = ata[col]; ata[col] = tr
                val tb = atb[piv]; atb[piv] = atb[col]; atb[col] = tb
            }
            for (r in col + 1 until m) {
                val f = ata[r][col] / ata[col][col]
                for (k in col until m) ata[r][k] -= f * ata[col][k]
                atb[r] -= f * atb[col]
            }
        }
        val coef = DoubleArray(m)
        for (r in m - 1 downTo 0) {
            var s = atb[r]
            for (k in r + 1 until m) s -= ata[r][k] * coef[k]
            coef[r] = s / ata[r][r]
        }
        return if (coef.all { it.isFinite() }) coef else null
    }

    /** GL thread only. */
    fun startRecording(files: RecordingFiles) {
        val active = session ?: run { listener.onRendererError("ARセッションがまだ起動していません。"); return }
        if (isRecording) return
        try {
            files.all().forEach { it.parentFile?.mkdirs(); if (it.exists()) it.delete() }
            csvRows.clear(); pointCloudRows.clear(); trajectoryRows.clear(); obstacleRows.clear()
            rawHistory.clear(); correctedHistory.clear(); lastPointCloudExportNs = 0L; lastObstacleExportMs = 0L
            // The map goes on: a reset would start a new map_epoch and throw away the GNSS heading on the Pi.
            pointCloudProcessor.reset()
            pointCloudRows.add("timestamp_ns,pixel_x,pixel_y,depth_m,confidence,camera_x_m,camera_y_m,camera_z_m,world_x_m,world_y_m,world_z_m,height_above_ground_m,class")
            csvRows.add("timestamp_ns,final_distance_m,raw_distance_m,corrected_distance_m,raw_confidence_mean,raw_valid_pixels,raw_strict_pixels,stage1_pass,stage2_pass,final_source,aruco_id,aruco_range_m,aruco_z_m,calibration_pairs,correction_a,correction_b,correction_c,model_type,inlier_ratio,validation_test_rms_m,method,raw_history_frames,tracking,target_x_px,target_y_px,left_m,left_pixels,center_m,center_pixels,right_m,right_pixels,raw_sample_reason,calibration_pairs_added_this_frame,aruco_marker_count,aruco_markers,cloud_points,cloud_accumulated,cloud_conf_mean,cloud_nearest_m,cloud_farthest_m,cloud_cam_min_x,cloud_cam_max_x,cloud_cam_min_y,cloud_cam_max_y,cloud_cam_min_z,cloud_cam_max_z,cloud_world_min_x,cloud_world_max_x,cloud_world_min_y,cloud_world_max_y,cloud_world_min_z,cloud_world_max_z,cloud_status,pose_map_x_m,pose_forward_m,pose_height_m,pose_yaw_deg,tracking_failure_reason,ground_reference,floor_fit_valid,floor_camera_height_m,floor_slope_deg,floor_inliers,floor_candidates,floor_points,ground_obstacle_points,tall_points,ground_obstacle_count,nearest_obstacle_m,nearest_obstacle_bearing_deg,nearest_obstacle_height_m")
            trajectoryRows.add("timestamp_ns,tracking,map_x_m,forward_m,height_m,yaw_deg,world_x_m,world_y_m,world_z_m,qx,qy,qz,qw,tracking_failure_reason,ground_reference")
            obstacleRows.add("timestamp_ns,obstacle_id,map_x_m,forward_m,distance_m,bearing_deg,width_m,length_m,height_m,cells,camera_height_m,ground_reference")
            active.startRecording(RecordingConfig(active).setMp4DatasetUri(Uri.fromFile(files.video)).setAutoStopOnPause(true))
            recordingFiles = files; isRecording = true; listener.onRecordingStarted()
        } catch (e: RecordingFailedException) { isRecording = false; listener.onRendererError("録画を開始できません: ${e.message ?: "ARCore recording error"}") }
        catch (e: Exception) { isRecording = false; listener.onRendererError("録画を開始できません: ${e.message ?: e.javaClass.simpleName}") }
    }

    /** GL thread only. */
    fun stopRecording() {
        if (!isRecording) return
        val files = recordingFiles
        try {
            session?.stopRecording()
            if (files != null) {
                files.csv.writeText(csvRows.joinToString("\n", postfix = "\n"))
                files.pointCloud.writeText(pointCloudRows.joinToString("\n", postfix = "\n"))
                files.trajectory.writeText(trajectoryRows.joinToString("\n", postfix = "\n"))
                files.obstacles.writeText(obstacleRows.joinToString("\n", postfix = "\n"))
                occupancyMapper.exportCsv(files.occupancyCsv)
                occupancyMapper.exportPng(files.occupancyPng)
                occupancyMapper.exportMarkersCsv(files.markers)
            }
            isRecording = false; recordingFiles = null
            if (files != null) listener.onRecordingFinished(files) else listener.onRendererError("録画ファイルの保存先を確認できませんでした。")
        } catch (e: Exception) {
            isRecording = false; recordingFiles = null
            listener.onRendererError("録画の終了処理に失敗しました: ${e.message ?: e.javaClass.simpleName}")
        }
    }

    private fun appendTrajectoryRow(timestampNs: Long, pose: com.google.ar.core.Pose, metrics: DistanceMetrics) {
        val t = pose.translation
        val q = pose.rotationQuaternion
        val local = metrics.localPose
        fun f(value: Float?) = value?.takeIf { it.isFinite() }?.let { String.format(Locale.US, "%.6f", it) } ?: ""
        val yawDeg = local?.yawRad?.let { Math.toDegrees(it.toDouble()).toFloat() }
        trajectoryRows.add(listOf(
            timestampNs.toString(), if (metrics.tracking) "1" else "0",
            f(local?.xMeters), f(local?.forwardMeters), f(local?.heightMeters), f(yawDeg),
            f(if (metrics.tracking) t.getOrNull(0) else null), f(if (metrics.tracking) t.getOrNull(1) else null), f(if (metrics.tracking) t.getOrNull(2) else null),
            f(if (metrics.tracking) q.getOrNull(0) else null), f(if (metrics.tracking) q.getOrNull(1) else null), f(if (metrics.tracking) q.getOrNull(2) else null), f(if (metrics.tracking) q.getOrNull(3) else null),
            metrics.trackingFailureReason, occupancyMapper.groundSource.replace(',', ';')
        ).joinToString(","))
    }

    private fun appendObstacleRows(ts: Long, snap: OccupancyMapSnapshot) {
        val ground = String.format(Locale.US, "%.4f", snap.ground.cameraHeightMeters)
        val source = snap.groundSource.replace(',', ';')
        if (snap.obstacles.isEmpty()) {
            obstacleRows.add("$ts,0,,,,,,,,0,$ground,$source")
            return
        }
        for (o in snap.obstacles) {
            obstacleRows.add(String.format(Locale.US, "%d,%d,%.3f,%.3f,%.3f,%.1f,%.2f,%.2f,%.3f,%d,%s,%s",
                ts, o.id, o.mapXMeters, o.forwardMeters, o.distanceMeters, o.bearingDeg, o.widthMeters, o.lengthMeters,
                o.heightMeters, o.cells, ground, source))
        }
    }

    private fun appendPointCloudCsv(ts: Long, cloudFrame: PointCloudFrame?) {
        val cloud = cloudFrame ?: return
        // Export at 1 Hz, at most ~1,500 points per export, to bound memory.
        if (ts - lastPointCloudExportNs < 1_000_000_000L) return
        lastPointCloudExportNs = ts
        val step = (cloud.points.size / 1500 + 1)
        for (i in cloud.points.indices step step) {
            val p = cloud.points[i]
            pointCloudRows.add(String.format(Locale.US, "%d,%d,%d,%.5f,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%s,%s",
                ts, p.pixelX, p.pixelY, p.depthMeters, p.confidence, p.cameraX, p.cameraY, p.cameraZ,
                p.worldX, p.worldY, p.worldZ,
                if (p.heightAboveGround.isFinite()) String.format(Locale.US, "%.4f", p.heightAboveGround) else "",
                PointClass.name(p.pointClass)))
        }
    }

    private fun appendCsvRow(ts: Long, m: DistanceMetrics) {
        fun f(v: Float?) = v?.let { String.format(Locale.US, "%.5f", it) } ?: ""
        val snap = m.occupancySnapshot
        val g = snap?.ground
        val nearest = snap?.obstacles?.firstOrNull()
        csvRows.add(listOf(ts.toString(), f(m.distanceMeters), f(m.rawDistanceMeters), f(m.correctedDistanceMeters), f(m.rawConfidence), m.validDepthPixels.toString(), m.rawStrictPixels.toString(), if (m.stage1Passed) "1" else "0", if (m.stage2Passed) "1" else "0", m.finalSource, m.arucoId?.toString() ?: "", f(m.arucoRangeMeters), f(m.arucoZMeters), m.calibrationCount.toString(), f(m.correctionA), f(m.correctionB), f(m.correctionC), m.correctionModelType ?: "", f(m.inlierRatio), f(m.validationRms), m.method, m.sampleCount.toString(), if (m.tracking) "1" else "0", String.format(Locale.US,"%.1f",targetX), String.format(Locale.US,"%.1f",targetY), f(m.leftDistanceMeters), m.leftValidPixels.toString(), f(m.centerDistanceMeters), m.centerValidPixels.toString(), f(m.rightDistanceMeters), m.rightValidPixels.toString(), m.rawSampleReason.replace(',', ';'), m.calibrationPairsAddedThisFrame.toString(), m.arucoMarkers.size.toString(), m.arucoMarkers.joinToString(";") { marker -> "ID${marker.observation.id}:PnP=${f(marker.observation.rangeMeters)}:Z=${f(marker.observation.zMeters)}:Raw=${f(marker.rawDistanceMeters)}:Conf=${f(marker.rawConfidenceMean)}:pixels=${marker.rawValidPixels}/${marker.rawStrictPixels}:RawZ=${f(marker.rawZMeters)}:RefZ=${f(marker.refZMeters)}:MAD=${f(marker.residualMadMeters)}:View=${f(marker.observation.viewAngleCos())}" }, m.pointCloud?.pointCount?.toString() ?: "", m.pointCloud?.accumulatedCount?.toString() ?: "", f(m.pointCloud?.confidenceMean), f(m.pointCloud?.nearestMeters), f(m.pointCloud?.farthestMeters), f(m.pointCloud?.cameraMinX), f(m.pointCloud?.cameraMaxX), f(m.pointCloud?.cameraMinY), f(m.pointCloud?.cameraMaxY), f(m.pointCloud?.cameraMinZ), f(m.pointCloud?.cameraMaxZ), f(m.pointCloud?.worldMinX), f(m.pointCloud?.worldMaxX), f(m.pointCloud?.worldMinY), f(m.pointCloud?.worldMaxY), f(m.pointCloud?.worldMinZ), f(m.pointCloud?.worldMaxZ), m.pointCloud?.status ?: "", f(m.localPose?.xMeters), f(m.localPose?.forwardMeters), f(m.localPose?.heightMeters), f(m.localPose?.yawRad?.let { Math.toDegrees(it.toDouble()).toFloat() }), m.trackingFailureReason, occupancyMapper.groundSource.replace(',', ';'),
            if (g?.fitValid == true) "1" else "0", f(g?.cameraHeightMeters), f(g?.slopeDeg), g?.inliers?.toString() ?: "", g?.candidates?.toString() ?: "", g?.floorPoints?.toString() ?: "", g?.groundObstaclePoints?.toString() ?: "", g?.tallPoints?.toString() ?: "",
            snap?.obstacles?.size?.toString() ?: "", f(nearest?.distanceMeters), f(nearest?.bearingDeg), f(nearest?.heightMeters)
        ).joinToString(","))
    }

    companion object {
        private const val TAG = "DistanceRenderer"
        private const val SNAPSHOT_INTERVAL_MS = 120L
        /** Pose rate of the Pi link (10 Hz). */
        const val LINK_SAMPLE_INTERVAL_MS = 100L
        /** ARCore frame timestamps further than this before update() are not trusted as capture times. */
        private const val MAX_CAPTURE_LAG_NS = 1_000_000_000L
        private const val OBSTACLE_EXPORT_INTERVAL_MS = 500L
        private const val MIN_RAW_CONFIDENCE = 96
        private const val MIN_STRICT_PIXELS = 3
        private const val MIN_MARKER_VALID_PIXELS = 5
        // Confidence mean is calculated from strict pixels, not diluted by weak pixels in ROI.
        private const val MIN_STRICT_MEAN_CONFIDENCE = 0.40f
        private const val MIN_MEAN_CONFIDENCE = 0.40f
        private const val MIN_STABLE_FRAMES = 5
        private const val MAX_TEMPORAL_STD = 0.12f
        private const val MIN_CALIBRATION_PAIRS = 10
        private const val MIN_CALIBRATION_RAW_SPAN = 0.50f
        /** Distinct 0.25 m distance bands required before any model is fitted. */
        private const val MIN_CALIBRATION_BINS = 3
        private const val MAX_PAIRS_PER_BIN = 8
        private const val MAX_CALIBRATION_PAIRS = 96
        private const val MIN_PAIR_INTERVAL_NS = 500_000_000L
        private const val MAX_MARKER_DEPTH_AGE_NS = 80_000_000L
        /** ≈20 px marker side in the CPU image; below that IPPE PnP becomes noisy. */
        private const val MIN_MARKER_AREA_PX = 400f
        /** cos 65°: markers tilted further than this from the line of sight are rejected. */
        private const val MIN_MARKER_VIEW_COS = 0.42f
        private const val MAX_PLANE_MAD_M = 0.03f
        private const val MAX_PLANE_MAD_REL = 0.02f
        private const val RANSAC_MIN_TOL_M = 0.04f
        private const val RANSAC_REL_TOL = 0.03f
        private const val MIN_INLIER_RATIO = 0.5f
        private const val MIN_SLOPE = 0.5f
        private const val MAX_SLOPE = 1.5f
        private const val MIN_TEST_PAIRS = 3
        private const val MAX_MODEL_RMS = 0.12f
        private const val MAX_MODEL_MAX_ERROR = 0.25f
    }
}
