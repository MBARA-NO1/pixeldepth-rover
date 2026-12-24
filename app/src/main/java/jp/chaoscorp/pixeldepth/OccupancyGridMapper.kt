package jp.chaoscorp.pixeldepth

import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.os.SystemClock
import com.google.ar.core.Pose
import java.io.File
import java.io.FileOutputStream
import java.util.Locale
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.atan2
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/** Fixed-mount and detection parameters. Tune these from field data. */
internal object GroundConfig {
    /** Camera optical centre height above the floor for the fixed mount. */
    const val MOUNT_HEIGHT_M = 0.80f
    /** Floor candidates must lie within this band around the mount-height prior. */
    const val FLOOR_PRIOR_BAND_M = 0.15f
    /** Maximum floor tilt accepted by the plane fit. */
    const val MAX_FLOOR_TILT_DEG = 8f
    const val RANSAC_ITERATIONS = 60
    const val RANSAC_INLIER_M = 0.025f
    const val MIN_FLOOR_INLIERS = 40
    /** Accepted camera-height range for a fit (guards against fitting a box top / table). */
    const val MIN_FIT_CAMERA_HEIGHT_M = MOUNT_HEIGHT_M - 0.15f
    const val MAX_FIT_CAMERA_HEIGHT_M = MOUNT_HEIGHT_M + 0.20f
    const val FIT_SMOOTHING = 0.3f
    /** A fit older than this falls back to the mount-height prior. */
    const val FIT_TIMEOUT_MS = 3000L

    /** Smallest obstacle height ever reported. */
    const val MIN_OBSTACLE_HEIGHT_M = 0.03f
    /** Height threshold grows with horizontal distance d: 0.015 + 0.015*d² (Raw Depth noise ∝ d²). */
    const val HEIGHT_NOISE_BASE_M = 0.015f
    const val HEIGHT_NOISE_QUADRATIC = 0.015f
    /** Points up to this height above the floor are "ground obstacles". */
    const val GROUND_OBSTACLE_MAX_HEIGHT_M = 0.50f
    const val TALL_OBSTACLE_MAX_HEIGHT_M = 2.0f
    /** Points closer than this (horizontally) are ignored: mount / vehicle body. */
    const val SELF_EXCLUSION_RADIUS_M = 0.20f
    /** Beyond this horizontal range the depth noise exceeds useful obstacle heights. */
    const val MAX_MAPPING_RANGE_M = 3.5f

    /** Local floor-height correction grid (absorbs gentle floor unevenness). */
    const val LOCAL_GROUND_CELL_M = 0.5f
    const val LOCAL_GROUND_MAX_OFFSET_M = 0.03f
    const val LOCAL_GROUND_MIN_POINTS = 5

    fun heightThreshold(horizontalDistance: Float): Float =
        max(MIN_OBSTACLE_HEIGHT_M, HEIGHT_NOISE_BASE_M + HEIGHT_NOISE_QUADRATIC * horizontalDistance * horizontalDistance)
}

internal data class GroundEstimate(
    val source: String,
    val fitValid: Boolean,
    val cameraHeightMeters: Float,
    val slopeDeg: Float,
    val inliers: Int,
    val candidates: Int,
    val floorPoints: Int,
    val groundObstaclePoints: Int,
    val tallPoints: Int,
    val fitAgeMs: Long
)

/** A connected group of occupied ground-obstacle cells. Bearing: + = right of camera heading. */
internal data class GroundObstacle(
    val id: Int,
    val mapXMeters: Float,
    val forwardMeters: Float,
    val widthMeters: Float,
    val lengthMeters: Float,
    val heightMeters: Float,
    val cells: Int,
    val distanceMeters: Float,
    val bearingDeg: Float
)

/** An ArUco marker registered in the map. Position is a 1/range²-weighted mean of PnP observations. */
internal data class MarkerLandmark(
    val id: Int,
    val mapXMeters: Float,
    val forwardMeters: Float,
    val heightMeters: Float,
    val observations: Int,
    val spreadMeters: Float,
    val lastSeenAgoMs: Long,
    val distanceMeters: Float,
    val bearingDeg: Float
)

internal data class OccupancyMapSnapshot(
    val groundLogOdds: FloatArray,
    val tallLogOdds: FloatArray,
    val widthCells: Int,
    val heightCells: Int,
    val cameraCellX: Float,
    val cameraCellY: Float,
    val cameraYawRad: Float,
    val groundObstacleCells: Int,
    val tallObstacleCells: Int,
    val freeCount: Int,
    val groundSource: String,
    val obstacles: List<GroundObstacle>,
    val ground: GroundEstimate,
    val markers: List<MarkerLandmark>,
    val minX: Float,
    val maxForward: Float,
    val cellSizeMeters: Float,
    /** Camera position in the map frame when the snapshot was taken (not clipped to the grid). */
    val cameraXMeters: Float = 0f,
    val cameraForwardMeters: Float = 0f
)

/** Position expressed in the map's gravity-aligned frame. */
internal data class LocalCameraPose(
    val xMeters: Float,
    val forwardMeters: Float,
    val heightMeters: Float,
    val yawRad: Float
)

/**
 * Ground-obstacle occupancy map in a gravity-aligned local frame.
 *
 * - The floor is re-fitted on every fresh depth frame with a gravity-constrained RANSAC plane
 *   around the fixed-mount prior (camera MOUNT_HEIGHT_M above the floor), plus a small local correction grid.
 * - Each point is classified as floor / ground obstacle / tall obstacle by its height above the
 *   fitted floor, with a distance-dependent noise threshold.
 * - Free space comes only from floor points that actually hit a cell. There is no 2D ray clearing,
 *   because a ray to a distant wall passes high above low objects and would erase them.
 * - Each cell receives at most one update per depth frame.
 */
internal class OccupancyGridMapper(
    val cellSizeMeters: Float = 0.10f,
    val widthCells: Int = 120,
    val heightCells: Int = 120,
    val minX: Float = -6.0f,
    val minForward: Float = -2.0f,
    val maxForward: Float = 10.0f
) {
    private val cellCount = widthCells * heightCells
    private val groundLayer = FloatArray(cellCount)
    private val tallLayer = FloatArray(cellCount)
    private val cellHeight = FloatArray(cellCount)

    // Per-frame scratch (one update per cell per depth frame).
    private val floorHits = IntArray(cellCount)
    private val groundHits = IntArray(cellCount)
    private val tallHits = IntArray(cellCount)
    private val frameMaxHeight = FloatArray(cellCount)
    private val touched = IntArray(cellCount)
    private var touchedCount = 0

    private val localCols = ((widthCells * cellSizeMeters) / GroundConfig.LOCAL_GROUND_CELL_M).toInt()
    private val localRows = ((heightCells * cellSizeMeters) / GroundConfig.LOCAL_GROUND_CELL_M).toInt()
    private val localOffset = FloatArray(localCols * localRows)
    private val localSum = FloatArray(localCols * localRows)
    private val localCount = IntArray(localCols * localRows)

    private class LandmarkAccumulator(val id: Int) {
        var sumW = 0.0; var meanX = 0.0; var meanF = 0.0; var meanH = 0.0; var m2 = 0.0
        var count = 0; var rejectedStreak = 0; var lastSeenMs = 0L; var lastTimestampNs = Long.MIN_VALUE
        fun clear() { sumW = 0.0; meanX = 0.0; meanF = 0.0; meanH = 0.0; m2 = 0.0; count = 0; rejectedStreak = 0 }
        fun add(x: Float, f: Float, h: Float, w: Double) {
            sumW += w
            val dx = x - meanX; val df = f - meanF
            meanX += w / sumW * dx; meanF += w / sumW * df; meanH += w / sumW * (h - meanH)
            m2 += w * (dx * (x - meanX) + df * (f - meanF))
            count++
        }
        fun spread() = if (sumW > 0) kotlin.math.sqrt(m2 / sumW).toFloat() else 0f
    }
    private val landmarks = HashMap<Int, LandmarkAccumulator>()

    private var originWorld: FloatArray? = null
    private var latestCameraPose: Pose? = null
    private var forwardWorldX = 0f
    private var forwardWorldZ = -1f
    private var rightWorldX = 1f
    private var rightWorldZ = 0f

    // Floor model relative to the camera: floorY(wx,wz) = camY - fitCamHeight + fitA*(wx-camX) + fitB*(wz-camZ)
    private var fitValid = false
    private var fitA = 0f
    private var fitB = 0f
    private var fitCamHeight = GroundConfig.MOUNT_HEIGHT_M
    private var lastFitMs = 0L
    private var lastInliers = 0
    private var lastCandidates = 0
    private var lastFloorPoints = 0
    private var lastGroundPoints = 0
    private var lastTallPoints = 0
    private var updateCount = 0
    private val random = java.util.Random(7)

    // Candidate scratch for RANSAC (dx, y, dz).
    private var candX = FloatArray(4096)
    private var candY = FloatArray(4096)
    private var candZ = FloatArray(4096)

    val groundSource: String
        get() = if (currentFitValid(SystemClock.elapsedRealtime())) "RANSAC床推定"
        else String.format(Locale.US, "取付高さ%.2fm仮定", GroundConfig.MOUNT_HEIGHT_M)

    @Synchronized
    fun reset() {
        groundLayer.fill(0f); tallLayer.fill(0f); cellHeight.fill(0f)
        localOffset.fill(0f)
        landmarks.clear()
        originWorld = null
        latestCameraPose = null
        fitValid = false; fitA = 0f; fitB = 0f; fitCamHeight = GroundConfig.MOUNT_HEIGHT_M; lastFitMs = 0L
        lastInliers = 0; lastCandidates = 0; lastFloorPoints = 0; lastGroundPoints = 0; lastTallPoints = 0
        updateCount = 0
        forwardWorldX = 0f; forwardWorldZ = -1f; rightWorldX = 1f; rightWorldZ = 0f
    }

    private fun currentFitValid(nowMs: Long) = fitValid && nowMs - lastFitMs <= GroundConfig.FIT_TIMEOUT_MS

    private fun ensureOrigin(cameraPose: Pose) {
        if (originWorld != null) return
        val t = cameraPose.translation
        originWorld = floatArrayOf(t[0], t[1], t[2])
        val f = cameraPose.rotateVector(floatArrayOf(0f, 0f, -1f))
        val horizontalNorm = sqrt(f[0] * f[0] + f[2] * f[2])
        if (horizontalNorm > 1e-4f) {
            forwardWorldX = f[0] / horizontalNorm
            forwardWorldZ = f[2] / horizontalNorm
        } else {
            forwardWorldX = 0f; forwardWorldZ = -1f
        }
        // Right = forward cross world-up in ARCore's Y-up world.
        rightWorldX = -forwardWorldZ
        rightWorldZ = forwardWorldX
    }

    private fun localX(worldX: Float, worldZ: Float, origin: FloatArray): Float =
        (worldX - origin[0]) * rightWorldX + (worldZ - origin[2]) * rightWorldZ

    private fun localForward(worldX: Float, worldZ: Float, origin: FloatArray): Float =
        (worldX - origin[0]) * forwardWorldX + (worldZ - origin[2]) * forwardWorldZ

    @Synchronized
    fun cameraLocalPose(cameraPose: Pose): LocalCameraPose {
        ensureOrigin(cameraPose)
        val origin = originWorld ?: floatArrayOf(0f, 0f, 0f)
        val t = cameraPose.translation
        val f = cameraPose.rotateVector(floatArrayOf(0f, 0f, -1f))
        val yawX = f[0] * rightWorldX + f[2] * rightWorldZ
        val yawForward = f[0] * forwardWorldX + f[2] * forwardWorldZ
        val height = if (currentFitValid(SystemClock.elapsedRealtime())) fitCamHeight else GroundConfig.MOUNT_HEIGHT_M
        return LocalCameraPose(localX(t[0], t[2], origin), localForward(t[0], t[2], origin), height, atan2(yawX, yawForward))
    }

    /** Fit the floor, classify the points (writing class/height into them) and update the layers. */
    @Synchronized
    fun update(points: List<CloudPoint>, cameraPose: Pose, nowMs: Long) {
        latestCameraPose = cameraPose
        ensureOrigin(cameraPose)
        if (points.isEmpty()) return
        val origin = originWorld ?: return
        val cam = cameraPose.translation
        val camX = cam[0]; val camY = cam[1]; val camZ = cam[2]
        updateCount++

        fitFloor(points, camX, camY, camZ, nowMs)
        val useFit = currentFitValid(nowMs)
        val a = if (useFit) fitA else 0f
        val b = if (useFit) fitB else 0f
        val camHeight = if (useFit) fitCamHeight else GroundConfig.MOUNT_HEIGHT_M
        val floorAtCamera = camY - camHeight

        touchedCount = 0
        localSum.fill(0f); localCount.fill(0)
        var nFloor = 0; var nGround = 0; var nTall = 0
        for (p in points) {
            val dx = p.worldX - camX; val dz = p.worldZ - camZ
            val d = sqrt(dx * dx + dz * dz)
            if (d < GroundConfig.SELF_EXCLUSION_RADIUS_M || d > GroundConfig.MAX_MAPPING_RANGE_M) {
                p.pointClass = PointClass.OUT_OF_RANGE; continue
            }
            val mx = localX(p.worldX, p.worldZ, origin)
            val mf = localForward(p.worldX, p.worldZ, origin)
            val li = localIndex(mx, mf)
            val planeY = floorAtCamera + a * dx + b * dz
            val offset = if (li >= 0) localOffset[li] else 0f
            val h = p.worldY - planeY - offset
            p.heightAboveGround = h
            val tau = GroundConfig.heightThreshold(d)
            p.pointClass = when {
                h < -tau -> PointClass.BELOW_FLOOR
                h < tau -> PointClass.FLOOR
                h <= GroundConfig.GROUND_OBSTACLE_MAX_HEIGHT_M -> PointClass.GROUND_OBSTACLE
                h <= GroundConfig.TALL_OBSTACLE_MAX_HEIGHT_M -> PointClass.TALL_OBSTACLE
                else -> PointClass.OUT_OF_RANGE
            }
            if (p.pointClass == PointClass.FLOOR && li >= 0 && abs(h) < tau * 0.5f) {
                localSum[li] += p.worldY - planeY; localCount[li]++
            }
            val idx = cellIndex(mx, mf)
            if (idx < 0) continue
            when (p.pointClass) {
                PointClass.FLOOR -> { touch(idx); floorHits[idx]++; nFloor++ }
                PointClass.GROUND_OBSTACLE -> {
                    touch(idx); groundHits[idx]++; nGround++
                    if (h > frameMaxHeight[idx]) frameMaxHeight[idx] = h
                }
                PointClass.TALL_OBSTACLE -> { touch(idx); tallHits[idx]++; nTall++ }
            }
        }
        lastFloorPoints = nFloor; lastGroundPoints = nGround; lastTallPoints = nTall

        for (k in 0 until touchedCount) {
            val idx = touched[k]
            val fh = floorHits[idx]; val gh = groundHits[idx]; val th = tallHits[idx]
            groundLayer[idx] = updateLayer(groundLayer[idx], gh, fh)
            tallLayer[idx] = updateLayer(tallLayer[idx], th, fh)
            if (gh > 0) {
                val hmax = frameMaxHeight[idx]
                cellHeight[idx] = if (cellHeight[idx] <= 0f) hmax else 0.7f * cellHeight[idx] + 0.3f * hmax
            } else if (groundLayer[idx] <= 0f) {
                cellHeight[idx] = 0f
            }
            floorHits[idx] = 0; groundHits[idx] = 0; tallHits[idx] = 0; frameMaxHeight[idx] = 0f
        }
        touchedCount = 0

        // Local floor correction: slow EMA of floor-point residuals, clamped to a few centimetres.
        for (i in localOffset.indices) {
            if (localCount[i] < GroundConfig.LOCAL_GROUND_MIN_POINTS) continue
            val mean = localSum[i] / localCount[i]
            localOffset[i] = (0.8f * localOffset[i] + 0.2f * mean)
                .coerceIn(-GroundConfig.LOCAL_GROUND_MAX_OFFSET_M, GroundConfig.LOCAL_GROUND_MAX_OFFSET_M)
        }
    }

    /** One log-odds step per cell per depth frame. */
    private fun updateLayer(value: Float, obstacleHits: Int, floorHits: Int): Float {
        val delta = when {
            obstacleHits >= 2 -> HIT_STRONG
            obstacleHits == 1 && floorHits <= 2 -> HIT_WEAK
            obstacleHits == 0 && floorHits >= 1 -> MISS
            else -> 0f
        }
        return (value + delta).coerceIn(LOG_ODDS_MIN, LOG_ODDS_MAX)
    }

    private fun touch(idx: Int) {
        if (floorHits[idx] == 0 && groundHits[idx] == 0 && tallHits[idx] == 0) touched[touchedCount++] = idx
    }

    /** Gravity-constrained RANSAC plane around the fixed-mount prior, refined by least squares. */
    private fun fitFloor(points: List<CloudPoint>, camX: Float, camY: Float, camZ: Float, nowMs: Long) {
        val priorY = camY - GroundConfig.MOUNT_HEIGHT_M
        if (candX.size < points.size) {
            candX = FloatArray(points.size); candY = FloatArray(points.size); candZ = FloatArray(points.size)
        }
        var n = 0
        for (p in points) {
            val dx = p.worldX - camX; val dz = p.worldZ - camZ
            val d = sqrt(dx * dx + dz * dz)
            if (d < 0.3f || d > GroundConfig.MAX_MAPPING_RANGE_M) continue
            if (abs(p.worldY - priorY) > GroundConfig.FLOOR_PRIOR_BAND_M) continue
            candX[n] = dx; candY[n] = p.worldY; candZ[n] = dz; n++
        }
        lastCandidates = n
        if (n < GroundConfig.MIN_FLOOR_INLIERS) { lastInliers = 0; return }

        val minNy = kotlin.math.cos(Math.toRadians(GroundConfig.MAX_FLOOR_TILT_DEG.toDouble())).toFloat()
        var bestCount = 0
        var bnx = 0f; var bny = 1f; var bnz = 0f; var bd = 0f
        for (iter in 0 until GroundConfig.RANSAC_ITERATIONS) {
            val i1 = random.nextInt(n); val i2 = random.nextInt(n); val i3 = random.nextInt(n)
            if (i1 == i2 || i2 == i3 || i1 == i3) continue
            val ux = candX[i2] - candX[i1]; val uy = candY[i2] - candY[i1]; val uz = candZ[i2] - candZ[i1]
            val vx = candX[i3] - candX[i1]; val vy = candY[i3] - candY[i1]; val vz = candZ[i3] - candZ[i1]
            var nx = uy * vz - uz * vy; var ny = uz * vx - ux * vz; var nz = ux * vy - uy * vx
            val norm = sqrt(nx * nx + ny * ny + nz * nz)
            if (norm < 1e-6f) continue
            nx /= norm; ny /= norm; nz /= norm
            if (ny < 0f) { nx = -nx; ny = -ny; nz = -nz }
            if (ny < minNy) continue
            val d0 = -(nx * candX[i1] + ny * candY[i1] + nz * candZ[i1])
            var count = 0
            for (k in 0 until n) if (abs(nx * candX[k] + ny * candY[k] + nz * candZ[k] + d0) < GroundConfig.RANSAC_INLIER_M) count++
            if (count > bestCount) { bestCount = count; bnx = nx; bny = ny; bnz = nz; bd = d0 }
        }
        lastInliers = bestCount
        if (bestCount < GroundConfig.MIN_FLOOR_INLIERS) return

        // Least squares y = a*dx + b*dz + c over the inliers.
        var sxx = 0.0; var sxz = 0.0; var szz = 0.0; var sx = 0.0; var sz = 0.0
        var sxy = 0.0; var szy = 0.0; var sy = 0.0; var m = 0
        for (k in 0 until n) {
            if (abs(bnx * candX[k] + bny * candY[k] + bnz * candZ[k] + bd) >= GroundConfig.RANSAC_INLIER_M) continue
            val x = candX[k].toDouble(); val y = candY[k].toDouble(); val z = candZ[k].toDouble()
            sxx += x * x; sxz += x * z; szz += z * z; sx += x; sz += z
            sxy += x * y; szy += z * y; sy += y; m++
        }
        val det = det3(sxx, sxz, sx, sxz, szz, sz, sx, sz, m.toDouble())
        if (abs(det) < 1e-9) return
        val a = det3(sxy, sxz, sx, szy, szz, sz, sy, sz, m.toDouble()) / det
        val b = det3(sxx, sxy, sx, sxz, szy, sz, sx, sy, m.toDouble()) / det
        val c = det3(sxx, sxz, sxy, sxz, szz, szy, sx, sz, sy) / det
        if (!a.isFinite() || !b.isFinite() || !c.isFinite()) return
        val slope = sqrt(a * a + b * b)
        if (slope > kotlin.math.tan(Math.toRadians(GroundConfig.MAX_FLOOR_TILT_DEG.toDouble()))) return
        val camHeight = (camY - c).toFloat()
        if (camHeight !in GroundConfig.MIN_FIT_CAMERA_HEIGHT_M..GroundConfig.MAX_FIT_CAMERA_HEIGHT_M) return

        if (!currentFitValid(nowMs)) {
            fitA = a.toFloat(); fitB = b.toFloat(); fitCamHeight = camHeight
        } else {
            val s = GroundConfig.FIT_SMOOTHING
            fitA += s * (a.toFloat() - fitA); fitB += s * (b.toFloat() - fitB); fitCamHeight += s * (camHeight - fitCamHeight)
        }
        fitValid = true
        lastFitMs = nowMs
    }

    private fun det3(a: Double, b: Double, c: Double, d: Double, e: Double, f: Double, g: Double, h: Double, i: Double) =
        a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)

    private fun cellIndex(x: Float, forward: Float): Int {
        val col = floor((x - minX) / cellSizeMeters).toInt()
        val row = floor((maxForward - forward) / cellSizeMeters).toInt()
        return if (col in 0 until widthCells && row in 0 until heightCells) row * widthCells + col else -1
    }

    private fun localIndex(x: Float, forward: Float): Int {
        val col = floor((x - minX) / GroundConfig.LOCAL_GROUND_CELL_M).toInt()
        val row = floor((maxForward - forward) / GroundConfig.LOCAL_GROUND_CELL_M).toInt()
        return if (col in 0 until localCols && row in 0 until localRows) row * localCols + col else -1
    }

    /**
     * Register an ArUco PnP observation. Each detector result is counted once (by image timestamp).
     * Observations further than [MARKER_MAX_RANGE_M] are ignored because PnP error grows with range.
     * A marker that keeps disagreeing with its estimate is assumed to have been moved and re-registered.
     */
    @Synchronized
    fun addMarkerObservation(obs: ArucoObservation, nowMs: Long): Boolean {
        val range = obs.rangeMeters ?: return false
        if (range > MARKER_MAX_RANGE_M) return false
        val world = obs.worldPosition() ?: return false
        val pose = obs.cameraPose ?: return false
        ensureOrigin(pose)
        val origin = originWorld ?: return false
        val acc = landmarks.getOrPut(obs.id) { LandmarkAccumulator(obs.id) }
        if (acc.lastTimestampNs == obs.timestampNs) return false
        acc.lastTimestampNs = obs.timestampNs
        val x = localX(world[0], world[2], origin)
        val f = localForward(world[0], world[2], origin)
        val camHeight = if (currentFitValid(nowMs)) fitCamHeight else GroundConfig.MOUNT_HEIGHT_M
        val h = world[1] - (pose.ty() - camHeight)
        if (acc.count >= 5) {
            val dx = x - acc.meanX; val df = f - acc.meanF
            if (kotlin.math.sqrt(dx * dx + df * df) > MARKER_OUTLIER_M) {
                acc.rejectedStreak++
                if (acc.rejectedStreak < MARKER_MOVED_STREAK) return false
                acc.clear() // consistently elsewhere: the marker was moved
            }
        }
        acc.rejectedStreak = 0
        val r = max(range, 0.3f).toDouble()
        acc.add(x, f, h, 1.0 / (r * r))
        acc.lastSeenMs = nowMs
        return true
    }

    private fun markerSnapshot(camMapX: Float, camMapForward: Float, camYaw: Float, nowMs: Long): List<MarkerLandmark> =
        landmarks.values.filter { it.count > 0 }.map { a ->
            val mx = a.meanX.toFloat(); val mf = a.meanF.toFloat()
            val dx = mx - camMapX; val df = mf - camMapForward
            var bearing = Math.toDegrees((atan2(dx, df) - camYaw).toDouble())
            while (bearing > 180.0) bearing -= 360.0
            while (bearing < -180.0) bearing += 360.0
            MarkerLandmark(a.id, mx, mf, a.meanH.toFloat(), a.count, a.spread(), nowMs - a.lastSeenMs,
                sqrt(dx * dx + df * df), bearing.toFloat())
        }.sortedBy { it.id }

    @Synchronized
    fun groundEstimate(nowMs: Long = SystemClock.elapsedRealtime()): GroundEstimate {
        val valid = currentFitValid(nowMs)
        return GroundEstimate(
            source = groundSource, fitValid = valid,
            cameraHeightMeters = if (valid) fitCamHeight else GroundConfig.MOUNT_HEIGHT_M,
            slopeDeg = if (valid) Math.toDegrees(atan(sqrt(fitA * fitA + fitB * fitB)).toDouble()).toFloat() else 0f,
            inliers = lastInliers, candidates = lastCandidates,
            floorPoints = lastFloorPoints, groundObstaclePoints = lastGroundPoints, tallPoints = lastTallPoints,
            fitAgeMs = if (lastFitMs == 0L) -1L else nowMs - lastFitMs
        )
    }

    /** Connected components (8-neighbour) of occupied ground-obstacle cells, nearest first. */
    private fun clusterObstacles(camMapX: Float, camMapForward: Float, camYaw: Float): List<GroundObstacle> {
        val visited = BooleanArray(cellCount)
        val queue = IntArray(cellCount)
        val result = ArrayList<GroundObstacle>()
        for (start in 0 until cellCount) {
            if (visited[start] || groundLayer[start] < OCCUPIED) continue
            var head = 0; var tail = 0
            queue[tail++] = start; visited[start] = true
            var minC = Int.MAX_VALUE; var maxC = Int.MIN_VALUE; var minR = Int.MAX_VALUE; var maxR = Int.MIN_VALUE
            var sumX = 0f; var sumF = 0f; var maxH = 0f; var nearest = Float.MAX_VALUE
            while (head < tail) {
                val idx = queue[head++]
                val r = idx / widthCells; val c = idx % widthCells
                minC = min(minC, c); maxC = max(maxC, c); minR = min(minR, r); maxR = max(maxR, r)
                val x = minX + (c + 0.5f) * cellSizeMeters
                val f = maxForward - (r + 0.5f) * cellSizeMeters
                sumX += x; sumF += f; maxH = max(maxH, cellHeight[idx])
                val dx = x - camMapX; val df = f - camMapForward
                nearest = min(nearest, sqrt(dx * dx + df * df))
                for (dr in -1..1) for (dc in -1..1) {
                    val nr = r + dr; val nc = c + dc
                    if (nr !in 0 until heightCells || nc !in 0 until widthCells) continue
                    val ni = nr * widthCells + nc
                    if (!visited[ni] && groundLayer[ni] >= OCCUPIED) { visited[ni] = true; queue[tail++] = ni }
                }
            }
            val cx = sumX / tail; val cf = sumF / tail
            var bearing = Math.toDegrees((atan2(cx - camMapX, cf - camMapForward) - camYaw).toDouble())
            while (bearing > 180.0) bearing -= 360.0
            while (bearing < -180.0) bearing += 360.0
            result.add(GroundObstacle(
                id = 0, mapXMeters = cx, forwardMeters = cf,
                widthMeters = (maxC - minC + 1) * cellSizeMeters, lengthMeters = (maxR - minR + 1) * cellSizeMeters,
                heightMeters = maxH, cells = tail, distanceMeters = nearest, bearingDeg = bearing.toFloat()
            ))
        }
        return result.sortedBy { it.distanceMeters }.mapIndexed { i, o -> o.copy(id = i + 1) }
    }

    @Synchronized
    fun getSnapshot(): OccupancyMapSnapshot {
        val pose = latestCameraPose?.let { cameraLocalPose(it) }
        val mapX = pose?.xMeters ?: 0f
        val mapForward = pose?.forwardMeters ?: 0f
        val yaw = pose?.yawRad ?: 0f
        var g = 0; var t = 0; var free = 0
        for (i in 0 until cellCount) {
            if (groundLayer[i] >= OCCUPIED) g++
            if (tallLayer[i] >= OCCUPIED) t++
            if (groundLayer[i] <= FREE && tallLayer[i] <= FREE) free++
        }
        return OccupancyMapSnapshot(
            groundLogOdds = groundLayer.clone(), tallLogOdds = tallLayer.clone(),
            widthCells = widthCells, heightCells = heightCells,
            cameraCellX = ((mapX - minX) / cellSizeMeters).coerceIn(0f, widthCells.toFloat()),
            cameraCellY = ((maxForward - mapForward) / cellSizeMeters).coerceIn(0f, heightCells.toFloat()),
            cameraYawRad = yaw, groundObstacleCells = g, tallObstacleCells = t, freeCount = free,
            groundSource = groundSource, obstacles = clusterObstacles(mapX, mapForward, yaw),
            ground = groundEstimate(),
            markers = markerSnapshot(mapX, mapForward, yaw, SystemClock.elapsedRealtime()),
            minX = minX, maxForward = maxForward, cellSizeMeters = cellSizeMeters,
            cameraXMeters = mapX, cameraForwardMeters = mapForward
        )
    }

    private fun state(v: Float) = when { v >= OCCUPIED -> "occupied"; v <= FREE -> "free"; else -> "unknown" }

    @Synchronized
    fun exportCsv(file: File) {
        file.parentFile?.mkdirs()
        val sb = StringBuilder("row,col,map_x_m,forward_m,ground_log_odds,ground_state,ground_height_m,tall_log_odds,tall_state\n")
        for (row in 0 until heightCells) for (col in 0 until widthCells) {
            val i = row * widthCells + col
            val x = minX + (col + 0.5f) * cellSizeMeters
            val forward = maxForward - (row + 0.5f) * cellSizeMeters
            sb.append(String.format(Locale.US, "%d,%d,%.3f,%.3f,%.3f,%s,%.3f,%.3f,%s\n",
                row, col, x, forward, groundLayer[i], state(groundLayer[i]), cellHeight[i], tallLayer[i], state(tallLayer[i])))
        }
        file.writeText(sb.toString())
    }

    /** Gray = unknown, white = floor seen, orange = ground obstacle, black = tall obstacle, blue = map origin. */
    @Synchronized
    fun exportPng(file: File) {
        file.parentFile?.mkdirs()
        val scale = 4
        val bmp = Bitmap.createBitmap(widthCells * scale, heightCells * scale, Bitmap.Config.ARGB_8888)
        val canvas = Canvas(bmp)
        canvas.drawColor(Color.rgb(130, 130, 130))
        val paint = Paint().apply { style = Paint.Style.FILL }
        for (row in 0 until heightCells) for (col in 0 until widthCells) {
            val i = row * widthCells + col
            paint.color = when {
                groundLayer[i] >= OCCUPIED -> Color.rgb(255, 140, 0)
                tallLayer[i] >= OCCUPIED -> Color.BLACK
                groundLayer[i] <= FREE && tallLayer[i] <= FREE -> Color.WHITE
                else -> Color.rgb(130, 130, 130)
            }
            canvas.drawRect(col * scale.toFloat(), row * scale.toFloat(), (col + 1) * scale.toFloat(), (row + 1) * scale.toFloat(), paint)
        }
        val markerPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { textSize = scale * 3.5f }
        for (a in landmarks.values) {
            if (a.count == 0) continue
            val px = ((a.meanX.toFloat() - minX) / cellSizeMeters) * scale
            val py = ((maxForward - a.meanF.toFloat()) / cellSizeMeters) * scale
            markerPaint.color = Color.rgb(255, 215, 0); markerPaint.style = Paint.Style.FILL
            canvas.drawRect(px - scale, py - scale, px + scale, py + scale, markerPaint)
            markerPaint.color = Color.rgb(120, 80, 0)
            canvas.drawText("ID${a.id}", px + scale * 1.5f, py - scale * 1.5f, markerPaint)
        }
        val camCol = floor((0f - minX) / cellSizeMeters).toInt()
        val camRow = floor((maxForward - 0f) / cellSizeMeters).toInt()
        paint.color = Color.BLUE
        canvas.drawCircle((camCol + 0.5f) * scale, (camRow + 0.5f) * scale, scale * 1.8f, paint)
        canvas.drawLine((camCol + 0.5f) * scale, (camRow + 0.5f) * scale,
            (camCol + 0.5f) * scale, (camRow - 3.5f) * scale, paint.apply { strokeWidth = scale.toFloat() })
        FileOutputStream(file).use { bmp.compress(Bitmap.CompressFormat.PNG, 100, it) }
        bmp.recycle()
    }

    @Synchronized
    fun exportMarkersCsv(file: File) {
        file.parentFile?.mkdirs()
        val now = SystemClock.elapsedRealtime()
        val sb = StringBuilder("marker_id,map_x_m,forward_m,height_m,observations,spread_m,last_seen_ago_ms\n")
        for (a in landmarks.values.sortedBy { it.id }) {
            if (a.count == 0) continue
            sb.append(String.format(Locale.US, "%d,%.3f,%.3f,%.3f,%d,%.3f,%d\n",
                a.id, a.meanX, a.meanF, a.meanH, a.count, a.spread(), now - a.lastSeenMs))
        }
        file.writeText(sb.toString())
    }

    fun summary(): String = "updates=$updateCount, grid=${widthCells}x${heightCells}, resolution=${cellSizeMeters}m, ground=$groundSource"

    companion object {
        const val OCCUPIED = 1.0f
        private const val MARKER_MAX_RANGE_M = 4.0f
        private const val MARKER_OUTLIER_M = 0.5f
        private const val MARKER_MOVED_STREAK = 10
        const val FREE = -0.45f
        private const val HIT_STRONG = 0.85f
        private const val HIT_WEAK = 0.4f
        private const val MISS = -0.35f
        // Narrow clamp so obstacles that are removed clear within ~1 s of seeing the floor again.
        private const val LOG_ODDS_MIN = -2.0f
        private const val LOG_ODDS_MAX = 3.5f
    }
}
