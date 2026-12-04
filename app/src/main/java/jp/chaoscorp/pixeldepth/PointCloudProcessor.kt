package jp.chaoscorp.pixeldepth

import com.google.ar.core.Pose
import kotlin.math.sqrt

/** Point class assigned by [OccupancyGridMapper] after floor fitting. */
internal object PointClass {
    const val UNCLASSIFIED = 0
    const val FLOOR = 1
    const val GROUND_OBSTACLE = 2
    const val TALL_OBSTACLE = 3
    const val BELOW_FLOOR = 4
    const val OUT_OF_RANGE = 5
    fun name(c: Int) = when (c) {
        FLOOR -> "floor"; GROUND_OBSTACLE -> "ground_obstacle"; TALL_OBSTACLE -> "tall"
        BELOW_FLOOR -> "below_floor"; OUT_OF_RANGE -> "out_of_range"; else -> "unclassified"
    }
}

/** Sparse Raw-Depth point cloud extraction and ARCore-pose world transformation. */
internal class CloudPoint(
    val pixelX: Int, val pixelY: Int, val depthMeters: Float, val confidence: Int,
    val cameraX: Float, val cameraY: Float, val cameraZ: Float,
    val worldX: Float, val worldY: Float, val worldZ: Float
) {
    /** Height above the fitted floor, filled by the mapper (NaN until classified). */
    var heightAboveGround: Float = Float.NaN
    var pointClass: Int = PointClass.UNCLASSIFIED
}

internal data class PointCloudStats(
    val timestampNs: Long, val pointCount: Int, val accumulatedCount: Int,
    val confidenceMean: Float, val nearestMeters: Float?, val farthestMeters: Float?,
    val cameraMinX: Float?, val cameraMaxX: Float?, val cameraMinY: Float?, val cameraMaxY: Float?,
    val cameraMinZ: Float?, val cameraMaxZ: Float?,
    val worldMinX: Float?, val worldMaxX: Float?, val worldMinY: Float?, val worldMaxY: Float?,
    val worldMinZ: Float?, val worldMaxZ: Float?,
    val status: String
)
internal data class PointCloudFrame(val points: List<CloudPoint>, val stats: PointCloudStats, val depthTimestampNs: Long)

/**
 * Builds a point cloud only when ARCore delivers a new Raw Depth image (timestamp change), so the
 * same depth estimate is never counted twice by the occupancy map.
 *
 * Sampling stride is 3 depth pixels (≈2,000 points on a 160x120 image) so that small objects on
 * the floor are hit by several points.
 */
internal class PointCloudProcessor(
    private val pixelStride: Int = 3,
    private val confidenceThreshold: Int = 96,
    private val minIntervalMs: Long = 100,
    private val maxAccumulatedPoints: Int = 12000
) {
    private val accumulated = ArrayDeque<CloudPoint>()
    private var lastProcessMs = 0L
    private var lastDepthTimestamp = Long.MIN_VALUE
    private var latest: PointCloudFrame? = null
    private val poseMatrix = FloatArray(16)

    fun latestFrame(): PointCloudFrame? = latest
    fun reset() { accumulated.clear(); latest = null; lastProcessMs = 0L; lastDepthTimestamp = Long.MIN_VALUE }

    /** Returns a new cloud only for a fresh depth image; otherwise null. */
    fun process(depth: RawDepthFrame, cameraPose: Pose, nowMs: Long): PointCloudFrame? {
        if (depth.timestampNs == lastDepthTimestamp) return null
        if (nowMs - lastProcessMs < minIntervalMs) return null
        lastProcessMs = nowMs
        lastDepthTimestamp = depth.timestampNs

        cameraPose.toMatrix(poseMatrix, 0) // column-major
        val m = poseMatrix
        val points = ArrayList<CloudPoint>(2400)
        var confSum = 0L
        var nearest = Float.MAX_VALUE; var farthest = 0f
        val half = pixelStride / 2
        for (y in half until depth.height step pixelStride) for (x in half until depth.width step pixelStride) {
            val mm = depth.depthMmAt(x, y)
            val c = depth.confidenceAt(x, y)
            if (mm !in 150..6000 || c < confidenceThreshold) continue
            val z = mm / 1000f
            val camX = (x - depth.cx) * z / depth.fx
            val camY = (depth.cy - y) * z / depth.fy // ARCore camera +Y is up
            val camZ = -z                           // ARCore camera forward is -Z
            val wx = m[0] * camX + m[4] * camY + m[8] * camZ + m[12]
            val wy = m[1] * camX + m[5] * camY + m[9] * camZ + m[13]
            val wz = m[2] * camX + m[6] * camY + m[10] * camZ + m[14]
            val range = sqrt(camX * camX + camY * camY + z * z)
            points.add(CloudPoint(x, y, z, c, camX, camY, camZ, wx, wy, wz))
            confSum += c
            if (range < nearest) nearest = range
            if (range > farthest) farthest = range
        }
        if (points.isEmpty()) {
            latest = PointCloudFrame(emptyList(), PointCloudStats(
                depth.timestampNs, 0, accumulated.size, 0f, null, null,
                null, null, null, null, null, null, null, null, null, null, null, null,
                "有効点なし (confidence/range条件)"), depth.timestampNs)
            return latest
        }
        points.forEach { accumulated.addLast(it) }
        while (accumulated.size > maxAccumulatedPoints) accumulated.removeFirst()
        val stats = PointCloudStats(
            depth.timestampNs, points.size, accumulated.size, confSum.toFloat() / points.size, nearest, farthest,
            points.minOf { it.cameraX }, points.maxOf { it.cameraX }, points.minOf { it.cameraY }, points.maxOf { it.cameraY },
            points.minOf { it.cameraZ }, points.maxOf { it.cameraZ }, points.minOf { it.worldX }, points.maxOf { it.worldX },
            points.minOf { it.worldY }, points.maxOf { it.worldY }, points.minOf { it.worldZ }, points.maxOf { it.worldZ },
            "OK"
        )
        latest = PointCloudFrame(points, stats, depth.timestampNs)
        return latest
    }
}
