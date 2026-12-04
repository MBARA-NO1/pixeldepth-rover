package jp.chaoscorp.pixeldepth

import com.google.ar.core.Frame
import com.google.ar.core.exceptions.NotYetAvailableException
import java.nio.ByteOrder

/**
 * One copy of the ARCore Raw Depth + confidence images per rendered frame.
 * Acquiring the images once and copying them (≈160x120) is cheaper and safer than
 * acquiring them separately in every sampler.
 *
 * Pixel coordinates are in the depth image (sensor orientation, not display orientation).
 * Depth is the optical-axis Z distance in millimetres; 0 means no estimate.
 */
internal class RawDepthFrame(
    val width: Int,
    val height: Int,
    private val depthMm: ShortArray,
    private val confidence: ByteArray,
    val timestampNs: Long,
    /** Intrinsics scaled to the depth image resolution. */
    val fx: Float, val fy: Float, val cx: Float, val cy: Float
) {
    fun depthMmAt(x: Int, y: Int): Int = depthMm[y * width + x].toInt() and 0xFFFF
    fun confidenceAt(x: Int, y: Int): Int = confidence[y * width + x].toInt() and 0xFF

    companion object {
        /** Returns the frame, or null with a human-readable reason in [failure]. */
        fun acquire(frame: Frame, failure: (String) -> Unit): RawDepthFrame? {
            return try {
                frame.acquireRawDepthImage16Bits().use { depth ->
                    frame.acquireRawDepthConfidenceImage().use { conf ->
                        if (depth.width != conf.width || depth.height != conf.height) {
                            failure("Depth/Confidence画像サイズ不一致"); return null
                        }
                        val intr = frame.camera.textureIntrinsics
                        val f = intr.focalLength; val p = intr.principalPoint; val dims = intr.imageDimensions
                        if (dims[0] <= 0 || dims[1] <= 0 || f[0] <= 0f || f[1] <= 0f) {
                            failure("カメラintrinsicsが無効"); return null
                        }
                        val w = depth.width; val h = depth.height
                        val dp = depth.planes[0]; val cp = conf.planes[0]
                        val db = dp.buffer.duplicate().order(ByteOrder.LITTLE_ENDIAN)
                        val cb = cp.buffer.duplicate()
                        val d = ShortArray(w * h); val c = ByteArray(w * h)
                        for (y in 0 until h) {
                            val dRow = y * dp.rowStride; val cRow = y * cp.rowStride
                            for (x in 0 until w) {
                                val di = dRow + x * dp.pixelStride
                                val ci = cRow + x * cp.pixelStride
                                if (di + 1 < db.limit()) d[y * w + x] = db.getShort(di)
                                if (ci < cb.limit()) c[y * w + x] = cb.get(ci)
                            }
                        }
                        val sx = w.toFloat() / dims[0]; val sy = h.toFloat() / dims[1]
                        RawDepthFrame(w, h, d, c, depth.timestamp, f[0] * sx, f[1] * sy, p[0] * sx, p[1] * sy)
                    }
                }
            } catch (_: NotYetAvailableException) {
                failure("RawDepth/Confidence画像がまだ利用不可"); null
            } catch (_: IllegalStateException) {
                failure("RawDepth画像取得状態エラー"); null
            }
        }
    }
}
