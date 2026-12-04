package jp.chaoscorp.pixeldepth

import android.media.Image
import android.util.Log
import com.google.ar.core.Coordinates2d
import com.google.ar.core.Frame
import com.google.ar.core.Pose
import com.google.ar.core.TrackingState
import com.google.ar.core.exceptions.NotYetAvailableException
import org.opencv.android.OpenCVLoader
import org.opencv.core.CvType
import org.opencv.core.Mat
import org.opencv.core.MatOfPoint2f
import org.opencv.core.MatOfPoint3f
import org.opencv.core.MatOfDouble
import org.opencv.core.Point
import org.opencv.core.Point3
import org.opencv.geometry.Geometry
import org.opencv.objdetect.ArucoDetector
import org.opencv.objdetect.DetectorParameters
import org.opencv.objdetect.Objdetect
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicBoolean
import kotlin.math.abs
import kotlin.math.sqrt

internal data class ArucoObservation(
    val id: Int,
    val rangeMeters: Float?,
    val zMeters: Float?,
    val centerImageX: Float,
    val centerImageY: Float,
    val centerViewX: Float,
    val centerViewY: Float,
    val cornersView: FloatArray,
    val cornersImage: FloatArray,
    val cornerAreaPixels: Float,
    val timestampNs: Long,
    /** PnP marker-centre translation in the OpenCV camera frame (x right, y down, z forward), metres. */
    val tvecX: Float? = null,
    val tvecY: Float? = null,
    /** ARCore camera pose of the frame the image came from; null if not tracking at capture time. */
    val cameraPose: Pose? = null,
    /** Unit normal of the marker plane in the OpenCV camera frame (third column of the PnP rotation). */
    val normalX: Float? = null,
    val normalY: Float? = null,
    val normalZ: Float? = null
) {
    /** |cos| of the angle between the line of sight and the marker normal; 1 = facing the camera. */
    fun viewAngleCos(): Float? {
        val nx = normalX ?: return null; val ny = normalY ?: return null; val nz = normalZ ?: return null
        val tx = tvecX ?: return null; val ty = tvecY ?: return null; val tz = zMeters ?: return null
        val len = sqrt(tx * tx + ty * ty + tz * tz)
        if (len <= 1e-6f) return null
        return abs(nx * tx + ny * ty + nz * tz) / len
    }

    /** Marker centre in ARCore world coordinates, or null without PnP or a tracked pose. */
    fun worldPosition(): FloatArray? {
        val pose = cameraPose ?: return null
        val x = tvecX ?: return null; val y = tvecY ?: return null; val z = zMeters ?: return null
        // OpenCV camera (x right, y down, z forward) -> ARCore camera (x right, y up, -z forward).
        return pose.transformPoint(floatArrayOf(x, -y, -z))
    }
}

/** Detects every visible DICT_7X7_1000 marker in the camera image asynchronously. */
internal class ArucoVerifier(private val markerSideMeters: Float = 0.20f) {
    companion object { private const val TAG = "ArucoVerifier" }

    @Volatile private var initDiagnostic: String = "初期化中"
    @Volatile private var detectionDiagnostic: String = "検出待ち"
    private val detector: ArucoDetector? = try {
        val loaded = OpenCVLoader.initLocal()
        if (!loaded) System.loadLibrary("opencv_java5")
        val buildInfo = org.opencv.core.Core.getBuildInformation()
        val dictionary = Objdetect.getPredefinedDictionary(Objdetect.DICT_7X7_1000)
        ArucoDetector(dictionary, DetectorParameters()).also {
            initDiagnostic = "初期化成功 · OpenCV ${org.opencv.core.Core.VERSION} · DICT_7X7_1000"
            Log.i(TAG, initDiagnostic)
        }
    } catch (t: Throwable) {
        initDiagnostic = "${t.javaClass.simpleName}: ${t.message ?: "詳細なし"}"
        Log.e(TAG, "OpenCV/ArUco initialization failed: $initDiagnostic", t)
        null
    }

    val available get() = detector != null
    val diagnostic get() = initDiagnostic
    val runtimeDiagnostic get() = detectionDiagnostic

    private val executor = Executors.newSingleThreadExecutor { r -> Thread(r, "ArUco-Detector-Thread") }
    private val isProcessing = AtomicBoolean(false)
    private var lastProcessNs = 0L
    @Volatile private var cachedObservations: List<ArucoObservation> = emptyList()

    fun getLatestObservations(): List<ArucoObservation> = cachedObservations

    fun detect(frame: Frame): List<ArucoObservation> {
        detectAsync(frame)
        return cachedObservations
    }

    fun detectAsync(frame: Frame) {
        val activeDetector = detector ?: return
        val now = System.nanoTime()
        if (now - lastProcessNs < 150_000_000L) return // Max ~6.6 fps detection to save power
        if (!isProcessing.compareAndSet(false, true)) return // Previous frame detection still running

        // Extract camera image and transformation data on GL thread before queuing
        val image = try {
            frame.acquireCameraImage()
        } catch (_: NotYetAvailableException) {
            isProcessing.set(false)
            detectionDiagnostic = "ARCoreカメラ画像はまだ取得できません"
            return
        } catch (t: Throwable) {
            isProcessing.set(false)
            detectionDiagnostic = "${t.javaClass.simpleName}: ${t.message ?: "詳細なし"}"
            return
        }

        val width = image.width
        val height = image.height
        val plane = image.planes[0]
        val rowStride = plane.rowStride
        val pixelStride = plane.pixelStride
        val buffer = plane.buffer.duplicate()
        val yData = ByteArray(buffer.remaining())
        buffer.get(yData)
        val frameTimestampNs = image.timestamp
        val capturePose = if (frame.camera.trackingState == TrackingState.TRACKING) frame.camera.pose else null

        val intr = frame.camera.imageIntrinsics
        val focal = intr.focalLength
        val pp = intr.principalPoint
        val dims = intr.imageDimensions
        val imageReference = floatArrayOf(0f, 0f, width.toFloat(), 0f, 0f, height.toFloat())
        val viewReference = FloatArray(6)
        try {
            frame.transformCoordinates2d(Coordinates2d.IMAGE_PIXELS, imageReference, Coordinates2d.VIEW, viewReference)
        } catch (t: Throwable) {
            image.close()
            isProcessing.set(false)
            detectionDiagnostic = "画像→画面座標変換失敗: ${t.javaClass.simpleName}"
            return
        }
        val imageToView = floatArrayOf(
            (viewReference[2] - viewReference[0]) / width.toFloat(),
            (viewReference[4] - viewReference[0]) / height.toFloat(),
            viewReference[0],
            (viewReference[3] - viewReference[1]) / width.toFloat(),
            (viewReference[5] - viewReference[1]) / height.toFloat(),
            viewReference[1]
        )
        image.close() // Release the ARCore image after all GL-thread reads/transforms are complete.

        executor.execute {
            try {
                lastProcessNs = System.nanoTime()
                processImageBackground(
                    activeDetector, yData, width, height, rowStride, pixelStride,
                    focal, pp, dims, imageToView, frameTimestampNs, capturePose
                )
            } catch (t: Throwable) {
                detectionDiagnostic = "バックグラウンド検出エラー: ${t.javaClass.simpleName}"
                Log.e(TAG, "Background Aruco detection error", t)
            } finally {
                isProcessing.set(false)
            }
        }
    }

    private fun processImageBackground(
        activeDetector: ArucoDetector,
        yData: ByteArray,
        width: Int,
        height: Int,
        rowStride: Int,
        pixelStride: Int,
        focal: FloatArray,
        pp: FloatArray,
        dims: IntArray,
        imageToView: FloatArray,
        frameTimestampNs: Long,
        capturePose: Pose?
    ) {
        if (dims[0] <= 0 || dims[1] <= 0 || focal[0] <= 0f || focal[1] <= 0f) {
            detectionDiagnostic = "カメラintrinsics不正"
            return
        }

        var gray: Mat? = null
        var ids: Mat? = null
        val cornerList = ArrayList<Mat>()

        try {
            gray = Mat(height, width, CvType.CV_8UC1)
            if (rowStride == width && pixelStride == 1) {
                gray.put(0, 0, yData)
            } else {
                val row = ByteArray(width)
                for (y in 0 until height) {
                    val base = y * rowStride
                    for (x in 0 until width) row[x] = yData[base + x * pixelStride]
                    gray.put(y, 0, row)
                }
            }

            ids = Mat()
            activeDetector.detectMarkers(gray, cornerList, ids)
            if (ids.empty() || cornerList.isEmpty()) {
                detectionDiagnostic = "検出処理正常 · ${width}x${height} · 0個"
                cachedObservations = emptyList()
                return
            }

            val sx = width.toFloat() / dims[0]
            val sy = height.toFloat() / dims[1]
            val cameraK = Mat.eye(3, 3, CvType.CV_64F)
            cameraK.put(0, 0, focal[0] * sx.toDouble())
            cameraK.put(1, 1, focal[1] * sy.toDouble())
            cameraK.put(0, 2, pp[0] * sx.toDouble())
            cameraK.put(1, 2, pp[1] * sy.toDouble())
            val dist = MatOfDouble()
            val result = ArrayList<ArucoObservation>(cornerList.size)

            try {
                for (index in cornerList.indices) {
                    val imageCorners = readCornerCoordinates(cornerList[index]) ?: continue
                    val area = polygonArea(imageCorners).toFloat()
                    val imageCenterX = ((imageCorners[0] + imageCorners[2] + imageCorners[4] + imageCorners[6]) / 4.0).toFloat()
                    val imageCenterY = ((imageCorners[1] + imageCorners[3] + imageCorners[5] + imageCorners[7]) / 4.0).toFloat()
                    // Frame coordinate transforms are captured on the GL thread before the
                    // asynchronous detector starts. Never call ARCore Frame methods from this worker.
                    val viewCorners = FloatArray(8)
                    for (j in 0 until 4) {
                        val ix = imageCorners[j * 2].toFloat()
                        val iy = imageCorners[j * 2 + 1].toFloat()
                        viewCorners[j * 2] = imageToView[0] * ix + imageToView[1] * iy + imageToView[2]
                        viewCorners[j * 2 + 1] = imageToView[3] * ix + imageToView[4] * iy + imageToView[5]
                    }
                    val centerViewX = (viewCorners[0] + viewCorners[2] + viewCorners[4] + viewCorners[6]) / 4f
                    val centerViewY = (viewCorners[1] + viewCorners[3] + viewCorners[5] + viewCorners[7]) / 4f
                    val idValue = if (ids.rows() >= cornerList.size) ids.get(index, 0) else ids.get(0, index)
                    val id = idValue?.getOrNull(0)?.toInt() ?: -1

                    var range: Float? = null
                    var z: Float? = null
                    var markerTx: Float? = null
                    var markerTy: Float? = null
                    var markerNormal: FloatArray? = null
                    var objectMat: MatOfPoint3f? = null
                    var imageMat: MatOfPoint2f? = null
                    var rvec: Mat? = null
                    var tvec: Mat? = null
                    try {
                        val half = markerSideMeters / 2f
                        objectMat = MatOfPoint3f(
                            Point3(-half.toDouble(), half.toDouble(), 0.0),
                            Point3(half.toDouble(), half.toDouble(), 0.0),
                            Point3(half.toDouble(), -half.toDouble(), 0.0),
                            Point3(-half.toDouble(), -half.toDouble(), 0.0)
                        )
                        imageMat = MatOfPoint2f(Point(imageCorners[0], imageCorners[1]), Point(imageCorners[2], imageCorners[3]), Point(imageCorners[4], imageCorners[5]), Point(imageCorners[6], imageCorners[7]))
                        rvec = Mat()
                        tvec = Mat()
                        val solved = Geometry.solvePnP(objectMat, imageMat, cameraK, dist, rvec, tvec, false, Geometry.SOLVEPNP_IPPE_SQUARE)
                        if (solved) {
                            val txValue = tvec.get(0, 0)?.getOrNull(0)
                            val tyValue = tvec.get(1, 0)?.getOrNull(0)
                            val tzValue = tvec.get(2, 0)?.getOrNull(0)
                            if (txValue != null && tyValue != null && tzValue != null) {
                                val tx = txValue.toFloat()
                                val ty = tyValue.toFloat()
                                val tz = tzValue.toFloat()
                                val computed = sqrt((tx * tx + ty * ty + tz * tz).toDouble()).toFloat()
                                if (computed.isFinite() && computed in 0.12f..8.0f && tz > 0f) {
                                    range = computed
                                    z = tz
                                    markerTx = tx
                                    markerTy = ty
                                    markerNormal = rodriguesNormal(
                                        rvec.get(0, 0)?.getOrNull(0), rvec.get(1, 0)?.getOrNull(0), rvec.get(2, 0)?.getOrNull(0)
                                    )
                                }
                            }
                        }
                    } catch (poseError: Throwable) {
                        Log.w(TAG, "PnP failed for marker ID=$id", poseError)
                    } finally {
                        objectMat?.release(); imageMat?.release(); rvec?.release(); tvec?.release()
                    }
                    result.add(ArucoObservation(
                        id, range, z, imageCenterX, imageCenterY, centerViewX, centerViewY, viewCorners,
                        imageCorners.map { it.toFloat() }.toFloatArray(), area, frameTimestampNs, markerTx, markerTy, capturePose,
                        normalX = markerNormal?.get(0), normalY = markerNormal?.get(1), normalZ = markerNormal?.get(2)
                    ))
                }
            } finally {
                cameraK.release()
                dist.release()
            }
            cachedObservations = result.sortedByDescending { it.cornerAreaPixels }
            detectionDiagnostic = "検出処理正常 · ${width}x${height} · ${result.size}個${result.joinToString(prefix=" [", postfix="]") { "ID${it.id}" }}"
        } finally {
            gray?.release()
            ids?.release()
            cornerList.forEach { it.release() }
        }
    }

    /**
     * Marker-plane normal = R·(0,0,1) from a Rodrigues vector, computed directly so no extra
     * OpenCV module is needed: R·e_z = cosθ·e_z + (1−cosθ)·k·k_z + sinθ·(k × e_z).
     */
    private fun rodriguesNormal(rx: Double?, ry: Double?, rz: Double?): FloatArray? {
        if (rx == null || ry == null || rz == null) return null
        val theta = sqrt(rx * rx + ry * ry + rz * rz)
        if (!theta.isFinite()) return null
        if (theta < 1e-9) return floatArrayOf(0f, 0f, 1f)
        val kx = rx / theta; val ky = ry / theta; val kz = rz / theta
        val c = kotlin.math.cos(theta); val s = kotlin.math.sin(theta)
        return floatArrayOf(
            ((1 - c) * kx * kz + s * ky).toFloat(),
            ((1 - c) * ky * kz - s * kx).toFloat(),
            (c + (1 - c) * kz * kz).toFloat()
        )
    }

    private fun readCornerCoordinates(mat: Mat): DoubleArray? {
        val values = FloatArray(8); if (mat.get(0, 0, values) < 8) return null
        return DoubleArray(8) { values[it].toDouble() }
    }
    private fun polygonArea(c: DoubleArray): Double {
        var area = 0.0
        for (i in 0 until 4) { val j = (i + 1) % 4; area += c[2*i] * c[2*j+1] - c[2*j] * c[2*i+1] }
        return abs(area) / 2.0
    }
}

