package jp.chaoscorp.pixeldepth

import android.content.Context
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.graphics.RectF
import android.util.AttributeSet
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import android.view.View
import java.util.Locale
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/**
 * Camera-centred occupancy map view. With a [GeoMapFrame] from the Pi: north up, GNSS position, heading and track.
 * Without one: the local frame, up = initial camera forward. [headingUp]: up = where the phone looks.
 * [spanMeters] is the visible width/height. With [interactiveZoom] the user can pinch to zoom.
 */
class OccupancyMapView @JvmOverloads constructor(
    context: Context, attrs: AttributeSet? = null, defStyleAttr: Int = 0
) : View(context, attrs, defStyleAttr) {

    var spanMeters = 5f
        set(value) { field = value.coerceIn(MIN_SPAN_M, MAX_SPAN_M); invalidate() }
    /** Fullscreen mode: pinch zoom, larger labels, obstacle/marker detail. */
    var interactiveZoom = false
    var showDetailLabels = false
    var headingUp = false
        set(value) { field = value; invalidate() }

    private var snapshot: OccupancyMapSnapshot? = null
    private var geo: GeoMapFrame? = null
    private var trail: GeoTrail? = null
    private var mapBitmap: Bitmap? = null
    private var pixels = IntArray(0)
    private val bitmapPaint = Paint() // no filtering: crisp cells when zoomed

    private val scaleDetector = ScaleGestureDetector(context, object : ScaleGestureDetector.SimpleOnScaleGestureListener() {
        override fun onScale(detector: ScaleGestureDetector): Boolean {
            spanMeters /= detector.scaleFactor
            return true
        }
    })

    private val panelPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xDC101820.toInt(); style = Paint.Style.FILL }
    private val borderPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xFF3D5A80.toInt(); strokeWidth = dp(2f); style = Paint.Style.STROKE }
    private val gridLinePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0x30FFFFFF; strokeWidth = dp(1f); style = Paint.Style.STROKE }
    private val playerPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.rgb(0, 225, 255); style = Paint.Style.FILL }
    private val playerLinePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.rgb(0, 255, 240); strokeWidth = dp(2f); style = Paint.Style.STROKE }
    private val trailPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.rgb(90, 220, 120); strokeWidth = dp(2f); style = Paint.Style.STROKE; strokeJoin = Paint.Join.ROUND }
    private val fovPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0x5000E1FF; style = Paint.Style.FILL }
    private val markerFillPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.rgb(255, 215, 0); style = Paint.Style.FILL }
    private val markerStrokePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.BLACK; strokeWidth = dp(1f); style = Paint.Style.STROKE }
    private val markerTextPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(255, 225, 90)
        typeface = android.graphics.Typeface.create("sans-serif-medium", android.graphics.Typeface.BOLD)
        setShadowLayer(dp(2f), 0f, 0f, Color.BLACK)
    }
    private val obstacleTextPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(255, 170, 60)
        typeface = android.graphics.Typeface.create("sans-serif-medium", android.graphics.Typeface.BOLD)
        setShadowLayer(dp(2f), 0f, 0f, Color.BLACK)
    }
    private val textPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(200, 225, 235)
        typeface = android.graphics.Typeface.create("sans-serif-medium", android.graphics.Typeface.NORMAL)
    }
    private val headingPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(0, 225, 255)
        typeface = android.graphics.Typeface.create("sans-serif-bold", android.graphics.Typeface.BOLD)
    }

    internal fun updateMap(newSnapshot: OccupancyMapSnapshot, geoFrame: GeoMapFrame?, geoTrail: GeoTrail?) {
        snapshot = newSnapshot
        geo = geoFrame; trail = geoTrail
        renderMapBitmap(newSnapshot)
        postInvalidate()
    }

    fun zoomBy(factor: Float) { spanMeters /= factor }

    override fun onTouchEvent(event: MotionEvent): Boolean {
        if (interactiveZoom) {
            scaleDetector.onTouchEvent(event)
            return true
        }
        return super.onTouchEvent(event)
    }

    private fun renderMapBitmap(snap: OccupancyMapSnapshot) {
        val w = snap.widthCells; val h = snap.heightCells
        if (w <= 0 || h <= 0) return
        if (mapBitmap?.width != w || mapBitmap?.height != h) mapBitmap = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
        if (pixels.size != w * h) pixels = IntArray(w * h)
        for (i in snap.groundLogOdds.indices) {
            val g = snap.groundLogOdds[i]; val t = snap.tallLogOdds[i]
            pixels[i] = when {
                g >= OccupancyGridMapper.OCCUPIED -> 0xFFFF9800.toInt()  // Ground obstacle: orange
                t >= OccupancyGridMapper.OCCUPIED -> 0xFFFF3366.toInt()  // Tall obstacle: red/pink
                g <= OccupancyGridMapper.FREE && t <= OccupancyGridMapper.FREE -> 0xFF155E6B.toInt() // Floor seen: teal
                else -> 0xFF1B232E.toInt()                               // Unknown
            }
        }
        mapBitmap?.setPixels(pixels, 0, w, 0, 0, w, h)
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val labelSize = if (showDetailLabels) dp(14f) else dp(10.5f)
        textPaint.textSize = labelSize; headingPaint.textSize = labelSize * 0.95f
        markerTextPaint.textSize = if (showDetailLabels) dp(14f) else dp(10f)
        obstacleTextPaint.textSize = dp(12f)

        val rect = RectF(dp(2f), dp(2f), width - dp(2f), height - dp(2f))
        canvas.drawRoundRect(rect, dp(12f), dp(12f), panelPaint)
        val snap = snapshot
        val bmp = mapBitmap
        if (snap == null || bmp == null) {
            canvas.drawText("環境マップ起動中…", dp(12f), height / 2f, textPaint)
            canvas.drawRoundRect(rect, dp(12f), dp(12f), borderPaint)
            return
        }

        val header = labelSize + dp(8f)
        val mapDest = RectF(dp(4f), header, width - dp(4f), height - header)
        val spanCells = spanMeters / snap.cellSizeMeters
        val ppc = min(mapDest.width(), mapDest.height()) / spanCells // screen px per cell
        val cx = mapDest.centerX(); val cy = mapDest.centerY()
        val geoFrame = geo
        val baseDeg = geoFrame?.thetaDeg?.toFloat() ?: 0f // local forward axis, clockwise from north (or from itself)
        val viewDeg = if (headingUp) -(baseDeg + Math.toDegrees(snap.cameraYawRad.toDouble()).toFloat()) else 0f
        val upDeg = baseDeg + viewDeg // screen angle (clockwise) of the local forward axis
        val ppm = ppc / snap.cellSizeMeters
        val camMapX = snap.minX + snap.cameraCellX * snap.cellSizeMeters
        val camMapF = snap.maxForward - snap.cameraCellY * snap.cellSizeMeters
        val upSin = sin(Math.toRadians(upDeg.toDouble())).toFloat(); val upCos = cos(Math.toRadians(upDeg.toDouble())).toFloat()
        fun px(mapX: Float, forward: Float) = cx + ((mapX - camMapX) * upCos + (forward - camMapF) * upSin) * ppm
        fun py(mapX: Float, forward: Float) = cy - (-(mapX - camMapX) * upSin + (forward - camMapF) * upCos) * ppm

        val save = canvas.save()
        canvas.clipPath(Path().apply { addRoundRect(rect, dp(12f), dp(12f), Path.Direction.CW) })
        canvas.clipRect(mapDest)

        // Occupancy cells
        val bmpSave = canvas.save()
        canvas.rotate(upDeg, cx, cy)
        canvas.translate(cx - snap.cameraCellX * ppc, cy - snap.cameraCellY * ppc)
        canvas.scale(ppc, ppc)
        canvas.drawBitmap(bmp, 0f, 0f, bitmapPaint)
        canvas.restoreToCount(bmpSave)

        // 1 m grid lines at integer metres, east/north or local (visible extent can exceed spanMeters on the long side)
        val gridX = geoFrame?.east(camMapX, camMapF) ?: camMapX.toDouble()
        val gridY = geoFrame?.north(camMapX, camMapF) ?: camMapF.toDouble()
        val reach = spanMeters * max(mapDest.width(), mapDest.height()) / min(mapDest.width(), mapDest.height())
        val reachPx = reach * ppm
        val northSave = canvas.save()
        canvas.rotate(viewDeg, cx, cy)
        for (k in floor(gridX - reach).toInt()..ceil(gridX + reach).toInt()) {
            val x = cx + ((k - gridX) * ppm).toFloat(); canvas.drawLine(x, cy - reachPx, x, cy + reachPx, gridLinePaint)
        }
        for (k in floor(gridY - reach).toInt()..ceil(gridY + reach).toInt()) {
            val y = cy - ((k - gridY) * ppm).toFloat(); canvas.drawLine(cx - reachPx, y, cx + reachPx, y, gridLinePaint)
        }

        // GNSS track
        if (geoFrame != null) {
            val path = Path()
            trail?.forEach { e, n ->
                val x = cx + ((e - gridX) * ppm).toFloat(); val y = cy - ((n - gridY) * ppm).toFloat()
                if (path.isEmpty) path.moveTo(x, y) else path.lineTo(x, y)
            }
            canvas.drawPath(path, trailPaint)
        }
        canvas.restoreToCount(northSave)

        // Ground obstacle labels (fullscreen only)
        if (showDetailLabels) {
            for (o in snap.obstacles) {
                val ox = px(o.mapXMeters, o.forwardMeters); val oy = py(o.mapXMeters, o.forwardMeters)
                if (!mapDest.contains(ox, oy)) continue
                canvas.drawText(String.format(Locale.JAPAN, "#%d %.0fcm", o.id, o.heightMeters * 100f), ox + dp(6f), oy + dp(4f), obstacleTextPaint)
            }
        }

        // ArUco landmarks: square sized to the 20 cm marker (at least 8 dp) + ID label
        val half = max(0.10f / snap.cellSizeMeters * ppc, dp(4f))
        for (m in snap.markers) {
            val mx = px(m.mapXMeters, m.forwardMeters); val my = py(m.mapXMeters, m.forwardMeters)
            if (mx < mapDest.left - half || mx > mapDest.right + half || my < mapDest.top - half || my > mapDest.bottom + half) continue
            canvas.drawRect(mx - half, my - half, mx + half, my + half, markerFillPaint)
            canvas.drawRect(mx - half, my - half, mx + half, my + half, markerStrokePaint)
            val label = if (showDetailLabels) String.format(Locale.JAPAN, "ID%d (%.2fm, n=%d)", m.id, m.distanceMeters, m.observations) else "ID${m.id}"
            canvas.drawText(label, mx + half + dp(3f), my - half, markerTextPaint)
        }

        // Camera: always at the centre
        val yaw = snap.cameraYawRad + Math.toRadians(upDeg.toDouble()).toFloat()
        val fanRadius = if (showDetailLabels) dp(48f) else dp(26f)
        val fovHalfAngle = Math.toRadians(32.0).toFloat()
        val fanPath = Path().apply {
            moveTo(cx, cy)
            for (i in 0..10) {
                val angle = (yaw - fovHalfAngle) + (2f * fovHalfAngle) * (i / 10f)
                lineTo(cx + fanRadius * sin(angle), cy - fanRadius * cos(angle))
            }
            close()
        }
        canvas.drawPath(fanPath, fovPaint)
        val pointerLen = if (showDetailLabels) dp(22f) else dp(14f)
        canvas.drawLine(cx, cy, cx + pointerLen * sin(yaw), cy - pointerLen * cos(yaw), playerLinePaint)
        canvas.drawCircle(cx, cy, dp(4.5f), playerPaint)
        val provisional = geoFrame != null && !geoFrame.headingFromGnss
        headingPaint.color = if (provisional) Color.rgb(255, 170, 60) else Color.rgb(0, 225, 255)
        if (geoFrame != null) drawNorth(canvas, mapDest.right - dp(24f), mapDest.top + dp(26f), viewDeg)
        canvas.restoreToCount(save)

        canvas.drawRoundRect(rect, dp(12f), dp(12f), borderPaint)
        canvas.drawText("障害物 ${snap.obstacles.size}  マーカー ${snap.markers.size}", dp(10f), labelSize + dp(2f), textPaint)
        val headingText = when {
            headingUp -> "▲ スマホの正面"
            geoFrame == null -> "▲ 初期正面"
            else -> "▲ 北 (${geoFrame.headingLabel})"
        }
        canvas.drawText(headingText, width - dp(10f) - headingPaint.measureText(headingText), labelSize + dp(2f), headingPaint)
        val footer = if (showDetailLabels) String.format(Locale.JAPAN, "格子1m · 縦横%.1fm · ピンチで拡大縮小", spanMeters)
        else "格子1m · タップで全画面"
        canvas.drawText(footer, dp(10f), height - dp(7f), textPaint)
    }

    /** Needle to north; [deg] is the screen angle of north, clockwise from up. */
    private fun drawNorth(canvas: Canvas, x: Float, y: Float, deg: Float) {
        val save = canvas.save()
        canvas.rotate(deg, x, y)
        canvas.drawPath(Path().apply {
            moveTo(x, y - dp(15f)); lineTo(x + dp(6f), y + dp(4f)); lineTo(x, y); lineTo(x - dp(6f), y + dp(4f)); close()
        }, headingPaint)
        canvas.drawText("北", x - headingPaint.measureText("北") / 2f, y + dp(6f) + headingPaint.textSize, headingPaint)
        canvas.restoreToCount(save)
    }

    private fun dp(value: Float): Float = value * resources.displayMetrics.density

    companion object {
        const val MIN_SPAN_M = 1.5f
        const val MAX_SPAN_M = 12f
    }
}
