package jp.chaoscorp.pixeldepth

import android.content.Context
import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.Path
import android.graphics.Color
import android.view.View

internal class CrosshairOverlay(context: Context) : View(context) {
    private val linePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(80, 235, 220)
        strokeWidth = dp(2f)
        style = Paint.Style.STROKE
    }
    private val centerPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.WHITE
        strokeWidth = dp(1.5f)
        style = Paint.Style.STROKE
    }
    private var targetX = 0f
    private var targetY = 0f
    private var markers: List<ArucoMarkerMeasurement> = emptyList()
    private val markerPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(60, 255, 120)
        strokeWidth = dp(2.5f)
        style = Paint.Style.STROKE
    }
    private val labelPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(60, 255, 120)
        textSize = dp(16f)
        style = Paint.Style.FILL
        typeface = android.graphics.Typeface.create("sans-serif", android.graphics.Typeface.BOLD)
    }
    private val labelBackgroundPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = 0xCC102018.toInt()
        style = Paint.Style.FILL
    }

    fun setMarkers(markers: List<ArucoMarkerMeasurement>) {
        this.markers = markers
        invalidate()
    }

    fun setTarget(x: Float, y: Float) {
        targetX = x
        targetY = y
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        if (targetX == 0f && targetY == 0f) {
            targetX = width / 2f
            targetY = height / 2f
        }
        // Draw every detected marker independently of the movable Raw Depth crosshair.
        markers.forEach { marker ->
            val corners = marker.observation.cornersView
            if (corners.size >= 8) {
                val path = Path().apply {
                    moveTo(corners[0], corners[1])
                    for (i in 1..3) lineTo(corners[i * 2], corners[i * 2 + 1])
                    close()
                }
                canvas.drawPath(path, markerPaint)
                val range = marker.observation.rangeMeters?.let { String.format(java.util.Locale.JAPAN, " %.2fm", it) } ?: ""
                val label = "ID ${marker.observation.id}$range"
                val x = marker.observation.centerViewX
                val y = marker.observation.centerViewY
                val textWidth = labelPaint.measureText(label)
                val labelHeight = labelPaint.textSize + dp(8f)
                val left = (x - textWidth / 2f).coerceIn(0f, (width - textWidth - dp(8f)).coerceAtLeast(0f))
                val top = (y - dp(22f) - labelHeight).coerceAtLeast(0f)
                canvas.drawRoundRect(left - dp(4f), top, left + textWidth + dp(4f), top + labelHeight, dp(4f), dp(4f), labelBackgroundPaint)
                canvas.drawText(label, left, top + labelPaint.textSize + dp(4f), labelPaint)
            }
        }

        val r = dp(17f)
        val gap = dp(5f)
        canvas.drawCircle(targetX, targetY, r, linePaint)
        canvas.drawLine(targetX - dp(29f), targetY, targetX - gap, targetY, linePaint)
        canvas.drawLine(targetX + gap, targetY, targetX + dp(29f), targetY, linePaint)
        canvas.drawLine(targetX, targetY - dp(29f), targetX, targetY - gap, linePaint)
        canvas.drawLine(targetX, targetY + gap, targetX, targetY + dp(29f), linePaint)
        canvas.drawCircle(targetX, targetY, dp(2f), centerPaint)
    }

    private fun dp(value: Float): Float = value * resources.displayMetrics.density
}
