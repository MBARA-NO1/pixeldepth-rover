package jp.chaoscorp.pixeldepth

import android.content.Context
import android.graphics.Color
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.view.Gravity
import android.widget.LinearLayout
import android.widget.TextView
import java.util.Locale

/** State of the Pi link for the UI, see [PiLink.uiState]. */
internal data class PiUiState(
    val enabled: Boolean, val connected: Boolean, val error: String?, val rtk: String?, val hAccM: Double?
)

/** Top of the main screen: three state chips (Pi, GPS, heading) and one line that says what to do next. */
internal class StatusPanel(context: Context) : LinearLayout(context) {
    private enum class Level(val color: Int) { GOOD(0xFF1F7A4D.toInt()), WAIT(0xFF9A5B12.toInt()), BAD(0xFF9E3540.toInt()), OFF(0xFF34434B.toInt()) }

    private val pi = chip(); private val gps = chip(); private val heading = chip()
    private val guide = TextView(context).apply {
        textSize = 15f; setTextColor(Color.WHITE); setTypeface(typeface, Typeface.BOLD)
        gravity = Gravity.CENTER_VERTICAL; setPadding(dp(12), dp(9), dp(12), dp(9))
    }

    init {
        orientation = VERTICAL
        val row = LinearLayout(context)
        listOf(pi, gps, heading).forEachIndexed { i, v ->
            row.addView(v, LayoutParams(0, LayoutParams.MATCH_PARENT, 1f).apply { if (i > 0) marginStart = dp(6) })
        }
        addView(row, LayoutParams(-1, -2))
        addView(guide, LayoutParams(-1, -2).apply { topMargin = dp(6) })
    }

    /** [error] (camera, ARCore) stays on top of everything else. */
    fun update(link: PiUiState, geo: GeoMapFrame?, pose: LocalCameraPose?, error: String?) {
        when {
            !link.enabled -> pi.set("Pi", "OFF", Level.OFF)
            link.connected -> pi.set("Pi", "接続中", Level.GOOD)
            else -> pi.set("Pi", "未接続", Level.BAD)
        }
        val acc = geo?.positionSigmaM ?: link.hAccM
        when {
            !link.connected || link.rtk == null -> gps.set("GPS", "--", Level.OFF)
            link.rtk == "fixed" -> gps.set("GPS", "FIX ${accuracy(acc)}", Level.GOOD)
            link.rtk == "none" -> gps.set("GPS", "測位なし", Level.BAD)
            else -> gps.set("GPS", (if (link.rtk == "float") "FLOAT " else "単独 ") + accuracy(acc), Level.WAIT)
        }
        if (geo != null && pose != null) {
            val h = geo.headingDeg(pose.yawRad)
            val value = String.format(Locale.JAPAN, "%.0f° %s", h, compassPoint(h))
            if (geo.headingFromGnss) heading.set("方位", value, Level.GOOD) else heading.set("方位（仮）", value, Level.WAIT)
        } else heading.set("方位", "--", Level.OFF)

        val (message, level) = when {
            error != null -> error to Level.BAD
            pose == null -> "位置を見失っています。明るい所でゆっくり動かしてください" to Level.BAD
            !link.enabled -> "Pi連携がOFFです。メニューからONにできます" to Level.OFF
            !link.connected -> ("Piを探しています" + (link.error?.let { "（$it）" } ?: "。同じWi-Fiか確認してください")) to Level.BAD
            geo == null -> "GPSの位置を待っています" to Level.WAIT
            !geo.headingFromGnss && geo.rtk == "fixed" -> "北は仮です。まっすぐ2m動かすと決まります" to Level.WAIT
            !geo.headingFromGnss -> "北は仮です。歩く速さで数秒まっすぐ動かしてください" to Level.WAIT
            geo.rtk != "fixed" -> "方位は決まりました。位置はFIX待ちです" to Level.WAIT
            else -> "準備完了です。位置も方位もGPSで決まっています" to Level.GOOD
        }
        if (guide.text.toString() != message) guide.text = message
        guide.background = panel(level.color)
    }

    private fun TextView.set(label: String, value: String, level: Level) {
        val t = "$label\n$value"
        if (text.toString() != t) text = t
        background = panel(level.color)
    }

    private fun chip() = TextView(context).apply {
        textSize = 14f; setTextColor(Color.WHITE); setTypeface(typeface, Typeface.BOLD)
        gravity = Gravity.CENTER; maxLines = 2; setPadding(dp(4), dp(6), dp(4), dp(6))
    }

    private fun panel(color: Int) = GradientDrawable().apply { setColor(color); alpha = 0xE6; cornerRadius = dp(10).toFloat() }
    private fun dp(v: Int): Int = (v * resources.displayMetrics.density).toInt()

    companion object {
        fun accuracy(m: Double?): String = when {
            m == null || m.isNaN() -> ""
            m < 0.995 -> String.format(Locale.JAPAN, "±%.0fcm", m * 100)
            else -> String.format(Locale.JAPAN, "±%.1fm", m)
        }

        fun compassPoint(deg: Double): String =
            arrayOf("北", "北東", "東", "南東", "南", "南西", "西", "北西")[((deg + 22.5) / 45.0).toInt().mod(8)]
    }
}
