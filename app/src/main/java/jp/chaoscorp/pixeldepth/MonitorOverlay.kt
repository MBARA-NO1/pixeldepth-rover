package jp.chaoscorp.pixeldepth

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.Color
import android.graphics.drawable.GradientDrawable
import android.view.View
import android.webkit.WebChromeClient
import android.webkit.WebResourceError
import android.webkit.WebResourceRequest
import android.webkit.WebView
import android.webkit.WebViewClient
import android.widget.Button
import android.widget.LinearLayout
import android.widget.TextView

/** The Pi's web monitor (GPS, compass, map recording) over the camera screen. The camera and the Pi link go on. */
@SuppressLint("SetJavaScriptEnabled")
internal class MonitorOverlay(context: Context) : LinearLayout(context) {
    private var url: String? = null
    private val message = TextView(context).apply {
        textSize = 15f; setTextColor(Color.WHITE); setPadding(dp(8), dp(8), dp(8), dp(8)); visibility = View.GONE
    }
    private val web = WebView(context).apply {
        settings.javaScriptEnabled = true
        settings.allowFileAccess = false
        settings.allowContentAccess = false
        webChromeClient = WebChromeClient() // the page asks before it stops a recording
        webViewClient = object : WebViewClient() {
            override fun shouldOverrideUrlLoading(view: WebView, request: WebResourceRequest): Boolean =
                url?.let { !request.url.toString().startsWith(it) } ?: true

            override fun onReceivedError(view: WebView, request: WebResourceRequest, error: WebResourceError) {
                if (request.isForMainFrame) show("モニターを開けません（${error.description}）。Piが動いているか確認して「再読み込み」を押してください")
            }
        }
    }

    init {
        orientation = VERTICAL
        setBackgroundColor(0xFF101820.toInt())
        isClickable = true // swallow touches so the camera view underneath is not retargeted
        visibility = View.GONE
        addView(message, LayoutParams(-1, -2))
        addView(web, LayoutParams(-1, 0, 1f))
        val row = LinearLayout(context)
        fun button(label: String, onClick: () -> Unit) = Button(context).apply {
            text = label; isAllCaps = false; textSize = 15f; setTextColor(Color.WHITE)
            background = GradientDrawable().apply { setColor(0xFF3C6579.toInt()); cornerRadius = dp(10).toFloat() }
            setOnClickListener { onClick() }
            row.addView(this, LayoutParams(0, dp(50), 1f).apply { if (row.childCount > 0) marginStart = dp(6) })
        }
        button("再読み込み") { url?.let(::load) }
        button("閉じる") { close() }
        addView(row, LayoutParams(-1, -2).apply { topMargin = dp(6) })
    }

    val isOpen: Boolean get() = visibility == View.VISIBLE

    fun open(target: String) {
        visibility = View.VISIBLE
        web.onResume()
        load(target)
    }

    fun close() {
        visibility = View.GONE
        web.loadUrl("about:blank") // stops the page's polling
        web.onPause()
    }

    private fun load(target: String) {
        url = target
        message.visibility = View.GONE
        web.loadUrl(target)
    }

    private fun show(text: String) { message.text = text; message.visibility = View.VISIBLE }
    private fun dp(v: Int): Int = (v * resources.displayMetrics.density).toInt()
}
