package jp.chaoscorp.pixeldepth

import android.Manifest
import android.annotation.SuppressLint
import android.app.Activity
import android.app.AlertDialog
import android.content.ClipData
import android.content.Intent
import android.content.pm.PackageManager
import android.graphics.Color
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.net.Uri
import android.opengl.GLSurfaceView
import android.os.Build
import android.os.Bundle
import android.os.Environment
import android.view.Gravity
import android.view.MotionEvent
import android.view.View
import android.view.WindowManager
import android.text.InputType
import android.widget.Button
import android.widget.EditText
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import android.widget.Toast
import androidx.core.content.ContextCompat
import androidx.core.content.FileProvider
import androidx.core.view.ViewCompat
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import com.google.ar.core.ArCoreApk
import com.google.ar.core.Config
import com.google.ar.core.Session
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit

@SuppressLint("SetTextI18n")
class MainActivity : Activity() {
    private lateinit var glView: GLSurfaceView
    private lateinit var renderer: DistanceRenderer
    private lateinit var crosshair: CrosshairOverlay
    private lateinit var distanceText: TextView
    private lateinit var detailText: TextView
    private lateinit var statusText: TextView
    private lateinit var poseText: TextView
    private lateinit var sectorText: TextView
    private lateinit var arucoText: TextView
    private lateinit var obstacleText: TextView
    private lateinit var nearestText: TextView
    private lateinit var statusPanel: StatusPanel
    private lateinit var detailPanel: ScrollView
    private lateinit var menuButton: Button
    private lateinit var monitor: MonitorOverlay
    private var startupError: String? = null
    private lateinit var recordButton: Button
    private lateinit var shareButton: Button
    private lateinit var occupancyMapView: OccupancyMapView
    private lateinit var fullMapContainer: FrameLayout
    private lateinit var fullMapView: OccupancyMapView
    private val geoTrail = GeoTrail()
    private lateinit var fullMapInfoText: TextView
    private lateinit var geoText: TextView
    private lateinit var geoRecorder: GeoEnvironmentRecorder
    private var latestGeoFiles: GeoRecordingFiles? = null
    private var geoStopping = false
    private lateinit var piText: TextView
    private lateinit var compassTracker: CompassTracker
    private lateinit var piLink: PiLink
    /** User's choice, persisted; the link itself runs only while the activity is resumed. */
    private var piWanted = false

    private var arSession: Session? = null
    private var installRequested = false
    private var latestRecording: RecordingFiles? = null
    private var recordingStartPending = false

    private val rendererListener = object : DistanceRendererListener {
        override fun onMetrics(metrics: DistanceMetrics) {
            handleMetrics(metrics)
        }

        override fun onRecordingStarted() {
            handleRecordingStarted()
        }

        override fun onRecordingFinished(files: RecordingFiles) {
            handleRecordingFinished(files)
        }

        override fun onRendererError(message: String) {
            handleRendererError(message)
        }

        override fun onLinkSample(sample: LinkSample) {
            if (::piLink.isInitialized) piLink.submit(sample)
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        WindowCompat.setDecorFitsSystemWindows(window, false)
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.VANILLA_ICE_CREAM) {
            @Suppress("DEPRECATION")
            window.statusBarColor = Color.TRANSPARENT
            @Suppress("DEPRECATION")
            window.navigationBarColor = Color.BLACK
        }
        // The ARCore session and the Pi link stop when the screen turns off.
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) window.isNavigationBarContrastEnforced = false
        WindowCompat.getInsetsController(window, window.decorView).apply {
            isAppearanceLightStatusBars = false; isAppearanceLightNavigationBars = false
        }
        buildInterface()
    }

    private fun buildInterface() {
        val root = FrameLayout(this).apply { setBackgroundColor(Color.BLACK) }

        renderer = DistanceRenderer(rendererListener)
        glView = GLSurfaceView(this).apply {
            setEGLContextClientVersion(2)
            preserveEGLContextOnPause = true
            setRenderer(renderer)
            renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY
            setOnTouchListener { v, event ->
                if (event.action == MotionEvent.ACTION_DOWN) {
                    v.performClick()
                    val x = event.x; val y = event.y
                    queueEvent { renderer.setTargetPoint(x, y) }
                    crosshair.setTarget(x, y)
                }
                true
            }
        }
        root.addView(glView, FrameLayout.LayoutParams(-1, -1))

        crosshair = CrosshairOverlay(this)
        root.addView(crosshair, FrameLayout.LayoutParams(-1, -1))

        geoRecorder = GeoEnvironmentRecorder(this)
        compassTracker = CompassTracker(this)
        piLink = PiLink(this, compassTracker, appVersionName())
        val prefs = getSharedPreferences(PREFS, MODE_PRIVATE)
        piWanted = prefs.getBoolean(PREF_PI_ENABLED, false)

        // Top to bottom: state + guidance, distances, camera (free, or the detail panel), map, buttons.
        val column = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        statusPanel = StatusPanel(this)
        column.addView(statusPanel, LinearLayout.LayoutParams(-1, -2))
        column.addView(buildDistanceBar(), LinearLayout.LayoutParams(-1, -2).apply { topMargin = dp(6) })

        val middle = FrameLayout(this)
        detailPanel = buildDetailPanel()
        middle.addView(detailPanel, FrameLayout.LayoutParams(-1, -2))
        column.addView(middle, LinearLayout.LayoutParams(-1, 0, 1f).apply { topMargin = dp(6); bottomMargin = dp(6) })
        showDetails(prefs.getBoolean(PREF_DETAILS, false))

        occupancyMapView = OccupancyMapView(this).apply {
            spanMeters = 5f
            contentDescription = "地図。タップで全画面"
            setOnClickListener { showFullMap(true) }
        }
        column.addView(occupancyMapView, LinearLayout.LayoutParams(-1, (resources.displayMetrics.heightPixels * 0.27f).toInt()))
        column.addView(buildButtonBar(), LinearLayout.LayoutParams(-1, dp(52)).apply { topMargin = dp(6) })
        root.addView(column, FrameLayout.LayoutParams(-1, -1))

        val fullMapColumn = buildFullMapOverlay()
        root.addView(fullMapContainer, FrameLayout.LayoutParams(-1, -1))
        monitor = MonitorOverlay(this)
        root.addView(monitor, FrameLayout.LayoutParams(-1, -1))
        setMapHeadingUp(prefs.getBoolean(PREF_HEADING_UP, false))

        setContentView(root)
        // Keep the controls clear of the status bar, camera cutout and navigation bar.
        ViewCompat.setOnApplyWindowInsetsListener(root) { _, insets ->
            val b = insets.getInsets(WindowInsetsCompat.Type.systemBars() or WindowInsetsCompat.Type.displayCutout())
            for (v in listOf(column, fullMapColumn, monitor)) v.setPadding(b.left + dp(10), b.top + dp(6), b.right + dp(10), b.bottom + dp(8))
            insets
        }
    }

    private fun buildDistanceBar(): LinearLayout {
        val bar = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setPadding(dp(12), dp(6), dp(12), dp(6))
            background = roundedPanel(0xCC101820.toInt(), dp(10).toFloat())
        }
        distanceText = text("--.-- m", 26f, Color.WHITE, true)
        bar.addView(distanceText, LinearLayout.LayoutParams(-2, -2).apply { marginEnd = dp(12) })
        val right = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        sectorText = text("左 --  中央 --  右 --", 14f, Color.WHITE, true)
        nearestText = text("障害物: 確認中", 14f, 0xFFFFB366.toInt(), true)
        right.addView(sectorText)
        right.addView(nearestText)
        bar.addView(right, LinearLayout.LayoutParams(0, -2, 1f))
        return bar
    }

    /** Measurement internals, hidden unless switched on in the menu. */
    private fun buildDetailPanel(): ScrollView {
        val list = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(12), dp(8), dp(12), dp(8))
        }
        fun line(value: String, color: Int) = text(value, 12f, color, false).also {
            it.setPadding(0, dp(3), 0, dp(3)); list.addView(it)
        }
        statusText = line("ARCore 起動待ち", 0xFF80D7A8.toInt())
        detailText = line("", 0xFFD0D9DE.toInt())
        poseText = line("", 0xFF9DE7C3.toInt())
        obstacleText = line("", 0xFFFFA040.toInt())
        arucoText = line("", 0xFFFFD180.toInt())
        piText = line("", 0xFFC9A8FF.toInt())
        geoText = line(geoRecorder.statusLine(), 0xFF8FC8FF.toInt())
        return ScrollView(this).apply {
            background = roundedPanel(0xCC101820.toInt(), dp(10).toFloat())
            addView(list)
        }
    }

    private fun buildButtonBar(): LinearLayout {
        val bar = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        fun button(label: String, color: Int, weight: Float, onClick: () -> Unit) = Button(this).apply {
            text = label; isAllCaps = false; textSize = 14f; setTextColor(Color.WHITE)
            minWidth = 0; minimumWidth = 0; setPadding(dp(2), 0, dp(2), 0)
            background = roundedPanel(color, dp(10).toFloat())
            setOnClickListener { onClick() }
            bar.addView(this, LinearLayout.LayoutParams(0, -1, weight).apply { if (bar.childCount > 0) marginStart = dp(6) })
        }
        recordButton = button("● 録画", 0xFFB43D49.toInt(), 1.2f) { toggleRecording() }
        shareButton = button("共有", 0xFF34434B.toInt(), 0.8f) { shareLatestCapture() }
        button("モニター", 0xFF3C6579.toInt(), 1f) { openMonitor() }
        menuButton = button("メニュー", 0xFF3C6579.toInt(), 1f) { showMenu() }
        updateShareButton()
        return bar
    }

    private fun setMapHeadingUp(on: Boolean) {
        occupancyMapView.headingUp = on
        fullMapView.headingUp = on
        getSharedPreferences(PREFS, MODE_PRIVATE).edit().putBoolean(PREF_HEADING_UP, on).apply()
    }

    private fun showDetails(on: Boolean) {
        detailPanel.visibility = if (on) View.VISIBLE else View.GONE
        getSharedPreferences(PREFS, MODE_PRIVATE).edit().putBoolean(PREF_DETAILS, on).apply()
    }

    private fun showMenu() {
        val details = detailPanel.visibility == View.VISIBLE
        fun state(on: Boolean) = if (on) "ON" else "OFF"
        val items = listOf<Pair<String, () -> Unit>>(
            "Pi連携: ${state(piWanted)}" to { togglePiLink() },
            "地図の向き: ${if (occupancyMapView.headingUp) "スマホの正面が上" else "北が上"}" to { setMapHeadingUp(!occupancyMapView.headingUp) },
            "Pi連携のドメイン番号: ${piDomainId()}" to { showPiDomainDialog() },
            "スマホ単体のGPS/方位記録: ${state(geoRecorder.isActive)}" to { toggleGeoRecording() },
            "ArUcoマーカーで距離を校正: ${state(renderer.calibrationMode)}" to { toggleCalibration() },
            "詳細表示: ${state(details)}" to { showDetails(!details) },
            "地図をリセット…" to { confirmMapReset() }
        )
        AlertDialog.Builder(this).setTitle("メニュー（v${appVersionName()}）")
            .setItems(items.map { it.first }.toTypedArray()) { _, i -> items[i].second() }
            .setNegativeButton("閉じる", null).show()
    }

    /** The Pi's web page, with start / stop of the GPS map recording. */
    private fun openMonitor() {
        val url = piLink.monitorUrl()
        if (url != null) monitor.open(url)
        else notice(if (piWanted) "Piのモニターがまだ見つかりません。上の表示が「Pi 接続中」になってから押してください" else "Pi連携がOFFです。メニューからONにしてください")
    }

    private fun toggleCalibration() {
        val start = !renderer.calibrationMode
        glView.queueEvent { renderer.setCalibrationMode(start) }
        notice(if (start) "校正を開始しました。マーカーを画面に入れてください" else "校正を停止しました")
    }

    private fun confirmMapReset() {
        AlertDialog.Builder(this).setTitle("地図をリセットしますか？")
            .setMessage("障害物、マーカー、軌跡の表示を消します。GPSの方位も、もう一度動かして決め直しになります。")
            .setPositiveButton("リセット") { _, _ ->
                glView.queueEvent { renderer.resetOccupancyMap() }
                geoTrail.clear()
                notice("地図をリセットしました")
            }
            .setNegativeButton("キャンセル", null).show()
    }

    /** Short message for the user; the detail panel keeps it until the next measurement. */
    private fun notice(message: String) {
        statusText.text = message
        Toast.makeText(this, message, Toast.LENGTH_LONG).show()
    }

    /** Activities that run in the background of the screen, shown on the menu button. */
    private fun updateMenuButton() {
        val active = when {
            geoStopping -> "保存中"
            geoRecorder.isActive -> "GPS記録中"
            renderer.calibrationMode -> "校正中"
            else -> null
        }
        val label = if (active == null) "メニュー" else "メニュー\n$active"
        if (menuButton.text.toString() != label) menuButton.text = label
    }

    /** Fullscreen map overlay: pinch / buttons to zoom, map reset, close. Hidden until the mini map is tapped. */
    private fun buildFullMapOverlay(): LinearLayout {
        fullMapContainer = FrameLayout(this).apply {
            setBackgroundColor(0xF0060A0E.toInt())
            visibility = View.GONE
            isClickable = true // swallow touches so the camera view underneath is not retargeted
        }
        val column = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
        }
        fullMapView = OccupancyMapView(this).apply {
            spanMeters = 8f
            interactiveZoom = true
            showDetailLabels = true
        }
        column.addView(fullMapView, LinearLayout.LayoutParams(-1, 0, 1f))
        fullMapInfoText = text("", 13f, 0xFFE6EEF2.toInt(), false).apply {
            setPadding(dp(6), dp(8), dp(6), dp(8))
        }
        column.addView(fullMapInfoText, LinearLayout.LayoutParams(-1, -2))
        val row = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER }
        fun button(label: String, color: Int, weight: Float, onClick: () -> Unit) = Button(this).apply {
            text = label; isAllCaps = false; textSize = 15f; setTextColor(Color.WHITE)
            background = roundedPanel(color, dp(12).toFloat())
            setOnClickListener { onClick() }
            row.addView(this, LinearLayout.LayoutParams(0, dp(50), weight).apply { marginStart = dp(4); marginEnd = dp(4) })
        }
        button("－", 0xFF34434B.toInt(), 0.6f) { fullMapView.zoomBy(1f / 1.4f) }
        button("＋", 0xFF34434B.toInt(), 0.6f) { fullMapView.zoomBy(1.4f) }
        button("地図の向き", 0xFF3C6579.toInt(), 1.2f) { setMapHeadingUp(!fullMapView.headingUp) }
        button("閉じる", 0xFF3C6579.toInt(), 1.0f) { showFullMap(false) }
        column.addView(row, LinearLayout.LayoutParams(-1, -2))
        fullMapContainer.addView(column, FrameLayout.LayoutParams(-1, -1))
        return column
    }

    private fun showFullMap(show: Boolean) {
        fullMapContainer.visibility = if (show) View.VISIBLE else View.GONE
    }

    @Deprecated("Deprecated in Java")
    @Suppress("DEPRECATION")
    override fun onBackPressed() {
        if (::monitor.isInitialized && monitor.isOpen) monitor.close()
        else if (::fullMapContainer.isInitialized && fullMapContainer.visibility == View.VISIBLE) showFullMap(false)
        else super.onBackPressed()
    }

    private fun fullMapInfo(snap: OccupancyMapSnapshot): String {
        val markers = if (snap.markers.isEmpty()) "ArUco: 未登録"
        else "ArUco " + snap.markers.joinToString("  ") { m ->
            String.format(Locale.JAPAN, "ID%d: X%+.2f 前%+.2f 高%.2fm (n=%d ±%.2fm)", m.id, m.mapXMeters, m.forwardMeters, m.heightMeters, m.observations, m.spreadMeters)
        }
        return "橙: 地面の障害物  赤: 高い障害物  緑の線: 走った跡\n${obstacleSummary(snap)}\n$markers"
    }

    override fun onResume() {
        super.onResume()
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(arrayOf(Manifest.permission.CAMERA), CAMERA_PERMISSION_REQUEST)
        } else {
            resumeArSession()
        }
    }

    /** Stays in the guidance line until the camera runs. */
    private fun showError(message: String) {
        startupError = message
        statusText.text = message
        statusPanel.update(piLink.uiState(), null, null, message)
    }

    private fun resumeArSession() {
        try {
            if (arSession == null) {
                val installStatus = ArCoreApk.getInstance().requestInstall(this, !installRequested)
                if (installStatus == ArCoreApk.InstallStatus.INSTALL_REQUESTED) {
                    installRequested = true
                    return
                }
                installRequested = true

                val created = Session(this)
                val config = created.config
                if (!created.isDepthModeSupported(Config.DepthMode.AUTOMATIC)) {
                    created.close()
                    showError("この端末ではARCoreの深度測定を使えません")
                    return
                }
                config.depthMode = Config.DepthMode.AUTOMATIC
                config.focusMode = Config.FocusMode.AUTO
                // Floor is fitted from Raw Depth (fixed mount, RANSAC); ARCore plane finding is not needed.
                config.planeFindingMode = Config.PlaneFindingMode.DISABLED
                created.configure(config)
                arSession = created
            }

            val current = arSession ?: return
            val displayRotation = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
                display?.rotation ?: 0
            } else {
                @Suppress("DEPRECATION")
                windowManager.defaultDisplay.rotation
            }
            renderer.setDisplayRotation(displayRotation)
            current.resume()
            glView.queueEvent { renderer.attachSession(current) }
            glView.onResume()
            if (piWanted) startPiLink()
            startupError = null
            statusText.text = "ARCore VIO開始 · 床推定を待機中"
        } catch (e: Exception) {
            showError("起動エラー: ${e.message ?: e.javaClass.simpleName}")
        }
    }

    override fun onPause() {
        if (::glView.isInitialized && renderer.isRecording) {
            val latch = CountDownLatch(1)
            glView.queueEvent {
                renderer.stopRecording()
                latch.countDown()
            }
            try {
                latch.await(1800, TimeUnit.MILLISECONDS)
            } catch (_: InterruptedException) {
                Thread.currentThread().interrupt()
            }
        }
        // No foreground service: sensors and GPS stop when the app leaves the screen, so finish the log.
        if (::geoRecorder.isInitialized && geoRecorder.isActive) stopGeoRecording("アプリが中断されたためGPS/コンパス記録を保存しました")
        // ARCore stops while paused, so the Pi sees a disconnect; the link restarts on resume if still wanted.
        if (::piLink.isInitialized) stopPiLink()
        if (::glView.isInitialized) glView.onPause()
        arSession?.pause()
        super.onPause()
    }

    override fun onDestroy() {
        val sessionToClose = arSession
        arSession = null
        if (sessionToClose != null) {
            // ARCore Session.close() can take several seconds; avoid blocking the UI thread.
            Thread({
                try {
                    sessionToClose.close()
                } catch (_: Exception) {
                    // The activity is already being destroyed; there is no UI to report this to.
                }
            }, "ARCore-session-close").start()
        }
        super.onDestroy()
    }

    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, grantResults: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (requestCode == LOCATION_PERMISSION_REQUEST) {
            // Start either way: without permission the compass is still logged.
            startGeoRecording(hasLocationPermission())
            return
        }
        if (requestCode == CAMERA_PERMISSION_REQUEST) {
            if (grantResults.isNotEmpty() && grantResults[0] == PackageManager.PERMISSION_GRANTED) {
                resumeArSession()
            } else {
                showError("カメラの使用を許可してください")
            }
        }
    }

    private fun toggleRecording() {
        if (recordingStartPending) return
        if (renderer.isRecording) {
            recordButton.isEnabled = false
            recordButton.text = "保存中..."
            glView.queueEvent { renderer.stopRecording() }
        } else {
            val dir = File(getExternalFilesDir(Environment.DIRECTORY_MOVIES), "DistanceEstimator")
            dir.mkdirs()
            val stamp = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
            val docs = getExternalFilesDir(Environment.DIRECTORY_DOCUMENTS)
            val files = RecordingFiles(
                video = File(dir, "depth_$stamp.mp4"),
                csv = File(dir, "depth_$stamp.csv"),
                pointCloud = File(docs, "depth_${stamp}_pointcloud.csv"),
                occupancyCsv = File(docs, "depth_${stamp}_occupancy.csv"),
                occupancyPng = File(docs, "depth_${stamp}_occupancy_map.png"),
                trajectory = File(docs, "depth_${stamp}_trajectory.csv"),
                obstacles = File(docs, "depth_${stamp}_obstacles.csv"),
                markers = File(docs, "depth_${stamp}_aruco_map.csv")
            )
            latestRecording = null
            shareButton.isEnabled = false
            shareButton.alpha = 0.45f
            recordingStartPending = true
            recordButton.isEnabled = false
            recordButton.text = "準備中..."
            glView.queueEvent { renderer.startRecording(files) }
        }
    }

    private fun hasLocationPermission(): Boolean =
        ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED ||
            ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_COARSE_LOCATION) == PackageManager.PERMISSION_GRANTED

    private fun toggleGeoRecording() {
        if (geoStopping) return
        if (geoRecorder.isActive) {
            stopGeoRecording("GPS/コンパス記録を保存しました · 共有ボタンで送信できます")
        } else if (hasLocationPermission()) {
            startGeoRecording(true)
        } else {
            requestPermissions(
                arrayOf(Manifest.permission.ACCESS_FINE_LOCATION, Manifest.permission.ACCESS_COARSE_LOCATION),
                LOCATION_PERMISSION_REQUEST
            )
        }
    }

    private fun startGeoRecording(locationPermitted: Boolean) {
        if (geoRecorder.isActive || geoStopping) return
        val dir = File(getExternalFilesDir(Environment.DIRECTORY_DOCUMENTS), "GeoEnvironment")
        dir.mkdirs()
        val stamp = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
        val files = GeoRecordingFiles(
            track = File(dir, "geo_${stamp}_track.csv"),
            obstacles = File(dir, "geo_${stamp}_obstacles.csv"),
            geoJson = File(dir, "geo_${stamp}.geojson")
        )
        geoRecorder.start(files, locationPermitted)
        updateMenuButton()
        geoText.text = geoRecorder.statusLine()
        notice(if (locationPermitted) "GPS/コンパス記録を開始しました" else "位置権限がないため、コンパスとVIOのみ記録します")
    }

    private fun stopGeoRecording(message: String) {
        if (!geoRecorder.isActive) return
        geoStopping = true
        updateMenuButton()
        geoRecorder.stop { files ->
            runOnUiThread {
                geoStopping = false
                if (files != null && files.all().all { it.exists() }) latestGeoFiles = files
                updateMenuButton()
                geoText.text = geoRecorder.statusLine()
                updateShareButton()
                notice(if (files != null) message else "GPS/コンパス記録の保存に失敗しました")
            }
        }
    }

    private fun piDomainId(): Int = getSharedPreferences(PREFS, MODE_PRIVATE).getInt(PREF_PI_DOMAIN, PiLink.DEFAULT_DOMAIN_ID)

    private fun startPiLink() {
        compassTracker.start(hasLocationPermission())
        piLink.start(piDomainId())
    }

    private fun stopPiLink() {
        piLink.stop()
        compassTracker.stop()
    }

    private fun togglePiLink() {
        piWanted = !piWanted
        getSharedPreferences(PREFS, MODE_PRIVATE).edit().putBoolean(PREF_PI_ENABLED, piWanted).apply()
        if (piWanted) {
            startPiLink()
            notice("Pi連携を開始: ROS 2 ドメイン${piDomainId()}")
        } else {
            stopPiLink()
            notice("Pi連携を停止しました")
        }
        piText.text = piLink.statusLine()
    }

    private fun showPiDomainDialog() {
        val input = EditText(this).apply {
            setText(piDomainId().toString())
            inputType = InputType.TYPE_CLASS_NUMBER
            setSelectAllOnFocus(true)
        }
        AlertDialog.Builder(this)
            .setTitle("Pi連携の ROS_DOMAIN_ID")
            .setMessage("Pi 側の ROS_DOMAIN_ID と同じ値 (0〜101)。既定値: ${PiLink.DEFAULT_DOMAIN_ID}")
            .setView(input)
            .setPositiveButton("保存") { _, _ ->
                val id = input.text.toString().trim().toIntOrNull()
                if (id == null || id !in 0..101) {
                    notice("ROS_DOMAIN_ID は 0〜101 の整数で入力してください")
                    return@setPositiveButton
                }
                getSharedPreferences(PREFS, MODE_PRIVATE).edit().putInt(PREF_PI_DOMAIN, id).apply()
                if (piLink.enabled) piLink.start(id)
                notice("Pi連携の ROS 2 ドメインを $id に設定しました")
            }
            .setNeutralButton("既定値に戻す") { _, _ ->
                getSharedPreferences(PREFS, MODE_PRIVATE).edit().remove(PREF_PI_DOMAIN).apply()
                if (piLink.enabled) piLink.start(PiLink.DEFAULT_DOMAIN_ID)
                notice("Pi連携の ROS 2 ドメインを既定値 ${PiLink.DEFAULT_DOMAIN_ID} に戻しました")
            }
            .setNegativeButton("キャンセル", null)
            .show()
    }

    private fun appVersionName(): String = try {
        packageManager.getPackageInfo(packageName, 0).versionName ?: "?"
    } catch (_: Exception) { "?" }

    private fun shareableFiles(): List<File> {
        val result = ArrayList<File>()
        latestRecording?.all()?.takeIf { list -> list.all { it.exists() } }?.let { result.addAll(it) }
        latestGeoFiles?.all()?.filter { it.exists() }?.let { result.addAll(it) }
        return result
    }

    private fun updateShareButton() {
        shareButton.isEnabled = !renderer.isRecording && shareableFiles().isNotEmpty()
        shareButton.alpha = if (shareButton.isEnabled) 1f else 0.45f
    }

    private fun shareLatestCapture() {
        val files = shareableFiles()
        if (files.isEmpty()) return
        try {
            val uris = ArrayList(files.map { FileProvider.getUriForFile(this, "$packageName.fileprovider", it) })
            val intent = Intent(Intent.ACTION_SEND_MULTIPLE).apply {
                type = "*/*"
                putParcelableArrayListExtra(Intent.EXTRA_STREAM, uris)
                addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
                clipData = ClipData.newUri(contentResolver, "Depth recording", uris[0]).apply {
                    uris.drop(1).forEach { addItem(ClipData.Item(it)) }
                }
            }
            startActivity(Intent.createChooser(intent, "動画・測距・点群・障害物マップ・位置軌跡・GPS/コンパス記録を共有"))
        } catch (e: Exception) {
            notice("共有エラー: ${e.message ?: e.javaClass.simpleName}")
        }
    }

    private fun handleMetrics(metrics: DistanceMetrics) {
        runOnUiThread {
            if (geoRecorder.isActive) {
                geoRecorder.submitMetrics(metrics)
                geoText.text = geoRecorder.statusLine()
            }
            piText.text = piLink.statusLine()
            val distance = metrics.distanceMeters
            distanceText.text = if (distance != null) String.format(Locale.JAPAN, "%.2f m", distance) else "--.-- m"
            val deviation = metrics.deviationMeters
            val rawLabel = metrics.rawDistanceMeters?.let { String.format(Locale.JAPAN, "Raw %.3f m", it) } ?: "Raw --"
            val validationLabel = when {
                metrics.stage1Passed -> "第1段階PASS"
                metrics.stage2Passed -> "補正後PASS"
                metrics.finalSource == "DEPTH_POINT_FALLBACK" -> "Depth Point補完"
                else -> "検証NG"
            }
            detailText.text = "$rawLabel · $validationLabel · strict ${metrics.rawStrictPixels}/${metrics.validDepthPixels}px · ${metrics.sampleCount}件の新規Depth画像 · ${metrics.rawSampleReason}"
            val p = metrics.localPose
            val geo = piLink.geoMapFrame()
            if (geo != null && p != null) geoTrail.add(geo, geo.east(p.xMeters, p.forwardMeters), geo.north(p.xMeters, p.forwardMeters))
            poseText.text = if (p != null && geo != null) String.format(
                Locale.JAPAN, "GPS 東 %+.2f m  北 %+.2f m ±%.2f m %s · 方位 %.0f°±%.0f° (%s) · 高さ %.2f m · 床: %s",
                geo.east(p.xMeters, p.forwardMeters), geo.north(p.xMeters, p.forwardMeters), geo.positionSigmaM, geo.rtkLabel,
                geo.headingDeg(p.yawRad), geo.thetaSigmaDeg, geo.headingLabel, p.heightMeters, metrics.occupancySnapshot?.groundSource ?: "未取得"
            ) else if (p != null) String.format(
                Locale.JAPAN, "VIO X %+.2f m  前方 %+.2f m  高さ %.2f m  yaw %+.1f° · 床: %s",
                p.xMeters, p.forwardMeters, p.heightMeters, Math.toDegrees(p.yawRad.toDouble()), metrics.occupancySnapshot?.groundSource ?: "未取得"
            ) else "VIO: tracking paused · ${metrics.trackingFailureReason}"
            crosshair.setMarkers(metrics.arucoMarkers)
            arucoText.text = if (!renderer.arucoAvailable) {
                "ArUco: 初期化失敗 · ${renderer.arucoDiagnostic}"
            } else {
                val detected = metrics.arucoMarkers
                val markerSummary = detected.take(3).joinToString(" / ") { m ->
                    val pnp = m.observation.rangeMeters?.let { String.format(Locale.JAPAN, "PnP %.2fm", it) } ?: "PnP --"
                    val raw = m.rawDistanceMeters?.let { String.format(Locale.JAPAN, "Raw %.2fm", it) } ?: "Raw --"
                    val sampleInfo = "${m.rawValidPixels}px/${m.rawStrictPixels}strict ${m.rawStatus}"
                    "ID${m.observation.id} $pnp $raw [$sampleInfo]"
                }
                val model = if (metrics.correctionA != null && metrics.correctionB != null) {
                    val modelName = when (metrics.correctionModelType) {
                        "QUADRATIC" -> "2次曲線モデル"
                        "LINEAR" -> "1次直線モデル"
                        else -> "補正モデル"
                    }
                    val inlierPercent = metrics.inlierRatio?.let { (it * 100).toInt() } ?: 100
                    String.format(Locale.JAPAN, "%s(%d組 RMS=%.3fm Inlier=%d%%)", modelName, metrics.calibrationCount, metrics.validationRms ?: Float.NaN, inlierPercent)
                } else "校正収集 %d/10ペア".format(metrics.calibrationCount)
                val pairStatus = if (metrics.calibrationPairsAddedThisFrame > 0) " · 校正ペア+${metrics.calibrationPairsAddedThisFrame}" else ""
                if (detected.isNotEmpty()) "ArUco ${detected.size}個: $markerSummary${if (detected.size > 3) " …" else ""} · $model$pairStatus"
                else "ArUco未検出 · ${renderer.arucoRuntimeDiagnostic} · $model"
            }
            fun meters(v: Float?) = v?.let { String.format(Locale.JAPAN, "%.1fm", it) } ?: "--"
            sectorText.text = "左 ${meters(metrics.leftDistanceMeters)}  中央 ${meters(metrics.centerDistanceMeters)}  右 ${meters(metrics.rightDistanceMeters)}"
            nearestText.text = nearestObstacle(metrics)
            statusPanel.update(piLink.uiState(), geo, p, startupError)
            updateMenuButton()
            obstacleText.text = obstacleSummary(metrics.occupancySnapshot)
            metrics.occupancySnapshot?.let { snap ->
                occupancyMapView.updateMap(snap, geo, geoTrail)
                if (fullMapContainer.visibility == View.VISIBLE) {
                    fullMapView.updateMap(snap, geo, geoTrail)
                    fullMapInfoText.text = (if (geo != null) String.format(Locale.JAPAN, "緯度 %.7f 経度 %.7f ±%.2f m\n", geo.cameraLat, geo.cameraLon, geo.positionSigmaM) else "") + fullMapInfo(snap)
                }
            }
            if (!renderer.isRecording) statusText.text = metrics.status
        }
    }

    private fun handleRecordingStarted() {
        runOnUiThread {
            recordingStartPending = false
            recordButton.isEnabled = true
            recordButton.text = "■ 停止"
            statusText.text = "録画中 · MP4 / 距離 / 点群 / 地面障害物 / 位置軌跡"
        }
    }

    private fun nearestObstacle(metrics: DistanceMetrics): String {
        val snap = metrics.occupancySnapshot ?: return "障害物: 確認中"
        val depthSeen = metrics.leftDistanceMeters != null || metrics.centerDistanceMeters != null || metrics.rightDistanceMeters != null
        // "none" only when there is depth to see one with
        if (!depthSeen && snap.obstacles.isEmpty()) return "障害物: 深度待ち（動かすと測れます）"
        val o = snap.obstacles.minByOrNull { it.distanceMeters } ?: return "障害物なし"
        val side = when { o.bearingDeg > 5f -> "右"; o.bearingDeg < -5f -> "左"; else -> "正面" }
        // Without a fitted floor the height is only assumed, so grass or a slope can look like an obstacle.
        val note = if (snap.ground.fitValid) "" else "（床は推定中）"
        return String.format(Locale.JAPAN, "障害物 %s %.1fm 高さ%.0fcm%s", side, o.distanceMeters, o.heightMeters * 100f, note)
    }

    private fun obstacleSummary(snap: OccupancyMapSnapshot?): String {
        if (snap == null) return "地面障害物: 床推定待ち (tracking待機)"
        val g = snap.ground
        val floor = if (g.fitValid) String.format(Locale.JAPAN, "床RANSAC 高さ%.2fm 傾き%.1f° (%d点)", g.cameraHeightMeters, g.slopeDeg, g.inliers)
        else String.format(Locale.JAPAN, "床=取付高さ%.2fm仮定 (候補%d点)", g.cameraHeightMeters, g.candidates)
        val obs = snap.obstacles
        if (obs.isEmpty()) return "地面障害物なし · $floor"
        val list = obs.take(3).joinToString(" / ") { o ->
            val side = when { o.bearingDeg > 5f -> "右"; o.bearingDeg < -5f -> "左"; else -> "正面" }
            String.format(Locale.JAPAN, "%.2fm %s%.0f° 高%.0fcm 幅%.0fcm", o.distanceMeters, side, kotlin.math.abs(o.bearingDeg), o.heightMeters * 100f, o.widthMeters * 100f)
        }
        return "地面障害物 ${obs.size}個: $list${if (obs.size > 3) " …" else ""} · $floor"
    }

    private fun handleRecordingFinished(files: RecordingFiles) {
        runOnUiThread {
            latestRecording = files
            recordingStartPending = false
            recordButton.isEnabled = true
            recordButton.text = "● 録画"
            val saved = files.all().all { it.exists() }
            updateShareButton()
            notice(if (saved) "保存完了 · 障害物・ArUcoマップCSVを含む8ファイルを共有できます" else "保存ファイルを確認できません")
        }
    }

    private fun handleRendererError(message: String) {
        runOnUiThread {
            recordingStartPending = false
            recordButton.isEnabled = true
            recordButton.text = if (renderer.isRecording) "■ 停止" else "● 録画"
            notice(message)
        }
    }

    private fun text(value: String, sizeSp: Float, color: Int, bold: Boolean): TextView = TextView(this).apply {
        text = value
        textSize = sizeSp
        setTextColor(color)
        if (bold) setTypeface(typeface, Typeface.BOLD)
    }

    private fun roundedPanel(color: Int, radius: Float): GradientDrawable = GradientDrawable().apply {
        setColor(color)
        cornerRadius = radius
    }

    private fun dp(value: Int): Int = (value * resources.displayMetrics.density).toInt()

    companion object {
        private const val CAMERA_PERMISSION_REQUEST = 4102
        private const val LOCATION_PERMISSION_REQUEST = 4103
        private const val PREFS = "pixeldepth"
        private const val PREF_DETAILS = "show_details"
        private const val PREF_HEADING_UP = "map_heading_up"
        private const val PREF_PI_ENABLED = "pi_link_enabled"
        private const val PREF_PI_DOMAIN = "pi_link_ros_domain_id"
    }
}
