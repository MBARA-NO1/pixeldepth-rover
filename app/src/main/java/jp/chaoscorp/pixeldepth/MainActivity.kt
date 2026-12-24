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
import android.text.InputType
import android.widget.Button
import android.widget.EditText
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.TextView
import androidx.core.content.ContextCompat
import androidx.core.content.FileProvider
import androidx.core.view.WindowCompat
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
    private lateinit var recordButton: Button
    private lateinit var calibrationButton: Button
    private lateinit var shareButton: Button
    private lateinit var occupancyMapView: OccupancyMapView
    private lateinit var fullMapContainer: FrameLayout
    private lateinit var fullMapView: OccupancyMapView
    private val geoTrail = GeoTrail()
    private lateinit var fullMapInfoText: TextView
    private lateinit var geoButton: Button
    private lateinit var geoText: TextView
    private lateinit var geoRecorder: GeoEnvironmentRecorder
    private var latestGeoFiles: GeoRecordingFiles? = null
    private var geoStopping = false
    private lateinit var piButton: Button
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

        val header = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(18), dp(14), dp(18), dp(14))
            background = roundedPanel(0xCC101820.toInt(), dp(18).toFloat())
        }
        header.addView(text("PIXEL DEPTH  /  ARCORE", 12f, 0xFF70E9DC.toInt(), true))
        header.addView(text("Pixel 6a · Depth API", 12f, 0xFFB7C6CC.toInt(), false).apply {
            setPadding(0, dp(3), 0, dp(6))
        })
        distanceText = text("--.-- m", 38f, Color.WHITE, true).apply {
            typeface = Typeface.create("sans-serif-condensed", Typeface.BOLD)
        }
        header.addView(distanceText)
        detailText = text("照準はRaw Depthの測定点 · ArUcoは画角内を自動検出", 12f, 0xFFD0D9DE.toInt(), false).apply {
            setPadding(0, dp(4), 0, 0)
        }
        header.addView(detailText)
        statusText = text("ARCore 起動待ち", 12f, 0xFF80D7A8.toInt(), true).apply {
            setPadding(0, dp(8), 0, 0)
        }
        header.addView(statusText)
        poseText = text("VIO X --.- m  前方 --.- m  高さ --.- m  yaw --.-°", 12f, 0xFF9DE7C3.toInt(), true).apply {
            setPadding(0, dp(7), 0, 0)
        }
        header.addView(poseText)
        sectorText = text("左 --.- m   中央 --.- m   右 --.- m", 14f, 0xFFFFFFFF.toInt(), true).apply {
            setPadding(0, dp(10), 0, dp(2))
        }
        header.addView(sectorText)
        obstacleText = text("地面障害物: 床推定待ち", 13f, 0xFFFFA040.toInt(), true).apply {
            setPadding(0, dp(6), 0, 0)
        }
        header.addView(obstacleText)
        geoText = text("GPS/コンパス記録: OFF", 12f, 0xFF8FC8FF.toInt(), true).apply {
            setPadding(0, dp(6), 0, 0)
        }
        header.addView(geoText)
        piText = text("Pi連携: OFF", 12f, 0xFFC9A8FF.toInt(), true).apply {
            setPadding(0, dp(4), 0, 0)
        }
        header.addView(piText)
        arucoText = text(if (renderer.arucoAvailable) "ArUco: OpenCV初期化完了 · DICT_7X7_1000" else "ArUco: OpenCV初期化失敗 (Depth測距は継続)", 12f, 0xFFFFD180.toInt(), true).apply {
            setPadding(0, dp(7), 0, dp(1))
        }
        header.addView(arucoText)

        val headerParams = FrameLayout.LayoutParams(-1, -2, Gravity.TOP)
        headerParams.setMargins(dp(14), dp(38), dp(14), 0)
        root.addView(header, headerParams)

        val footer = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(14), dp(12), dp(14), dp(14))
            background = roundedPanel(0xD9101820.toInt(), dp(18).toFloat())
        }
        footer.addView(text("タップでRaw Depth照準を移動 · ArUcoは画角内の全マーカーを自動検出", 12f, 0xFFD0D9DE.toInt(), false).apply {
            gravity = Gravity.CENTER
            setPadding(0, 0, 0, dp(10))
        })
        val buttons = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER
        }
        recordButton = Button(this).apply {
            text = "●  録画開始"
            isAllCaps = false
            setTextColor(Color.WHITE)
            textSize = 14f
            background = roundedPanel(0xFFB43D49.toInt(), dp(12).toFloat())
            setOnClickListener { toggleRecording() }
        }
        shareButton = Button(this).apply {
            text = "共有"
            isAllCaps = false
            textSize = 14f
            setTextColor(0xFFB8C5CA.toInt())
            background = roundedPanel(0xFF34434B.toInt(), dp(12).toFloat())
            isEnabled = false
            setOnClickListener { shareLatestCapture() }
        }
        val buttonParams = LinearLayout.LayoutParams(0, dp(52), 1f).apply {
            marginEnd = dp(7)
        }
        buttons.addView(recordButton, buttonParams)
        buttons.addView(shareButton, LinearLayout.LayoutParams(0, dp(52), 0.55f).apply {
            marginStart = dp(7)
        })
        footer.addView(buttons)
        calibrationButton = Button(this).apply {
            text = "ArUco補正校正を開始"
            isAllCaps = false
            setTextColor(Color.WHITE)
            textSize = 13f
            background = roundedPanel(0xFF3C6579.toInt(), dp(12).toFloat())
            setOnClickListener {
                val start = !renderer.calibrationMode
                glView.queueEvent { renderer.setCalibrationMode(start) }
                text = if (start) "校正を停止 (データを収集中)" else "ArUco補正校正を開始"
                statusText.text = if (start) "画角内のマーカーとRaw Depthを自動対応付けして校正します" else "校正モード停止"
            }
        }
        footer.addView(calibrationButton, LinearLayout.LayoutParams(-1, dp(48)).apply { topMargin = dp(8) })
        geoRecorder = GeoEnvironmentRecorder(this)
        geoButton = Button(this).apply {
            isAllCaps = false
            setTextColor(Color.WHITE)
            textSize = 13f
            setOnClickListener { toggleGeoRecording() }
        }
        updateGeoButton()
        compassTracker = CompassTracker(this)
        piLink = PiLink(this, compassTracker, appVersionName())
        val prefs = getSharedPreferences(PREFS, MODE_PRIVATE)
        piWanted = prefs.getBoolean(PREF_PI_ENABLED, false)
        piButton = Button(this).apply {
            isAllCaps = false
            setTextColor(Color.WHITE)
            textSize = 13f
            setOnClickListener { togglePiLink() }
            setOnLongClickListener { showPiDomainDialog(); true }
        }
        updatePiButton()
        // GPS log and Pi link share one row so the footer height (and the mini-map margin) is unchanged.
        val toggleRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        toggleRow.addView(geoButton, LinearLayout.LayoutParams(0, dp(48), 1f).apply { marginEnd = dp(4) })
        toggleRow.addView(piButton, LinearLayout.LayoutParams(0, dp(48), 1f).apply { marginStart = dp(4) })
        footer.addView(toggleRow, LinearLayout.LayoutParams(-1, dp(48)).apply { topMargin = dp(8) })
        val footerParams = FrameLayout.LayoutParams(-1, -2, Gravity.BOTTOM)
        footerParams.setMargins(dp(14), 0, dp(14), dp(20))
        root.addView(footer, footerParams)

        // Mini map: camera-centred 5 m window, above the footer. Tap to open fullscreen.
        occupancyMapView = OccupancyMapView(this).apply {
            spanMeters = 5f
            setOnClickListener { showFullMap(true) }
        }
        val mapParams = FrameLayout.LayoutParams(dp(185), dp(185), Gravity.END or Gravity.BOTTOM).apply {
            setMargins(0, 0, dp(14), dp(246)) // clears the footer, including the GPS/compass toggle row
        }
        root.addView(occupancyMapView, mapParams)

        root.addView(buildFullMapOverlay(), FrameLayout.LayoutParams(-1, -1))

        setContentView(root)
    }

    /** Fullscreen map overlay: pinch / buttons to zoom, map reset, close. Hidden until the mini map is tapped. */
    private fun buildFullMapOverlay(): FrameLayout {
        fullMapContainer = FrameLayout(this).apply {
            setBackgroundColor(0xF0060A0E.toInt())
            visibility = android.view.View.GONE
            isClickable = true // swallow touches so the camera view underneath is not retargeted
        }
        val column = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(10), dp(40), dp(10), dp(18))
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
        button("地図リセット", 0xFF7A3B3B.toInt(), 1.2f) {
            glView.queueEvent { renderer.resetOccupancyMap() }
            geoTrail.clear()
            statusText.text = "環境マップ・ArUcoマップ・VIO原点をリセットしました"
            fullMapInfoText.text = "リセットしました"
        }
        button("閉じる", 0xFF3C6579.toInt(), 1.0f) { showFullMap(false) }
        column.addView(row, LinearLayout.LayoutParams(-1, -2))
        fullMapContainer.addView(column, FrameLayout.LayoutParams(-1, -1))
        return fullMapContainer
    }

    private fun showFullMap(show: Boolean) {
        fullMapContainer.visibility = if (show) android.view.View.VISIBLE else android.view.View.GONE
    }

    @Deprecated("Deprecated in Java")
    @Suppress("DEPRECATION")
    override fun onBackPressed() {
        if (::fullMapContainer.isInitialized && fullMapContainer.visibility == android.view.View.VISIBLE) showFullMap(false)
        else super.onBackPressed()
    }

    private fun fullMapInfo(snap: OccupancyMapSnapshot): String {
        val markers = if (snap.markers.isEmpty()) "ArUco: 未登録"
        else "ArUco " + snap.markers.joinToString("  ") { m ->
            String.format(Locale.JAPAN, "ID%d: X%+.2f 前%+.2f 高%.2fm (n=%d ±%.2fm)", m.id, m.mapXMeters, m.forwardMeters, m.heightMeters, m.observations, m.spreadMeters)
        }
        return "${obstacleSummary(snap)}\n$markers"
    }

    override fun onResume() {
        super.onResume()
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(arrayOf(Manifest.permission.CAMERA), CAMERA_PERMISSION_REQUEST)
        } else {
            resumeArSession()
        }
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
                    statusText.text = "この端末ではARCore Depthを利用できません"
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
            statusText.text = "ARCore VIO開始 · 床推定を待機中"
        } catch (e: Exception) {
            statusText.text = "起動エラー: ${e.message ?: e.javaClass.simpleName}"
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
                statusText.text = "カメラ権限が必要です"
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
        updateGeoButton()
        geoText.text = geoRecorder.statusLine()
        statusText.text = if (locationPermitted) "GPS/コンパス記録を開始しました" else "位置権限がないため、コンパスとVIOのみ記録します"
    }

    private fun stopGeoRecording(message: String) {
        if (!geoRecorder.isActive) return
        geoStopping = true
        updateGeoButton()
        geoRecorder.stop { files ->
            runOnUiThread {
                geoStopping = false
                if (files != null && files.all().all { it.exists() }) latestGeoFiles = files
                updateGeoButton()
                geoText.text = geoRecorder.statusLine()
                updateShareButton()
                statusText.text = if (files != null) message else "GPS/コンパス記録の保存に失敗しました"
            }
        }
    }

    private fun updateGeoButton() {
        val active = geoRecorder.isActive
        geoButton.isEnabled = !geoStopping
        geoButton.text = when {
            geoStopping -> "GPS記録を保存中..."
            active -> "◉ GPS/方位記録 ON"
            else -> "○ GPS/方位記録 OFF"
        }
        geoButton.background = roundedPanel(if (active) 0xFF2F7A4E.toInt() else 0xFF34434B.toInt(), dp(12).toFloat())
    }

    private fun piDomainId(): Int = getSharedPreferences(PREFS, MODE_PRIVATE).getInt(PREF_PI_DOMAIN, PiLink.DEFAULT_DOMAIN_ID)

    private fun startPiLink() {
        compassTracker.start(hasLocationPermission())
        piLink.start(piDomainId())
        updatePiButton()
    }

    private fun stopPiLink() {
        piLink.stop()
        compassTracker.stop()
        updatePiButton()
    }

    private fun togglePiLink() {
        piWanted = !piWanted
        getSharedPreferences(PREFS, MODE_PRIVATE).edit().putBoolean(PREF_PI_ENABLED, piWanted).apply()
        if (piWanted) {
            startPiLink()
            statusText.text = "Pi連携を開始: ROS 2 ドメイン${piDomainId()} · 長押しでドメインを変更"
        } else {
            stopPiLink()
            statusText.text = "Pi連携を停止しました"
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
                    statusText.text = "ROS_DOMAIN_ID は 0〜101 の整数で入力してください"
                    return@setPositiveButton
                }
                getSharedPreferences(PREFS, MODE_PRIVATE).edit().putInt(PREF_PI_DOMAIN, id).apply()
                if (piLink.enabled) piLink.start(id)
                statusText.text = "Pi連携の ROS 2 ドメインを $id に設定しました"
            }
            .setNeutralButton("既定値に戻す") { _, _ ->
                getSharedPreferences(PREFS, MODE_PRIVATE).edit().remove(PREF_PI_DOMAIN).apply()
                if (piLink.enabled) piLink.start(PiLink.DEFAULT_DOMAIN_ID)
                statusText.text = "Pi連携の ROS 2 ドメインを既定値 ${PiLink.DEFAULT_DOMAIN_ID} に戻しました"
            }
            .setNegativeButton("キャンセル", null)
            .show()
    }

    private fun updatePiButton() {
        val on = piWanted
        piButton.text = if (on) "◉ Pi連携 ON" else "○ Pi連携 OFF"
        piButton.background = roundedPanel(if (on) 0xFF5B3F8C.toInt() else 0xFF34434B.toInt(), dp(12).toFloat())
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
            statusText.text = "共有エラー: ${e.message ?: e.javaClass.simpleName}"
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
            distanceText.text = if (distance != null) String.format(Locale.JAPAN, "%.3f m", distance) else "--.-- m"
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
            sectorText.text = String.format(
                Locale.JAPAN,
                "左 %s m (%dpx)   中央 %s m (%dpx)   右 %s m (%dpx)",
                metrics.leftDistanceMeters?.let { String.format(Locale.JAPAN, "%.2f", it) } ?: "--.-", metrics.leftValidPixels,
                metrics.centerDistanceMeters?.let { String.format(Locale.JAPAN, "%.2f", it) } ?: "--.-", metrics.centerValidPixels,
                metrics.rightDistanceMeters?.let { String.format(Locale.JAPAN, "%.2f", it) } ?: "--.-", metrics.rightValidPixels
            )
            obstacleText.text = obstacleSummary(metrics.occupancySnapshot)
            metrics.occupancySnapshot?.let { snap ->
                occupancyMapView.updateMap(snap, geo, geoTrail)
                if (fullMapContainer.visibility == android.view.View.VISIBLE) {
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
            recordButton.text = "■  録画停止"
            statusText.text = "録画中 · MP4 / 距離 / 点群 / 地面障害物 / 位置軌跡"
        }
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
            recordButton.text = "●  録画開始"
            val saved = files.all().all { it.exists() }
            updateShareButton()
            statusText.text = if (saved) "保存完了 · 障害物・ArUcoマップCSVを含む8ファイルを共有できます" else "保存ファイルを確認できません"
        }
    }

    private fun handleRendererError(message: String) {
        runOnUiThread {
            recordingStartPending = false
            recordButton.isEnabled = true
            recordButton.text = if (renderer.isRecording) "■  録画停止" else "●  録画開始"
            statusText.text = message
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
        private const val PREF_PI_ENABLED = "pi_link_enabled"
        private const val PREF_PI_DOMAIN = "pi_link_ros_domain_id"
    }
}
