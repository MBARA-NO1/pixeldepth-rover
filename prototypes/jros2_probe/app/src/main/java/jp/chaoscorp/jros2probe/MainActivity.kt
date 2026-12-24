package jp.chaoscorp.jros2probe

import android.app.Activity
import android.content.Context
import android.net.ConnectivityManager
import android.net.Network
import android.net.NetworkCapabilities
import android.net.wifi.WifiManager
import android.os.Build
import android.os.Bundle
import android.os.SystemClock
import android.view.Gravity
import android.widget.Button
import android.widget.EditText
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import java.net.Inet4Address
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import us.ihmc.jros2.ROS2Node
import us.ihmc.jros2.ROS2Topic

/**
 * Prototype: is jros2 (Fast-DDS) usable as the phone-to-Pi link?
 *
 * Publishes, on ROS 2 domain [domainId]:
 *   /probe/counter    std_msgs/msg/Int32                 2 Hz
 *   /probe/obstacles  phone_interfaces/msg/ObstacleArray 2 Hz (two dummy obstacles)
 *   /probe/hello      phone_interfaces/msg/PhoneHello    every 5 s
 * Subscribes:
 *   /probe/echo       std_msgs/msg/String  (Pi -> phone direction)
 *
 * The Pi's access point has no internet, so Android keeps mobile data as the default
 * network. Fast-DDS opens its sockets in native code, so we bind the whole process to the
 * Wi-Fi network (this app talks to nothing else) and whitelist the Wi-Fi IPv4 address.
 */
class MainActivity : Activity() {

    private lateinit var logView: TextView
    private lateinit var statusView: TextView
    private lateinit var domainEdit: EditText
    private lateinit var startButton: Button

    @Volatile private var running = false
    private var worker: Thread? = null
    private var multicastLock: WifiManager.MulticastLock? = null

    @Volatile private var sent = 0L
    @Volatile private var received = 0L
    @Volatile private var lastEcho = "-"

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        val pad = (12 * resources.displayMetrics.density).toInt()
        val root = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(pad, pad, pad, pad) }
        val row = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL }
        row.addView(TextView(this).apply { text = "ROS_DOMAIN_ID " })
        domainEdit = EditText(this).apply { setText("0"); inputType = android.text.InputType.TYPE_CLASS_NUMBER; minEms = 3 }
        row.addView(domainEdit)
        startButton = Button(this).apply { text = "Start"; setOnClickListener { if (running) stopProbe() else startProbe() } }
        row.addView(startButton)
        root.addView(row)
        statusView = TextView(this).apply { textSize = 16f }
        root.addView(statusView)
        logView = TextView(this).apply { textSize = 12f; typeface = android.graphics.Typeface.MONOSPACE }
        root.addView(ScrollView(this).apply { addView(logView) }, LinearLayout.LayoutParams(-1, 0, 1f))
        setContentView(root)
        refreshStatus()
    }

    override fun onDestroy() {
        stopProbe()
        super.onDestroy()
    }

    private fun log(msg: String) {
        val line = SimpleDateFormat("HH:mm:ss.SSS", Locale.US).format(Date()) + "  " + msg
        android.util.Log.i("jros2probe", msg)
        runOnUiThread { logView.text = line + "\n" + logView.text.take(8000) }
    }

    private fun refreshStatus() {
        statusView.text = "running=$running  sent=$sent  echo received=$received\nlast echo: $lastEcho"
    }

    private fun findWifi(): Pair<Network, String?>? {
        val cm = getSystemService(Context.CONNECTIVITY_SERVICE) as ConnectivityManager
        @Suppress("DEPRECATION")
        for (n in cm.allNetworks) {
            val caps = cm.getNetworkCapabilities(n) ?: continue
            if (!caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)) continue
            val ip = cm.getLinkProperties(n)?.linkAddresses
                ?.map { it.address }?.firstOrNull { it is Inet4Address }?.hostAddress
            return n to ip
        }
        return null
    }

    private fun startProbe() {
        val domain = domainEdit.text.toString().toIntOrNull() ?: 0
        running = true
        startButton.text = "Stop"
        sent = 0; received = 0; lastEcho = "-"
        worker = Thread({ runProbe(domain) }, "jros2probe").also { it.start() }
    }

    private fun stopProbe() {
        if (!running) return
        running = false
        worker?.join(2000)
        worker = null
        startButton.text = "Start"
        refreshStatus()
    }

    private fun runProbe(domain: Int) {
        val cm = getSystemService(Context.CONNECTIVITY_SERVICE) as ConnectivityManager
        val wifi = findWifi()
        if (wifi == null) {
            log("No Wi-Fi network. Connect to the Pi's AP (rover-d-link) first.")
        } else {
            val bound = cm.bindProcessToNetwork(wifi.first)
            log("Wi-Fi IPv4 ${wifi.second}, process bound to Wi-Fi: $bound")
            if (wifi.second != null) System.setProperty("fastdds.interface.whitelist", wifi.second!!)
        }
        val wm = applicationContext.getSystemService(Context.WIFI_SERVICE) as WifiManager
        multicastLock = wm.createMulticastLock("jros2probe").apply { setReferenceCounted(false); acquire() }
        log("Multicast lock held: ${multicastLock?.isHeld}")

        var node: ROS2Node? = null
        try {
            val t0 = SystemClock.elapsedRealtime()
            node = ROS2Node("pixel_probe", domain)
            log("ROS2Node created on domain $domain in ${SystemClock.elapsedRealtime() - t0} ms")

            val counterPub = node.createPublisher(ROS2Topic("/probe/counter", std_msgs.Int32::class.java))
            val obstaclesPub = node.createPublisher(ROS2Topic("/probe/obstacles", phone_interfaces.ObstacleArray::class.java))
            val helloPub = node.createPublisher(ROS2Topic("/probe/hello", phone_interfaces.PhoneHello::class.java))
            node.createSubscription(ROS2Topic("/probe/echo", std_msgs.String_::class.java)) { reader ->
                val m = reader.read()
                received++
                lastEcho = m.getDataAsString()
                log("echo <- '$lastEcho'")
                runOnUiThread { refreshStatus() }
            }
            log("Publishers and subscription ready")

            val counter = std_msgs.Int32()
            val obstacles = phone_interfaces.ObstacleArray()
            val hello = phone_interfaces.PhoneHello()
            var i = 0L
            while (running) {
                val mono = SystemClock.elapsedRealtimeNanos()
                val unixMs = System.currentTimeMillis()

                counter.setData(i.toInt())
                counterPub.publish(counter)

                fillStamp(obstacles.getPhone(), i, mono, unixMs)
                obstacles.getHeader().setFrameId("phone_map")
                obstacles.getObstacles().clear()
                for (k in 0 until 2) {
                    val o = obstacles.getObstacles().add()
                    o.getPosition().setX(1.0 + k)
                    o.getPosition().setY(0.5 * k)
                    o.setLengthM(0.2); o.setWidthM(0.3); o.setHeightM(0.1); o.setCells(4 + k)
                    o.setDistanceM(1.0 + k); o.setBearingDeg(10.0 * k)
                }
                obstaclesPub.publish(obstacles)

                if (i % 10 == 0L) {
                    fillStamp(hello.getPhone(), i, mono, unixMs)
                    hello.setDevice(Build.MODEL)
                    hello.setAppVersion("jros2probe 0.1.0")
                    hello.setMountHeightM(0.40)
                    helloPub.publish(hello)
                }

                sent = i + 1
                if (i % 10 == 0L) log("published #$i")
                runOnUiThread { refreshStatus() }
                i++
                Thread.sleep(500)
            }
        } catch (e: Throwable) {
            log("ERROR: $e")
            android.util.Log.e("jros2probe", "probe failed", e)
        } finally {
            try { node?.close() } catch (e: Throwable) { log("close failed: $e") }
            multicastLock?.release()
            multicastLock = null
            cm.bindProcessToNetwork(null)
            log("Stopped")
            running = false
            runOnUiThread { startButton.text = "Start"; refreshStatus() }
        }
    }

    private fun fillStamp(s: phone_interfaces.PhoneStamp, seq: Long, mono: Long, unixMs: Long) {
        s.setMapEpoch(1)
        s.setSeq(seq)
        s.setPhoneMonoNs(mono)
        s.setPhoneUnixMs(unixMs)
        s.setTimeSynced(false)
    }
}
