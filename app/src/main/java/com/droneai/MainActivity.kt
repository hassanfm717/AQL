package com.droneai

import android.Manifest
import android.content.Intent
import android.os.Build
import android.os.Bundle
import android.os.PowerManager
import android.provider.Settings
import android.widget.*
import androidx.appcompat.app.AlertDialog
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import com.droneai.sensors.GpsProvider
import kotlinx.coroutines.*
import kotlin.math.*

class MainActivity : AppCompatActivity() {

    private lateinit var etStartLat: EditText
    private lateinit var etStartLon: EditText
    private lateinit var etHomeLat: EditText
    private lateinit var etHomeLon: EditText
    private lateinit var etTargetLat: EditText
    private lateinit var etTargetLon: EditText
    private lateinit var etMaxAlt: EditText
    private lateinit var etSpeed: EditText
    private lateinit var etThrottle: EditText
    private lateinit var etAuxArm: EditText
    private lateinit var etAuxAngle: EditText
    private lateinit var cbRecordVideo: CheckBox
    private lateinit var cbPhotoTarget: CheckBox
    private lateinit var cbRTH: CheckBox
    private lateinit var cbUseStartAsHome: CheckBox
    private lateinit var btnUseCurrentGps: Button
    private lateinit var btnStart: Button
    private lateinit var btnStop: Button
    private lateinit var btnTesting: Button
    private lateinit var tvStatus: TextView
    private lateinit var tvGps: TextView
    private lateinit var tvLive: TextView

    private lateinit var gps: GpsProvider
    private val scope = CoroutineScope(Dispatchers.Main + SupervisorJob())

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)

        bindViews()
        requestPermissions()
        requestBatteryOptimizationOff()

        gps = GpsProvider(this)
        gps.start()

        scope.launch {
            gps.fix.collect { fix ->
                tvGps.text = if (fix != null)
                    "GPS: %.6f, %.6f | Alt: %.1f | ±%.1fm | Sats: %d"
                        .format(fix.lat, fix.lon, fix.altM, fix.accuracyM, fix.sats)
                else "GPS: في انتظار الأقمار..."
            }
        }

        btnUseCurrentGps.setOnClickListener { useCurrentGpsAsStart() }
        btnStart.setOnClickListener { confirmAndStart() }
        btnStop.setOnClickListener { stopFlight() }
        btnTesting.setOnClickListener {
            startActivity(Intent(this, TestingActivity::class.java))
        }

        cbUseStartAsHome.isChecked = true
        cbUseStartAsHome.setOnCheckedChangeListener { _, checked ->
            etHomeLat.isEnabled = !checked
            etHomeLon.isEnabled = !checked
        }
        etHomeLat.isEnabled = false
        etHomeLon.isEnabled = false

        startLiveUpdates()
    }

    private fun bindViews() {
        etStartLat = findViewById(R.id.etStartLat)
        etStartLon = findViewById(R.id.etStartLon)
        etHomeLat = findViewById(R.id.etHomeLat)
        etHomeLon = findViewById(R.id.etHomeLon)
        etTargetLat = findViewById(R.id.etTargetLat)
        etTargetLon = findViewById(R.id.etTargetLon)
        etMaxAlt = findViewById(R.id.etMaxAlt)
        etSpeed = findViewById(R.id.etSpeed)
        etThrottle = findViewById(R.id.etThrottle)
        etAuxArm = findViewById(R.id.etAuxArm)
        etAuxAngle = findViewById(R.id.etAuxAngle)
        cbRecordVideo = findViewById(R.id.cbRecordVideo)
        cbPhotoTarget = findViewById(R.id.cbPhotoTarget)
        cbRTH = findViewById(R.id.cbRTH)
        cbUseStartAsHome = findViewById(R.id.cbUseStartAsHome)
        btnUseCurrentGps = findViewById(R.id.btnUseCurrentGps)
        btnStart = findViewById(R.id.btnStart)
        btnStop = findViewById(R.id.btnStop)
        btnTesting = findViewById(R.id.btnTesting)
        tvStatus = findViewById(R.id.tvStatus)
        tvGps = findViewById(R.id.tvGps)
        tvLive = findViewById(R.id.tvLive)

        etMaxAlt.setText("30.0")
        etSpeed.setText("8.0")
        etThrottle.setText("1450")
        etAuxArm.setText("1300")
        etAuxAngle.setText("1800")
        cbRecordVideo.isChecked = true
        cbPhotoTarget.isChecked = true
        cbRTH.isChecked = true
    }

    private fun useCurrentGpsAsStart() {
        val fix = gps.fix.value
        if (fix == null) {
            Toast.makeText(this, "لا يوجد GPS fix بعد", Toast.LENGTH_SHORT).show()
            return
        }
        etStartLat.setText("%.7f".format(fix.lat))
        etStartLon.setText("%.7f".format(fix.lon))
        Toast.makeText(this, "تم اعتماد الموقع الحالي", Toast.LENGTH_SHORT).show()
    }

    private fun confirmAndStart() {
        val startLat = etStartLat.text.toString().toDoubleOrNull() ?: return err("Start Lat")
        val startLon = etStartLon.text.toString().toDoubleOrNull() ?: return err("Start Lon")
        val targetLat = etTargetLat.text.toString().toDoubleOrNull() ?: return err("Target Lat")
        val targetLon = etTargetLon.text.toString().toDoubleOrNull() ?: return err("Target Lon")
        val maxAlt = etMaxAlt.text.toString().toDoubleOrNull() ?: 30.0
        val speed = etSpeed.text.toString().toDoubleOrNull() ?: 5.0
        val homeLat = if (cbUseStartAsHome.isChecked) startLat
        else etHomeLat.text.toString().toDoubleOrNull() ?: startLat
        val homeLon = if (cbUseStartAsHome.isChecked) startLon
        else etHomeLon.text.toString().toDoubleOrNull() ?: startLon

        val dist = haversine(startLat, startLon, targetLat, targetLon)
        val timeS = dist / speed

        AlertDialog.Builder(this)
            .setTitle("تأكيد المهمة")
            .setMessage("""
                نقطة الانطلاق: $startLat, $startLon
                الهدف: $targetLat, $targetLon
                المسافة: ${"%.0f".format(dist)} م
                الارتفاع الأقصى: $maxAlt م
                السرعة: $speed م/ث
                زمن الطيران المتوقع: ${"%.0f".format(timeS)} ث
                نقطة العودة: $homeLat, $homeLon
                تصوير الهدف: ${cbPhotoTarget.isChecked}
                تسجيل فيديو: ${cbRecordVideo.isChecked}
            """.trimIndent())
            .setPositiveButton("ابدأ") { _, _ ->
                startFlight(startLat, startLon, targetLat, targetLon,
                    homeLat, homeLon, maxAlt, speed)
            }
            .setNegativeButton("إلغاء", null)
            .show()
    }

    private fun err(field: String) {
        Toast.makeText(this, "أدخل $field", Toast.LENGTH_SHORT).show()
    }

    private fun startFlight(
        startLat: Double, startLon: Double,
        targetLat: Double, targetLon: Double,
        homeLat: Double, homeLon: Double,
        maxAlt: Double, speed: Double
    ) {
        val i = Intent(this, DroneService::class.java).apply {
            action = "START"
            putExtra("start_lat", startLat)
            putExtra("start_lon", startLon)
            putExtra("target_lat", targetLat)
            putExtra("target_lon", targetLon)
            putExtra("home_lat", homeLat)
            putExtra("home_lon", homeLon)
            putExtra("max_alt", maxAlt)
            putExtra("speed", speed)
            putExtra("throttle", etThrottle.text.toString().toIntOrNull() ?: 1450)
            putExtra("aux_arm", etAuxArm.text.toString().toIntOrNull() ?: 1300)
            putExtra("aux_angle", etAuxAngle.text.toString().toIntOrNull() ?: 1800)
            putExtra("record_video", cbRecordVideo.isChecked)
            putExtra("photo_target", cbPhotoTarget.isChecked)
            putExtra("do_rth", cbRTH.isChecked)
        }
        ContextCompat.startForegroundService(this, i)
        btnStart.isEnabled = false
        btnStop.isEnabled = true
    }

    private fun stopFlight() {
        val i = Intent(this, DroneService::class.java).apply { action = "STOP" }
        startService(i)
        btnStart.isEnabled = true
        btnStop.isEnabled = false
    }

    private fun startLiveUpdates() {
        scope.launch {
            while (isActive) {
                tvStatus.text = "الحالة: ${DroneService.status}"
                tvLive.text = "Running: ${DroneService.running}\n" +
                        "State: ${DroneService.stateName}\n" +
                        "Alt: ${"%.1f".format(DroneService.currentAltM)}m\n" +
                        "Dist Home: ${"%.0f".format(DroneService.distToHomeM)}m\n" +
                        "Photos: ${DroneService.photoCount}"
                delay(200)
            }
        }
    }

    private fun requestPermissions() {
        val perms = mutableListOf(
            Manifest.permission.ACCESS_FINE_LOCATION,
            Manifest.permission.ACCESS_COARSE_LOCATION,
            Manifest.permission.CAMERA,
            Manifest.permission.RECORD_AUDIO
        )
        if (Build.VERSION.SDK_INT >= 33) perms.add(Manifest.permission.POST_NOTIFICATIONS)
        ActivityCompat.requestPermissions(this, perms.toTypedArray(), 100)
    }

    private fun requestBatteryOptimizationOff() {
        val pm = getSystemService(POWER_SERVICE) as PowerManager
        if (!pm.isIgnoringBatteryOptimizations(packageName)) {
            try {
                val i = Intent(Settings.ACTION_REQUEST_IGNORE_BATTERY_OPTIMIZATIONS)
                i.data = android.net.Uri.parse("package:$packageName")
                startActivity(i)
            } catch (_: Exception) {}
        }
    }

    private fun haversine(lat1: Double, lon1: Double,
                          lat2: Double, lon2: Double): Double {
        val R = 6371000.0
        val dLat = Math.toRadians(lat2 - lat1)
        val dLon = Math.toRadians(lon2 - lon1)
        val a = sin(dLat / 2).pow(2) +
                cos(Math.toRadians(lat1)) * cos(Math.toRadians(lat2)) *
                sin(dLon / 2).pow(2)
        return R * 2 * atan2(sqrt(a), sqrt(1 - a))
    }

    override fun onDestroy() {
        gps.stop()
        scope.cancel()
        super.onDestroy()
    }
}