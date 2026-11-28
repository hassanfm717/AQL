package com.droneai

import android.app.*
import android.content.Intent
import android.os.Build
import android.os.IBinder
import android.os.PowerManager
import android.util.Log
import androidx.core.app.NotificationCompat
import com.droneai.camera.CameraHelper
import com.droneai.control.PID
import com.droneai.fusion.HighRateTracker
import com.droneai.intelligence.IntelligentCore
import com.droneai.mission.FlightState
import com.droneai.mission.StateMachine
import com.droneai.mission.TestStep
import com.droneai.msp.MSPConnection
import com.droneai.sensors.GpsProvider
import kotlinx.coroutines.*
import java.io.File
import java.io.PrintWriter
import java.text.SimpleDateFormat
import java.util.*
import kotlin.math.*

class DroneService : Service() {

    companion object {
        const val CHANNEL_ID = "AQL"
        const val NOTIF_ID = 1

        // عتبات بطارية 6S
        const val MIN_V = 21.0f
        const val WARN_V = 22.2f

        @Volatile var running = false
        @Volatile var status = "متوقف"
        @Volatile var stateName = "IDLE"
        @Volatile var currentAltM = 0.0
        @Volatile var distToHomeM = 0.0
        @Volatile var photoCount = 0
        @Volatile var testMode = false
        @Volatile var testStepInfo = "—"
    }

    private val scope = CoroutineScope(Dispatchers.Default + SupervisorJob())
    private var controlJob: Job? = null

    private lateinit var msp: MSPConnection
    private lateinit var gps: GpsProvider

    private val tracker = HighRateTracker()
    private val brain = IntelligentCore()
    private val sm = StateMachine()

    private val pidRoll = PID(3.0, 0.05, 0.5, -200.0, 200.0)
    private val pidPitch = PID(3.0, 0.05, 0.5, -200.0, 200.0)
    private val pidYaw = PID(2.0, 0.02, 0.3, -150.0, 150.0)
    private val pidAlt = PID(80.0, 20.0, 8.0, -400.0, 400.0)
    private val pidVe = PID(0.6, 0.0, 0.15, -25.0, 25.0)
    private val pidVn = PID(0.6, 0.0, 0.15, -25.0, 25.0)

    // مهمة عادية
    private var startLat = 0.0
    private var startLon = 0.0
    private var targetLat = 0.0
    private var targetLon = 0.0
    private var homeLat = 0.0
    private var homeLon = 0.0
    private var maxAlt = 30.0
    private var cruiseSpeed = 8.0
    private var hoverThrottle = 1450
    private var auxArm = 1300
    private var auxAngle = 1800
    private var recordVideo = true
    private var photoTarget = true
    private var doRTH = true

    private lateinit var missionDir: File
    private var videoFile: File? = null
    private var wakeLock: PowerManager.WakeLock? = null

    // سجل الاختبار
    private var testLog: PrintWriter? = null

    override fun onCreate() {
        super.onCreate()
        createNotificationChannel()
        msp = MSPConnection(this)
        gps = GpsProvider(this)
    }

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        when (intent?.action) {
            "START" -> startFlight(intent)
            "TEST_START" -> startTestFlight(intent)
            "TEST_STOP" -> { testMode = true; status = "إيقاف اختبار"; landFromTest = true }
            "STOP" -> stopFlight()
        }
        return START_STICKY
    }

    override fun onBind(intent: Intent?): IBinder? = null

    private fun createNotificationChannel() {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O) {
            val ch = NotificationChannel(CHANNEL_ID, "AQL",
                NotificationManager.IMPORTANCE_LOW)
            getSystemService(NotificationManager::class.java).createNotificationChannel(ch)
        }
    }

    private fun buildNotif(text: String): Notification =
        NotificationCompat.Builder(this, CHANNEL_ID)
            .setContentTitle("AQL")
            .setContentText(text)
            .setSmallIcon(android.R.drawable.ic_menu_compass)
            .setOngoing(true)
            .build()

    private fun commonInit(dirPrefix: String, withVideo: Boolean) {
        val ts = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
        missionDir = File(getExternalFilesDir(null), dirPrefix + ts)
        missionDir.mkdirs()

        startForeground(NOTIF_ID, buildNotif("بدء..."))

        val pm = getSystemService(POWER_SERVICE) as PowerManager
        wakeLock = pm.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "AQL::Lock")
        wakeLock?.acquire(60 * 60 * 1000L)

        tracker.reset()
        tracker.refLat = startLat
        tracker.refLon = startLon

        pidRoll.reset(); pidPitch.reset(); pidYaw.reset()
        pidAlt.reset(); pidVe.reset(); pidVn.reset()
        brain.smoother.reset(); brain.wind.reset()

        gps.start()

        if (!msp.connect()) {
            status = "فشل USB"
            stopSelf()
            return
        }

        if (withVideo) {
            val videoDir = File(missionDir, "video")
            videoDir.mkdirs()
            videoFile = File(videoDir, "flight.mp4")
            CameraHelper.init(this)
            CameraHelper.startVideoRecording(this, videoFile!!)
        }
    }

    private fun startFlight(intent: Intent) {
        startLat = intent.getDoubleExtra("start_lat", 0.0)
        startLon = intent.getDoubleExtra("start_lon", 0.0)
        targetLat = intent.getDoubleExtra("target_lat", 0.0)
        targetLon = intent.getDoubleExtra("target_lon", 0.0)
        homeLat = intent.getDoubleExtra("home_lat", startLat)
        homeLon = intent.getDoubleExtra("home_lon", startLon)
        maxAlt = intent.getDoubleExtra("max_alt", 30.0)
        cruiseSpeed = intent.getDoubleExtra("speed", 8.0)
        hoverThrottle = intent.getIntExtra("throttle", 1450)
        auxArm = intent.getIntExtra("aux_arm", 1300)
        auxAngle = intent.getIntExtra("aux_angle", 1800)
        recordVideo = intent.getBooleanExtra("record_video", true)
        photoTarget = intent.getBooleanExtra("photo_target", true)
        doRTH = intent.getBooleanExtra("do_rth", true)
        testMode = false
        landFromTest = false

        commonInit("mission_", recordVideo)
        if (!msp.connected) return

        running = true
        controlJob = scope.launch { controlLoop() }
    }

    // ═══ الاختبار ═══
    @Volatile private var landFromTest = false

    private fun startTestFlight(intent: Intent) {
        val steps = intent.getSerializableExtra("steps") as? ArrayList<TestStep>
        if (steps == null || steps.isEmpty()) return

        // الحد الأقصى للارتفاع في وضع الاختبار = أعلى TAKEOFF/CLIMB/GOTO في السيناريو
        startLat = gps.fix.value?.lat ?: 0.0
        startLon = gps.fix.value?.lon ?: 0.0
        homeLat = startLat; homeLon = startLon
        cruiseSpeed = steps.filter { it.b in 0.5..15.0 }.maxOfOrNull { it.b } ?: 8.0
        testMode = true
        landFromTest = false

        commonInit("test_", false)
        if (!msp.connected) return

        val logFile = File(missionDir, "testing_log.csv")
        try {
            testLog = PrintWriter(logFile)
            testLog!!.println("time_ms,step,action,params,phase,roll_deg,pitch_deg,yaw_deg,alt_m,rc_roll,rc_pitch,rc_yaw,rc_throttle")
        } catch (e: Exception) {
            Log.e("AQL", "Log open: ${e.message}")
        }

        running = true
        controlJob = scope.launch { testLoop(steps) }
    }

    private fun logLine(line: String) {
        try {
            testLog?.println(line)
            testLog?.flush()
        } catch (_: Exception) {}
    }

    private suspend fun armSequence(label: String) {
        stateName = label
        status = "تسليح..."
        for (i in 0 until 50) {
            msp.setRC(1500, 1500, 1500, 1000, 1000, auxAngle)
            delay(20)
        }
        for (i in 0 until 50) {
            msp.setRC(1500, 1500, 1500, 1000, auxArm, auxAngle)
            delay(20)
        }
    }

    private fun wrapDeg(e: Double): Double {
        var r = e
        while (r > 180) r -= 360
        while (r < -180) r += 360
        return r
    }

    // ═══ حلقة الاختبار ═══
    private suspend fun testLoop(steps: List<TestStep>) {
        val dt = 0.02
        armSequence("TEST_ARMING")
        status = "تنفيذ السيناريو"
        stateName = "TEST_RUNNING"

        var idx = 0
        var phase = 0 // 0=بداية خطوة 1=تنفيذ 2=انتظار بعد الخطوة
        var stepStartMs = 0L
        var waitUntilMs = 0L
        var lastYawOkMs = 0L
        var startE = 0.0; var startN = 0.0; var startYaw = 0.0
        var tgtE = 0.0; var tgtN = 0.0
        var tgtAlt = 0.0
        var desiredSpeed = 0.0
        var yawOverride = false; var tgtYaw = 0.0
        var rollBias = 0; var pitchBias = 0
        var lastGpsTime = 0L
        var loopCount = 0L

        while (running && idx < steps.size) {
            val loopStart = System.nanoTime()
            val nowMs = System.currentTimeMillis()

            // ── قراءة الحساسات ──
            val fix = gps.fix.value
            if (fix != null && fix.timeMs != lastGpsTime && fix.accuracyM < 20f) {
                lastGpsTime = fix.timeMs
                val rad = Math.toRadians(fix.courseDeg.toDouble())
                tracker.onGpsFix(fix.lat, fix.lon, fix.altM,
                    fix.speedMs * cos(rad), fix.speedMs * sin(rad), fix.timeMs)
                msp.sendGps(fix.lat, fix.lon, fix.altM,
                    fix.speedMs.toDouble(), fix.courseDeg.toDouble(), fix.sats)
            }
            msp.requestAttitude(); msp.requestAltitude()
            msp.requestAnalog(); msp.requestRawImu()

            val attYaw = msp.yawDeg.toDouble()
            val alt = msp.altitudeCm / 100.0
            val batt = msp.batteryV
            currentAltM = alt

            val (accE, accN) = bodyAccToNed(msp.rollDeg, msp.pitchDeg, msp.yawDeg)
            tracker.onImu(accE, accN, nowMs)

            val st = tracker.getState()
            val posE = st[0]; val posN = st[1]
            val velE = st[2]; val velN = st[3]

            val h = HighRateTracker.latLonToLocal(homeLat, homeLon, tracker.refLat, tracker.refLon)
            distToHomeM = sqrt((h.first - posE).pow(2) + (h.second - posN).pow(2))

            // ── Fail-safe ──
            if (batt in 0.1f..MIN_V) {
                status = "بطارية منخفضة — إنهاء بهبوط"
                logLine("$nowMs,$idx,FORCE_LAND,batt=$batt,FORCE,0,0,0,$alt,0,0,0,0")
                landFromTest = true
            }
            if (!msp.connected) {
                status = "فقد USB — طوارئ"
                stateName = "EMERGENCY"
                msp.setRC(1500, 1500, 1500, 1000, 1000, auxAngle)
                break
            }

            val step = steps[idx]

            if (phase == 0) {
                stepStartMs = nowMs
                startE = posE; startN = posN; startYaw = attYaw
                yawOverride = false; rollBias = 0; pitchBias = 0
                desiredSpeed = 0.0
                lastYawOkMs = 0L
                testStepInfo = "خطوة ${idx + 1}/${steps.size}: ${step.describe()}"
                logLine("$nowMs,$idx,${step.action},a=${step.a},b=${step.b},c=${step.c},d=${step.d},START,0,0,0,$alt,0,0,0,0")
                phase = 1
            }

            var stepDone = false
            if (phase == 1) {
                when (step.action) {
                    "TAKEOFF" -> {
                        tgtAlt = step.a; tgtE = startE; tgtN = startN
                        if (alt > step.a - 0.5) stepDone = true
                    }
                    "CLIMB" -> {
                        tgtAlt = step.a
                        if (abs(alt - step.a) < 0.5) stepDone = true
                    }
                    "HOVER" -> {
                        if (nowMs - stepStartMs > step.a * 1000) stepDone = true
                    }
                    "MOVE" -> {
                        val rad = Math.toRadians(startYaw)
                        tgtE = startE + step.a * sin(rad)
                        tgtN = startN + step.a * cos(rad)
                        desiredSpeed = step.b.coerceAtLeast(0.5)
                        val dist = sqrt((tgtE - posE).pow(2) + (tgtN - posN).pow(2))
                        if (dist < 1.0) stepDone = true
                    }
                    "GOTO" -> {
                        val t = HighRateTracker.latLonToLocal(step.a, step.b, tracker.refLat, tracker.refLon)
                        tgtE = t.first; tgtN = t.second
                        tgtAlt = step.c
                        desiredSpeed = step.d.coerceAtLeast(0.5)
                        val dist = sqrt((tgtE - posE).pow(2) + (tgtN - posN).pow(2))
                        if (dist < 1.0 && abs(alt - step.c) < 0.5) stepDone = true
                    }
                    "ROLL" -> {
                        rollBias = step.a.toInt()
                        tgtE = posE; tgtN = posN
                        if (nowMs - stepStartMs > step.b * 1000) stepDone = true
                    }
                    "PITCH" -> {
                        pitchBias = step.a.toInt()
                        tgtE = posE; tgtN = posN
                        if (nowMs - stepStartMs > step.b * 1000) stepDone = true
                    }
                    "YAW" -> {
                        yawOverride = true
                        tgtYaw = startYaw + step.a
                        tgtE = posE; tgtN = posN
                        val err = abs(wrapDeg(tgtYaw - attYaw))
                        if (err < 5) {
                            if (lastYawOkMs == 0L) lastYawOkMs = nowMs
                            if (nowMs - lastYawOkMs > 500) stepDone = true
                        } else lastYawOkMs = 0L
                        if (nowMs - stepStartMs > 15000) stepDone = true
                    }
                    "WAIT" -> {
                        tgtE = posE; tgtN = posN
                        if (nowMs - stepStartMs > step.a * 1000) stepDone = true
                    }
                    "HOME_HERE" -> {
                        val f = gps.fix.value
                        if (f != null) { homeLat = f.lat; homeLon = f.lon }
                        stepDone = true
                    }
                    "RTH" -> {
                        val t = HighRateTracker.latLonToLocal(homeLat, homeLon, tracker.refLat, tracker.refLon)
                        tgtE = t.first; tgtN = t.second
                        desiredSpeed = (if (step.b > 0.1) step.b else cruiseSpeed)
                        if (distToHomeM < 1.0) stepDone = true
                    }
                    "LAND" -> {
                        tgtE = posE; tgtN = posN
                        tgtAlt = 0.0
                        if (alt < 0.15) {
                            msp.setRC(1500, 1500, 1500, 1000, 1000, auxAngle)
                            delay(500)
                            logLine("$nowMs,$idx,LAND,DISARMED,END,0,0,0,$alt,0,0,0,0")
                            closeTestLog()
                            stopFlight()
                            return
                        }
                    }
                }
            }

            if (phase == 2) {
                tgtE = posE; tgtN = posN
                if (nowMs >= waitUntilMs) { idx++; phase = 0 }
            } else if (stepDone && step.action != "LAND") {
                logLine("$nowMs,$idx,${step.action},DONE,PHASE_END,0,0,0,$alt,0,0,0,0")
                phase = 2
                waitUntilMs = nowMs + (step.waitAfterS * 1000).toLong()
            }

            // ── التحكم ──
            val (cmdVe, cmdVn) = brain.lookAhead.computeVelocityCommand(
                posE, posN, velE, velN, tgtE, tgtN, desiredSpeed)
            val (compVe, compVn) = brain.compensateWind(cmdVe, cmdVn)
            val veCmd = pidVe.update(compVe - velE)
            val vnCmd = pidVn.update(compVn - velN)

            val targetYaw = if (yawOverride) tgtYaw else attYaw
            val yawErr = wrapDeg(targetYaw - attYaw)
            val yawCmd = pidYaw.update(yawErr)

            val altErr = (tgtAlt - alt) * 100
            var throttleCmd = when {
                step.action == "LAND" && alt < 3.0 -> hoverThrottle - 200
                step.action == "LAND" -> (hoverThrottle - 100 + pidAlt.update(altErr) * 0.5).toInt()
                else -> (hoverThrottle + pidAlt.update(altErr)).toInt()
            }
            throttleCmd = throttleCmd.coerceIn(1000, 2000)

            val rcRoll = (1500 + veCmd + rollBias).toInt().coerceIn(1000, 2000)
            val rcPitch = (1500 + vnCmd + pitchBias).toInt().coerceIn(1000, 2000)
            val rcYaw = (1500 + yawCmd).toInt().coerceIn(1000, 2000)

            val smoothed = brain.smoother.smooth(rcRoll, rcPitch, rcYaw, throttleCmd)
            msp.setRC(smoothed[0], smoothed[1], smoothed[2], smoothed[3], auxArm, auxAngle)

            // سجل كل 5 دورات (10 Hz)
            loopCount++
            if (loopCount % 5 == 0L) {
                logLine("$nowMs,$idx,${step.action},run,LOOP," +
                        "${"%.1f".format(msp.rollDeg)},${"%.1f".format(msp.pitchDeg)}," +
                        "${"%.1f".format(attYaw)},${"%.2f".format(alt)}," +
                        "${smoothed[0]},${smoothed[1]},${smoothed[2]},${smoothed[3]}")
            }

            if (landFromTest) {
                // إجبار هبوط من أي خطوة
                if (alt < 0.15) {
                    msp.setRC(1500, 1500, 1500, 1000, 1000, auxAngle)
                    delay(500)
                    logLine("$nowMs,$idx,FORCE_LAND,DISARMED,END,0,0,0,$alt,0,0,0,0")
                    closeTestLog()
                    stopFlight()
                    return
                }
                tgtAlt = 0.0
                if (alt < 3.0) throttleCmd = hoverThrottle - 200
            }

            if ((loopStart / 500_000_000L) % 2 == 0L) {
                updateNotif("$status | Alt:%.1fm Bat:%.1fV".format(alt, batt))
            }

            val elapsed = (System.nanoTime() - loopStart) / 1e9
            val sleep = dt - elapsed
            if (sleep > 0) delay((sleep * 1000).toLong())
        }

        closeTestLog()
        if (running) stopFlight()
    }

    private fun closeTestLog() {
        try { testLog?.flush(); testLog?.close() } catch (_: Exception) {}
        testLog = null
    }

    // ═══ المهمة الكاملة (كما كانت) ═══
    private fun stopFlight() {
        running = false
        testMode = false
        controlJob?.cancel()
        scope.launch {
            msp.setRC(1500, 1500, 1500, 1000, 1000, auxAngle)
            delay(500)
            msp.disconnect()
            gps.stop()
            CameraHelper.release()
        }
        wakeLock?.release()
        stopForeground(STOP_FOREGROUND_REMOVE)
        stopSelf()
    }

    private suspend fun controlLoop() {
        val dt = 0.02
        var lastGpsTime = 0L

        armSequence("ARMING")

        if (recordVideo) {
            // بدأ في commonInit
        }

        sm.transition(FlightState.TAKEOFF)
        stateName = "TAKEOFF"
        status = "إقلاع"

        var photoAnglesTaken = 0

        while (running) {
            val loopStart = System.nanoTime()
            val nowMs = System.currentTimeMillis()

            val fix = gps.fix.value
            if (fix != null && fix.timeMs != lastGpsTime && fix.accuracyM < 20f) {
                lastGpsTime = fix.timeMs
                val rad = Math.toRadians(fix.courseDeg.toDouble())
                tracker.onGpsFix(fix.lat, fix.lon, fix.altM,
                    fix.speedMs * cos(rad), fix.speedMs * sin(rad), fix.timeMs)
                msp.sendGps(fix.lat, fix.lon, fix.altM,
                    fix.speedMs.toDouble(), fix.courseDeg.toDouble(), fix.sats)
            }

            msp.requestAttitude(); msp.requestAltitude()
            msp.requestAnalog(); msp.requestRawImu()

            val attYaw = msp.yawDeg.toDouble()
            val altBaro = msp.altitudeCm / 100.0
            val batt = msp.batteryV
            currentAltM = altBaro

            val (accE, accN) = bodyAccToNed(msp.rollDeg, msp.pitchDeg, msp.yawDeg)
            tracker.onImu(accE, accN, nowMs)

            val st = tracker.getState()
            val posE = st[0]; val posN = st[1]
            val velE = st[2]; val velN = st[3]
            val currentSpeed = sqrt(velE * velE + velN * velN)

            val tE = HighRateTracker.latLonToLocal(targetLat, targetLon, tracker.refLat, tracker.refLon)
            val hE = HighRateTracker.latLonToLocal(homeLat, homeLon, tracker.refLat, tracker.refLon)
            val distTarget = sqrt((tE.first - posE).pow(2) + (tE.second - posN).pow(2))
            val distHome = sqrt((hE.first - posE).pow(2) + (hE.second - posN).pow(2))
            distToHomeM = distHome

            if (batt in 0.1f..MIN_V) {
                status = "بطارية منخفضة %.1fV".format(batt)
                if (sm.state !in listOf(FlightState.LANDING_S1, FlightState.LANDING_S2,
                        FlightState.LANDING_S3, FlightState.DISARM)) {
                    sm.transition(FlightState.LANDING_S1)
                    stateName = "LANDING_S1"
                }
            }
            if (!msp.connected) {
                status = "فقد USB — طوارئ"
                sm.transition(FlightState.EMERGENCY)
                stateName = "EMERGENCY"
            }

            brain.tick(
                timeMs = nowMs, dt = dt,
                gpsVx = velE, gpsVy = velN,
                batteryV = batt, commReceived = msp.connected,
                targetVx = 0.0, targetVy = 0.0,
                homeDistM = distHome, maxSpeed = cruiseSpeed,
                minV = MIN_V,
                missionProgress = if (distTarget + distHome > 0.5)
                    1.0 - distTarget / (distTarget + distHome) else 1.0,
                pidRoll = pidRoll, pidPitch = pidPitch
            )

            if (brain.shouldReturnHome() && sm.state !in listOf(
                    FlightState.CRUISE_TO_HOME, FlightState.LANDING_S1,
                    FlightState.LANDING_S2, FlightState.LANDING_S3, FlightState.DISARM)
                && batt > 0.1f && doRTH &&
                sm.state in listOf(FlightState.PHOTO_SEQUENCE, FlightState.HOVER_AT_TARGET,
                    FlightState.CRUISE_TO_TARGET)
            ) {
                sm.transition(FlightState.CRUISE_TO_HOME)
                stateName = "CRUISE_TO_HOME"
                status = "RTH ذكي: ${brain.getReason()}"
            }

            var tgtE = posE; var tgtN = posN
            var tgtAlt = maxAlt
            var desiredSpeed = 0.0
            var yawMode = "hold"

            when (sm.state) {
                FlightState.TAKEOFF -> {
                    tgtAlt = 2.0
                    if (altBaro > 1.5) {
                        sm.transition(FlightState.CLIMB_TO_ALT)
                        stateName = "CLIMB_TO_ALT"
                    }
                }
                FlightState.CLIMB_TO_ALT -> {
                    tgtAlt = maxAlt
                    if (altBaro > maxAlt - 0.5) {
                        sm.transition(FlightState.CRUISE_TO_TARGET)
                        stateName = "CRUISE_TO_TARGET"
                    }
                }
                FlightState.CRUISE_TO_TARGET -> {
                    tgtE = tE.first; tgtN = tE.second
                    tgtAlt = maxAlt
                    desiredSpeed = brain.braking.targetSpeed(cruiseSpeed, distTarget, currentSpeed)
                    yawMode = "toTarget"
                    if (distTarget < 1.0) {
                        sm.transition(FlightState.HOVER_AT_TARGET)
                        stateName = "HOVER_AT_TARGET"
                        status = "ثبات فوق الهدف"
                    }
                }
                FlightState.HOVER_AT_TARGET -> {
                    tgtE = tE.first; tgtN = tE.second
                    tgtAlt = maxAlt
                    if (photoTarget) {
                        sm.transition(FlightState.PHOTO_SEQUENCE)
                        stateName = "PHOTO_SEQUENCE"
                        photoAnglesTaken = 0
                    } else {
                        sm.transition(FlightState.CRUISE_TO_HOME)
                        stateName = "CRUISE_TO_HOME"
                    }
                }
                FlightState.PHOTO_SEQUENCE -> {
                    tgtE = tE.first; tgtN = tE.second
                    tgtAlt = maxAlt
                    yawMode = "spin"
                    if (photoAnglesTaken < 8) {
                        takePhoto(photoAnglesTaken)
                        photoAnglesTaken++
                        photoCount = photoAnglesTaken
                        delay(500)
                    } else {
                        if (doRTH) {
                            sm.transition(FlightState.CRUISE_TO_HOME)
                            stateName = "CRUISE_TO_HOME"
                        } else {
                            sm.transition(FlightState.LANDING_S1)
                            stateName = "LANDING_S1"
                        }
                    }
                }
                FlightState.CRUISE_TO_HOME -> {
                    tgtE = hE.first; tgtN = hE.second
                    tgtAlt = maxAlt
                    desiredSpeed = brain.braking.targetSpeed(cruiseSpeed, distHome, currentSpeed)
                    yawMode = "toTarget"
                    if (distHome < 1.0) {
                        sm.transition(FlightState.LANDING_S1)
                        stateName = "LANDING_S1"
                    }
                }
                FlightState.LANDING_S1 -> {
                    tgtE = hE.first; tgtN = hE.second
                    tgtAlt = 5.0
                    if (altBaro < 5.5) {
                        sm.transition(FlightState.LANDING_S2)
                        stateName = "LANDING_S2"
                    }
                }
                FlightState.LANDING_S2 -> {
                    tgtE = hE.first; tgtN = hE.second
                    tgtAlt = 1.0
                    if (altBaro < 1.2) {
                        sm.transition(FlightState.LANDING_S3)
                        stateName = "LANDING_S3"
                    }
                }
                FlightState.LANDING_S3 -> {
                    tgtE = hE.first; tgtN = hE.second
                    tgtAlt = 0.0
                    if (altBaro < 0.15) {
                        msp.setRC(1500, 1500, 1500, 1000, 1000, auxAngle)
                        delay(500)
                        stopFlight()
                        return
                    }
                }
                FlightState.DISARM -> {
                    msp.setRC(1500, 1500, 1500, 1000, 1000, auxAngle)
                    delay(500)
                    stopFlight()
                    return
                }
                FlightState.EMERGENCY -> {
                    tgtAlt = 0.0
                    tgtE = hE.first; tgtN = hE.second
                }
                else -> {}
            }

            val (cmdVe, cmdVn) = brain.lookAhead.computeVelocityCommand(
                posE, posN, velE, velN, tgtE, tgtN, desiredSpeed)
            val (compVe, compVn) = brain.compensateWind(cmdVe, cmdVn)
            val veCmd = pidVe.update(compVe - velE)
            val vnCmd = pidVn.update(compVn - velN)

            var targetYaw = attYaw
            when (yawMode) {
                "toTarget" -> {
                    val dE = tgtE - posE
                    val dN = tgtN - posN
                    if (sqrt(dE * dE + dN * dN) > 0.3) {
                        targetYaw = atan2(dE, dN) * 180.0 / PI
                    }
                }
                "spin" -> targetYaw = attYaw + 20.0
            }
            val yawErr = wrapDeg(targetYaw - attYaw)
            val yawCmd = pidYaw.update(yawErr)

            val altErr = (tgtAlt - altBaro) * 100
            var throttleCmd = when (sm.state) {
                FlightState.LANDING_S3 -> hoverThrottle - 200
                FlightState.LANDING_S2 ->
                    (hoverThrottle - 100 + pidAlt.update(altErr) * 0.5).toInt()
                FlightState.EMERGENCY -> hoverThrottle - 100
                else -> (hoverThrottle + pidAlt.update(altErr)).toInt()
            }
            throttleCmd = throttleCmd.coerceIn(1000, 2000)

            val smoothed = brain.smoother.smooth(
                (1500 + veCmd).toInt().coerceIn(1000, 2000),
                (1500 + vnCmd).toInt().coerceIn(1000, 2000),
                (1500 + yawCmd).toInt().coerceIn(1000, 2000),
                throttleCmd
            )
            msp.setRC(smoothed[0], smoothed[1], smoothed[2], smoothed[3], auxArm, auxAngle)

            if ((loopStart / 500_000_000L) % 2 == 0L) {
                updateNotif("$status | Alt:%.1fm Bat:%.1fV".format(altBaro, batt))
            }

            val elapsed = (System.nanoTime() - loopStart) / 1e9
            val sleep = dt - elapsed
            if (sleep > 0) delay((sleep * 1000).toLong())
        }
    }

    private fun bodyAccToNed(roll: Float, pitch: Float, yaw: Float): Pair<Double, Double> {
        val y = Math.toRadians(yaw.toDouble())
        val ax = msp.imuAccX.toDouble()
        val ay = msp.imuAccY.toDouble()
        val az = msp.imuAccZ.toDouble() - 9.81
        val cy = cos(y); val sy = sin(y)
        val accE = cy * ax - sy * ay
        val accN = sy * ax + cy * ay
        val r = Math.toRadians(roll.toDouble())
        val p = Math.toRadians(pitch.toDouble())
        val tiltScale = cos(r) * cos(p)
        return Pair(accE * tiltScale, accN * tiltScale)
    }

    private fun takePhoto(index: Int) {
        scope.launch {
            try {
                val photoDir = File(missionDir, "photos")
                photoDir.mkdirs()
                val file = File(photoDir, "target_%03d.jpg".format(index))
                CameraHelper.capturePhoto(file)
                Log.i("AQL", "Photo: ${file.absolutePath}")
            } catch (e: Exception) {
                Log.e("AQL", "Photo failed: ${e.message}")
            }
        }
    }

    private fun updateNotif(text: String) {
        getSystemService(NotificationManager::class.java).notify(NOTIF_ID, buildNotif(text))
    }

    override fun onDestroy() {
        running = false
        closeTestLog()
        CameraHelper.release()
        scope.cancel()
        super.onDestroy()
    }
}