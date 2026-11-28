package com.droneai.intelligence

import com.droneai.control.PID
import kotlin.math.*

// ═══ LAYER 1: PREDICTION ═══
class PredictorEngine {

    private val batteryHistory = ArrayDeque<Pair<Long, Float>>()

    fun addBatterySample(timeMs: Long, voltage: Float) {
        batteryHistory.addLast(timeMs to voltage)
        if (batteryHistory.size > 300) batteryHistory.removeFirst()
    }

    fun batteryDrainRate(): Float {
        if (batteryHistory.size < 50) return 0f
        val first = batteryHistory.first()
        val last = batteryHistory.last()
        val dt = (last.first - first.first) / 1000f
        if (dt < 1f) return 0f
        return (last.second - first.second) / dt
    }

    fun timeUntilVoltage(minV: Float, currentV: Float): Float {
        val rate = batteryDrainRate()
        if (rate >= 0) return Float.MAX_VALUE
        return (currentV - minV) / -rate
    }

    // رياح
    private var windVelN = 0.0
    private var windVelE = 0.0
    private var windConfidence = 0.0

    fun estimateWind(gpsVx: Double, gpsVy: Double,
                     targetVx: Double, targetVy: Double) {
        val alpha = 0.05
        windVelN = windVelN * (1 - alpha) + (targetVy - gpsVy) * alpha
        windVelE = windVelE * (1 - alpha) + (targetVx - gpsVx) * alpha
        windConfidence = min(windConfidence + 0.01, 1.0)
    }

    fun getWindCompensation(): Pair<Double, Double> =
        Pair(windVelN * windConfidence * 0.8, windVelE * windConfidence * 0.8)

    fun getWindSpeed(): Double = sqrt(windVelN.pow(2) + windVelE.pow(2))

    fun timeToHome(distM: Double, speedMs: Double): Float {
        if (speedMs < 0.5) return Float.MAX_VALUE
        return (distM / speedMs).toFloat() + 5f
    }

    data class RiskAssessment(
        val batteryRisk: Float, val windRisk: Float, val commRisk: Float,
        val overall: Float, val shouldRTH: Boolean, val reason: String
    )

    fun assessRisk(batteryV: Float, minV: Float,
                   homeDistM: Double, speedMs: Double,
                   windSpeedMs: Double, commQuality: Float): RiskAssessment {
        val timeAvail = timeUntilVoltage(minV, batteryV)
        val timeNeeded = timeToHome(homeDistM, speedMs)
        val batteryRisk = if (timeNeeded <= 0) 0f
        else min(1f, timeNeeded / timeAvail.coerceAtLeast(1f))
        val windRisk = min(1f, (windSpeedMs / 15.0).toFloat())
        val commRisk = 1f - commQuality
        val overall = batteryRisk * 0.6f + windRisk * 0.2f + commRisk * 0.2f
        val shouldRTH = batteryRisk > 0.7f || commRisk > 0.8f
        val reason = when {
            batteryRisk > 0.7f -> "بطارية: متاح %.0fث / مطلوب %.0fث".format(timeAvail, timeNeeded)
            commRisk > 0.8f -> "اتصال ضعيف"
            else -> "طبيعي"
        }
        return RiskAssessment(batteryRisk, windRisk, commRisk, overall, shouldRTH, reason)
    }

    fun update(dtSec: Double, gpsVx: Double, gpsVy: Double,
               targetVx: Double, targetVy: Double,
               batteryV: Float, timeMs: Long) {
        addBatterySample(timeMs, batteryV)
        estimateWind(gpsVx, gpsVy, targetVx, targetVy)
    }
}

// ═══ LAYER 3: ADAPTIVE TUNER ═══
class AdaptiveTuner {
    private var oscillationCount = 0
    private var lastSign = 0

    fun updatePID(error: Double) {
        val sign = if (error > 0) 1 else -1
        if (sign != lastSign && lastSign != 0) oscillationCount++
        lastSign = sign
    }

    fun tune(pid: PID, windSpeed: Double, gpsAccuracy: Double) {
        if (oscillationCount > 5) {
            pid.kp *= 0.95
            pid.kd *= 1.05
            oscillationCount = 0
        }
        if (windSpeed > 5.0) pid.kp *= 1.02
        if (gpsAccuracy > 5.0) pid.kp *= 0.98
        pid.kp = pid.kp.coerceIn(0.5, 15.0)
        pid.ki = pid.ki.coerceIn(0.0, 2.0)
        pid.kd = pid.kd.coerceIn(0.0, 3.0)
    }
}

// ═══ تعويض الرياح ═══
class WindCompensator {
    private var compN = 0.0
    private var compE = 0.0
    private var samples = 0

    fun update(targetN: Double, targetE: Double, actualN: Double, actualE: Double) {
        val alpha = 0.1
        compN = compN * (1 - alpha) + (targetN - actualN) * alpha
        compE = compE * (1 - alpha) + (targetE - actualE) * alpha
        samples++
    }

    fun apply(targetN: Double, targetE: Double): Pair<Double, Double> {
        if (samples < 20) return targetN to targetE
        return (targetN + compN * 0.7) to (targetE + compE * 0.7)
    }

    fun reset() { compN = 0.0; compE = 0.0; samples = 0 }
}

// ═══ السرعة التكيفية ═══
class SpeedPlanner {
    fun planSpeed(maxSpeed: Double, distToTarget: Double,
                  batteryV: Float, minV: Float,
                  windSpeed: Double, state: String): Double {
        var speed = maxSpeed
        if (distToTarget < 10.0) speed = min(speed, distToTarget * 0.4)
        val battRatio = ((batteryV - minV) / (25.2f - minV)).toDouble()
        if (battRatio < 0.3) speed *= 0.7
        if (battRatio < 0.15) speed *= 0.5
        if (windSpeed > 8.0) speed *= 0.8
        speed *= when (state) {
            "TAKEOFF", "CLIMB_TO_ALT" -> 0.0
            "CRUISE_TO_HOME" -> 1.15
            "CRUISE_TO_TARGET" -> 1.0
            else -> 0.0
        }
        return speed.coerceIn(0.0, maxSpeed * 1.2)
    }
}

// ═══ مراقبة الاتصال ═══
class CommunicationMonitor {
    private val receivedTimestamps = ArrayDeque<Long>()
    private var consecutiveMisses = 0
    private val expectedRateHz = 50.0

    fun onReceived(timeMs: Long) {
        receivedTimestamps.addLast(timeMs)
        if (receivedTimestamps.size > 100) receivedTimestamps.removeFirst()
        consecutiveMisses = 0
    }

    fun onMissed() { consecutiveMisses++ }

    fun quality(): Float {
        if (receivedTimestamps.size < 10) return 0f
        val expectedIntervalMs = 1000.0 / expectedRateHz
        val recent = receivedTimestamps.takeLast(20)
        if (recent.size < 2) return 0f
        val intervals = recent.zipWithNext { a, b -> (b - a).toDouble() }
        val avgInterval = intervals.average()
        val jitter = intervals.map { abs(it - avgInterval) }.average()
        val intervalScore = (expectedIntervalMs / avgInterval).coerceIn(0.0, 1.0)
        val jitterScore = (1.0 - jitter / expectedIntervalMs).coerceIn(0.0, 1.0)
        val missPenalty = (1.0 - consecutiveMisses / 20.0).coerceIn(0.0, 1.0)
        return (intervalScore * 0.5 + jitterScore * 0.3 + missPenalty * 0.2).toFloat()
    }

    fun isHealthy(): Boolean = quality() > 0.5f
    fun isCritical(): Boolean = quality() < 0.2f
}

// ═══ LAYER 2: DECISION ARBITER ═══
class MissionArbiter {
    enum class Priority { EMERGENCY, BATTERY_CRITICAL, COMM_LOST, RTH_REQUIRED, MISSION }

    data class Decision(val priority: Priority, val command: String, val reason: String)

    fun arbitrate(risk: PredictorEngine.RiskAssessment, commQuality: Float,
                  missionProgress: Double): Decision {
        if (risk.overall > 0.9f) return Decision(Priority.EMERGENCY, "LAND", "خطر حرج: ${risk.reason}")
        if (risk.batteryRisk > 0.8f) return Decision(Priority.BATTERY_CRITICAL, "RTH", "بطارية: ${risk.reason}")
        if (commQuality < 0.2f) return Decision(Priority.COMM_LOST, "RTH", "اتصال ضعيف %.0f%%".format(commQuality * 100))
        if (risk.shouldRTH) return Decision(Priority.RTH_REQUIRED, "RTH", risk.reason)
        return Decision(Priority.MISSION, "CONTINUE", "المهمة %.0f%%".format(missionProgress * 100))
    }
}

// ═══ تنعيم الأوامر ═══
class TrajectorySmoother {
    private var lastRoll = 1500.0
    private var lastPitch = 1500.0
    private var lastYaw = 1500.0
    private var lastThrottle = 1000.0

    private val maxRate = 50.0
    private val maxThrottleRate = 80.0

    fun smooth(roll: Int, pitch: Int, yaw: Int, throttle: Int): IntArray {
        lastRoll = approach(lastRoll, roll.toDouble(), maxRate)
        lastPitch = approach(lastPitch, pitch.toDouble(), maxRate)
        lastYaw = approach(lastYaw, yaw.toDouble(), maxRate)
        lastThrottle = approach(lastThrottle, throttle.toDouble(), maxThrottleRate)
        return intArrayOf(
            lastRoll.toInt().coerceIn(1000, 2000),
            lastPitch.toInt().coerceIn(1000, 2000),
            lastYaw.toInt().coerceIn(1000, 2000),
            lastThrottle.toInt().coerceIn(1000, 2000)
        )
    }

    private fun approach(current: Double, target: Double, maxDelta: Double): Double {
        val diff = target - current
        return if (abs(diff) <= maxDelta) target else current + sign(diff) * maxDelta
    }

    fun reset() {
        lastRoll = 1500.0; lastPitch = 1500.0
        lastYaw = 1500.0; lastThrottle = 1000.0
    }
}

// ═══ الفرملة التنبؤية ═══
class AnticipatoryBraking {
    var maxDecelMs2 = 4.0

    fun maxSafeSpeed(distToTargetM: Double): Double {
        if (distToTargetM <= 0) return 0.0
        return sqrt(2 * maxDecelMs2 * distToTargetM)
    }

    fun targetSpeed(desiredSpeed: Double, distToTargetM: Double, currentSpeedMs: Double): Double {
        val vMaxSafe = maxSafeSpeed(distToTargetM)
        if (desiredSpeed > vMaxSafe) {
            val diff = currentSpeedMs - vMaxSafe
            return (currentSpeedMs - diff * 0.5).coerceAtLeast(0.0)
        }
        return desiredSpeed
    }
}

// ═══ Look-Ahead Controller ═══
class LookAheadController {
    var lookAheadSec = 0.2
    var maxDecelMs2 = 4.0

    /** الإرجاع: (cmdVx, cmdVy) في الإطار المحلي x=شرق y=شمال */
    fun computeVelocityCommand(posE: Double, posN: Double,
                               velE: Double, velN: Double,
                               targetE: Double, targetN: Double,
                               desiredSpeed: Double): Pair<Double, Double> {
        val predE = posE + velE * lookAheadSec
        val predN = posN + velN * lookAheadSec
        val dE = targetE - predE
        val dN = targetN - predN
        val dist = sqrt(dE * dE + dN * dN)
        if (dist < 0.1) return 0.0 to 0.0
        val vMaxSafe = sqrt(2 * maxDecelMs2 * dist)
        val vTarget = min(desiredSpeed, vMaxSafe)
        return (vTarget * dE / dist) to (vTarget * dN / dist)
    }
}

// ═══ النواة الذكية ═══
class IntelligentCore {
    val predictor = PredictorEngine()
    val tuner = AdaptiveTuner()
    val wind = WindCompensator()
    val speedPlanner = SpeedPlanner()
    val commMonitor = CommunicationMonitor()
    val arbiter = MissionArbiter()
    val smoother = TrajectorySmoother()
    val braking = AnticipatoryBraking()
    val lookAhead = LookAheadController()

    var lastDecision: MissionArbiter.Decision? = null
    var lastRisk: PredictorEngine.RiskAssessment? = null
    var lastWindSpeed = 0.0
    var lastCommQuality = 1.0f

    fun tick(timeMs: Long, dt: Double,
             gpsVx: Double, gpsVy: Double,
             batteryV: Float, commReceived: Boolean,
             targetVx: Double, targetVy: Double,
             homeDistM: Double, maxSpeed: Double,
             minV: Float, missionProgress: Double,
             pidRoll: PID, pidPitch: PID) {
        predictor.update(dt, gpsVx, gpsVy, targetVx, targetVy, batteryV, timeMs)
        lastWindSpeed = predictor.getWindSpeed()
        if (commReceived) commMonitor.onReceived(timeMs) else commMonitor.onMissed()
        val commQuality = commMonitor.quality()
        lastCommQuality = commQuality
        wind.update(targetVx, targetVy, gpsVx, gpsVy)
        val risk = predictor.assessRisk(batteryV, minV, homeDistM, maxSpeed, lastWindSpeed, commQuality)
        lastRisk = risk
        lastDecision = arbiter.arbitrate(risk, commQuality, missionProgress)
        tuner.tune(pidRoll, lastWindSpeed, 3.0)
        tuner.tune(pidPitch, lastWindSpeed, 3.0)
    }

    fun shouldReturnHome(): Boolean =
        lastDecision?.command in listOf("RTH", "LAND")

    fun getReason(): String = lastDecision?.reason ?: "طبيعي"

    fun compensateWind(targetVx: Double, targetVy: Double): Pair<Double, Double> =
        wind.apply(targetVx, targetVy)
}
