package com.droneai.control

class PID(
    var kp: Double, var ki: Double, var kd: Double,
    var outMin: Double = -200.0, var outMax: Double = 200.0,
    var iLimit: Double = 50.0
) {
    private var integral = 0.0
    private var prevError = 0.0
    private var prevTime = System.nanoTime()

    fun update(error: Double, dt: Double? = null): Double {
        val now = System.nanoTime()
        val actualDt = dt ?: ((now - prevTime) / 1e9).coerceAtLeast(0.001)
        prevTime = now
        val p = kp * error
        integral = (integral + error * actualDt).coerceIn(-iLimit, iLimit)
        val i = ki * integral
        val d = kd * (error - prevError) / actualDt
        prevError = error
        return (p + i + d).coerceIn(outMin, outMax)
    }

    fun reset() {
        integral = 0.0
        prevError = 0.0
        prevTime = System.nanoTime()
    }
}