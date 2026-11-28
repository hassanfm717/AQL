package com.droneai.fusion

/** Kalman مبسّط 6D: [x, y, z, vx, vy, vz] — GPS + Barometer للتصحيح */
class KalmanFilter {

    private val state = DoubleArray(6)
    private val P = DoubleArray(6) { 100.0 }

    private val qPos = 0.1
    private val qVel = 0.5
    private val rGps = 25.0
    private val rBaro = 4.0

    fun predict(accWorld: DoubleArray, dt: Double) {
        state[0] += state[3] * dt + 0.5 * accWorld[0] * dt * dt
        state[1] += state[4] * dt + 0.5 * accWorld[1] * dt * dt
        state[2] += state[5] * dt + 0.5 * accWorld[2] * dt * dt
        state[3] += accWorld[0] * dt
        state[4] += accWorld[1] * dt
        state[5] += accWorld[2] * dt
        for (i in 0 until 6) P[i] += if (i < 3) qPos * dt else qVel * dt
    }

    fun updateGps(gpsX: Double, gpsY: Double) {
        updateAxis(0, gpsX, rGps)
        updateAxis(1, gpsY, rGps)
    }

    fun updateBaro(baroZ: Double) = updateAxis(2, baroZ, rBaro)

    private fun updateAxis(idx: Int, measurement: Double, r: Double) {
        val k = P[idx] / (P[idx] + r)
        state[idx] += k * (measurement - state[idx])
        P[idx] *= (1 - k)
    }

    fun getPosition(): DoubleArray = doubleArrayOf(state[0], state[1], state[2])
    fun getVelocity(): DoubleArray = doubleArrayOf(state[3], state[4], state[5])

    fun reset() {
        for (i in 0 until 6) { state[i] = 0.0; P[i] = 100.0 }
    }
}