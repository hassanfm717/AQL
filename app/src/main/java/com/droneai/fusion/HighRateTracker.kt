package com.droneai.fusion

import kotlin.math.*

/** تتبع عالي التردد (IMU + GPS) — الإطار المحلي: x=شرق, y=شمال, z=أعلى (متر) */
class HighRateTracker {

    var refLat = 0.0
    var refLon = 0.0
    private var initialized = false

    private var posE = 0.0; private var posN = 0.0
    private var velE = 0.0; private var velN = 0.0

    private var gpsVe = 0.0; private var gpsVn = 0.0
    private var gpsTimeMs = 0L

    private var accE = 0.0; private var accN = 0.0
    private var lastImuMs = 0L

    fun onGpsFix(lat: Double, lon: Double, altM: Double,
                 velN: Double, velE: Double, timeMs: Long) {
        if (!initialized) {
            refLat = lat; refLon = lon
            initialized = true
        }
        val (e, n) = latLonToLocal(lat, lon, refLat, refLon)
        posE = e; posN = n
        gpsVn = velN; gpsVe = velE
        gpsTimeMs = timeMs
    }

    fun onImu(accWorldE: Double, accWorldN: Double, timeMs: Long) {
        if (!initialized) return
        val dt = if (lastImuMs == 0L) 0.0 else (timeMs - lastImuMs) / 1000.0
        lastImuMs = timeMs
        if (dt <= 0.0 || dt > 0.5) return
        accE = accWorldE; accN = accWorldN
        velE += accE * dt
        velN += accN * dt
        posE += velE * dt + 0.5 * accE * dt * dt
        posN += velN * dt + 0.5 * accN * dt * dt
        // سحب نحو GPS velocity إذا طال الزمن بلا fix (تصحيح drift)
        val sinceGps = (timeMs - gpsTimeMs) / 1000.0
        if (sinceGps > 0.5) {
            val k = (sinceGps / 2.0).coerceIn(0.0, 0.3)
            velE = velE * (1 - k) + gpsVe * k
            velN = velN * (1 - k) + gpsVn * k
        }
    }

    fun getState(): DoubleArray = doubleArrayOf(posE, posN, velE, velN)

    fun distanceTo(targetLat: Double, targetLon: Double): Double {
        if (!initialized) return 0.0
        val (tE, tN) = latLonToLocal(targetLat, targetLon, refLat, refLon)
        val dE = tE - posE
        val dN = tN - posN
        return sqrt(dE * dE + dN * dN)
    }

    fun reset() {
        initialized = false
        posE = 0.0; posN = 0.0; velE = 0.0; velN = 0.0
        lastImuMs = 0L
    }

    companion object {
        fun latLonToLocal(lat: Double, lon: Double,
                          refLat: Double, refLon: Double): Pair<Double, Double> {
            val mPerDegLat = 111320.0
            val mPerDegLon = 111320.0 * cos(refLat * PI / 180.0)
            return Pair((lon - refLon) * mPerDegLon, (lat - refLat) * mPerDegLat)
        }
    }
}