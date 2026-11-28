package com.droneai.sensors

import android.annotation.SuppressLint
import android.content.Context
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Build
import android.os.Bundle
import android.os.Looper
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow

data class GpsFix(
    val lat: Double, val lon: Double, val altM: Double,
    val speedMs: Float, val courseDeg: Float,
    val accuracyM: Float, val sats: Int, val timeMs: Long
)

class GpsProvider(private val context: Context) : LocationListener {

    private val _fix = MutableStateFlow<GpsFix?>(null)
    val fix: StateFlow<GpsFix?> = _fix

    private val lm = context.getSystemService(Context.LOCATION_SERVICE) as LocationManager

    @SuppressLint("MissingPermission")
    fun start() {
        val minTimeMs = 100L // 10 Hz
        for (p in listOf(LocationManager.GPS_PROVIDER, LocationManager.NETWORK_PROVIDER)) {
            try {
                lm.requestLocationUpdates(p, minTimeMs, 0f, this, Looper.getMainLooper())
            } catch (_: Exception) {}
        }
        try {
            val last = lm.getLastKnownLocation(LocationManager.GPS_PROVIDER)
            if (last != null) onLocationChanged(last)
        } catch (_: Exception) {}
    }

    fun stop() {
        try { lm.removeUpdates(this) } catch (_: Exception) {}
    }

    override fun onLocationChanged(location: Location) {
        val sats = location.extras?.getInt("satellites") ?: 0
        _fix.value = GpsFix(
            lat = location.latitude,
            lon = location.longitude,
            altM = if (location.hasAltitude()) location.altitude else 0.0,
            speedMs = if (location.hasSpeed()) location.speed else 0f,
            courseDeg = if (location.hasBearing()) location.bearing else 0f,
            accuracyM = if (location.hasAccuracy()) location.accuracy else 99f,
            sats = sats,
            timeMs = location.time
        )
    }

    override fun onProviderEnabled(p: String) {}
    override fun onProviderDisabled(p: String) {}
}