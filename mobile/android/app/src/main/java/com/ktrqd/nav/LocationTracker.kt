package com.ktrqd.nav

import android.annotation.SuppressLint
import android.content.Context
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Bundle
import android.os.Looper
import com.google.android.gms.location.FusedLocationProviderClient
import com.google.android.gms.location.LocationCallback
import com.google.android.gms.location.LocationRequest
import com.google.android.gms.location.LocationResult
import com.google.android.gms.location.LocationServices
import com.google.android.gms.location.Priority

class LocationTracker(private val context: Context) {
    private val fusedClient: FusedLocationProviderClient =
        LocationServices.getFusedLocationProviderClient(context)
    private val locationManager: LocationManager =
        context.getSystemService(Context.LOCATION_SERVICE) as LocationManager

    private var fusedCallback: LocationCallback? = null
    private var gpsListener: LocationListener? = null
    private var lastDeliveredTimeMs: Long = 0L

    @SuppressLint("MissingPermission")
    fun start(onLocation: (Location) -> Unit) {
        stop()

        val deliver: (Location) -> Unit = { loc ->
            val ts = if (loc.time > 0L) loc.time else System.currentTimeMillis()
            if (ts >= lastDeliveredTimeMs) {
                lastDeliveredTimeMs = ts
                onLocation(loc)
            }
        }

        val request = LocationRequest.Builder(Priority.PRIORITY_HIGH_ACCURACY, 1000L)
            .setMinUpdateIntervalMillis(500L)
            .setMinUpdateDistanceMeters(0f)
            .build()

        val cb = object : LocationCallback() {
            override fun onLocationResult(result: LocationResult) {
                result.lastLocation?.let(deliver)
            }
        }
        fusedCallback = cb
        try {
            fusedClient.requestLocationUpdates(request, cb, Looper.getMainLooper())
            fusedClient.lastLocation.addOnSuccessListener { loc ->
                if (loc != null && (System.currentTimeMillis() - loc.time) < 10_000L) {
                    deliver(loc)
                }
            }
        } catch (_: SecurityException) {
        } catch (_: Exception) {
        }

        val listener = object : LocationListener {
            override fun onLocationChanged(location: Location) {
                deliver(location)
            }

            @Deprecated("Deprecated in API 29")
            override fun onStatusChanged(provider: String?, status: Int, extras: Bundle?) {}
        }
        gpsListener = listener
        try {
            if (locationManager.isProviderEnabled(LocationManager.GPS_PROVIDER)) {
                locationManager.requestLocationUpdates(
                    LocationManager.GPS_PROVIDER,
                    1000L,
                    0f,
                    listener,
                    Looper.getMainLooper()
                )
            }
        } catch (_: SecurityException) {
        } catch (_: Exception) {
        }
    }

    fun stop() {
        fusedCallback?.let {
            try {
                fusedClient.removeLocationUpdates(it)
            } catch (_: Exception) {
            }
        }
        fusedCallback = null

        gpsListener?.let {
            try {
                locationManager.removeUpdates(it)
            } catch (_: Exception) {
            }
        }
        gpsListener = null
    }
}
