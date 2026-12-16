package com.ktrqd.nav

import android.graphics.Color
import android.os.Bundle
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalLifecycleOwner
import androidx.compose.ui.viewinterop.AndroidView
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext
import org.json.JSONArray
import org.json.JSONObject
import org.maplibre.android.MapLibre
import org.maplibre.android.camera.CameraPosition
import org.maplibre.android.camera.CameraUpdateFactory
import org.maplibre.android.geometry.LatLng
import org.maplibre.android.geometry.LatLngBounds
import org.maplibre.android.maps.MapLibreMap
import org.maplibre.android.maps.MapView
import org.maplibre.android.maps.Style
import org.maplibre.android.style.expressions.Expression
import org.maplibre.android.style.layers.CircleLayer
import org.maplibre.android.style.layers.LineLayer
import org.maplibre.android.style.layers.Property
import org.maplibre.android.style.layers.PropertyFactory
import org.maplibre.android.style.layers.SymbolLayer
import org.maplibre.android.style.sources.GeoJsonSource

private const val SRC_POIS = "pois-source"
private const val SRC_ROUTE = "route-source"
private const val SRC_ENDPOINTS = "endpoints-source"
private const val SRC_GPS = "gps-source"
private const val EMPTY_FC = """{"type":"FeatureCollection","features":[]}"""

@Composable
fun MapLibreView(
    modifier: Modifier = Modifier,
    allPoisGeoJson: String,
    activeRouteGeoJson: String,
    startPoi: PoiItem?,
    goalPoi: PoiItem?,
    navUpdate: NavUpdate?,
    isNavigating: Boolean,
    followGps: Boolean,
    cameraFitBounds: List<Pair<Double, Double>>,
    cameraFitTick: Int,
) {
    val context = LocalContext.current
    val lifecycleOwner = LocalLifecycleOwner.current

    remember {
        MapLibre.getInstance(context)
    }

    val mapView = remember {
        MapView(context).apply {
            onCreate(Bundle())
        }
    }

    var mapRef by remember { mutableStateOf<MapLibreMap?>(null) }
    var styleLoaded by remember { mutableStateOf(false) }
    var localStyleUri by remember { mutableStateOf<String?>(null) }

    LaunchedEffect(Unit) {
        localStyleUri = withContext(Dispatchers.IO) {
            OfflineMapInstaller.ensureInstalled(context)
        }
    }

    LaunchedEffect(mapRef, localStyleUri) {
        val map = mapRef ?: return@LaunchedEffect
        val uri = localStyleUri ?: return@LaunchedEffect
        if (styleLoaded) return@LaunchedEffect
        map.setStyle(Style.Builder().fromUri(uri)) { style ->
            setupMapLayers(style)
            styleLoaded = true
        }
    }

    DisposableEffect(lifecycleOwner, mapView) {
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_START -> mapView.onStart()
                Lifecycle.Event.ON_RESUME -> mapView.onResume()
                Lifecycle.Event.ON_PAUSE -> mapView.onPause()
                Lifecycle.Event.ON_STOP -> mapView.onStop()
                Lifecycle.Event.ON_DESTROY -> mapView.onDestroy()
                else -> Unit
            }
        }
        lifecycleOwner.lifecycle.addObserver(observer)
        onDispose {
            lifecycleOwner.lifecycle.removeObserver(observer)
            mapView.onDestroy()
        }
    }

    LaunchedEffect(styleLoaded, allPoisGeoJson) {
        val style = mapRef?.style ?: return@LaunchedEffect
        if (!styleLoaded || allPoisGeoJson.isEmpty()) return@LaunchedEffect
        style.getSourceAs<GeoJsonSource>(SRC_POIS)?.setGeoJson(allPoisGeoJson)
    }

    LaunchedEffect(styleLoaded, activeRouteGeoJson) {
        val style = mapRef?.style ?: return@LaunchedEffect
        if (!styleLoaded) return@LaunchedEffect
        val data = activeRouteGeoJson.ifEmpty { EMPTY_FC }
        style.getSourceAs<GeoJsonSource>(SRC_ROUTE)?.setGeoJson(data)
    }

    LaunchedEffect(styleLoaded, startPoi, goalPoi, isNavigating) {
        val style = mapRef?.style ?: return@LaunchedEffect
        if (!styleLoaded) return@LaunchedEffect
        val epJson = buildEndpointsGeoJson(if (isNavigating) null else startPoi, goalPoi)
        style.getSourceAs<GeoJsonSource>(SRC_ENDPOINTS)?.setGeoJson(epJson)
    }

    LaunchedEffect(styleLoaded, navUpdate, isNavigating, followGps) {
        val map = mapRef ?: return@LaunchedEffect
        val style = map.style ?: return@LaunchedEffect
        if (!styleLoaded) return@LaunchedEffect

        if (isNavigating && navUpdate != null) {
            style.getSourceAs<GeoJsonSource>(SRC_GPS)?.setGeoJson(
                buildPointGeoJson(navUpdate.snappedLat, navUpdate.snappedLon)
            )
            if (followGps) {
                map.animateCamera(
                    CameraUpdateFactory.newCameraPosition(
                        CameraPosition.Builder()
                            .target(LatLng(navUpdate.snappedLat, navUpdate.snappedLon))
                            .zoom(16.2)
                            .build()
                    ),
                    450
                )
            }
        } else {
            style.getSourceAs<GeoJsonSource>(SRC_GPS)?.setGeoJson(EMPTY_FC)
        }
    }

    LaunchedEffect(styleLoaded, cameraFitTick) {
        val map = mapRef ?: return@LaunchedEffect
        if (!styleLoaded || isNavigating || cameraFitBounds.size < 2) return@LaunchedEffect

        val builder = LatLngBounds.Builder()
        for ((lon, lat) in cameraFitBounds) {
            builder.include(LatLng(lat, lon))
        }
        try {
            val density = context.resources.displayMetrics.density
            val hPad = (48 * density).toInt()
            val topPad = (230 * density).toInt()
            val bottomPad = (270 * density).toInt()
            map.animateCamera(
                CameraUpdateFactory.newLatLngBounds(
                    builder.build(),
                    hPad,
                    topPad,
                    hPad,
                    bottomPad
                ),
                600
            )
        } catch (_: Exception) {
        }
    }

    AndroidView(
        modifier = modifier,
        factory = {
            mapView.getMapAsync { map ->
                map.setMinZoomPreference(10.5)
                map.uiSettings.isCompassEnabled = true
                map.uiSettings.isLogoEnabled = false
                map.uiSettings.isAttributionEnabled = false
                map.cameraPosition = CameraPosition.Builder()
                    .target(LatLng(10.879, 106.794))
                    .zoom(13.4)
                    .build()
                mapRef = map
            }
            mapView
        }
    )
}

private fun setupMapLayers(style: Style) {
    if (style.getSource(SRC_ROUTE) == null) {
        style.addSource(GeoJsonSource(SRC_ROUTE, EMPTY_FC))
    }
    if (style.getSource(SRC_POIS) == null) {
        style.addSource(GeoJsonSource(SRC_POIS, EMPTY_FC))
    }
    if (style.getSource(SRC_GPS) == null) {
        style.addSource(GeoJsonSource(SRC_GPS, EMPTY_FC))
    }
    if (style.getSource(SRC_ENDPOINTS) == null) {
        style.addSource(GeoJsonSource(SRC_ENDPOINTS, EMPTY_FC))
    }

    if (style.getLayer("route-casing") == null) {
        style.addLayer(
            LineLayer("route-casing", SRC_ROUTE).withProperties(
                PropertyFactory.lineColor(Color.parseColor("#1E3A8A")),
                PropertyFactory.lineWidth(8.5f),
                PropertyFactory.lineCap(Property.LINE_CAP_ROUND),
                PropertyFactory.lineJoin(Property.LINE_JOIN_ROUND)
            )
        )
    }

    if (style.getLayer("route-line") == null) {
        style.addLayer(
            LineLayer("route-line", SRC_ROUTE).withProperties(
                PropertyFactory.lineColor(Color.parseColor("#3B82F6")),
                PropertyFactory.lineWidth(5.0f),
                PropertyFactory.lineCap(Property.LINE_CAP_ROUND),
                PropertyFactory.lineJoin(Property.LINE_JOIN_ROUND)
            )
        )
    }

    if (style.getLayer("pois-circle") == null) {
        val colorExpr = Expression.match(
            Expression.get("category"),
            Expression.color(Color.parseColor("#16A34A")),
            Expression.stop("member_university", Expression.color(Color.parseColor("#2563EB"))),
            Expression.stop("nearby_university", Expression.color(Color.parseColor("#0284C7"))),
            Expression.stop("dormitory", Expression.color(Color.parseColor("#7C3AED"))),
            Expression.stop("residence", Expression.color(Color.parseColor("#EF4444"))),
            Expression.stop("cafe", Expression.color(Color.parseColor("#D97706"))),
            Expression.stop("food_and_dining", Expression.color(Color.parseColor("#EA580C"))),
            Expression.stop("transit", Expression.color(Color.parseColor("#0D9488"))),
            Expression.stop("hospital", Expression.color(Color.parseColor("#DC2626")))
        )
        style.addLayer(
            CircleLayer("pois-circle", SRC_POIS).withProperties(
                PropertyFactory.circleRadius(6.0f),
                PropertyFactory.circleColor(colorExpr),
                PropertyFactory.circleStrokeColor(Color.WHITE),
                PropertyFactory.circleStrokeWidth(1.5f)
            )
        )
    }

    if (style.getLayer("pois-label") == null) {
        style.addLayer(
            SymbolLayer("pois-label", SRC_POIS).withProperties(
                PropertyFactory.textField(Expression.get("short_name")),
                PropertyFactory.textFont(arrayOf("Noto Sans Regular")),
                PropertyFactory.textSize(10.5f),
                PropertyFactory.textOffset(arrayOf(0f, 1.3f)),
                PropertyFactory.textColor(Color.parseColor("#0F172A")),
                PropertyFactory.textHaloColor(Color.WHITE),
                PropertyFactory.textHaloWidth(1.5f),
                PropertyFactory.textAllowOverlap(false)
            ).apply {
                minZoom = 12.8f
            }
        )
    }

    if (style.getLayer("endpoints-circle") == null) {
        val epColor = Expression.match(
            Expression.get("role"),
            Expression.color(Color.parseColor("#DC2626")),
            Expression.stop("start", Expression.color(Color.parseColor("#16A34A"))),
            Expression.stop("goal", Expression.color(Color.parseColor("#DC2626")))
        )
        style.addLayer(
            CircleLayer("endpoints-circle", SRC_ENDPOINTS).withProperties(
                PropertyFactory.circleRadius(9.5f),
                PropertyFactory.circleColor(epColor),
                PropertyFactory.circleStrokeColor(Color.WHITE),
                PropertyFactory.circleStrokeWidth(2.8f)
            )
        )
    }

    if (style.getLayer("endpoints-label") == null) {
        style.addLayer(
            SymbolLayer("endpoints-label", SRC_ENDPOINTS).withProperties(
                PropertyFactory.textField(Expression.get("label")),
                PropertyFactory.textFont(arrayOf("Noto Sans Bold")),
                PropertyFactory.textSize(12.0f),
                PropertyFactory.textOffset(arrayOf(0f, -1.6f)),
                PropertyFactory.textColor(Color.parseColor("#0F172A")),
                PropertyFactory.textHaloColor(Color.WHITE),
                PropertyFactory.textHaloWidth(2.0f),
                PropertyFactory.textAllowOverlap(true)
            )
        )
    }

    if (style.getLayer("gps-halo") == null) {
        style.addLayer(
            CircleLayer("gps-halo", SRC_GPS).withProperties(
                PropertyFactory.circleRadius(15f),
                PropertyFactory.circleColor(Color.parseColor("#3B82F6")),
                PropertyFactory.circleOpacity(0.28f)
            )
        )
    }

    if (style.getLayer("gps-dot") == null) {
        style.addLayer(
            CircleLayer("gps-dot", SRC_GPS).withProperties(
                PropertyFactory.circleRadius(7.5f),
                PropertyFactory.circleColor(Color.parseColor("#2563EB")),
                PropertyFactory.circleStrokeColor(Color.WHITE),
                PropertyFactory.circleStrokeWidth(2.6f)
            )
        )
    }
}

private fun buildPointGeoJson(lat: Double, lon: Double): String {
    val pt = JSONObject().apply {
        put("type", "Point")
        put("coordinates", JSONArray().put(lon).put(lat))
    }
    val feat = JSONObject().apply {
        put("type", "Feature")
        put("geometry", pt)
        put("properties", JSONObject())
    }
    return JSONObject().apply {
        put("type", "FeatureCollection")
        put("features", JSONArray().put(feat))
    }.toString()
}

private fun buildEndpointsGeoJson(startPoi: PoiItem?, goalPoi: PoiItem?): String {
    val features = JSONArray()
    startPoi?.let {
        features.put(JSONObject().apply {
            put("type", "Feature")
            put("geometry", JSONObject().apply {
                put("type", "Point")
                put("coordinates", JSONArray().put(it.lon).put(it.lat))
            })
            put("properties", JSONObject().apply {
                put("role", "start")
                put("label", "Từ: ${it.shortName}")
            })
        })
    }
    goalPoi?.let {
        features.put(JSONObject().apply {
            put("type", "Feature")
            put("geometry", JSONObject().apply {
                put("type", "Point")
                put("coordinates", JSONArray().put(it.lon).put(it.lat))
            })
            put("properties", JSONObject().apply {
                put("role", "goal")
                put("label", "Đến: ${it.shortName}")
            })
        })
    }
    return JSONObject().apply {
        put("type", "FeatureCollection")
        put("features", features)
    }.toString()
}
