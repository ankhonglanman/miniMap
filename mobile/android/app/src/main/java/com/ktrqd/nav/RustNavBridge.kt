package com.ktrqd.nav

import org.json.JSONArray
import org.json.JSONObject

data class GraphStats(
    val nodes: Int,
    val edges: Int,
    val pois: Int,
    val streets: Int
)

data class PoiItem(
    val id: String,
    val name: String,
    val shortName: String,
    val category: String,
    val categoryVi: String,
    val lat: Double,
    val lon: Double
)

data class RouteResponse(
    val found: Boolean,
    val algorithm: String,
    val weight: String,
    val roadDistanceM: Double,
    val roadDurationS: Double,
    val expandedNodes: Int,
    val runtimeUs: Double,
    val nodeCount: Int,
    val coordinates: List<Pair<Double, Double>>, // (lon, lat)
    val geoJson: String
)

data class NavUpdate(
    val snappedLat: Double,
    val snappedLon: Double,
    val snappedBearingDeg: Float,
    val remainingDistanceM: Int,
    val remainingDurationS: Int,
    val distanceToNextTurnM: Int,
    val nextInstruction: String,
    val isOffRoute: Boolean,
    val rerouted: Boolean,
    val routeRevision: Int,
    val arrived: Boolean,
    val computeUs: Double
)

object RustNavBridge {
    init {
        System.loadLibrary("nav_android")
    }

    @JvmStatic
    external fun nativeLoadBytes(data: ByteArray): Long

    @JvmStatic
    external fun nativeGetStats(handle: Long): String?

    @JvmStatic
    external fun nativeGetAllPois(handle: Long): String?

    @JvmStatic
    external fun nativeSearchPois(handle: Long, query: String, limit: Int): String?

    @JvmStatic
    external fun nativeRoutePois(
        handle: Long,
        startId: String,
        goalId: String,
        weightCode: Int,
        algoCode: Int
    ): String?

    @JvmStatic
    external fun nativeCreateSession(handle: Long, goalId: String, weightCode: Int): Long

    @JvmStatic
    external fun nativePushGps(
        session: Long,
        lat: Double,
        lon: Double,
        accuracyM: Float,
        speedMps: Float,
        bearingDeg: Float,
        timestampMs: Long
    ): String?

    @JvmStatic
    external fun nativeGetRouteGeoJson(session: Long): String?

    @JvmStatic
    external fun nativeFreeSession(session: Long)

    @JvmStatic
    external fun nativeFreeEngine(handle: Long)

    fun parseStats(handle: Long): GraphStats? {
        val raw = nativeGetStats(handle) ?: return null
        val obj = JSONObject(raw)
        return GraphStats(
            nodes = obj.getInt("nodes"),
            edges = obj.getInt("edges"),
            pois = obj.getInt("pois"),
            streets = obj.getInt("streets")
        )
    }

    fun searchPois(handle: Long, query: String, limit: Int = 12): List<PoiItem> {
        val raw = nativeSearchPois(handle, query, limit) ?: return emptyList()
        val arr = JSONArray(raw)
        val out = ArrayList<PoiItem>(arr.length())
        for (i in 0 until arr.length()) {
            val obj = arr.getJSONObject(i)
            out.add(
                PoiItem(
                    id = obj.getString("id"),
                    name = obj.getString("name"),
                    shortName = obj.getString("short_name"),
                    category = obj.getString("category"),
                    categoryVi = obj.getString("category_vi"),
                    lat = obj.getDouble("lat"),
                    lon = obj.getDouble("lon")
                )
            )
        }
        return out
    }

    fun routePois(
        handle: Long,
        startId: String,
        goalId: String,
        weightCode: Int,
        algoCode: Int
    ): RouteResponse? {
        val raw = nativeRoutePois(handle, startId, goalId, weightCode, algoCode) ?: return null
        val obj = JSONObject(raw)
        val coordsArr = obj.getJSONArray("coordinates")
        val coords = ArrayList<Pair<Double, Double>>(coordsArr.length())
        for (i in 0 until coordsArr.length()) {
            val pair = coordsArr.getJSONArray(i)
            coords.add(pair.getDouble(0) to pair.getDouble(1))
        }
        val geoJson = buildRouteGeoJson(coordsArr)
        return RouteResponse(
            found = obj.getBoolean("found"),
            algorithm = obj.getString("algorithm"),
            weight = obj.getString("weight"),
            roadDistanceM = obj.getDouble("road_distance_m"),
            roadDurationS = obj.getDouble("road_duration_s"),
            expandedNodes = obj.getInt("expanded_nodes"),
            runtimeUs = obj.getDouble("runtime_us"),
            nodeCount = obj.getInt("node_count"),
            coordinates = coords,
            geoJson = geoJson
        )
    }

    fun pushGps(
        session: Long,
        lat: Double,
        lon: Double,
        accuracyM: Float,
        speedMps: Float,
        bearingDeg: Float,
        timestampMs: Long
    ): NavUpdate? {
        val raw = nativePushGps(
            session,
            lat,
            lon,
            accuracyM,
            speedMps,
            bearingDeg,
            timestampMs
        ) ?: return null
        val obj = JSONObject(raw)
        return NavUpdate(
            snappedLat = obj.getDouble("snapped_lat"),
            snappedLon = obj.getDouble("snapped_lon"),
            snappedBearingDeg = obj.getDouble("snapped_bearing_deg").toFloat(),
            remainingDistanceM = obj.getInt("remaining_distance_m"),
            remainingDurationS = obj.getInt("remaining_duration_s"),
            distanceToNextTurnM = obj.getInt("distance_to_next_turn_m"),
            nextInstruction = obj.getString("next_instruction"),
            isOffRoute = obj.getBoolean("is_off_route"),
            rerouted = obj.getBoolean("rerouted"),
            routeRevision = obj.getInt("route_revision"),
            arrived = obj.getBoolean("arrived"),
            computeUs = obj.getDouble("compute_us")
        )
    }

    private fun buildRouteGeoJson(coordsArr: JSONArray): String {
        val feature = JSONObject().apply {
            put("type", "Feature")
            put(
                "geometry",
                JSONObject().apply {
                    put("type", "LineString")
                    put("coordinates", coordsArr)
                }
            )
            put("properties", JSONObject())
        }
        return JSONObject().apply {
            put("type", "FeatureCollection")
            put("features", JSONArray().put(feature))
        }.toString()
    }
}
