package com.ktrqd.nav

import android.content.Context
import android.location.Location
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

data class NavUiState(
    val isLoading: Boolean = true,
    val errorMsg: String? = null,
    val stats: GraphStats? = null,
    val allPoisGeoJson: String = "",
    val quickPois: List<PoiItem> = emptyList(),
    val searchQuery: String = "",
    val searchResults: List<PoiItem> = emptyList(),
    val isSearchActive: Boolean = false,
    val selectingStart: Boolean = false,
    val startPoi: PoiItem? = null,
    val goalPoi: PoiItem? = null,
    val weightCode: Int = 0, // 0 = road_distance_m, 1 = road_duration_s
    val algoCode: Int = 2,   // 2 = Bidirectional A*, 1 = A*, 0 = Dijkstra
    val previewRoute: RouteResponse? = null,
    val activeRouteGeoJson: String = "",
    val cameraFitBounds: List<Pair<Double, Double>> = emptyList(),
    val cameraFitTick: Int = 0,
    val isNavigating: Boolean = false,
    val isSimulating: Boolean = false,
    val followGps: Boolean = true,
    val navUpdate: NavUpdate? = null,
    val rerouteCount: Int = 0,
    val hasLocationPermission: Boolean = false,
)

class NavController(context: Context) {
    private val appContext = context.applicationContext
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Default)
    private val locationTracker = LocationTracker(appContext)

    private val _state = MutableStateFlow(NavUiState())
    val state: StateFlow<NavUiState> = _state.asStateFlow()

    @Volatile
    private var engineHandle: Long = 0L

    @Volatile
    private var sessionHandle: Long = 0L

    private var simJob: Job? = null
    private var lastRouteRevision: Int = 0

    private val quickIds = listOf(
        "uit",
        "hcmut_cs2",
        "ktx_khu_a",
        "ktx_khu_b",
        "ho_da_01",
        "go_di_an",
        "ga_metro_dhqg",
        "cho_dong_hoa"
    )

    init {
        loadEngine()
    }

    fun setLocationPermission(granted: Boolean) {
        _state.update { it.copy(hasLocationPermission = granted) }
    }

    private fun loadEngine() {
        scope.launch(Dispatchers.IO) {
            try {
                val bytes = appContext.assets.open("lang_dai_hoc_roads.navbin").use { it.readBytes() }
                val handle = RustNavBridge.nativeLoadBytes(bytes)
                if (handle == 0L) {
                    _state.update {
                        it.copy(isLoading = false, errorMsg = "Không nạp được dữ liệu đồ thị Rust (.navbin)")
                    }
                    return@launch
                }
                engineHandle = handle
                val stats = RustNavBridge.parseStats(handle)
                val allPoisJson = RustNavBridge.nativeGetAllPois(handle) ?: ""
                val allPois = RustNavBridge.searchPois(handle, "", 60)
                val quick = quickIds.mapNotNull { id -> allPois.find { it.id == id } }
                val defaultStart = allPois.find { it.id == "phuc_dat_tower" } ?: allPois.firstOrNull()
                val defaultGoal = allPois.find { it.id == "uit" } ?: allPois.getOrNull(1)

                _state.update {
                    it.copy(
                        isLoading = false,
                        stats = stats,
                        allPoisGeoJson = allPoisJson,
                        quickPois = quick,
                        searchResults = allPois.take(10),
                        startPoi = defaultStart,
                        goalPoi = defaultGoal
                    )
                }
                recomputePreviewRoute()
            } catch (t: Throwable) {
                _state.update {
                    it.copy(isLoading = false, errorMsg = "Lỗi khởi tạo: ${t.message}")
                }
            }
        }
    }

    fun onSearchQueryChange(query: String) {
        _state.update { it.copy(searchQuery = query, isSearchActive = true) }
        val handle = engineHandle
        if (handle == 0L) return
        scope.launch {
            val hits = RustNavBridge.searchPois(handle, query, 15)
            _state.update { it.copy(searchResults = hits) }
        }
    }

    fun setSearchActive(active: Boolean, selectingStart: Boolean = false) {
        _state.update { it.copy(isSearchActive = active, selectingStart = selectingStart) }
    }

    fun selectPoiFromSearch(poi: PoiItem) {
        if (_state.value.selectingStart) {
            _state.update {
                it.copy(
                    startPoi = poi,
                    searchQuery = "",
                    isSearchActive = false,
                    selectingStart = false
                )
            }
            recomputePreviewRoute()
        } else {
            selectGoal(poi)
        }
    }

    fun selectGoal(poi: PoiItem) {
        _state.update {
            it.copy(
                goalPoi = poi,
                searchQuery = "",
                isSearchActive = false
            )
        }
        if (_state.value.isNavigating) {
            val wasSim = _state.value.isSimulating
            stopNavigation()
            if (wasSim) startDemoSimulation() else startLiveNavigation()
        } else {
            recomputePreviewRoute()
        }
    }

    fun swapStartAndGoal() {
        val st = _state.value
        val s = st.startPoi ?: return
        val g = st.goalPoi ?: return
        _state.update { it.copy(startPoi = g, goalPoi = s) }
        recomputePreviewRoute()
    }

    fun setWeightCode(code: Int) {
        _state.update { it.copy(weightCode = code) }
        if (_state.value.isNavigating) {
            val wasSim = _state.value.isSimulating
            stopNavigation()
            if (wasSim) startDemoSimulation() else startLiveNavigation()
        } else {
            recomputePreviewRoute()
        }
    }

    fun setAlgoCode(code: Int) {
        _state.update { it.copy(algoCode = code) }
        recomputePreviewRoute()
    }

    fun setFollowGps(follow: Boolean) {
        _state.update { it.copy(followGps = follow) }
    }

    fun triggerFitPreviewBounds() {
        val route = _state.value.previewRoute ?: return
        _state.update {
            it.copy(
                cameraFitBounds = route.coordinates,
                cameraFitTick = it.cameraFitTick + 1
            )
        }
    }

    private fun recomputePreviewRoute() {
        val handle = engineHandle
        val st = _state.value
        val start = st.startPoi ?: return
        val goal = st.goalPoi ?: return
        if (handle == 0L) return

        scope.launch {
            val route = RustNavBridge.routePois(
                handle = handle,
                startId = start.id,
                goalId = goal.id,
                weightCode = st.weightCode,
                algoCode = st.algoCode
            )
            if (route != null && route.found) {
                _state.update {
                    it.copy(
                        previewRoute = route,
                        activeRouteGeoJson = route.geoJson,
                        cameraFitBounds = route.coordinates,
                        cameraFitTick = it.cameraFitTick + 1
                    )
                }
            }
        }
    }

    fun startLiveNavigation() {
        val handle = engineHandle
        val st = _state.value
        val goal = st.goalPoi ?: return
        if (handle == 0L) return

        stopNavigationInternal()
        val sess = RustNavBridge.nativeCreateSession(handle, goal.id, st.weightCode)
        if (sess == 0L) return

        sessionHandle = sess
        lastRouteRevision = 0
        _state.update {
            it.copy(
                isNavigating = true,
                isSimulating = false,
                followGps = true,
                rerouteCount = 0,
                navUpdate = null
            )
        }

        locationTracker.start { loc ->
            handleIncomingLocation(loc)
        }
    }

    private fun handleIncomingLocation(loc: Location) {
        val sess = sessionHandle
        if (sess == 0L) return
        val bearing = if (loc.hasBearing()) loc.bearing else -1f
        val speed = if (loc.hasSpeed()) loc.speed else 5f
        val acc = if (loc.hasAccuracy()) loc.accuracy else 8f
        val ts = if (loc.time > 0L) loc.time else System.currentTimeMillis()

        scope.launch {
            val activeSess = sessionHandle
            if (activeSess != sess || activeSess == 0L) return@launch
            val upd = RustNavBridge.pushGps(
                session = activeSess,
                lat = loc.latitude,
                lon = loc.longitude,
                accuracyM = acc,
                speedMps = speed,
                bearingDeg = bearing,
                timestampMs = ts
            ) ?: return@launch

            applyNavUpdate(activeSess, upd)
        }
    }

    fun startDemoSimulation() {
        val handle = engineHandle
        val st = _state.value
        val goal = st.goalPoi ?: return
        val routeCoords = st.previewRoute?.coordinates ?: return
        if (handle == 0L || routeCoords.size < 2) return

        stopNavigationInternal()
        val sess = RustNavBridge.nativeCreateSession(handle, goal.id, st.weightCode)
        if (sess == 0L) return

        sessionHandle = sess
        lastRouteRevision = 0
        _state.update {
            it.copy(
                isNavigating = true,
                isSimulating = true,
                followGps = true,
                rerouteCount = 0,
                navUpdate = null
            )
        }

        simJob = scope.launch {
            var ts = System.currentTimeMillis()
            val sampleStep = (routeCoords.size / 18).coerceAtLeast(1)
            val detourIdx = (routeCoords.size / 3).coerceIn(1, routeCoords.size - 2)
            var didDetour = false

            var i = 0
            while (isActive && sessionHandle == sess && i < routeCoords.size) {
                val (lon, lat) = routeCoords[i]
                val nextPair = routeCoords.getOrElse(i + 1) { routeCoords[i] }
                val bearing = computeBearing(lat, lon, nextPair.second, nextPair.first)

                val upd = RustNavBridge.pushGps(
                    session = sess,
                    lat = lat,
                    lon = lon,
                    accuracyM = 5f,
                    speedMps = 9.5f,
                    bearingDeg = bearing,
                    timestampMs = ts
                )
                if (upd != null) {
                    applyNavUpdate(sess, upd)
                    if (upd.arrived) break
                }
                ts += 1000L
                delay(550L)

                // Inject deliberate 90m off-route deviation once to demonstrate live Rust rerouting
                if (!didDetour && i >= detourIdx) {
                    didDetour = true
                    for (dStep in 1..3) {
                        if (!isActive || sessionHandle != sess) break
                        val offUpd = RustNavBridge.pushGps(
                            session = sess,
                            lat = lat + 0.00085,
                            lon = lon + 0.00022 * dStep,
                            accuracyM = 5f,
                            speedMps = 7.5f,
                            bearingDeg = 90f,
                            timestampMs = ts
                        )
                        if (offUpd != null) {
                            applyNavUpdate(sess, offUpd)
                        }
                        ts += 1000L
                        delay(650L)
                    }
                }

                i = if (i + sampleStep >= routeCoords.size && i < routeCoords.size - 1) {
                    routeCoords.size - 1
                } else {
                    i + sampleStep
                }
            }
        }
    }

    private fun applyNavUpdate(sess: Long, upd: NavUpdate) {
        var newGeoJson: String? = null
        var rerouteInc = 0
        if (upd.routeRevision != lastRouteRevision) {
            if (lastRouteRevision > 0 && upd.rerouted) {
                rerouteInc = 1
            }
            lastRouteRevision = upd.routeRevision
            newGeoJson = RustNavBridge.nativeGetRouteGeoJson(sess)
        }
        _state.update { cur ->
            cur.copy(
                navUpdate = upd,
                activeRouteGeoJson = newGeoJson ?: cur.activeRouteGeoJson,
                rerouteCount = cur.rerouteCount + rerouteInc
            )
        }
    }

    fun stopNavigation() {
        stopNavigationInternal()
        _state.update {
            it.copy(
                isNavigating = false,
                isSimulating = false,
                navUpdate = null,
                rerouteCount = 0,
                activeRouteGeoJson = it.previewRoute?.geoJson ?: it.activeRouteGeoJson
            )
        }
        triggerFitPreviewBounds()
    }

    private fun stopNavigationInternal() {
        simJob?.cancel()
        simJob = null
        locationTracker.stop()
        val oldSess = sessionHandle
        sessionHandle = 0L
        if (oldSess != 0L) {
            RustNavBridge.nativeFreeSession(oldSess)
        }
    }

    fun close() {
        stopNavigationInternal()
        val oldEngine = engineHandle
        engineHandle = 0L
        if (oldEngine != 0L) {
            RustNavBridge.nativeFreeEngine(oldEngine)
        }
        scope.cancel()
    }

    private fun computeBearing(lat1: Double, lon1: Double, lat2: Double, lon2: Double): Float {
        val p1 = Math.toRadians(lat1)
        val p2 = Math.toRadians(lat2)
        val dl = Math.toRadians(lon2 - lon1)
        val y = sin(dl) * cos(p2)
        val x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl)
        val deg = Math.toDegrees(atan2(y, x))
        return ((deg + 360.0) % 360.0).toFloat()
    }
}
