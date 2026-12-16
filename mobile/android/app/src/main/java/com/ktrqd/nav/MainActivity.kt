package com.ktrqd.nav

import android.Manifest
import android.content.pm.PackageManager
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Close
import androidx.compose.material.icons.filled.Directions
import androidx.compose.material.icons.filled.Flag
import androidx.compose.material.icons.filled.MyLocation
import androidx.compose.material.icons.filled.Navigation
import androidx.compose.material.icons.filled.PlayArrow
import androidx.compose.material.icons.filled.Search
import androidx.compose.material.icons.filled.Stop
import androidx.compose.material.icons.filled.SwapVert
import androidx.compose.material.icons.filled.TurnLeft
import androidx.compose.material.icons.filled.TurnRight
import androidx.compose.material.icons.filled.UTurnLeft
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.FilterChip
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.core.content.ContextCompat
import java.util.Locale

class MainActivity : ComponentActivity() {
    private lateinit var navController: NavController

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        navController = NavController(this)

        setContent {
            MaterialTheme {
                NavScreen(navController = navController)
            }
        }
    }

    override fun onDestroy() {
        super.onDestroy()
        if (::navController.isInitialized) {
            navController.close()
        }
    }
}

@Composable
private fun NavScreen(navController: NavController) {
    val context = LocalContext.current
    val state by navController.state.collectAsState()

    val permissionLauncher = rememberLauncherForActivityResult(
        contract = ActivityResultContracts.RequestMultiplePermissions()
    ) { grants ->
        val fine = grants[Manifest.permission.ACCESS_FINE_LOCATION] == true
        val coarse = grants[Manifest.permission.ACCESS_COARSE_LOCATION] == true
        navController.setLocationPermission(fine || coarse)
    }

    LaunchedEffect(Unit) {
        val fine = ContextCompat.checkSelfPermission(
            context,
            Manifest.permission.ACCESS_FINE_LOCATION
        ) == PackageManager.PERMISSION_GRANTED
        val coarse = ContextCompat.checkSelfPermission(
            context,
            Manifest.permission.ACCESS_COARSE_LOCATION
        ) == PackageManager.PERMISSION_GRANTED
        if (fine || coarse) {
            navController.setLocationPermission(true)
        } else {
            permissionLauncher.launch(
                arrayOf(
                    Manifest.permission.ACCESS_FINE_LOCATION,
                    Manifest.permission.ACCESS_COARSE_LOCATION
                )
            )
        }
    }

    Box(modifier = Modifier.fillMaxSize()) {
        MapLibreView(
            modifier = Modifier.fillMaxSize(),
            allPoisGeoJson = state.allPoisGeoJson,
            activeRouteGeoJson = state.activeRouteGeoJson,
            startPoi = state.startPoi,
            goalPoi = state.goalPoi,
            navUpdate = state.navUpdate,
            isNavigating = state.isNavigating,
            followGps = state.followGps,
            cameraFitBounds = state.cameraFitBounds,
            cameraFitTick = state.cameraFitTick
        )

        if (state.isLoading) {
            Surface(
                modifier = Modifier.align(Alignment.Center),
                shape = RoundedCornerShape(16.dp),
                shadowElevation = 6.dp
            ) {
                Row(
                    modifier = Modifier.padding(20.dp),
                    verticalAlignment = Alignment.CenterVertically
                ) {
                    CircularProgressIndicator(modifier = Modifier.size(24.dp))
                    Spacer(Modifier.width(12.dp))
                    Text("Đang nạp lõi Rust & bản đồ Làng Đại học...")
                }
            }
        } else if (state.errorMsg != null) {
            Surface(
                modifier = Modifier
                    .align(Alignment.Center)
                    .padding(24.dp),
                shape = RoundedCornerShape(16.dp),
                color = MaterialTheme.colorScheme.errorContainer
            ) {
                Text(
                    text = state.errorMsg ?: "",
                    modifier = Modifier.padding(16.dp),
                    color = MaterialTheme.colorScheme.onErrorContainer
                )
            }
        } else if (state.isNavigating) {
            ActiveNavigationOverlay(
                state = state,
                onRecenter = { navController.setFollowGps(true) },
                onStop = { navController.stopNavigation() }
            )
        } else {
            PlannerOverlay(
                state = state,
                onSearchChange = navController::onSearchQueryChange,
                onSearchToggle = navController::setSearchActive,
                onSelectSearchPoi = navController::selectPoiFromSearch,
                onSelectGoal = navController::selectGoal,
                onSwap = navController::swapStartAndGoal,
                onWeightChange = navController::setWeightCode,
                onAlgoChange = navController::setAlgoCode,
                onStartLiveGps = {
                    if (!state.hasLocationPermission) {
                        permissionLauncher.launch(
                            arrayOf(
                                Manifest.permission.ACCESS_FINE_LOCATION,
                                Manifest.permission.ACCESS_COARSE_LOCATION
                            )
                        )
                    } else {
                        navController.startLiveNavigation()
                    }
                },
                onStartSimulation = navController::startDemoSimulation
            )
        }
    }
}

@Composable
private fun PlannerOverlay(
    state: NavUiState,
    onSearchChange: (String) -> Unit,
    onSearchToggle: (Boolean, Boolean) -> Unit,
    onSelectSearchPoi: (PoiItem) -> Unit,
    onSelectGoal: (PoiItem) -> Unit,
    onSwap: () -> Unit,
    onWeightChange: (Int) -> Unit,
    onAlgoChange: (Int) -> Unit,
    onStartLiveGps: () -> Unit,
    onStartSimulation: () -> Unit,
) {
    Box(modifier = Modifier.fillMaxSize()) {
        // Top search & quick-chip card
        Surface(
            modifier = Modifier
                .align(Alignment.TopCenter)
                .fillMaxWidth()
                .statusBarsPadding()
                .padding(horizontal = 12.dp, vertical = 10.dp),
            shape = RoundedCornerShape(18.dp),
            shadowElevation = 6.dp,
            color = Color.White.copy(alpha = 0.96f)
        ) {
            Column(modifier = Modifier.padding(12.dp)) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.SpaceBetween
                ) {
                    Text(
                        text = "Định tuyến Làng ĐH (Lõi Rust)",
                        fontWeight = FontWeight.Bold,
                        fontSize = 15.sp,
                        color = Color(0xFF0F172A)
                    )
                    state.stats?.let { st ->
                        Text(
                            text = "⚡ Offline • ${st.pois} POI",
                            maxLines = 1,
                            fontSize = 11.sp,
                            fontWeight = FontWeight.SemiBold,
                            color = Color(0xFF1D4ED8),
                            modifier = Modifier
                                .background(Color(0xFFDBEAFE), RoundedCornerShape(8.dp))
                                .padding(horizontal = 8.dp, vertical = 3.dp)
                        )
                    }
                }

                Spacer(Modifier.height(8.dp))

                OutlinedTextField(
                    value = state.searchQuery,
                    onValueChange = onSearchChange,
                    modifier = Modifier.fillMaxWidth(),
                    singleLine = true,
                    placeholder = {
                        Text(
                            if (state.selectingStart) {
                                "Chọn điểm xuất phát (vd: phuc dat, ktx a)..."
                            } else {
                                "Tìm điểm đến (vd: uit, bach khoa, ktx b)..."
                            },
                            fontSize = 13.sp
                        )
                    },
                    leadingIcon = { Icon(Icons.Default.Search, contentDescription = null) },
                    trailingIcon = {
                        if (state.searchQuery.isNotEmpty() || state.isSearchActive) {
                            IconButton(onClick = {
                                onSearchChange("")
                                onSearchToggle(false, false)
                            }) {
                                Icon(Icons.Default.Close, contentDescription = "Đóng")
                            }
                        }
                    },
                    shape = RoundedCornerShape(12.dp)
                )

                if (state.isSearchActive && state.searchResults.isNotEmpty()) {
                    Spacer(Modifier.height(6.dp))
                    LazyColumn(
                        modifier = Modifier
                            .fillMaxWidth()
                            .heightIn(max = 220.dp)
                    ) {
                        items(state.searchResults) { poi ->
                            Column(
                                modifier = Modifier
                                    .fillMaxWidth()
                                    .clickable { onSelectSearchPoi(poi) }
                                    .padding(vertical = 8.dp, horizontal = 4.dp)
                            ) {
                                Text(
                                    text = poi.shortName,
                                    fontWeight = FontWeight.SemiBold,
                                    fontSize = 14.sp,
                                    color = Color(0xFF0F172A)
                                )
                                Text(
                                    text = "${poi.name} • ${poi.categoryVi}",
                                    fontSize = 11.sp,
                                    color = Color(0xFF475569),
                                    maxLines = 1,
                                    overflow = TextOverflow.Ellipsis
                                )
                            }
                            HorizontalDivider(color = Color(0xFFE2E8F0))
                        }
                    }
                } else {
                    Spacer(Modifier.height(8.dp))
                    Row(
                        modifier = Modifier
                            .fillMaxWidth()
                            .horizontalScroll(rememberScrollState()),
                        horizontalArrangement = Arrangement.spacedBy(6.dp)
                    ) {
                        state.quickPois.forEach { poi ->
                            FilterChip(
                                selected = state.goalPoi?.id == poi.id,
                                onClick = { onSelectGoal(poi) },
                                label = { Text(poi.shortName, fontSize = 12.sp) }
                            )
                        }
                    }
                }
            }
        }

        // Bottom route card
        state.previewRoute?.let { route ->
            Surface(
                modifier = Modifier
                    .align(Alignment.BottomCenter)
                    .fillMaxWidth()
                    .navigationBarsPadding()
                    .padding(horizontal = 12.dp, vertical = 10.dp),
                shape = RoundedCornerShape(20.dp),
                shadowElevation = 8.dp,
                color = Color.White.copy(alpha = 0.97f)
            ) {
                Column(modifier = Modifier.padding(14.dp)) {
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.SpaceBetween
                    ) {
                        Column(modifier = Modifier.weight(1f)) {
                            Text(
                                text = "Từ: ${state.startPoi?.shortName ?: "-"} (chạm để đổi)",
                                fontSize = 12.sp,
                                color = Color(0xFF15803D),
                                fontWeight = FontWeight.Medium,
                                maxLines = 1,
                                overflow = TextOverflow.Ellipsis,
                                modifier = Modifier.clickable { onSearchToggle(true, true) }
                            )
                            Text(
                                text = "Đến: ${state.goalPoi?.shortName ?: "-"}",
                                fontSize = 16.sp,
                                fontWeight = FontWeight.Bold,
                                color = Color(0xFF0F172A),
                                maxLines = 1,
                                overflow = TextOverflow.Ellipsis,
                                modifier = Modifier.clickable { onSearchToggle(true, false) }
                            )
                        }
                        IconButton(onClick = onSwap) {
                            Icon(Icons.Default.SwapVert, contentDescription = "Đảo chiều")
                        }
                    }

                    Spacer(Modifier.height(6.dp))

                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.SpaceBetween
                    ) {
                        val distKm = route.roadDistanceM / 1000.0
                        val durMin = (route.roadDurationS / 60.0).coerceAtLeast(1.0)
                        Text(
                            text = String.format(
                                Locale.US,
                                "%.2f km • ~%.0f phút (%d nút đường)",
                                distKm,
                                durMin,
                                route.nodeCount
                            ),
                            fontWeight = FontWeight.SemiBold,
                            fontSize = 14.sp,
                            color = Color(0xFF1E3A8A)
                        )
                        Text(
                            text = String.format(Locale.US, "⚡ %.0f µs", route.runtimeUs),
                            fontSize = 12.sp,
                            fontWeight = FontWeight.Bold,
                            color = Color(0xFF065F46),
                            modifier = Modifier
                                .background(Color(0xFFD1FAE5), RoundedCornerShape(8.dp))
                                .padding(horizontal = 8.dp, vertical = 3.dp)
                        )
                    }

                    Spacer(Modifier.height(8.dp))

                    Row(
                        modifier = Modifier
                            .fillMaxWidth()
                            .horizontalScroll(rememberScrollState()),
                        horizontalArrangement = Arrangement.spacedBy(6.dp)
                    ) {
                        FilterChip(
                            selected = state.weightCode == 0,
                            onClick = { onWeightChange(0) },
                            label = { Text("Ngắn nhất", fontSize = 11.sp) }
                        )
                        FilterChip(
                            selected = state.weightCode == 1,
                            onClick = { onWeightChange(1) },
                            label = { Text("Nhanh nhất", fontSize = 11.sp) }
                        )
                        FilterChip(
                            selected = state.algoCode == 2,
                            onClick = { onAlgoChange(2) },
                            label = { Text("Bi-A*", fontSize = 11.sp) }
                        )
                        FilterChip(
                            selected = state.algoCode == 1,
                            onClick = { onAlgoChange(1) },
                            label = { Text("A*", fontSize = 11.sp) }
                        )
                        FilterChip(
                            selected = state.algoCode == 0,
                            onClick = { onAlgoChange(0) },
                            label = { Text("Dijkstra", fontSize = 11.sp) }
                        )
                    }

                    Spacer(Modifier.height(10.dp))

                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(8.dp)
                    ) {
                        Button(
                            onClick = onStartLiveGps,
                            modifier = Modifier.weight(1.3f),
                            colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF2563EB))
                        ) {
                            Icon(
                                Icons.Default.Navigation,
                                contentDescription = null,
                                modifier = Modifier.size(18.dp)
                            )
                            Spacer(Modifier.width(6.dp))
                            Text("Dẫn đường GPS", fontSize = 13.sp, fontWeight = FontWeight.Bold)
                        }
                        OutlinedButton(
                            onClick = onStartSimulation,
                            modifier = Modifier.weight(1f)
                        ) {
                            Icon(
                                Icons.Default.PlayArrow,
                                contentDescription = null,
                                modifier = Modifier.size(18.dp)
                            )
                            Spacer(Modifier.width(4.dp))
                            Text("Mô phỏng", fontSize = 13.sp)
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun ActiveNavigationOverlay(
    state: NavUiState,
    onRecenter: () -> Unit,
    onStop: () -> Unit,
) {
    val upd = state.navUpdate
    val bannerColor = when {
        upd?.arrived == true -> Color(0xFF065F46)
        upd?.isOffRoute == true -> Color(0xFFB91C1C)
        else -> Color(0xFF0F172A)
    }

    Box(modifier = Modifier.fillMaxSize()) {
        // Top Turn-by-Turn banner
        Surface(
            modifier = Modifier
                .align(Alignment.TopCenter)
                .fillMaxWidth()
                .statusBarsPadding()
                .padding(horizontal = 12.dp, vertical = 10.dp),
            shape = RoundedCornerShape(18.dp),
            shadowElevation = 8.dp,
            color = bannerColor
        ) {
            Row(
                modifier = Modifier.padding(16.dp),
                verticalAlignment = Alignment.CenterVertically
            ) {
                Icon(
                    imageVector = instructionIcon(upd),
                    contentDescription = null,
                    tint = Color.White,
                    modifier = Modifier.size(38.dp)
                )
                Spacer(Modifier.width(14.dp))
                Column(modifier = Modifier.weight(1f)) {
                    Text(
                        text = upd?.nextInstruction ?: "Đang chờ tín hiệu GPS thiết bị...",
                        color = Color.White,
                        fontWeight = FontWeight.Bold,
                        fontSize = 17.sp,
                        maxLines = 2,
                        overflow = TextOverflow.Ellipsis
                    )
                    Spacer(Modifier.height(4.dp))
                    Row(
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.spacedBy(8.dp)
                    ) {
                        if (upd != null) {
                            Text(
                                text = if (upd.arrived) "Hoàn thành" else "Còn ${upd.distanceToNextTurnM} m tới chỗ rẽ",
                                color = Color(0xFFCBD5E1),
                                fontSize = 12.sp
                            )
                            Text(
                                text = String.format(Locale.US, "⚡ %.0f µs", upd.computeUs),
                                color = Color(0xFF6EE7B7),
                                fontSize = 11.sp,
                                fontWeight = FontWeight.Bold
                            )
                        }
                        if (state.rerouteCount > 0) {
                            Text(
                                text = "Reroute #${state.rerouteCount}",
                                color = Color(0xFFFDE68A),
                                fontSize = 11.sp,
                                fontWeight = FontWeight.Bold
                            )
                        }
                    }
                }
            }
        }

        // Bottom live telemetry sheet
        Surface(
            modifier = Modifier
                .align(Alignment.BottomCenter)
                .fillMaxWidth()
                .navigationBarsPadding()
                .padding(horizontal = 12.dp, vertical = 10.dp),
            shape = RoundedCornerShape(20.dp),
            shadowElevation = 8.dp,
            color = Color.White.copy(alpha = 0.97f)
        ) {
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .padding(14.dp),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.SpaceBetween
            ) {
                Column(modifier = Modifier.weight(1f)) {
                    Text(
                        text = "Đích: ${state.goalPoi?.shortName ?: ""}" +
                            if (state.isSimulating) " (Mô phỏng)" else " (GPS Thực)",
                        fontWeight = FontWeight.Bold,
                        fontSize = 14.sp,
                        color = Color(0xFF0F172A)
                    )
                    if (upd != null) {
                        val remKm = upd.remainingDistanceM / 1000.0
                        val etaMin = (upd.remainingDurationS / 60.0).coerceAtLeast(1.0)
                        Text(
                            text = if (upd.arrived) {
                                "Đã tới nơi!"
                            } else {
                                String.format(Locale.US, "Còn %.2f km • ~%.0f phút", remKm, etaMin)
                            },
                            fontWeight = FontWeight.SemiBold,
                            fontSize = 15.sp,
                            color = Color(0xFF2563EB)
                        )
                        Text(
                            text = String.format(
                                Locale.US,
                                "Snap: %.5f, %.5f (rev %d)",
                                upd.snappedLat,
                                upd.snappedLon,
                                upd.routeRevision
                            ),
                            fontSize = 11.sp,
                            color = Color(0xFF64748B)
                        )
                    } else {
                        Text(
                            text = "Đang đợi GPS fix đầu tiên...",
                            fontSize = 13.sp,
                            color = Color(0xFF64748B)
                        )
                    }
                }

                IconButton(onClick = onRecenter) {
                    Icon(Icons.Default.MyLocation, contentDescription = "Về vị trí hiện tại")
                }

                Button(
                    onClick = onStop,
                    colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFDC2626))
                ) {
                    Icon(Icons.Default.Stop, contentDescription = null, modifier = Modifier.size(18.dp))
                    Spacer(Modifier.width(4.dp))
                    Text("Dừng", fontSize = 13.sp)
                }
            }
        }
    }
}

private fun instructionIcon(upd: NavUpdate?): ImageVector {
    if (upd == null) return Icons.Default.Directions
    if (upd.arrived) return Icons.Default.Flag
    val instr = upd.nextInstruction
    return when {
        instr.contains("Quay đầu") -> Icons.Default.UTurnLeft
        instr.contains("Rẽ trái") -> Icons.Default.TurnLeft
        instr.contains("Rẽ phải") -> Icons.Default.TurnRight
        else -> Icons.Default.Directions
    }
}
