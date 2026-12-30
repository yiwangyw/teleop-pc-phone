package dev.teleopfbs.androidmoba

import android.view.ViewGroup
import androidx.camera.view.PreviewView
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Slider
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.input.pointer.changedToDownIgnoreConsumed
import androidx.compose.ui.input.pointer.changedToUpIgnoreConsumed
import androidx.compose.ui.input.pointer.PointerId
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.text.input.PasswordVisualTransformation
import androidx.compose.ui.unit.Density
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.lifecycle.LifecycleOwner
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver

private val DeepNavy = Color(0xFF071018)
private val Panel = Color(0xD9182833)
private val Cyan = Color(0xFF65D5FF)
private val SafeGreen = Color(0xFF4BE38B)
private val Danger = Color(0xFFFF5E67)
private const val ReferenceUiWidthDp = 960f
private const val ReferenceUiHeightDp = 540f
private const val UiAspectRatio = ReferenceUiWidthDp / ReferenceUiHeightDp

@Composable
fun AndroidMobaTheme(content: @Composable () -> Unit) {
    MaterialTheme(content = content)
}

@Composable
fun MobaTeleopScreen(
    cameraPermission: Boolean,
    config: OperatorConfig,
    server: ServerState,
    camera: CameraGeometry?,
    cameraError: String,
    connectionMode: ConnectionMode?,
    inputEpoch: Int,
    lifecycleOwner: LifecycleOwner,
    onCameraReady: (CameraGeometry) -> Unit,
    onCameraError: (String) -> Unit,
    canSendCalibrationFrame: () -> Boolean,
    onCalibrationJpeg: (ByteArray) -> Unit,
    onSaveConfig: (OperatorConfig) -> Unit,
    onConnect: (ConnectionMode) -> Unit,
    onDisconnect: () -> Unit,
    onEnable: () -> Unit,
    onHold: () -> Unit,
    onDragBegin: (Float, Float) -> Unit,
    onDragMove: (Float, Float) -> Unit,
    onDragEnd: () -> Unit,
    onDepth: (Float) -> Unit,
    onOrientation: (OrientationEvent) -> Unit,
    onGripper: (Boolean) -> Unit,
    onSpeedScale: (Float) -> Unit,
) {
    val context = LocalContext.current
    var showSettings by remember { mutableStateOf(false) }
    var previewView by remember { mutableStateOf<PreviewView?>(null) }
    val cameraSession = remember(
        config.physicalCameraId,
        config.imageWidth,
        config.imageHeight,
    ) {
        PhoneCameraSession(
            context,
            lifecycleOwner,
            { config },
            onCameraReady,
            onCameraError,
            canSendCalibrationFrame,
            onCalibrationJpeg,
        )
    }
    DisposableEffect(cameraSession) { onDispose { cameraSession.close() } }
    DisposableEffect(lifecycleOwner, onDisconnect) {
        val observer = LifecycleEventObserver { _, event ->
            if (event == Lifecycle.Event.ON_PAUSE) onDisconnect()
        }
        lifecycleOwner.lifecycle.addObserver(observer)
        onDispose { lifecycleOwner.lifecycle.removeObserver(observer) }
    }
    LaunchedEffect(cameraSession, connectionMode, server.connected) {
        cameraSession.setCalibrationStreaming(
            connectionMode == ConnectionMode.CALIBRATION && server.connected
        )
    }

    BoxWithConstraints(
        modifier = Modifier.fillMaxSize().background(Color.Black),
        contentAlignment = Alignment.Center,
    ) {
        val availableAspectRatio = constraints.maxWidth.toFloat() / constraints.maxHeight
        val uiHeightPx = if (availableAspectRatio > UiAspectRatio) {
            constraints.maxHeight.toFloat()
        } else {
            constraints.maxWidth / UiAspectRatio
        }
        val responsiveDensity = Density(
            density = uiHeightPx / ReferenceUiHeightDp,
            fontScale = 1f,
        )
        CompositionLocalProvider(LocalDensity provides responsiveDensity) {
            Box(
                Modifier
                    .width(ReferenceUiWidthDp.dp)
                    .height(ReferenceUiHeightDp.dp)
                    .background(DeepNavy)
            ) {
                if (cameraPermission) {
                    key(cameraSession) {
                        AndroidView(
                            modifier = Modifier.fillMaxSize(),
                            factory = { viewContext ->
                                PreviewView(viewContext).also {
                                    it.layoutParams = ViewGroup.LayoutParams(
                                        ViewGroup.LayoutParams.MATCH_PARENT,
                                        ViewGroup.LayoutParams.MATCH_PARENT,
                                    )
                                    previewView = it
                                    cameraSession.bind(it)
                                }
                            },
                        )
                    }
                } else {
                    Text(
                        "Rear camera permission is required",
                        color = Danger,
                        modifier = Modifier.align(Alignment.Center),
                    )
                }

                if (previewView != null && connectionMode == ConnectionMode.CONTROL) {
                    key(cameraSession) {
                        TcpDragOverlay(
                            state = server,
                            mapImagePoint = cameraSession::mapImagePoint,
                            mapViewPoint = cameraSession::mapViewPoint,
                            onDragBegin = onDragBegin,
                            onDragMove = onDragMove,
                            onDragEnd = onDragEnd,
                            inputEpoch = inputEpoch,
                            enabled = server.connected && server.teleopEnabled && !showSettings,
                        )
                    }
                }

                StatusStrip(
                    server,
                    camera,
                    cameraError,
                    connectionMode,
                    modifier = Modifier.align(Alignment.TopCenter).fillMaxWidth(),
                )

                TeleopControlOverlay(
                    connected = server.connected,
                    connectionMode = connectionMode,
                    enabled = server.connected && server.teleopEnabled && !showSettings,
                    inputEpoch = inputEpoch,
                    onConnect = onConnect,
                    onDisconnect = onDisconnect,
                    onEnable = onEnable,
                    onHold = onHold,
                    onGripper = onGripper,
                    onSettings = { showSettings = true },
                    onDepth = onDepth,
                    onOrientation = onOrientation,
                    onSpeedScale = onSpeedScale,
                )
                if (showSettings) {
                    SettingsDialog(
                        initial = config,
                        activeCamera = camera,
                        onDismiss = { showSettings = false },
                        onSave = {
                            onSaveConfig(it)
                            showSettings = false
                        },
                    )
                }
            }
        }
    }
}

@Composable
private fun StatusStrip(
    state: ServerState,
    camera: CameraGeometry?,
    cameraError: String,
    connectionMode: ConnectionMode?,
    modifier: Modifier = Modifier,
) {
    Surface(modifier, color = Panel) {
        Row(
            Modifier.fillMaxWidth().padding(horizontal = 18.dp, vertical = 9.dp),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(18.dp),
        ) {
            StatusDot(state.connected, "PHONE")
            StatusDot(state.robotConnected, "ROBOT")
            StatusDot(state.robotEnabled, "PROGRAM")
            StatusDot(state.teleopEnabled, "ARMED")
            Text(
                camera?.let { "CAM ${it.physicalCameraId} ${it.width}x${it.height}" }
                    ?: "CAM STARTING",
                color = if (camera == null || cameraError.isNotBlank()) Danger else SafeGreen,
            )
            Text(connectionMode?.name ?: "OFFLINE", color = Cyan)
            if (connectionMode == ConnectionMode.CALIBRATION && state.connected) {
                Text(
                    "JPEG #${state.calibrationFrameCount} " +
                        "${state.calibrationFrameHz} Hz " +
                        "${state.calibrationFrameBytes / 1024} KB",
                    color = if (state.calibrationFrameCount > 0) SafeGreen else Danger,
                )
            }
            if (
                connectionMode == ConnectionMode.CONTROL &&
                state.robotConnected &&
                state.actualTcpPixel == null
            ) {
                Text("TCP OUT OF CAMERA VIEW", color = Danger)
            }
            Text(state.mode, color = Color.White)
            if (state.commandStatus.isNotBlank()) Text(state.commandStatus, color = Color.LightGray)
            Spacer(Modifier.weight(1f))
            if (cameraError.isNotBlank()) Text(cameraError, color = Danger)
            if (state.error.isNotBlank()) Text(state.error, color = Danger)
        }
    }
}

@Composable
internal fun TcpDragOverlay(
    state: ServerState,
    mapImagePoint: (Float, Float) -> Pair<Float, Float>?,
    mapViewPoint: (Float, Float) -> Pair<Float, Float>?,
    onDragBegin: (Float, Float) -> Unit,
    onDragMove: (Float, Float) -> Unit,
    onDragEnd: () -> Unit,
    inputEpoch: Int,
    enabled: Boolean,
) {
    val tcpPixel = if (state.teleopEnabled) {
        state.targetTcpPixel ?: state.actualTcpPixel
    } else {
        state.actualTcpPixel
    }
    val projected = tcpPixel?.let { mapImagePoint(it.u, it.v) }
    val currentMapImagePoint by rememberUpdatedState(mapImagePoint)
    val currentMapViewPoint by rememberUpdatedState(mapViewPoint)
    val currentTcpPixel by rememberUpdatedState(tcpPixel)
    val currentOnBegin by rememberUpdatedState(onDragBegin)
    val currentOnMove by rememberUpdatedState(onDragMove)
    val currentOnEnd by rememberUpdatedState(onDragEnd)
    var dragging by remember { mutableStateOf(false) }
    var fingerOffset by remember { mutableStateOf(Offset.Zero) }
    var draggedCenter by remember { mutableStateOf<Offset?>(null) }
    val hitRadiusPx = with(LocalDensity.current) { 44.dp.toPx() }
    val markerCenter = if (dragging) draggedCenter else projected?.let { Offset(it.first, it.second) }

    Canvas(
        Modifier.fillMaxSize().pointerInput(
            hitRadiusPx,
            enabled,
            inputEpoch,
        ) {
            var owner: PointerId? = null
            try {
                if (enabled) awaitPointerEventScope {
                    while (true) {
                        val event = awaitPointerEvent()
                        for (change in event.changes) {
                            if (owner == null && change.changedToDownIgnoreConsumed() && !change.isConsumed) {
                                val pixel = currentTcpPixel ?: continue
                                val projectedCenter = currentMapImagePoint(pixel.u, pixel.v) ?: continue
                                val center = Offset(projectedCenter.first, projectedCenter.second)
                                if ((change.position - center).getDistance() > hitRadiusPx) continue
                                owner = change.id
                                dragging = true
                                fingerOffset = change.position - center
                                draggedCenter = center
                                currentOnBegin(pixel.u, pixel.v)
                                change.consume()
                            } else if (change.id == owner) {
                                change.consume()
                                if (change.changedToUpIgnoreConsumed()) {
                                    currentOnEnd()
                                    owner = null
                                    dragging = false
                                    draggedCenter = null
                                } else if (change.pressed && change.position != change.previousPosition) {
                                    val center = change.position - fingerOffset
                                    currentMapViewPoint(center.x, center.y)?.let { pixel ->
                                        draggedCenter = center
                                        currentOnMove(pixel.first, pixel.second)
                                    }
                                }
                            }
                        }
                    }
                }
            } finally {
                if (owner != null) currentOnEnd()
                dragging = false
                draggedCenter = null
            }
        }
    ) {
        markerCenter?.let { center ->
            val activeColor = if (state.teleopEnabled) Cyan else Color.White.copy(alpha = 0.75f)
            drawCircle(Color.Black.copy(alpha = 0.70f), radius = 29.dp.toPx(), center = center)
            drawCircle(activeColor.copy(alpha = 0.22f), radius = 25.dp.toPx(), center = center)
            drawCircle(activeColor, radius = 18.dp.toPx(), center = center, style = Stroke(4.dp.toPx()))
            drawCircle(activeColor, radius = 5.dp.toPx(), center = center)
            drawLine(
                activeColor,
                center - Offset(31.dp.toPx(), 0f),
                center + Offset(31.dp.toPx(), 0f),
                2.dp.toPx(),
            )
            drawLine(
                activeColor,
                center - Offset(0f, 31.dp.toPx()),
                center + Offset(0f, 31.dp.toPx()),
                2.dp.toPx(),
            )
        }
    }
}

@Composable
private fun StatusDot(active: Boolean, label: String) {
    Row(verticalAlignment = Alignment.CenterVertically) {
        Box(
            Modifier.size(9.dp).background(if (active) SafeGreen else Danger, CircleShape)
        )
        Spacer(Modifier.width(5.dp))
        Text(label, color = Color.White)
    }
}

@Composable
internal fun TeleopControlOverlay(
    connected: Boolean,
    connectionMode: ConnectionMode?,
    enabled: Boolean,
    inputEpoch: Int,
    onConnect: (ConnectionMode) -> Unit,
    onDisconnect: () -> Unit,
    onEnable: () -> Unit,
    onHold: () -> Unit,
    onGripper: (Boolean) -> Unit,
    onSettings: () -> Unit,
    onDepth: (Float) -> Unit,
    onOrientation: (OrientationEvent) -> Unit,
    onSpeedScale: (Float) -> Unit,
    modifier: Modifier = Modifier,
) {
    var speed by remember { mutableFloatStateOf(0.10f) }
    Box(modifier.fillMaxSize()) {
        if (connectionMode == ConnectionMode.CONTROL) {
            Box(
                Modifier.align(Alignment.CenterStart).padding(start = 18.dp)
                    .background(Panel, RoundedCornerShape(18.dp)).padding(8.dp),
            ) {
                OrientationRings(enabled, inputEpoch, onOrientation)
            }
            Column(
                Modifier.align(Alignment.CenterEnd).padding(end = 18.dp)
                    .background(Panel, RoundedCornerShape(18.dp)).padding(8.dp),
                horizontalAlignment = Alignment.CenterHorizontally,
            ) {
                Text("DEPTH", color = Color.White, fontSize = 11.sp)
                VerticalDepthSlider(onDepth, enabled, inputEpoch)
            }
        }
        Surface(
            Modifier.align(Alignment.BottomCenter).padding(horizontal = 18.dp, vertical = 12.dp)
                .fillMaxWidth(),
            color = Panel,
            shape = RoundedCornerShape(14.dp),
        ) {
            Row(
                Modifier.padding(horizontal = 12.dp, vertical = 4.dp),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                if (!connected) {
                    ActionButton("CONNECT", SafeGreen) { onConnect(ConnectionMode.CONTROL) }
                    CompactOutlinedButton("CALIBRATE") { onConnect(ConnectionMode.CALIBRATION) }
                } else {
                    ActionButton("DISCONNECT", Danger, onDisconnect)
                    if (connectionMode == ConnectionMode.CONTROL) {
                        ActionButton("ENABLE", SafeGreen, onEnable)
                        ActionButton("HOLD", Danger, onHold)
                        CompactOutlinedButton("OPEN GRIPPER") { onGripper(true) }
                        CompactOutlinedButton("CLOSE GRIPPER") { onGripper(false) }
                    }
                }
                CompactOutlinedButton("SETTINGS", onSettings)
                Spacer(Modifier.weight(1f))
                if (connectionMode == ConnectionMode.CONTROL) {
                    Text("SPEED\n${(speed * 100).toInt()}%", color = Color.White, fontSize = 11.sp)
                    Slider(
                        value = speed,
                        onValueChange = { speed = it },
                        onValueChangeFinished = { onSpeedScale(speed) },
                        valueRange = 0.05f..0.30f,
                        modifier = Modifier.width(140.dp).height(48.dp),
                    )
                }
            }
        }
    }
}

@Composable
internal fun VerticalDepthSlider(onDepth: (Float) -> Unit, enabled: Boolean, inputEpoch: Int) {
    var value by remember { mutableFloatStateOf(0f) }
    val emit by rememberUpdatedState(onDepth)
    Canvas(
        Modifier.width(58.dp).height(250.dp).pointerInput(enabled, inputEpoch) {
            var owner: PointerId? = null
            try {
                if (enabled) awaitPointerEventScope {
                    while (true) {
                        for (change in awaitPointerEvent().changes) {
                            if (owner == null && change.changedToDownIgnoreConsumed() && !change.isConsumed) owner = change.id
                            if (change.id != owner) continue
                            change.consume()
                            if (change.changedToUpIgnoreConsumed()) {
                                owner = null
                                value = 0f
                            } else {
                                value = (1f - 2f * change.position.y / size.height).coerceIn(-1f, 1f)
                            }
                            emit(value)
                        }
                    }
                }
            } finally {
                value = 0f
                emit(0f)
            }
        }
    ) {
        drawLine(
            Color.White.copy(alpha = 0.65f),
            Offset(center.x, 12f),
            Offset(center.x, size.height - 12f),
            8f,
            StrokeCap.Round,
        )
        drawCircle(Cyan, 20f, Offset(center.x, size.height * (1f - value) / 2f))
        drawLine(Color.White, Offset(9f, center.y), Offset(size.width - 9f, center.y), 2f)
    }
}

@Composable
private fun ActionButton(label: String, color: Color, onClick: () -> Unit) {
    Button(
        onClick = onClick,
        modifier = Modifier.height(40.dp),
        contentPadding = PaddingValues(horizontal = 12.dp, vertical = 0.dp),
        colors = ButtonDefaults.buttonColors(containerColor = color, contentColor = DeepNavy),
    ) { Text(label, fontSize = 11.sp, maxLines = 1) }
}

@Composable
private fun CompactOutlinedButton(label: String, onClick: () -> Unit) {
    OutlinedButton(
        onClick = onClick,
        modifier = Modifier.height(40.dp),
        contentPadding = PaddingValues(horizontal = 12.dp, vertical = 0.dp),
        colors = ButtonDefaults.outlinedButtonColors(contentColor = Color.White),
    ) { Text(label, fontSize = 11.sp, maxLines = 1) }
}

@Composable
private fun SettingsDialog(
    initial: OperatorConfig,
    activeCamera: CameraGeometry?,
    onDismiss: () -> Unit,
    onSave: (OperatorConfig) -> Unit,
) {
    var controlUrl by remember { mutableStateOf(initial.controlUrl) }
    var calibrationUrl by remember { mutableStateOf(initial.calibrationUrl) }
    var token by remember { mutableStateOf(initial.token) }
    var cameraId by remember { mutableStateOf(initial.physicalCameraId) }
    var width by remember { mutableStateOf(initial.imageWidth.toString()) }
    var height by remember { mutableStateOf(initial.imageHeight.toString()) }
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("Fixed phone configuration") },
        text = {
            Column(
                modifier = Modifier.fillMaxWidth().verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                Text(
                    activeCamera?.let {
                        "Active camera: ${it.physicalCameraId}, ${it.width}x${it.height}"
                    } ?: "Active camera: starting or unavailable",
                    color = if (activeCamera == null) Danger else SafeGreen,
                )
                OutlinedTextField(
                    controlUrl,
                    { controlUrl = it },
                    label = { Text("Control WSS URL") },
                    singleLine = true,
                )
                OutlinedTextField(
                    calibrationUrl,
                    { calibrationUrl = it },
                    label = { Text("Calibration WSS URL") },
                    singleLine = true,
                )
                OutlinedTextField(
                    token,
                    { token = it },
                    label = { Text("Operator token") },
                    visualTransformation = PasswordVisualTransformation(),
                    singleLine = true,
                )
                OutlinedTextField(
                    cameraId,
                    { cameraId = it },
                    label = { Text("Physical rear camera ID") },
                    singleLine = true,
                )
                Row {
                    OutlinedTextField(
                        width,
                        { width = it.filter(Char::isDigit) },
                        label = { Text("Requested width") },
                        modifier = Modifier.weight(1f),
                        singleLine = true,
                    )
                    Spacer(Modifier.width(8.dp))
                    OutlinedTextField(
                        height,
                        { height = it.filter(Char::isDigit) },
                        label = { Text("Requested height") },
                        modifier = Modifier.weight(1f),
                        singleLine = true,
                    )
                }
            }
        },
        confirmButton = {
            TextButton(
                onClick = {
                    onSave(
                        OperatorConfig(
                            controlUrl.trim(),
                            calibrationUrl.trim(),
                            token.trim(),
                            cameraId.trim(),
                            width.toIntOrNull() ?: initial.imageWidth,
                            height.toIntOrNull() ?: initial.imageHeight,
                        )
                    )
                }
            ) { Text("SAVE") }
        },
        dismissButton = { TextButton(onClick = onDismiss) { Text("CANCEL") } },
    )
}
