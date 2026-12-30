package dev.teleopfbs.androidmoba

import android.app.Application
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch

class MobaTeleopViewModel(application: Application) : AndroidViewModel(application) {
    private val _config = MutableStateFlow(OperatorConfigStore.load(application))
    val config: StateFlow<OperatorConfig> = _config.asStateFlow()
    private val _server = MutableStateFlow(ServerState())
    val server: StateFlow<ServerState> = _server.asStateFlow()
    private val _camera = MutableStateFlow<CameraGeometry?>(null)
    val camera: StateFlow<CameraGeometry?> = _camera.asStateFlow()
    private val _cameraError = MutableStateFlow("")
    val cameraError: StateFlow<String> = _cameraError.asStateFlow()
    private val _connectionMode = MutableStateFlow<ConnectionMode?>(null)
    val connectionMode: StateFlow<ConnectionMode?> = _connectionMode.asStateFlow()
    private val _inputEpoch = MutableStateFlow(0)
    val inputEpoch: StateFlow<Int> = _inputEpoch.asStateFlow()
    private val client = TeleopClient(
        onState = {
            if ((!it.connected || !it.teleopEnabled) && _server.value.teleopEnabled) {
                _inputEpoch.value++
            }
            _server.value = it
        },
        onConnectionEnded = { _connectionMode.value = null },
        onCameraParameters = ::acceptCameraParameters,
    )

    init {
        viewModelScope.launch {
            while (isActive) {
                if (_connectionMode.value == ConnectionMode.CONTROL && _server.value.connected) {
                    client.heartbeat()
                }
                delay(100)
            }
        }
    }

    fun saveConfig(value: OperatorConfig) {
        val previous = _config.value
        val cameraSelectionChanged =
            previous.physicalCameraId != value.physicalCameraId ||
                previous.imageWidth != value.imageWidth ||
                previous.imageHeight != value.imageHeight
        disconnect()
        OperatorConfigStore.save(getApplication(), value)
        _config.value = value
        if (cameraSelectionChanged) {
            _camera.value = null
            _cameraError.value = "Waiting for the configured camera"
        } else {
            val activeCamera = _camera.value
            _cameraError.value = when {
                activeCamera == null -> "Waiting for the configured camera"
                activeCamera.physicalCameraId != value.physicalCameraId ->
                    cameraMismatchMessage(value, activeCamera)
                else -> ""
            }
        }
    }

    fun cameraReady(value: CameraGeometry) {
        val previous = _camera.value
        if (_connectionMode.value == ConnectionMode.CONTROL && previous != null && previous != value) {
            disconnect()
        }
        _camera.value = value
        val expected = _config.value
        _cameraError.value = if (value.previewMirrored == true) {
            "Mirrored preview is not supported"
        } else if (
            value.physicalCameraId == expected.physicalCameraId
        ) {
            ""
        } else {
            cameraMismatchMessage(expected, value)
        }
    }

    fun cameraError(message: String) {
        if (_connectionMode.value == ConnectionMode.CONTROL) disconnect()
        _cameraError.value = message
    }

    fun connect(mode: ConnectionMode) {
        val expected = _config.value
        val actual = _camera.value
        if (actual == null) {
            cameraError("Camera analysis is not ready; wait for the preview or check camera settings")
            return
        }
        if (actual.physicalCameraId != expected.physicalCameraId) {
            cameraError(cameraMismatchMessage(expected, actual))
            return
        }
        if (mode == ConnectionMode.CONTROL && (actual.displayRotationDegreesCw == null || actual.previewMirrored != false)) {
            cameraError("An unmirrored fixed preview transform is required")
            return
        }
        try {
            _connectionMode.value = mode
            client.connect(expected, mode, actual)
        } catch (error: Exception) {
            _connectionMode.value = null
            cameraError(error.message ?: "Invalid connection settings")
        }
    }

    fun disconnect() {
        _inputEpoch.value++
        if (_connectionMode.value == ConnectionMode.CONTROL) client.hold()
        client.disconnect()
        _connectionMode.value = null
    }

    fun enable() { _inputEpoch.value++; client.enable(true) }
    fun hold() { _inputEpoch.value++; client.hold() }
    fun dragBegin(u: Float, v: Float) {
        val value = _camera.value ?: return
        client.drag("drag_begin", u, v, value.width, value.height)
    }
    fun dragMove(u: Float, v: Float) {
        val value = _camera.value ?: return
        client.drag("drag_move", u, v, value.width, value.height)
    }
    fun dragEnd() = client.dragEnd()
    fun depth(value: Float) = client.depth(value)
    fun orientation(event: OrientationEvent) = client.orientation(event)
    fun gripper(open: Boolean) = client.gripper(open)
    fun speedScale(value: Float) = client.speedScale(value)
    fun canSendCalibrationFrame(): Boolean = client.canSendCalibrationFrame()
    fun calibrationFrame(jpeg: ByteArray) = client.sendCalibrationFrame(jpeg)

    private fun acceptCameraParameters(value: CameraGeometry) {
        val current = _config.value
        if (value.physicalCameraId != current.physicalCameraId) {
            cameraError("Calibration server returned a different physical camera ID")
            return
        }
        val updated = current.copy(imageWidth = value.width, imageHeight = value.height)
        if (updated != current) {
            OperatorConfigStore.save(getApplication(), updated)
            _config.value = updated
        }
        _cameraError.value = ""
    }

    private fun cameraMismatchMessage(expected: OperatorConfig, actual: CameraGeometry): String =
        "Active camera ${actual.physicalCameraId} ${actual.width}x${actual.height}; " +
            "configured ${expected.physicalCameraId} ${expected.imageWidth}x${expected.imageHeight}"

    override fun onCleared() {
        disconnect()
        super.onCleared()
    }
}
