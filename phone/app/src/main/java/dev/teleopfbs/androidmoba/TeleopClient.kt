package dev.teleopfbs.androidmoba

import android.util.Log
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.Response
import okhttp3.WebSocket
import okhttp3.WebSocketListener
import okio.ByteString.Companion.toByteString
import org.json.JSONObject
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicLong

enum class ConnectionMode { CONTROL, CALIBRATION }

data class TcpPixel(val u: Float, val v: Float)

data class ServerState(
    val connected: Boolean = false,
    val robotConnected: Boolean = false,
    val robotEnabled: Boolean = false,
    val teleopEnabled: Boolean = false,
    val moving: Boolean = false,
    val mode: String = "Disconnected",
    val commandStatus: String = "",
    val error: String = "",
    val actualTcpPixel: TcpPixel? = null,
    val targetTcpPixel: TcpPixel? = null,
    val calibrationFrameCount: Long = 0,
    val calibrationFrameHz: Double = 0.0,
    val calibrationFrameBytes: Int = 0,
)

class TeleopClient(
    private val onState: (ServerState) -> Unit,
    private val onConnectionEnded: () -> Unit,
    private val onCameraParameters: (CameraGeometry) -> Unit,
) {
    private val http = OkHttpClient.Builder()
        .connectTimeout(3, TimeUnit.SECONDS)
        .readTimeout(0, TimeUnit.MILLISECONDS)
        .pingInterval(10, TimeUnit.SECONDS)
        .build()
    private val nextEventId = AtomicLong(0)
    private val nextCalibrationFrameId = AtomicLong(0)
    private val calibrationFrameInFlight = AtomicLong(0)
    private val calibrationFrameSentAtNanos = AtomicLong(0)
    @Volatile private var socket: WebSocket? = null
    @Volatile private var connectionMode: ConnectionMode? = null
    @Volatile private var state = ServerState()
    @Volatile private var lastServerMessageNanos = 0L

    fun connect(config: OperatorConfig, mode: ConnectionMode, camera: CameraGeometry) {
        disconnect()
        val url = if (mode == ConnectionMode.CONTROL) config.controlUrl else config.calibrationUrl
        require(url.startsWith("wss://")) { "Only wss:// endpoints are allowed" }
        require(config.token.length >= 32) { "Operator token must contain at least 32 characters" }
        nextEventId.set(0)
        nextCalibrationFrameId.set(0)
        calibrationFrameInFlight.set(0)
        calibrationFrameSentAtNanos.set(0)
        connectionMode = mode
        socket = http.newWebSocket(
            Request.Builder().url(url).build(),
            Listener(config, mode, camera),
        )
        update(state.copy(mode = "Connecting", error = ""))
    }

    fun disconnect() {
        socket?.close(1000, "operator disconnected")
        socket = null
        connectionMode = null
        calibrationFrameInFlight.set(0)
        calibrationFrameSentAtNanos.set(0)
        update(ServerState())
    }

    fun enable(enabled: Boolean) = sendEvent("enable", "enabled" to enabled)
    fun hold() = sendEvent("hold")
    fun drag(type: String, u: Float, v: Float, width: Int, height: Int) = sendEvent(
        type,
        "pixel_u" to u.toDouble(),
        "pixel_v" to v.toDouble(),
        "width" to width,
        "height" to height,
    )
    fun dragEnd() = sendEvent("drag_end")
    fun depth(value: Float) = sendEvent("depth", "value" to value.coerceIn(-1f, 1f).toDouble())
    fun orientation(event: OrientationEvent): Boolean = when (event.type) {
        "roll_delta" -> sendEvent(event.type, "delta_angle_rad" to event.delta)
        "roll_end" -> sendEvent(event.type, "cancelled" to event.cancelled)
        "orientation_button_down", "orientation_button_up" -> sendEvent(event.type, "action" to requireNotNull(event.action))
        else -> sendEvent(event.type)
    }
    fun gripper(open: Boolean) = sendEvent(if (open) "gripper_open" else "gripper_close")
    fun speedScale(scale: Float) = sendEvent("speed_scale", "scale" to scale.toDouble())
    fun heartbeat() {
        if (state.connected && System.nanoTime() - lastServerMessageNanos > 500_000_000L) {
            socket?.cancel()
            disconnect()
            onConnectionEnded()
        } else sendEvent("heartbeat")
    }

    fun canSendCalibrationFrame(): Boolean {
        if (connectionMode != ConnectionMode.CALIBRATION || !state.connected) return false
        val inFlight = calibrationFrameInFlight.get()
        if (inFlight == 0L) return true
        val age = System.nanoTime() - calibrationFrameSentAtNanos.get()
        if (age < CalibrationFrameAckTimeoutNanos) return false
        if (calibrationFrameInFlight.compareAndSet(inFlight, 0)) {
            update(
                state.copy(
                    error = "JPEG frame $inFlight acknowledgement timed out; check Wi-Fi",
                )
            )
        }
        return calibrationFrameInFlight.get() == 0L
    }

    fun sendCalibrationFrame(jpeg: ByteArray): Boolean {
        if (connectionMode != ConnectionMode.CALIBRATION || !state.connected) return false
        val frameId = nextCalibrationFrameId.get() + 1
        if (!calibrationFrameInFlight.compareAndSet(0, frameId)) return false
        calibrationFrameSentAtNanos.set(System.nanoTime())

        val accepted = socket?.send(jpeg.toByteString()) == true
        if (accepted) {
            nextCalibrationFrameId.set(frameId)
        } else {
            calibrationFrameInFlight.compareAndSet(frameId, 0)
            calibrationFrameSentAtNanos.set(0)
        }
        return accepted
    }

    @Synchronized
    private fun sendEvent(type: String, vararg values: Pair<String, Any>): Boolean {
        if (connectionMode != ConnectionMode.CONTROL || !state.connected) return false
        val message = JSONObject()
            .put("v", ProtocolVersion)
            .put("type", type)
            .put("event_id", nextEventId.incrementAndGet())
        values.forEach { (key, value) -> message.put(key, value) }
        val activeSocket = socket ?: return false
        // A congested control channel must not replay stale finger motion later.
        if (activeSocket.queueSize() > 8192L) {
            activeSocket.cancel()
            disconnect()
            onConnectionEnded()
            return false
        }
        return activeSocket.send(message.toString())
    }

    private inner class Listener(
        private val config: OperatorConfig,
        private val mode: ConnectionMode,
        private val camera: CameraGeometry,
    ) : WebSocketListener() {
        override fun onOpen(webSocket: WebSocket, response: Response) {
            if (socket !== webSocket) return
            val helloType = if (mode == ConnectionMode.CONTROL) "hello" else "calibration_hello"
            val hello = JSONObject()
                .put("v", ProtocolVersion)
                .put("type", helloType)
                .put("token", config.token)
                .put("physical_camera_id", camera.physicalCameraId)
                .put("width", camera.width)
                .put("height", camera.height)
            if (mode == ConnectionMode.CONTROL) {
                hello.put("event_id", nextEventId.incrementAndGet())
                    .put("display_rotation_degrees_cw", camera.displayRotationDegreesCw)
                    .put("preview_mirrored", camera.previewMirrored)
            }
            webSocket.send(hello.toString())
        }

        override fun onMessage(webSocket: WebSocket, text: String) {
            if (socket !== webSocket) return
            try {
                val message = JSONObject(text)
                require(message.optInt("v") == ProtocolVersion) { "Protocol v2 is required; update app and gateway together" }
                lastServerMessageNanos = System.nanoTime()
                when (message.optString("type")) {
                    "hello_ack" -> {
                        require(message.optInt("display_rotation_degrees_cw", -1) == camera.displayRotationDegreesCw &&
                            !message.optBoolean("preview_mirrored", true)) { "Fixed preview transform mismatch" }
                        acceptCameraParameters(message)
                        update(state.copy(connected = true, mode = "Ready", error = ""))
                    }
                    "calibration_hello_ack" -> {
                        acceptCameraParameters(message)
                        update(
                            state.copy(
                                connected = true,
                                mode = "Calibration streaming",
                                error = "",
                            )
                        )
                    }
                    "state" -> {
                        val command = message.optJSONObject("command")
                        update(
                            state.copy(
                                connected = true,
                                robotConnected = message.optBoolean("connected"),
                                robotEnabled = message.optBoolean("robot_enabled"),
                                teleopEnabled = message.optBoolean("teleop_enabled"),
                                moving = message.optBoolean("moving"),
                                mode = message.optString("mode", "Unknown"),
                                commandStatus = command?.optString("status") ?: "",
                                actualTcpPixel = message.tcpPixel("actual_tcp_pixel"),
                                targetTcpPixel = message.tcpPixel("target_tcp_pixel"),
                                error = if (command?.optBoolean("accepted", true) == false) {
                                    command.optString("message")
                                } else "",
                            )
                        )
                    }
                    "calibration_state" -> {
                        // The server emits one state response after consuming each JPEG. Use it
                        // as an acknowledgement so OkHttp can never accumulate a frame backlog.
                        val frameId = message.optLong("frame_id", 0)
                        val activeFrameId = calibrationFrameInFlight.get()
                        if (frameId == 0L || frameId == activeFrameId) {
                            calibrationFrameInFlight.compareAndSet(activeFrameId, 0)
                            calibrationFrameSentAtNanos.set(0)
                        }
                        update(
                            state.copy(
                                connected = true,
                                mode = if (message.optBoolean("ready")) "Tag tracking" else
                                    message.optString("status", "Waiting for tag"),
                                calibrationFrameCount = frameId,
                                calibrationFrameHz = message.optDouble("transport_hz", 0.0),
                                calibrationFrameBytes = message.optInt("frame_bytes", 0),
                                error = "",
                            )
                        )
                    }
                    "error" -> {
                        calibrationFrameInFlight.set(0)
                        calibrationFrameSentAtNanos.set(0)
                        update(state.copy(error = message.optString("message")))
                    }
                }
            } catch (error: Exception) {
                update(state.copy(error = "Invalid server response: ${error.message}"))
            }
        }

        override fun onClosing(webSocket: WebSocket, code: Int, reason: String) {
            webSocket.close(code, reason)
        }

        override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
            if (socket !== webSocket) return
            socket = null
            connectionMode = null
            calibrationFrameInFlight.set(0)
            calibrationFrameSentAtNanos.set(0)
            val detail = state.error
            val closeError = when {
                detail.isNotBlank() -> detail
                code == 1000 -> ""
                else -> reason
            }
            update(ServerState(error = closeError))
            onConnectionEnded()
        }

        override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
            if (socket !== webSocket) return
            Log.w("TeleopClient", "WebSocket failed", t)
            socket = null
            connectionMode = null
            calibrationFrameInFlight.set(0)
            calibrationFrameSentAtNanos.set(0)
            val responseDetail = response?.let { " (HTTP ${it.code})" } ?: ""
            update(
                ServerState(
                    error = (t.message ?: "Connection failed") + responseDetail,
                )
            )
            onConnectionEnded()
        }

        private fun acceptCameraParameters(message: JSONObject) {
            val physicalCameraId = message.optString("physical_camera_id")
            val width = message.optInt("width")
            val height = message.optInt("height")
            require(physicalCameraId.isNotBlank() && width > 0 && height > 0) {
                "Server acknowledgement has no valid camera parameters"
            }
            onCameraParameters(CameraGeometry(physicalCameraId, width, height))
        }
    }

    @Synchronized
    private fun update(value: ServerState) {
        state = value
        onState(value)
    }

    private fun JSONObject.tcpPixel(name: String): TcpPixel? {
        val value = optJSONObject(name) ?: return null
        val u = value.optDouble("u", Double.NaN)
        val v = value.optDouble("v", Double.NaN)
        if (!u.isFinite() || !v.isFinite()) return null
        return TcpPixel(u.toFloat(), v.toFloat())
    }

    private companion object {
        const val ProtocolVersion = 2
        const val CalibrationFrameAckTimeoutNanos = 2_000_000_000L
    }
}
