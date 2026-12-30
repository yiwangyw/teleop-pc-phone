package dev.teleopfbs.androidmoba

import android.content.Context

data class OperatorConfig(
    val controlUrl: String = "wss://robot-pc.example.invalid:8765",
    val calibrationUrl: String = "wss://robot-pc.example.invalid:8766",
    val token: String = "",
    val physicalCameraId: String = "0",
    val imageWidth: Int = 1920,
    val imageHeight: Int = 1080,
)

object OperatorConfigStore {
    private const val NAME = "operator_config"

    fun load(context: Context): OperatorConfig {
        val values = context.getSharedPreferences(NAME, Context.MODE_PRIVATE)
        return OperatorConfig(
            controlUrl = values.getString("control_url", null)
                ?: OperatorConfig().controlUrl,
            calibrationUrl = values.getString("calibration_url", null)
                ?: OperatorConfig().calibrationUrl,
            token = values.getString("token", "") ?: "",
            physicalCameraId = values.getString("camera_id", "0") ?: "0",
            imageWidth = values.getInt("width", 1920),
            imageHeight = values.getInt("height", 1080),
        )
    }

    fun save(context: Context, config: OperatorConfig) {
        context.getSharedPreferences(NAME, Context.MODE_PRIVATE).edit()
            .putString("control_url", config.controlUrl.trim())
            .putString("calibration_url", config.calibrationUrl.trim())
            .putString("token", config.token.trim())
            .putString("camera_id", config.physicalCameraId.trim())
            .putInt("width", config.imageWidth)
            .putInt("height", config.imageHeight)
            .apply()
    }
}
