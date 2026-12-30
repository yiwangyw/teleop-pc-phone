package dev.teleopfbs.androidmoba

import android.Manifest
import android.content.pm.PackageManager
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.core.content.ContextCompat
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.lifecycle.viewmodel.compose.viewModel

class MainActivity : ComponentActivity() {
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        setContent {
            val viewModel: MobaTeleopViewModel = viewModel()
            val config by viewModel.config.collectAsStateWithLifecycle()
            val server by viewModel.server.collectAsStateWithLifecycle()
            val camera by viewModel.camera.collectAsStateWithLifecycle()
            val cameraError by viewModel.cameraError.collectAsStateWithLifecycle()
            val connectionMode by viewModel.connectionMode.collectAsStateWithLifecycle()
            val inputEpoch by viewModel.inputEpoch.collectAsStateWithLifecycle()
            var cameraPermission by remember {
                mutableStateOf(
                    ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) ==
                        PackageManager.PERMISSION_GRANTED
                )
            }
            val permissionRequest = rememberLauncherForActivityResult(
                ActivityResultContracts.RequestPermission()
            ) { granted -> cameraPermission = granted }
            LaunchedEffect(Unit) {
                if (!cameraPermission) permissionRequest.launch(Manifest.permission.CAMERA)
            }
            AndroidMobaTheme {
                MobaTeleopScreen(
                    cameraPermission = cameraPermission,
                    config = config,
                    server = server,
                    camera = camera,
                    cameraError = cameraError,
                    connectionMode = connectionMode,
                    inputEpoch = inputEpoch,
                    lifecycleOwner = this,
                    onCameraReady = viewModel::cameraReady,
                    onCameraError = viewModel::cameraError,
                    canSendCalibrationFrame = viewModel::canSendCalibrationFrame,
                    onCalibrationJpeg = viewModel::calibrationFrame,
                    onSaveConfig = viewModel::saveConfig,
                    onConnect = viewModel::connect,
                    onDisconnect = viewModel::disconnect,
                    onEnable = viewModel::enable,
                    onHold = viewModel::hold,
                    onDragBegin = viewModel::dragBegin,
                    onDragMove = viewModel::dragMove,
                    onDragEnd = viewModel::dragEnd,
                    onDepth = viewModel::depth,
                    onOrientation = viewModel::orientation,
                    onGripper = viewModel::gripper,
                    onSpeedScale = viewModel::speedScale,
                )
            }
        }
    }
}
