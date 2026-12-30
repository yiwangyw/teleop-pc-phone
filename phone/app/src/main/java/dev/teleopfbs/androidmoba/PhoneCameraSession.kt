package dev.teleopfbs.androidmoba

import android.content.Context
import android.graphics.Matrix
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraManager
import android.util.Size
import androidx.camera.camera2.interop.Camera2Interop
import androidx.camera.camera2.interop.Camera2CameraInfo
import androidx.camera.camera2.interop.ExperimentalCamera2Interop
import androidx.camera.core.CameraSelector
import androidx.camera.core.ImageAnalysis
import androidx.camera.core.ImageProxy
import androidx.camera.core.Preview
import androidx.camera.core.UseCaseGroup
import androidx.camera.core.resolutionselector.ResolutionSelector
import androidx.camera.core.resolutionselector.ResolutionStrategy
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.camera.view.PreviewView
import androidx.camera.view.TransformExperimental
import androidx.camera.view.transform.CoordinateTransform
import androidx.camera.view.transform.ImageProxyTransformFactory
import androidx.core.content.ContextCompat
import androidx.lifecycle.LifecycleOwner
import java.io.ByteArrayOutputStream
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicLong
import java.util.concurrent.atomic.AtomicReference

data class CameraGeometry(
    val physicalCameraId: String,
    val width: Int,
    val height: Int,
    val displayRotationDegreesCw: Int? = null,
    val previewMirrored: Boolean? = null,
)

@androidx.annotation.OptIn(markerClass = [ExperimentalCamera2Interop::class, TransformExperimental::class])
class PhoneCameraSession(
    private val context: Context,
    private val lifecycleOwner: LifecycleOwner,
    private val config: () -> OperatorConfig,
    private val onReady: (CameraGeometry) -> Unit,
    private val onError: (String) -> Unit,
    private val canSendCalibrationFrame: () -> Boolean,
    private val onCalibrationJpeg: (ByteArray) -> Unit,
) {
    private val analysisExecutor = Executors.newSingleThreadExecutor()
    private val forwardViewTransform = AtomicReference<Matrix?>(null)
    private val inverseViewTransform = AtomicReference<Matrix?>(null)
    private val calibrationEnabled = AtomicBoolean(false)
    private val lastJpegNanos = AtomicLong(0)
    @Volatile private var geometry: CameraGeometry? = null
    @Volatile private var cameraProvider: ProcessCameraProvider? = null
    @Volatile private var previewUseCase: Preview? = null
    @Volatile private var analysisUseCase: ImageAnalysis? = null

    fun bind(previewView: PreviewView) {
        val desired = config()
        val future = ProcessCameraProvider.getInstance(context)
        future.addListener(
            {
                try {
                    val provider = future.get()
                    val cameraManager = context.getSystemService(CameraManager::class.java)
                    val logicalCameraId = cameraManager.cameraIdList.firstOrNull { cameraId ->
                        cameraId == desired.physicalCameraId ||
                            cameraManager.getCameraCharacteristics(cameraId)
                                .physicalCameraIds.contains(desired.physicalCameraId)
                    } ?: throw IllegalArgumentException(
                        "Physical camera ID ${desired.physicalCameraId} is unavailable"
                    )
                    val lensFacing = cameraManager.getCameraCharacteristics(logicalCameraId)
                        .get(CameraCharacteristics.LENS_FACING)
                    if (lensFacing != CameraCharacteristics.LENS_FACING_BACK) {
                        throw IllegalArgumentException("The selected camera is not rear-facing")
                    }
                    val selector = CameraSelector.Builder()
                        .addCameraFilter { cameras ->
                            cameras.filter {
                                Camera2CameraInfo.from(it).cameraId == logicalCameraId
                            }
                        }
                        .build()
                    val resolution = ResolutionSelector.Builder()
                        .setResolutionStrategy(
                            ResolutionStrategy(
                                Size(desired.imageWidth, desired.imageHeight),
                                ResolutionStrategy.FALLBACK_RULE_CLOSEST_HIGHER_THEN_LOWER,
                            )
                        )
                        .build()
                    val previewBuilder = Preview.Builder()
                    val analysisBuilder = ImageAnalysis.Builder()
                        .setResolutionSelector(resolution)
                        .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
                        .setOutputImageFormat(ImageAnalysis.OUTPUT_IMAGE_FORMAT_RGBA_8888)
                    if (logicalCameraId != desired.physicalCameraId) {
                        Camera2Interop.Extender(previewBuilder)
                            .setPhysicalCameraId(desired.physicalCameraId)
                        Camera2Interop.Extender(analysisBuilder)
                            .setPhysicalCameraId(desired.physicalCameraId)
                    }
                    val preview = previewBuilder.build().also {
                        it.surfaceProvider = previewView.surfaceProvider
                    }
                    val analysis = analysisBuilder.build()
                    analysis.setAnalyzer(analysisExecutor) { image -> analyze(image, previewView) }
                    previewView.scaleType = PreviewView.ScaleType.FIT_CENTER
                    previewView.post {
                        try {
                            val viewPort = previewView.viewPort
                                ?: throw IllegalStateException("Camera viewport is unavailable")
                            provider.unbindAll()
                            provider.bindToLifecycle(
                                lifecycleOwner,
                                selector,
                                UseCaseGroup.Builder()
                                    .setViewPort(viewPort)
                                    .addUseCase(preview)
                                    .addUseCase(analysis)
                                    .build(),
                            )
                            cameraProvider = provider
                            previewUseCase = preview
                            analysisUseCase = analysis
                        } catch (error: Exception) {
                            onError(error.message ?: "Could not bind the selected camera")
                        }
                    }
                } catch (error: Exception) {
                    onError(error.message ?: "Could not open the selected camera")
                }
            },
            ContextCompat.getMainExecutor(context),
        )
    }

    fun setCalibrationStreaming(enabled: Boolean) {
        calibrationEnabled.set(enabled)
    }

    fun mapViewPoint(x: Float, y: Float): Pair<Float, Float>? {
        val matrix = inverseViewTransform.get() ?: return null
        val points = floatArrayOf(x, y)
        matrix.mapPoints(points)
        val current = geometry ?: return null
        if (points[0] < 0f || points[1] < 0f ||
            points[0] >= current.width || points[1] >= current.height
        ) return null
        return points[0] to points[1]
    }

    fun mapImagePoint(x: Float, y: Float): Pair<Float, Float>? {
        val matrix = forwardViewTransform.get() ?: return null
        val points = floatArrayOf(x, y)
        matrix.mapPoints(points)
        if (!points[0].isFinite() || !points[1].isFinite()) return null
        return points[0] to points[1]
    }

    fun close() {
        val provider = cameraProvider
        val preview = previewUseCase
        val analysis = analysisUseCase
        cameraProvider = null
        previewUseCase = null
        analysisUseCase = null
        if (provider != null && preview != null && analysis != null) {
            ContextCompat.getMainExecutor(context).execute {
                provider.unbind(preview, analysis)
            }
        }
        analysisExecutor.shutdownNow()
    }

    private fun analyze(image: ImageProxy, previewView: PreviewView) {
        try {
            val desired = config()
            val width = image.width
            val height = image.height
            val sourceFactory = ImageProxyTransformFactory().apply {
                isUsingCropRect = true
                isUsingRotationDegrees = false
            }
            val source = sourceFactory.getOutputTransform(image)
            ContextCompat.getMainExecutor(context).execute {
                val target = previewView.outputTransform ?: return@execute
                val forward = Matrix()
                CoordinateTransform(source, target).transform(forward)
                try {
                    val values = FloatArray(9)
                    forward.getValues(values)
                    require(values[6] == 0f && values[7] == 0f && values[8] == 1f) {
                        "Perspective preview transform is unsupported"
                    }
                    val orientation = PreviewOrientation.fromLinearMap(
                        values[0], values[1], values[3], values[4],
                    )
                    val inverse = Matrix()
                    check(forward.invert(inverse)) { "Preview transform is singular" }
                    forwardViewTransform.set(forward)
                    inverseViewTransform.set(inverse)
                    val current = CameraGeometry(
                        desired.physicalCameraId, width, height,
                        orientation.rotationDegreesCw, orientation.mirrored,
                    )
                    if (geometry != current) {
                        geometry = current
                        onReady(current)
                    }
                } catch (error: Exception) {
                    forwardViewTransform.set(null)
                    inverseViewTransform.set(null)
                    geometry = null
                    onError(error.message ?: "Preview transform is invalid")
                }
            }
            val now = System.nanoTime()
            if (calibrationEnabled.get() && canSendCalibrationFrame() &&
                now - lastJpegNanos.get() >= CalibrationFrameIntervalNanos &&
                lastJpegNanos.getAndSet(now) <= now - CalibrationFrameIntervalNanos
            ) {
                onCalibrationJpeg(toJpeg(image))
            }
        } finally {
            image.close()
        }
    }

    private fun toJpeg(image: ImageProxy): ByteArray {
        val bitmap = image.toBitmap()
        return ByteArrayOutputStream().use { output ->
            check(bitmap.compress(android.graphics.Bitmap.CompressFormat.JPEG, 90, output))
            bitmap.recycle()
            output.toByteArray()
        }
    }

    private companion object {
        // Five frames per second is enough for hand-eye sampling and keeps a
        // 1920x1440 JPEG stream comfortably below typical Wi-Fi throughput.
        const val CalibrationFrameIntervalNanos = 200_000_000L
    }
}
