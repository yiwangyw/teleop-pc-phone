package dev.teleopfbs.androidmoba

import android.Manifest
import androidx.camera.view.PreviewView
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Row
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.test.junit4.createAndroidComposeRule
import androidx.compose.ui.test.onNodeWithTag
import androidx.compose.ui.test.performTouchInput
import androidx.compose.ui.viewinterop.AndroidView
import androidx.test.rule.GrantPermissionRule
import org.junit.Assert.*
import org.junit.Rule
import org.junit.Test
import java.util.concurrent.atomic.AtomicReference

/** Runs on a phone with in-memory event sinks only. Does not connect to a robot. */
class OrientationDeviceTest {
    @get:Rule val compose = createAndroidComposeRule<OrientationTestActivity>()
    @get:Rule val cameraPermission = GrantPermissionRule.grant(Manifest.permission.CAMERA)

    @Test fun rollAndDepthKeepTheirOwnPointersAndReleaseIndependently() {
        val events = mutableListOf<OrientationEvent>()
        val depth = mutableListOf<Float>()
        compose.setContent {
            Row(Modifier.testTag("controls").background(Color.Black)) {
                VerticalDepthSlider({ depth.add(it) }, true, 0)
                OrientationRings(true, 0) { events.add(it) }
            }
        }
        compose.onNodeWithTag("controls").performTouchInput {
            val unit = width / 306f // 58dp depth + 248dp rings
            down(10, Offset(29f, 55f) * unit)
            down(20, Offset(239f, 124f) * unit) // inner right: center 182 + 57
            moveTo(20, Offset(222.305f, 83.695f) * unit)
        }
        compose.runOnIdle {
            assertTrue(depth.last() > 0f)
            assertEquals("roll_begin", events.first().type)
            assertTrue(events.any { it.type == "roll_delta" && it.delta > 0 })
            assertFalse(events.any { it.type.startsWith("orientation_button") })
        }
        compose.onNodeWithTag("controls").performTouchInput { up(20) }
        compose.runOnIdle { assertTrue(depth.last() > 0f) }
        compose.onNodeWithTag("controls").performTouchInput { up(10) }
        compose.runOnIdle {
            assertEquals(0f, depth.last())
            assertEquals("roll_end", events.last().type)
            assertFalse(events.last().cancelled)
        }
    }

    @Test fun outerDragNeverSwitchesRegionAndStationaryRollNeverSpins() {
        val events = mutableListOf<OrientationEvent>()
        compose.setContent { Row(Modifier.testTag("rings")) { OrientationRings(true, 0) { events.add(it) } } }
        compose.onNodeWithTag("rings").performTouchInput {
            val unit = width / 248f
            down(1, Offset(124f, 22f) * unit)
            moveTo(1, Offset(226f, 124f) * unit)
            advanceEventTime(500)
            up(1)
            down(2, Offset(181f, 124f) * unit)
            advanceEventTime(500)
            moveTo(2, Offset(181f, 124f) * unit)
            up(2)
        }
        compose.runOnIdle {
            assertEquals(listOf("orientation_button_down", "orientation_button_up", "roll_begin", "roll_end"), events.map { it.type })
            assertEquals(listOf("pitch_up", "pitch_up"), events.take(2).map { it.action })
        }
    }

    @Test fun epochResetCancelsAllHeldPointersWithoutReacquiring() {
        val epoch = mutableIntStateOf(0)
        val events = mutableListOf<OrientationEvent>()
        compose.setContent { Row(Modifier.testTag("rings")) { OrientationRings(true, epoch.intValue) { events.add(it) } } }
        compose.onNodeWithTag("rings").performTouchInput {
            val unit = width / 248f
            down(1, Offset(181f, 124f) * unit)
            down(2, Offset(124f, 22f) * unit)
        }
        compose.runOnIdle { epoch.intValue++ }
        compose.waitForIdle()
        compose.runOnIdle {
            assertTrue(events.any { it.type == "roll_end" && it.cancelled })
            assertTrue(events.any { it.type == "orientation_button_up" })
        }
        compose.onNodeWithTag("rings").performTouchInput {
            moveTo(1, Offset(width * 0.5f, height * 0.27f))
            up(1)
            up(2)
        }
        compose.runOnIdle { assertEquals(4, events.size) }
    }

    @Test fun fixedRearCameraHasExpectedUnmirroredLandscapeTransform() {
        val geometry = AtomicReference<CameraGeometry?>(null)
        val error = AtomicReference<String?>(null)
        var session: PhoneCameraSession? = null
        compose.setContent {
            AndroidView(factory = { context ->
                PreviewView(context).also { preview ->
                    session = PhoneCameraSession(
                        context, compose.activity,
                        { OperatorConfig(physicalCameraId = "0", imageWidth = 1920, imageHeight = 1440) },
                        { geometry.set(it) }, { error.set(it) }, { false }, {},
                    ).also { it.bind(preview) }
                }
            })
        }
        try {
            compose.waitUntil(20_000) { geometry.get() != null || error.get() != null }
            assertNull(error.get())
            assertEquals(CameraGeometry("0", 1920, 1440, 0, false), geometry.get())
        } finally {
            compose.runOnIdle { session?.close() }
        }
    }
}
