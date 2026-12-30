package dev.teleopfbs.androidmoba

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.width
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.test.junit4.createAndroidComposeRule
import androidx.compose.ui.test.onNodeWithTag
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performTouchInput
import androidx.compose.ui.unit.Density
import androidx.compose.ui.unit.dp
import org.junit.Assert.*
import org.junit.Rule
import org.junit.Test

/** Production overlay and hit testing with identity camera mapping; no network or robot. */
class TwoHandControlsDeviceTest {
    @get:Rule val compose = createAndroidComposeRule<OrientationTestActivity>()
    private val orientation = mutableListOf<OrientationEvent>()
    private val depth = mutableListOf<Float>()
    private val drag = mutableListOf<String>()
    private val moves = mutableListOf<Pair<Float, Float>>()
    private val epoch = mutableIntStateOf(0)

    private fun showControls() {
        compose.setContent {
            BoxWithConstraints(Modifier.fillMaxSize(), contentAlignment = Alignment.Center) {
                val density = minOf(constraints.maxWidth / 960f, constraints.maxHeight / 540f)
                CompositionLocalProvider(LocalDensity provides Density(density, 1f)) {
                    AndroidMobaTheme {
                        Box(Modifier.width(960.dp).height(540.dp).testTag("workspace").background(Color.Black)) {
                            TcpDragOverlay(
                                state = ServerState(connected = true, teleopEnabled = true,
                                    actualTcpPixel = TcpPixel(640f, 270f)),
                                mapImagePoint = { x, y -> x * density to y * density },
                                mapViewPoint = { x, y -> x / density to y / density },
                                onDragBegin = { _, _ -> drag.add("begin") },
                                onDragMove = { x, y -> drag.add("move"); moves.add(x to y) },
                                onDragEnd = { drag.add("end") },
                                inputEpoch = epoch.intValue,
                                enabled = true,
                            )
                            TeleopControlOverlay(
                                connected = true, connectionMode = ConnectionMode.CONTROL,
                                enabled = true, inputEpoch = epoch.intValue,
                                onConnect = {}, onDisconnect = {}, onEnable = {},
                                onHold = { epoch.intValue++ }, onGripper = {}, onSettings = {},
                                onDepth = { depth.add(it) }, onOrientation = { orientation.add(it) },
                                onSpeedScale = {},
                            )
                        }
                    }
                }
            }
        }
    }

    @Test fun leftRollAndRightTranslationReleaseIndependently() = checkTwoHands(rotationFirst = true)

    @Test fun rightTranslationCanStartBeforeLeftRoll() = checkTwoHands(rotationFirst = false)

    private fun checkTwoHands(rotationFirst: Boolean) {
        showControls()
        compose.onNodeWithTag("workspace").performTouchInput {
            val unit = width / 960f
            // Left ring center = (150, 270); right finger acquires the TCP marker.
            if (rotationFirst) {
                down(10, Offset(207f, 270f) * unit)
                down(20, Offset(640f, 270f) * unit)
            } else {
                down(20, Offset(640f, 270f) * unit)
                down(10, Offset(207f, 270f) * unit)
            }
            moveTo(10, Offset(190.305f, 229.695f) * unit)
            moveTo(20, Offset(660f, 285f) * unit)
        }
        compose.runOnIdle {
            assertEquals("roll_begin", orientation.first().type)
            assertTrue(orientation.any { it.type == "roll_delta" && it.delta > 0 })
            assertEquals(listOf("begin", "move"), drag)
            assertEquals(660f, moves.last().first, 0.1f)
            assertEquals(285f, moves.last().second, 0.1f)
        }
        compose.onNodeWithTag("workspace").performTouchInput {
            val unit = width / 960f
            if (rotationFirst) {
                up(10)
                moveTo(20, Offset(680f, 290f) * unit)
            } else {
                up(20)
                // Re-establish the angle baseline in case the assertions took >100ms.
                moveTo(10, Offset(190.305f, 229.695f) * unit)
                moveTo(10, Offset(150f, 213f) * unit)
            }
        }
        compose.runOnIdle {
            if (rotationFirst) {
                assertEquals("roll_end", orientation.last().type)
                assertFalse(orientation.last().cancelled)
                assertEquals("move", drag.last())
                assertEquals(680f, moves.last().first, 0.1f)
            } else {
                assertEquals("end", drag.last())
                assertEquals("roll_delta", orientation.last().type)
                assertFalse(orientation.any { it.type == "roll_end" })
            }
        }
        compose.onNodeWithTag("workspace").performTouchInput { up(if (rotationFirst) 20 else 10) }
        compose.runOnIdle {
            assertEquals("end", drag.last())
            assertEquals("roll_end", orientation.last().type)
            assertFalse(orientation.any { it.type.startsWith("orientation_button") })
        }
    }

    @Test fun leftPitchAndRightDepthWorkTogetherAndHoldClearsBoth() {
        showControls()
        compose.onNodeWithTag("workspace").performTouchInput {
            val unit = width / 960f
            down(10, Offset(150f, 168f) * unit) // left Pitch Up
            down(20, Offset(905f, 210f) * unit) // right depth, above center
        }
        compose.runOnIdle {
            assertEquals("pitch_up", orientation.single().action)
            assertEquals("orientation_button_down", orientation.single().type)
            assertTrue(depth.last() > 0f)
            assertTrue(drag.isEmpty())
        }
        val workspace = compose.onNodeWithTag("workspace").fetchSemanticsNode().boundsInRoot
        val hold = compose.onNodeWithText("HOLD").fetchSemanticsNode().boundsInRoot
        compose.onNodeWithTag("workspace").performTouchInput {
            down(30, hold.center - workspace.topLeft)
            up(30)
        }
        compose.runOnIdle {
            assertEquals(1, epoch.intValue)
            assertEquals("orientation_button_up", orientation.last().type)
            assertEquals(0f, depth.last())
        }
        compose.onNodeWithTag("workspace").performTouchInput {
            val unit = width / 960f
            moveTo(10, Offset(180f, 180f) * unit)
            moveTo(20, Offset(905f, 190f) * unit)
            up(10)
            up(20)
        }
        compose.runOnIdle {
            assertEquals(2, orientation.size)
            assertEquals(0f, depth.last())
        }
    }
}
