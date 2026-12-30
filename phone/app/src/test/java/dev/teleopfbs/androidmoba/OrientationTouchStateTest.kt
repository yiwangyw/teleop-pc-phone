package dev.teleopfbs.androidmoba

import kotlin.math.cos
import kotlin.math.sin
import org.junit.Assert.*
import org.junit.Test

class OrientationTouchStateTest {
    private fun point(degrees: Double, radius: Double = 57.0): Pair<Float, Float> {
        val angle = Math.toRadians(degrees)
        return (124 + radius * cos(angle)).toFloat() to (124 - radius * sin(angle)).toFloat()
    }

    @Test fun initialTouchAndStationaryFingerDoNotRotate() {
        val state = OrientationTouchState()
        assertEquals(listOf(OrientationEvent("roll_begin")), state.down(1, 181f, 124f, 0))
        assertTrue(state.move(1, 181f, 124f, 50).isEmpty())
        assertEquals(listOf(OrientationEvent("roll_end")), state.up(1))
        assertTrue(state.move(1, 124f, 67f, 90).isEmpty())
        assertNull(state.rollPosition)
    }

    @Test fun clockwiseAndCounterclockwiseProduceRelativeDisplacements() {
        val state = OrientationTouchState()
        state.down(1, 181f, 124f, 0)
        assertEquals(Math.PI / 2, state.move(1, 124f, 67f, 10).single().delta, 1e-6)
        assertEquals(-Math.PI / 2, state.move(1, 181f, 124f, 20).single().delta, 1e-6)
    }

    @Test fun crossingPiDoesNotJump() {
        val state = OrientationTouchState()
        val before = point(179.0)
        val after = point(-179.0)
        state.down(1, before.first, before.second, 0)
        assertEquals(Math.toRadians(2.0), state.move(1, after.first, after.second, 10).single().delta, 1e-6)
    }

    @Test fun invalidTrackingRegionPausesAndResumesWithABaseline() {
        for ((x, y) in listOf(124f to 124f, 230f to 124f)) {
            val state = OrientationTouchState()
            state.down(1, 181f, 124f, 0)
            assertTrue(state.move(1, x, y, 10).isEmpty())
            assertNull(state.rollPosition)
            assertTrue(state.move(1, 124f, 67f, 20).isEmpty())
            assertEquals(-Math.PI / 2, state.move(1, 181f, 124f, 30).single().delta, 1e-6)
            assertEquals(setOf(OrientationRegion.ROLL), state.activeRegions)
        }
    }

    @Test fun schedulingPauseReestablishesAngle() {
        val state = OrientationTouchState()
        state.down(1, 181f, 124f, 0)
        assertTrue(state.move(1, 124f, 67f, 200).isEmpty())
        assertEquals(-Math.PI / 2, state.move(1, 181f, 124f, 210).single().delta, 1e-6)
    }

    @Test fun ringsAndButtonsHaveVisibleNonInteractiveGaps() {
        assertNull(OrientationTouchState.hitRegion(124f, 124f))
        assertNull(OrientationTouchState.hitRegion(201f, 124f))
        val diagonal = point(45.0, 102.0)
        assertNull(OrientationTouchState.hitRegion(diagonal.first, diagonal.second))
        assertEquals(OrientationRegion.PITCH_UP, OrientationTouchState.hitRegion(124f, 22f))
        assertEquals(OrientationRegion.PITCH_DOWN, OrientationTouchState.hitRegion(124f, 226f))
        assertEquals(OrientationRegion.YAW_LEFT, OrientationTouchState.hitRegion(22f, 124f))
        assertEquals(OrientationRegion.YAW_RIGHT, OrientationTouchState.hitRegion(226f, 124f))
    }

    @Test fun pointerNeverTransfersBetweenRegions() {
        val state = OrientationTouchState()
        state.down(1, 181f, 124f, 0)
        assertTrue(state.move(1, 124f, 22f, 10).isEmpty())
        assertTrue(state.down(2, 124f, 67f, 10).isEmpty()) // one Roll owner
        assertFalse(state.owns(2))
        assertEquals(listOf(OrientationEvent("orientation_button_down", "yaw_left")), state.down(3, 22f, 124f, 10))
        assertTrue(state.move(3, 181f, 124f, 20).isEmpty())
        assertEquals(setOf(OrientationRegion.ROLL, OrientationRegion.YAW_LEFT), state.activeRegions)
        state.up(1)
        assertEquals(setOf(OrientationRegion.YAW_LEFT), state.activeRegions)
    }

    @Test fun outerButtonsReferenceCountPointersAndCancelAll() {
        val state = OrientationTouchState()
        assertEquals(1, state.down(1, 124f, 22f, 0).size)
        assertTrue(state.down(2, 124f, 22f, 0).isEmpty())
        assertTrue(state.up(1).isEmpty())
        assertTrue(state.move(2, -100f, -100f, 10).isEmpty())
        assertEquals(listOf(OrientationEvent("orientation_button_up", "pitch_up")), state.cancel())
        assertTrue(state.activeRegions.isEmpty())
        assertTrue(state.cancel().isEmpty())
    }

    @Test fun unrelatedTranslationPointerIsNeverOwnedOrConsumed() {
        val state = OrientationTouchState()
        assertTrue(state.down(42, -300f, 124f, 0).isEmpty())
        state.down(1, 181f, 124f, 0)
        assertFalse(state.owns(42))
        assertTrue(state.move(42, 124f, 22f, 20).isEmpty())
        assertTrue(state.up(42).isEmpty())
        assertTrue(state.owns(1))
    }
}
