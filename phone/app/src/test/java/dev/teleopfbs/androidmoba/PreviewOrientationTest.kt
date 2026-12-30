package dev.teleopfbs.androidmoba

import org.junit.Assert.*
import org.junit.Test

class PreviewOrientationTest {
    @Test fun actualPixelMapReportsAllQuarterTurns() {
        assertEquals(PreviewOrientation(0, false), PreviewOrientation.fromLinearMap(2f, 0f, 0f, 2f))
        assertEquals(PreviewOrientation(90, false), PreviewOrientation.fromLinearMap(0f, -2f, 2f, 0f))
        assertEquals(PreviewOrientation(180, false), PreviewOrientation.fromLinearMap(-2f, 0f, 0f, -2f))
        assertEquals(PreviewOrientation(270, false), PreviewOrientation.fromLinearMap(0f, 2f, -2f, 0f))
    }

    @Test fun reflectionIsExplicitlyReportedInsteadOfDisguisedAsRotation() {
        assertTrue(PreviewOrientation.fromLinearMap(-2f, 0f, 0f, 2f).mirrored)
        assertTrue(PreviewOrientation.fromLinearMap(0f, 2f, 2f, 0f).mirrored)
    }

    @Test fun invalidMapsCannotArmOrientationControls() {
        listOf(floatArrayOf(0f, 0f, 0f, 0f), floatArrayOf(1f, 0.2f, 0f, 1f),
            floatArrayOf(1f, 0f, 0f, 2f), floatArrayOf(Float.NaN, 0f, 0f, 1f),
            floatArrayOf(0.707f, -0.707f, 0.707f, 0.707f)).forEach { m ->
            assertThrows(IllegalArgumentException::class.java) { PreviewOrientation.fromLinearMap(m[0], m[1], m[2], m[3]) }
        }
    }
}
