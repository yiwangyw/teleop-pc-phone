package dev.teleopfbs.androidmoba

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.roundToInt

data class PreviewOrientation(val rotationDegreesCw: Int, val mirrored: Boolean) {
    companion object {
        /** Linear part of the calibrated-image -> displayed-preview pixel map. */
        fun fromLinearMap(a: Float, b: Float, c: Float, d: Float): PreviewOrientation {
            require(listOf(a, b, c, d).all { it.isFinite() }) { "Invalid preview transform" }
            val sx = hypot(a, c)
            val sy = hypot(b, d)
            require(sx > 1e-6f && sy > 1e-6f && abs(a * b + c * d) < 0.001f * sx * sy &&
                abs(sx - sy) < 0.001f * maxOf(sx, sy)) { "Preview transform must be an orthogonal uniform scale" }
            val degrees = Math.toDegrees(atan2(c.toDouble(), a.toDouble()))
            val quarter = (degrees / 90.0).roundToInt()
            require(abs(degrees - quarter * 90.0) < 0.1) { "Preview rotation must be a quarter turn" }
            return PreviewOrientation(((quarter % 4) + 4) % 4 * 90, a * d - b * c < 0)
        }
    }
}
