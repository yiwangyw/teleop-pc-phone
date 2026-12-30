package dev.teleopfbs.androidmoba

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

enum class OrientationRegion(val action: String?) {
    ROLL(null), PITCH_UP("pitch_up"), PITCH_DOWN("pitch_down"),
    YAW_LEFT("yaw_left"), YAW_RIGHT("yaw_right"),
}

data class OrientationEvent(
    val type: String, val action: String? = null, val delta: Double = 0.0,
    val cancelled: Boolean = false,
)

/** Coordinates are in the 248-unit design square. One immutable region per pointer. */
class OrientationTouchState {
    private val owners = mutableMapOf<Long, OrientationRegion>()
    private var rollAngle: Double? = null
    private var lastRollTimeMs: Long? = null
    var rollPosition: Pair<Float, Float>? = null
        private set
    val activeRegions: Set<OrientationRegion> get() = owners.values.toSet()
    fun owns(id: Long): Boolean = id in owners

    fun down(id: Long, x: Float, y: Float, timeMs: Long): List<OrientationEvent> {
        if (owns(id)) return emptyList()
        val region = hitRegion(x, y) ?: return emptyList()
        if (region == OrientationRegion.ROLL && OrientationRegion.ROLL in owners.values) return emptyList()
        val alreadyPressed = region in owners.values
        owners[id] = region
        if (region == OrientationRegion.ROLL) {
            rollAngle = angle(x, y)
            lastRollTimeMs = timeMs
            rollPosition = x to y
            return listOf(OrientationEvent("roll_begin"))
        }
        return if (alreadyPressed) emptyList() else listOf(OrientationEvent("orientation_button_down", region.action))
    }

    fun move(id: Long, x: Float, y: Float, timeMs: Long): List<OrientationEvent> {
        if (owners[id] != OrientationRegion.ROLL) return emptyList()
        val radius = hypot(x - CENTER, y - CENTER)
        if (!radius.isFinite() || radius !in 32f..82f) {
            rollAngle = null
            lastRollTimeMs = null
            rollPosition = null
            return emptyList()
        }
        val current = angle(x, y)
        val previous = rollAngle
        val lastTime = lastRollTimeMs
        rollAngle = current
        lastRollTimeMs = timeMs
        rollPosition = x to y
        // Resume from a baseline after a UI scheduling pause, never jump to the finger.
        if (previous == null || lastTime == null || timeMs - lastTime !in 0..100) return emptyList()
        val delta = atan2(sin(current - previous), cos(current - previous))
        return if (delta == 0.0) emptyList() else listOf(OrientationEvent("roll_delta", delta = delta))
    }

    fun up(id: Long): List<OrientationEvent> {
        val region = owners.remove(id) ?: return emptyList()
        if (region == OrientationRegion.ROLL) {
            rollAngle = null
            lastRollTimeMs = null
            rollPosition = null
            return listOf(OrientationEvent("roll_end"))
        }
        return if (region in owners.values) emptyList() else listOf(OrientationEvent("orientation_button_up", region.action))
    }

    fun cancel(): List<OrientationEvent> = owners.keys.toList().flatMap(::up).map {
        if (it.type == "roll_end") it.copy(cancelled = true) else it
    }

    companion object {
        const val CENTER = 124f
        private fun angle(x: Float, y: Float): Double = atan2((CENTER - y).toDouble(), (x - CENTER).toDouble())

        fun hitRegion(x: Float, y: Float): OrientationRegion? {
            val radius = hypot(x - CENTER, y - CENTER)
            if (!radius.isFinite()) return null
            if (radius in 42f..72f) return OrientationRegion.ROLL
            if (radius !in 86f..118f) return null
            val degrees = angle(x, y) * 180.0 / PI
            return when {
                abs(degrees - 90) <= 38 -> OrientationRegion.PITCH_UP
                abs(degrees + 90) <= 38 -> OrientationRegion.PITCH_DOWN
                abs(degrees) <= 38 -> OrientationRegion.YAW_RIGHT
                abs(degrees) >= 142 -> OrientationRegion.YAW_LEFT
                else -> null
            }
        }
    }
}
