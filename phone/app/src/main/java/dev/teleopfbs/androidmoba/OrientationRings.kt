package dev.teleopfbs.androidmoba

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.offset
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.changedToDownIgnoreConsumed
import androidx.compose.ui.input.pointer.changedToUpIgnoreConsumed
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlin.math.cos
import kotlin.math.sin

@Composable
fun OrientationRings(enabled: Boolean, inputEpoch: Int, onEvent: (OrientationEvent) -> Unit) {
    val touch = remember { OrientationTouchState() }
    val emit by rememberUpdatedState(onEvent)
    var revision by remember { mutableIntStateOf(0) }
    val cyan = Color(0xFF65D5FF)
    Box(Modifier.size(248.dp), contentAlignment = Alignment.Center) {
        Canvas(
            Modifier.size(248.dp)
                .semantics { contentDescription = "End effector orientation. Drag inner ring for Roll; hold outer Pitch and Yaw buttons." }
                .pointerInput(enabled, inputEpoch) {
                    try {
                        if (enabled) awaitPointerEventScope {
                            while (true) {
                                val event = awaitPointerEvent()
                                event.changes.forEach { change ->
                                    val id = change.id.value
                                    val x = change.position.x * 248f / size.width
                                    val y = change.position.y * 248f / size.height
                                    val owned = touch.owns(id)
                                    val events = when {
                                        change.changedToUpIgnoreConsumed() -> touch.up(id)
                                        change.changedToDownIgnoreConsumed() && !change.isConsumed ->
                                            touch.down(id, x, y, change.uptimeMillis)
                                        change.pressed -> touch.move(id, x, y, change.uptimeMillis)
                                        else -> emptyList()
                                    }
                                    events.forEach(emit)
                                    if (owned || touch.owns(id)) change.consume()
                                }
                                revision++
                            }
                        }
                    } finally {
                        touch.cancel().forEach(emit)
                        revision++
                    }
                }
        ) {
            @Suppress("UNUSED_VARIABLE") val redraw = revision
            val unit = size.width / 248f
            val opacity = if (enabled) 1f else 0.35f
            val active = touch.activeRegions
            val starts = listOf(
                OrientationRegion.PITCH_UP to 232f, OrientationRegion.PITCH_DOWN to 52f,
                OrientationRegion.YAW_LEFT to 142f, OrientationRegion.YAW_RIGHT to -38f,
            )
            starts.forEach { (region, start) ->
                drawArc(
                    if (region in active) cyan.copy(alpha = opacity) else cyan.copy(alpha = 0.23f * opacity),
                    start, 76f, false, Offset(22f * unit, 22f * unit), Size(204f * unit, 204f * unit),
                    style = Stroke(32f * unit, cap = StrokeCap.Butt),
                )
            }
            drawCircle(cyan.copy(alpha = 0.16f * opacity), 57f * unit, style = Stroke(30f * unit))
            drawCircle(cyan.copy(alpha = 0.7f * opacity), 72f * unit, style = Stroke(1f * unit))
            drawCircle(cyan.copy(alpha = 0.7f * opacity), 42f * unit, style = Stroke(1f * unit))
            // Opposing circular direction arrows are a displacement cue, not buttons.
            for ((start, sweep) in listOf(200f to 105f, 125f to -105f)) {
                drawArc(cyan.copy(alpha = opacity), start, sweep, false,
                    Offset(67f * unit, 67f * unit), Size(114f * unit, 114f * unit), style = Stroke(2f * unit))
                val angle = Math.toRadians((start + sweep).toDouble())
                val radial = Offset(cos(angle).toFloat(), sin(angle).toFloat())
                val tangent = Offset(-radial.y, radial.x) * if (sweep > 0) 1f else -1f
                val tip = center + radial * (57f * unit)
                for (side in listOf(-1f, 1f)) {
                    val tail = tip - tangent * (8f * unit) + radial * (side * 4f * unit)
                    drawLine(cyan.copy(alpha = opacity), tip, tail, 2f * unit)
                }
            }
            touch.rollPosition?.let { (x, y) ->
                val point = Offset(x * unit, y * unit)
                drawLine(cyan.copy(alpha = 0.4f), center, point, 2f * unit)
                drawCircle(Color.White, 7f * unit, point)
                drawCircle(cyan, 10f * unit, point, style = Stroke(2f * unit))
            }
        }
        val textColor = Color.White.copy(alpha = if (enabled) 1f else 0.45f)
        Text("ROLL\nDRAG", color = textColor, fontSize = 13.sp, textAlign = TextAlign.Center)
        listOf(
            Triple("Pitch\nUp", 0, -102), Triple("Pitch\nDown", 0, 102),
            Triple("Yaw\nLeft", -102, 0), Triple("Yaw\nRight", 102, 0),
        ).forEach { (label, x, y) ->
            Text(label, Modifier.offset(x.dp, y.dp).width(52.dp), color = textColor,
                fontSize = 11.sp, lineHeight = 12.sp, textAlign = TextAlign.Center)
        }
    }
}
