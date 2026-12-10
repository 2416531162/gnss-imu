package com.gnssimu.app.ui

import androidx.compose.foundation.Canvas
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.text.TextMeasurer
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.drawText
import androidx.compose.ui.unit.sp
import com.gnssimu.app.TrendPoint
import kotlin.math.max

/**
 * 最近 [spanS] 秒高程曲线：灰色 RTK 原始，彩色融合。纵轴以最新融合值为 0，单位 mm，量程至少 ±[minHalfMm]。
 */
@Composable
fun TrendChart(
    points: List<TrendPoint>,
    color: Color,
    textMeasurer: TextMeasurer,
    modifier: Modifier = Modifier,
    spanS: Double = 60.0,
    minHalfMm: Double = 20.0,
) {
    Canvas(modifier) {
        drawRect(Palette.panel)
        if (points.size < 2) return@Canvas
        val tEnd = points.last().t
        val ref = points.last().fused
        var half = minHalfMm / 1000
        for (p in points) {
            if (p.fused.isFinite()) half = max(half, kotlin.math.abs(p.fused - ref))
            if (p.raw.isFinite()) half = max(half, kotlin.math.abs(p.raw - ref))
        }
        half *= 1.1
        fun x(t: Double) = ((t - (tEnd - spanS)) / spanS * size.width).toFloat()
        fun y(h: Double) = (size.height / 2 - (h - ref) / half * size.height / 2).toFloat()

        // 0 线和 ±10 mm 线
        drawLine(Palette.border, Offset(0f, size.height / 2), Offset(size.width, size.height / 2), 2f)
        for (s in listOf(-1, 1)) {
            val yy = y(ref + s * 0.01)
            if (yy in 0f..size.height) drawLine(Color(0xFFE6E9EC), Offset(0f, yy), Offset(size.width, yy), 1f)
        }

        fun line(sel: (TrendPoint) -> Double, c: Color, w: Float) {
            val path = Path(); var started = false
            for (p in points) {
                val v = sel(p)
                if (!v.isFinite()) { started = false; continue }
                if (!started) { path.moveTo(x(p.t), y(v)); started = true } else path.lineTo(x(p.t), y(v))
            }
            drawPath(path, c, style = Stroke(w))
        }
        line({ it.raw }, Palette.raw, 2f)
        line({ it.fused }, color, 4f)

        val style = TextStyle(fontSize = 11.sp, color = Palette.muted)
        drawText(textMeasurer.measure("+%.0f mm".format(half * 1000), style), topLeft = Offset(6f, 4f))
        val lo = textMeasurer.measure("−%.0f mm".format(half * 1000), style)
        drawText(lo, topLeft = Offset(6f, size.height - lo.size.height - 4f))
        val span = textMeasurer.measure("${spanS.toInt()} s", style)
        drawText(span, topLeft = Offset(size.width - span.size.width - 6f, size.height - span.size.height - 4f))
    }
}
