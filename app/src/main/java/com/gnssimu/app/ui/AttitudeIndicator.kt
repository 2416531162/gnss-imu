package com.gnssimu.app.ui

import androidx.compose.foundation.Canvas
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Rect
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.clipPath
import androidx.compose.ui.graphics.drawscope.rotate
import androidx.compose.ui.graphics.drawscope.translate
import androidx.compose.ui.text.TextMeasurer
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.drawText
import androidx.compose.ui.unit.sp
import kotlin.math.cos
import kotlin.math.min
import kotlin.math.sin

/**
 * 姿态仪：天地线随横滚转动、随俯仰上下移动，中间的车体符号固定。
 * 角度用 ROS 约定（横滚正 = 左高 = 向右倾，俯仰正 = 车头低）。
 * 车上坡度一般只有几度，刻度按 ±[rangeDeg] 放大显示。
 */
@androidx.compose.runtime.Composable
fun AttitudeIndicator(
    rollDeg: Double,
    pitchDeg: Double,
    valid: Boolean,
    textMeasurer: TextMeasurer,
    modifier: Modifier = Modifier,
    rangeDeg: Float = 10f,
) {
    Canvas(modifier) {
        val r = min(size.width, size.height) / 2f * 0.92f
        val c = Offset(size.width / 2f, size.height / 2f)
        val pxPerDeg = r / rangeDeg
        val roll = if (rollDeg.isFinite()) rollDeg.toFloat() else 0f
        val pitch = if (pitchDeg.isFinite()) pitchDeg.toFloat().coerceIn(-rangeDeg * 1.2f, rangeDeg * 1.2f) else 0f

        val circle = Path().apply { addOval(Rect(c, r)) }
        clipPath(circle) {
            // 车头低（俯仰正）→ 地面占更多 → 天地线上移
            rotate(-roll, c) {
                translate(0f, -pitch * pxPerDeg) {
                    drawRect(Palette.sky, Offset(c.x - 2 * r, c.y - 3 * r), Size(4 * r, 3 * r))
                    drawRect(Palette.ground, Offset(c.x - 2 * r, c.y), Size(4 * r, 3 * r))
                    drawLine(Color.White, Offset(c.x - 2 * r, c.y), Offset(c.x + 2 * r, c.y), strokeWidth = 3f)
                    // 俯仰刻度：每 2°，长短交替
                    for (d in -10..10) {
                        if (d == 0 || d % 2 != 0) continue
                        val y = c.y + d * pxPerDeg
                        val half = if (d % 4 == 0) r * 0.28f else r * 0.14f
                        drawLine(Color.White, Offset(c.x - half, y), Offset(c.x + half, y), strokeWidth = 2f)
                        if (d % 4 == 0) {
                            val label = textMeasurer.measure("${-d}", TextStyle(fontSize = 11.sp, color = Color.White))
                            drawText(label, topLeft = Offset(c.x + half + 6f, y - label.size.height / 2f))
                        }
                    }
                }
            }
        }
        // 外圈和横滚刻度（0、±5、±10、±20、±30°）
        drawCircle(Palette.border, r, c, style = Stroke(4f))
        for (a in listOf(-30, -20, -10, -5, 0, 5, 10, 20, 30)) {
            val ang = Math.toRadians((a - 90).toDouble())
            val len = if (a % 10 == 0) 0.12f else 0.07f
            val p1 = Offset(c.x + r * cos(ang).toFloat(), c.y + r * sin(ang).toFloat())
            val p2 = Offset(c.x + r * (1 - len) * cos(ang).toFloat(), c.y + r * (1 - len) * sin(ang).toFloat())
            drawLine(Palette.ink, p1, p2, strokeWidth = 3f)
        }
        // 横滚指针（随天地线转）
        rotate(-roll, c) {
            val tip = Offset(c.x, c.y - r * 0.86f)
            val tri = Path().apply {
                moveTo(tip.x, tip.y); lineTo(tip.x - r * 0.05f, tip.y + r * 0.09f); lineTo(tip.x + r * 0.05f, tip.y + r * 0.09f); close()
            }
            drawPath(tri, Color(0xFFFFD33D))
        }
        // 固定的车体符号
        val w = r * 0.42f
        drawLine(Color(0xFFFFD33D), Offset(c.x - w, c.y), Offset(c.x - w * 0.3f, c.y), strokeWidth = 7f, cap = StrokeCap.Round)
        drawLine(Color(0xFFFFD33D), Offset(c.x + w * 0.3f, c.y), Offset(c.x + w, c.y), strokeWidth = 7f, cap = StrokeCap.Round)
        drawCircle(Color(0xFFFFD33D), 7f, c)
        if (!valid) {
            drawCircle(Color(0x99FFFFFF), r, c)
            val t = textMeasurer.measure("IMU 无数据", TextStyle(fontSize = 18.sp, color = Palette.invalid))
            drawText(t, topLeft = Offset(c.x - t.size.width / 2f, c.y - t.size.height / 2f))
        }
    }
}
