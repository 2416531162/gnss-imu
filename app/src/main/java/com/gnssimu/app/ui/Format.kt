package com.gnssimu.app.ui

import androidx.compose.ui.graphics.Color
import com.gnssimu.core.HeightFusion
import com.gnssimu.core.HeightMode
import com.gnssimu.core.SideStatus
import com.gnssimu.core.Solution
import kotlin.math.abs

object Palette {
    val rtk = Color(0xFF1A7F37)
    val hold = Color(0xFFB7791F)
    val invalid = Color(0xFFCF222E)
    val left = Color(0xFF1F6FEB)
    val right = Color(0xFF8250DF)
    val raw = Color(0xFFB0B4BA)
    val sky = Color(0xFF6CB4EE)
    val ground = Color(0xFF9C6B3F)
    val ink = Color(0xFF1F2328)
    val muted = Color(0xFF656D76)
    val panel = Color(0xFFF6F8FA)
    val border = Color(0xFFD0D7DE)
}

fun statusColor(s: SideStatus) = when (s) {
    SideStatus.RTK -> Palette.rtk
    SideStatus.HOLD -> Palette.hold
    SideStatus.INVALID -> Palette.invalid
}

fun statusLabel(s: SideStatus, mode: HeightMode = HeightMode.RTK_LED) = when (s) {
    SideStatus.RTK -> if (mode == HeightMode.IMU_LED) "RTK 修正" else "RTK 固定"
    SideStatus.HOLD -> "IMU 推算"
    SideStatus.INVALID -> "不可用"
}

fun modeLabel(m: HeightMode) = when (m) {
    HeightMode.RTK_LED -> "RTK 主导"
    HeightMode.IMU_LED -> "IMU 主导"
}

fun solutionLabel(s: Solution) = HeightFusion.solutionName(s)

/** 米 → "12.345"（3 位小数）；无效 "—"。 */
fun m3(v: Double) = if (v.isFinite()) "%.3f".format(v) else "—"

/** 米 → 带符号毫米 "+12.3 mm"。 */
fun mmSigned(v: Double) = if (v.isFinite()) "%+.1f mm".format(v * 1000) else "—"

fun mm(v: Double) = if (v.isFinite()) "%.1f mm".format(v * 1000) else "—"

/** 横滚（ROS：正 = 左高）→ 文字。 */
fun rollText(deg: Double) = when {
    !deg.isFinite() -> "—"
    abs(deg) < 0.05 -> "水平 0.0°"
    deg > 0 -> "左高 %.1f°".format(deg)
    else -> "右高 %.1f°".format(-deg)
}

/** 俯仰（ROS：正 = 车头低）→ 文字。 */
fun pitchText(deg: Double) = when {
    !deg.isFinite() -> "—"
    abs(deg) < 0.05 -> "水平 0.0°"
    deg > 0 -> "车头低 %.1f°".format(deg)
    else -> "车头高 %.1f°".format(-deg)
}

/** 航向（东 0 逆时针）→ 方位角（北 0 顺时针）。 */
fun headingText(yawDeg: Double) =
    if (yawDeg.isFinite()) "%.1f°".format(((90.0 - yawDeg) % 360.0 + 360.0) % 360.0) else "—"
