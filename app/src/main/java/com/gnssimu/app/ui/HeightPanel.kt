package com.gnssimu.app.ui

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.text.TextMeasurer
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.gnssimu.app.TrendPoint
import com.gnssimu.core.HeightMode
import com.gnssimu.core.SideOutput
import com.gnssimu.core.SideStatus

/**
 * 一侧天线的高程面板：大字高程（归零后显示相对高程，否则椭球高）、状态、精度、原始对比、最近 60 s 曲线。
 */
@Composable
fun HeightPanel(
    title: String,
    accent: Color,
    side: SideOutput?,
    trend: List<TrendPoint>,
    zeroed: Boolean,
    textMeasurer: TextMeasurer,
    modifier: Modifier = Modifier,
    mode: HeightMode = HeightMode.RTK_LED,
) {
    val status = side?.status ?: SideStatus.INVALID
    val sc = statusColor(status)
    Column(
        modifier
            .border(2.dp, if (status == SideStatus.INVALID) Palette.invalid else Palette.border, RoundedCornerShape(12.dp))
            .background(Color.White, RoundedCornerShape(12.dp))
            .padding(14.dp),
        verticalArrangement = Arrangement.spacedBy(6.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Box(Modifier.size(12.dp).background(accent, CircleShape))
            Spacer(Modifier.width(8.dp))
            Text(title, fontSize = 20.sp, fontWeight = FontWeight.Bold, color = Palette.ink)
            Spacer(Modifier.weight(1f))
            Text(
                statusLabel(status, mode), color = Color.White, fontSize = 14.sp, fontWeight = FontWeight.Bold,
                modifier = Modifier.background(sc, RoundedCornerShape(6.dp)).padding(horizontal = 10.dp, vertical = 3.dp),
            )
        }

        Text(if (zeroed) "相对高程（m）" else "椭球高（m）· 未归零", fontSize = 13.sp, color = Palette.muted)
        val big = if (zeroed) side?.relativeM else side?.heightM
        Text(
            m3(big ?: Double.NaN),
            fontSize = 54.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace,
            color = if (status == SideStatus.INVALID) Palette.muted else Palette.ink,
            maxLines = 1,
        )

        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Metric("精度 1σ", mm(side?.sigmaM ?: Double.NaN))
            Metric("融合−原始", mmSigned((side?.heightM ?: Double.NaN) - (side?.rawM ?: Double.NaN)))
            Metric("解状态", side?.let { solutionLabel(it.solution) } ?: "—")
        }
        if (zeroed) Text("椭球高 ${m3(side?.heightM ?: Double.NaN)} m", fontSize = 13.sp, color = Palette.muted)

        Text(
            side?.reason?.ifEmpty { " " } ?: "无数据",
            fontSize = 13.sp, color = if (status == SideStatus.RTK) Palette.muted else sc,
            maxLines = 2, overflow = TextOverflow.Ellipsis, modifier = Modifier.height(36.dp),
        )
        TrendChart(trend, accent, textMeasurer, Modifier.fillMaxWidth().weight(1f))
    }
}

@Composable
private fun Metric(label: String, value: String) {
    Column {
        Text(label, fontSize = 12.sp, color = Palette.muted)
        Text(value, fontSize = 16.sp, fontWeight = FontWeight.Medium, fontFamily = FontFamily.Monospace, color = Palette.ink)
    }
}
