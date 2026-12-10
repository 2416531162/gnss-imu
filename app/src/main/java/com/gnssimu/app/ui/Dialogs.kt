package com.gnssimu.app.ui

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.SegmentedButton
import androidx.compose.material3.SegmentedButtonDefaults
import androidx.compose.material3.SingleChoiceSegmentedButtonRow
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.gnssimu.app.SavedBias
import com.gnssimu.core.BiasCalResult
import com.gnssimu.core.ImuLedStatus
import com.gnssimu.core.KnownPoint

private val pointLabels = listOf(KnownPoint.CENTER to "车体中心", KnownPoint.LEFT to "左控制点", KnownPoint.RIGHT to "右控制点")

@Composable
private fun PointPicker(point: KnownPoint, onPick: (KnownPoint) -> Unit) {
    SingleChoiceSegmentedButtonRow {
        pointLabels.forEachIndexed { i, (p, label) ->
            SegmentedButton(selected = point == p, onClick = { onPick(p) }, shape = SegmentedButtonDefaults.itemShape(i, pointLabels.size)) {
                Text(label)
            }
        }
    }
}

@Composable
private fun NumberField(value: String, onChange: (String) -> Unit, label: String) {
    OutlinedTextField(value, onChange, label = { Text(label) },
        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal), singleLine = true)
}

/**
 * 输入已知高程：车停在水准点 / 全站仪测过的点 / 桩上，输入这个点的高程（和归零用同一个高程系统）。
 * IMU 主导从这里重新起算；没归零时等于在这里归零。
 */
@Composable
fun KnownHeightDialog(onDismiss: () -> Unit, onApply: (Double, KnownPoint, Double) -> Unit) {
    var h by remember { mutableStateOf("") }
    var sigma by remember { mutableStateOf("2") }
    var point by remember { mutableStateOf(KnownPoint.CENTER) }
    val hv = h.toDoubleOrNull()
    val sv = sigma.toDoubleOrNull()
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("输入已知高程") },
        text = {
            Column(verticalArrangement = Arrangement.spacedBy(10.dp)) {
                Text("车停稳在已知点上（水准仪、全站仪测过的点或桩），输入这个点的高程，和归零用同一个高程系统。" +
                    "IMU 主导从这里重新起算，推算误差清零；还没归零的话，等于在这里归零。")
                Text("已知点对着车上哪个位置：", fontSize = 13.sp, color = Palette.muted)
                PointPicker(point) { point = it }
                NumberField(h, { h = it }, "已知点高程（m）")
                NumberField(sigma, { sigma = it }, "这个高程的精度（mm，1σ）")
            }
        },
        confirmButton = {
            TextButton(enabled = hv != null && sv != null && sv > 0, onClick = { onApply(hv!!, point, sv!! / 1000) }) { Text("修正") }
        },
        dismissButton = { TextButton(onClick = onDismiss) { Text("取消") } },
    )
}

/** 记检查点：停在点上记一条，有实测高程就一起填上，事后对比精度。 */
@Composable
fun CheckpointDialog(count: Int, file: String, onDismiss: () -> Unit, onRecord: (String, Double, KnownPoint) -> Unit) {
    var label by remember { mutableStateOf("点 ${count + 1}") }
    var known by remember { mutableStateOf("") }
    var point by remember { mutableStateOf(KnownPoint.CENTER) }
    val kv = known.toDoubleOrNull()
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("记检查点") },
        text = {
            Column(verticalArrangement = Arrangement.spacedBy(10.dp)) {
                Text("车停稳后记录当前两种融合方式的高程（不改滤波）。有实测高程就填上，会直接算出误差。")
                OutlinedTextField(label, { label = it }, label = { Text("名称") }, singleLine = true)
                Text("实测高程对着车上哪个位置：", fontSize = 13.sp, color = Palette.muted)
                PointPicker(point) { point = it }
                NumberField(known, { known = it }, "实测高程（m，可不填）")
                Text("已记 $count 个，文件：$file", fontSize = 12.sp, color = Palette.muted)
            }
        },
        confirmButton = {
            TextButton(enabled = label.isNotBlank() && (known.isBlank() || kv != null), onClick = {
                onRecord(label.trim(), kv ?: Double.NaN, point)
            }) { Text("记录") }
        },
        dismissButton = { TextButton(onClick = onDismiss) { Text("取消") } },
    )
}

/** 俯仰零偏标定说明 + 开始。 */
@Composable
fun CalibrationDialog(
    imu: ImuLedStatus?,
    saved: SavedBias?,
    onDismiss: () -> Unit,
    onStart: () -> Unit,
    onClear: () -> Unit,
) {
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("俯仰零偏标定") },
        text = {
            Column(Modifier.verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Text("IMU 安装零偏决定了没有可信 RTK 时能推多远：零偏误差 0.05° 推 10 m 差 8.7 mm，标到 0.01° 能推约 30 m。")
                Text("做法：在一段路上来回推（倒着推回来或掉头推回来都行）：", fontSize = 14.sp)
                Text("1. 停稳 5 s 以上\n2. 推 5–10 m，停稳 5 s 以上\n3. 推回来，停稳 5 s 以上\n4. 重复 2–3 次，点「完成标定」",
                    fontSize = 14.sp, fontFamily = FontFamily.Monospace)
                Text("每次停车时用「已知高程」输入水准仪测的高程，精度高一个量级（不输入就用 RTK 平均，要 RTK 固定解）。",
                    fontSize = 13.sp, color = Palette.muted)
                Text("当前零偏 %s；%s".format(
                    imu?.let { "%+.3f° ± %.3f°".format(it.pitchBiasDeg, it.pitchBiasSigmaDeg) } ?: "—",
                    saved?.let { "已保存标定 %+.3f° ± %.3f°".format(it.biasDeg, it.sigmaDeg) } ?: "未标定"),
                    fontSize = 13.sp, color = Palette.muted)
            }
        },
        confirmButton = { TextButton(onClick = onStart) { Text("开始标定") } },
        dismissButton = {
            Row {
                if (saved != null) TextButton(onClick = onClear) { Text("清除已保存") }
                TextButton(onClick = onDismiss) { Text("关闭") }
            }
        },
    )
}

/** 标定结果确认。 */
@Composable
fun CalibrationResultDialog(r: BiasCalResult, onApply: () -> Unit, onDiscard: () -> Unit) {
    val ok = r.biasDeg.isFinite()
    AlertDialog(
        onDismissRequest = onDiscard,
        title = { Text(if (ok) "标定结果" else "标定不成功") },
        text = {
            Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                if (ok) {
                    Text("俯仰零偏 %+.3f° ± %.3f°".format(r.biasDeg, r.sigmaDeg), fontSize = 22.sp, fontFamily = FontFamily.Monospace)
                } else {
                    Text("没有有效的段：${r.message}")
                }
                Text("停车点 ${r.stops} 个，有效 ${r.legs.size} 段：", fontSize = 13.sp, color = Palette.muted)
                Column(Modifier.heightIn(max = 200.dp).verticalScroll(rememberScrollState())) {
                    r.legs.forEachIndexed { i, l ->
                        Text("%d. %+6.1f m  高差 %+6.1f mm  → %+.3f° ± %.3f°%s".format(
                            i + 1, l.distanceM, l.measuredDhM * 1000, l.biasDeg, l.sigmaDeg, if (l.known) "（已知高程）" else ""),
                            fontSize = 13.sp, fontFamily = FontFamily.Monospace)
                    }
                }
                if (ok && r.sigmaDeg > 0.03) Text("精度一般：多推几段，或停车时输入已知高程。", fontSize = 13.sp, color = Palette.hold)
            }
        },
        confirmButton = { TextButton(enabled = ok, onClick = onApply) { Text("写入并保存") } },
        dismissButton = { TextButton(onClick = onDiscard) { Text("放弃") } },
    )
}

/** 标定进行中的提示条内容。 */
@Composable
fun CalibrationProgress(r: BiasCalResult, onFinish: () -> Unit, onCancel: () -> Unit, modifier: Modifier = Modifier) {
    Column(modifier, verticalArrangement = Arrangement.spacedBy(4.dp)) {
        Text("零偏标定中 · 停车点 ${r.stops} · ${r.legs.size} 段" +
            (if (r.biasDeg.isFinite()) " · %+.3f° ± %.3f°".format(r.biasDeg, r.sigmaDeg) else ""),
            fontSize = 14.sp, color = Palette.ink)
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text(r.message, fontSize = 13.sp, color = Palette.hold, modifier = Modifier.weight(1f))
            TextButton(onClick = onCancel) { Text("取消") }
            TextButton(onClick = onFinish) { Text("完成标定") }
        }
    }
}
