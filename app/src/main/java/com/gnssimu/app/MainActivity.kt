package com.gnssimu.app

import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.viewModels
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.SegmentedButton
import androidx.compose.material3.SegmentedButtonDefaults
import androidx.compose.material3.SingleChoiceSegmentedButtonRow
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.material3.lightColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.rememberTextMeasurer
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import com.gnssimu.app.ui.AttitudeIndicator
import com.gnssimu.app.ui.HeightPanel
import com.gnssimu.app.ui.Palette
import com.gnssimu.app.ui.headingText
import com.gnssimu.app.ui.mmSigned
import com.gnssimu.app.ui.pitchText
import com.gnssimu.app.ui.rollText
import com.gnssimu.app.ui.CalibrationDialog
import com.gnssimu.app.ui.CalibrationProgress
import com.gnssimu.app.ui.CalibrationResultDialog
import com.gnssimu.app.ui.CheckpointDialog
import com.gnssimu.app.ui.KnownHeightDialog
import com.gnssimu.app.ui.modeLabel
import com.gnssimu.core.BiasCalResult
import com.gnssimu.core.FusionConfig
import com.gnssimu.core.HeightMode
import com.gnssimu.core.ImuLedStatus
import com.gnssimu.core.KnownPoint
import com.gnssimu.core.SideMode
import com.gnssimu.core.ZeroState

class MainActivity : ComponentActivity() {
    private val vm: FusionViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContent {
            MaterialTheme(colorScheme = lightColorScheme(primary = Palette.left)) {
                val state by vm.state.collectAsStateWithLifecycle()
                MainScreen(state, UiActions(
                    selectSource = vm::selectSource, setSideMode = vm::setSideMode, startZero = vm::startZero, cancelZero = vm::cancelZero,
                    setMode = vm::setMode, knownHeight = vm::knownHeight, checkpoint = vm::checkpoint,
                    startCalibration = vm::startCalibration, finishCalibration = vm::finishCalibration,
                    cancelCalibration = vm::cancelCalibration, applyCalibration = vm::applyCalibration,
                    discardCalibration = vm::discardCalibration, clearSavedBias = vm::clearSavedBias,
                ))
            }
        }
    }
}

/** 界面上的操作（和 ViewModel 解耦，方便截图测试）。 */
data class UiActions(
    val selectSource: (SourceKind) -> Unit = {},
    val setSideMode: (SideMode) -> Unit = {},
    val startZero: (Double, Double) -> Unit = { _, _ -> },
    val cancelZero: () -> Unit = {},
    val setMode: (HeightMode) -> Unit = {},
    val knownHeight: (Double, KnownPoint, Double) -> Unit = { _, _, _ -> },
    val checkpoint: (String, Double, KnownPoint) -> Unit = { _, _, _ -> },
    val startCalibration: () -> Unit = {},
    val finishCalibration: () -> Unit = {},
    val cancelCalibration: () -> Unit = {},
    val applyCalibration: (BiasCalResult) -> Unit = {},
    val discardCalibration: () -> Unit = {},
    val clearSavedBias: () -> Unit = {},
)

@Composable
fun MainScreen(state: UiState, vm: UiActions) {
    val tm = rememberTextMeasurer()
    val o = state.out
    val zeroed = o?.zero?.state == ZeroState.DONE
    Column(Modifier.fillMaxSize().background(Color(0xFFEEF1F4)).padding(12.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
        TopBar(state, vm)
        Row(Modifier.fillMaxWidth().weight(1f), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            // RTK 主导「各用各的天线」时左右就是两根天线；IMU 主导时是车体中心按姿态推到左右控制点
            val imuMode = state.mode == HeightMode.IMU_LED
            HeightPanel(if (imuMode) "左侧" else "左天线", Palette.left, o?.left, state.leftTrend, zeroed, tm, Modifier.weight(1f).fillMaxHeight(), state.mode)
            AttitudePanel(state, vm, tm, Modifier.weight(0.9f).fillMaxHeight())
            HeightPanel(if (imuMode) "右侧" else "右天线", Palette.right, o?.right, state.rightTrend, zeroed, tm, Modifier.weight(1f).fillMaxHeight(), state.mode)
        }
        BottomBar(state, vm)
    }
    state.calResult?.let { r ->
        CalibrationResultDialog(r, onApply = { vm.applyCalibration(r) }, onDiscard = vm.discardCalibration)
    }
}

@Composable
private fun TopBar(state: UiState, vm: UiActions) {
    var open by remember { mutableStateOf(false) }
    Row(verticalAlignment = Alignment.CenterVertically) {
        Text("GNSS 高程 + IMU 姿态", fontSize = 22.sp, fontWeight = FontWeight.Bold, color = Palette.ink)
        Spacer(Modifier.width(16.dp))
        Box {
            OutlinedButton(onClick = { open = true }) { Text("数据源：${state.sourceName}") }
            DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
                SourceKind.values().forEach { k ->
                    DropdownMenuItem(text = { Text(k.label) }, onClick = { open = false; vm.selectSource(k) })
                }
            }
        }
        Spacer(Modifier.width(12.dp))
        SingleChoiceSegmentedButtonRow {
            val modes = HeightMode.values()
            modes.forEachIndexed { i, m ->
                SegmentedButton(
                    selected = state.mode == m, onClick = { vm.setMode(m) },
                    shape = SegmentedButtonDefaults.itemShape(i, modes.size),
                ) { Text(modeLabel(m)) }
            }
        }
        Spacer(Modifier.width(12.dp))
        Text(state.sourceStatus, fontSize = 13.sp, color = Palette.muted, maxLines = 1, overflow = TextOverflow.Ellipsis,
            modifier = Modifier.weight(1f))
        if (state.out?.isStatic == true) {
            Text(if (state.mode == HeightMode.IMU_LED) "静止 · 零速修正" else "静止 · 长时间平均", color = Color.White, fontSize = 13.sp, fontWeight = FontWeight.Bold,
                modifier = Modifier.background(Palette.rtk, RoundedCornerShape(6.dp)).padding(horizontal = 8.dp, vertical = 2.dp))
            Spacer(Modifier.width(12.dp))
        }
        val v = state.out?.forwardMps ?: 0.0
        Text("速度 %.2f m/s".format(v), fontSize = 16.sp, fontFamily = FontFamily.Monospace, color = Palette.ink)
    }
}

@Composable
private fun AttitudePanel(state: UiState, vm: UiActions, tm: androidx.compose.ui.text.TextMeasurer, modifier: Modifier) {
    val o = state.out
    val a = o?.attitude
    Column(
        modifier.border(2.dp, Palette.border, RoundedCornerShape(12.dp)).background(Color.White, RoundedCornerShape(12.dp)).padding(14.dp),
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.spacedBy(6.dp),
    ) {
        Text("IMU 姿态", fontSize = 20.sp, fontWeight = FontWeight.Bold, color = Palette.ink, modifier = Modifier.fillMaxWidth())
        AttitudeIndicator(
            a?.rollDeg ?: Double.NaN, a?.pitchDeg ?: Double.NaN, a?.valid ?: false, tm,
            Modifier.weight(1f).aspectRatio(1f, matchHeightConstraintsFirst = true),
        )
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceEvenly) {
            Big("横滚", rollText(a?.rollDeg ?: Double.NaN))
            Big("俯仰", pitchText(a?.pitchDeg ?: Double.NaN))
            Big("航向", headingText(a?.yawDeg ?: Double.NaN))
        }
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceEvenly) {
            Small("左−右高差", mmSigned(o?.leftMinusRightM ?: Double.NaN))
            Small("横坡", o?.crossSlopePct?.takeIf { it.isFinite() }?.let { "%+.2f %%".format(it) } ?: "—")
            Small("俯仰零偏", a?.pitchBiasDeg?.let { "%+.2f°".format(it) } ?: "—")
        }
        val zeroed = o?.zero?.state == ZeroState.DONE
        if (state.mode == HeightMode.IMU_LED) o?.imu?.let { DeadReckoning(it, zeroed) }
        o?.calibration?.let { r ->
            CalibrationProgress(r, onFinish = vm.finishCalibration, onCancel = vm.cancelCalibration,
                modifier = Modifier.fillMaxWidth().background(Color(0xFFFFF8E1), RoundedCornerShape(6.dp)).padding(horizontal = 8.dp, vertical = 4.dp))
        }
        if (o?.dualMismatch == true) {
            Text(
                "左右天线不一致 ${mmSigned(o.dualMismatchM)}：至少一侧不可信，请暂停高程控制",
                color = Color.White, fontSize = 14.sp, fontWeight = FontWeight.Bold,
                modifier = Modifier.fillMaxWidth().background(Palette.invalid, RoundedCornerShape(6.dp)).padding(8.dp),
            )
        }
    }
}

/**
 * IMU 主导的推算状态：距上次可信高程走了多远，推算误差用了上限的多少。
 * 不限距离：只要推算误差没到上限就一直可用；途中有可信 RTK / 已知高程就清零重来。
 */
@Composable
private fun DeadReckoning(imu: ImuLedStatus, zeroed: Boolean) {
    val limit = FusionConfig().sigmaMaxM
    val frac = if (imu.initialized) (imu.sigmaDrM / limit).coerceIn(0.0, 1.0) else 0.0
    val color = when {
        frac >= 1.0 -> Palette.invalid
        frac > 0.7 -> Palette.hold
        else -> Palette.rtk
    }
    Column(Modifier.fillMaxWidth().background(Palette.panel, RoundedCornerShape(6.dp)).padding(8.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("距上次可信高程", fontSize = 13.sp, color = Palette.muted)
            Text(if (imu.initialized) "%.1f m".format(imu.distanceSinceTrustedM) else "—",
                fontSize = 15.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace, color = Palette.ink)
        }
        LinearProgressIndicator(progress = { frac.toFloat() }, color = color, trackColor = Palette.border, modifier = Modifier.fillMaxWidth())
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("推算误差 ±%.1f / %.1f mm".format(imu.sigmaDrM * 1000, limit * 1000), fontSize = 12.sp, fontFamily = FontFamily.Monospace, color = Palette.ink)
            Text("总精度 ±%.1f mm%s".format(imu.sigmaM * 1000, if (zeroed) "" else "（未归零）"), fontSize = 12.sp, fontFamily = FontFamily.Monospace, color = Palette.muted)
        }
        val mp = imu.multipathSigmaM
        if (mp.isFinite()) {
            // 单天线 RTK 高程慢误差（由左右天线之差估计）：开阔地约 1–1.5 cm，多路径 2.5 cm 以上
            val bad = mp > 0.02
            Text(
                if (bad) "多路径 ±%.1f cm：RTK 降权使用，高程主要靠 IMU 推算".format(mp * 100) else "RTK 正常（±%.1f cm）".format(mp * 100),
                fontSize = 12.sp, color = if (bad) Palette.hold else Palette.muted, modifier = Modifier.fillMaxWidth(),
            )
        }
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("零偏 %+.3f° ± %.3f°".format(imu.pitchBiasDeg, imu.pitchBiasSigmaDeg), fontSize = 12.sp, fontFamily = FontFamily.Monospace, color = Palette.muted)
            Text("RTK 可信 ${imu.acceptedBlocks} · 降权 ${imu.degradedBlocks} · 未用 ${imu.rejectedBlocks}" + (if (imu.reanchors > 0) " · 重起算 ${imu.reanchors}" else ""),
                fontSize = 12.sp, color = Palette.muted)
        }
    }
}

@Composable
private fun Big(label: String, value: String) {
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Text(label, fontSize = 12.sp, color = Palette.muted)
        Text(value, fontSize = 18.sp, fontWeight = FontWeight.Bold, color = Palette.ink)
    }
}

@Composable
private fun Small(label: String, value: String) {
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Text(label, fontSize = 12.sp, color = Palette.muted)
        Text(value, fontSize = 15.sp, fontFamily = FontFamily.Monospace, color = Palette.ink)
    }
}

@Composable
private fun BottomBar(state: UiState, vm: UiActions) {
    var dialog by remember { mutableStateOf<BottomDialog?>(null) }
    val o = state.out
    val z = o?.zero
    Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(10.dp)) {
        if (z?.state == ZeroState.COLLECTING) {
            Button(onClick = vm.cancelZero, colors = ButtonDefaults.buttonColors(containerColor = Palette.hold)) { Text("取消归零") }
            LinearProgressIndicator(progress = { z.progress.toFloat() }, modifier = Modifier.width(160.dp))
        } else {
            Button(onClick = { dialog = BottomDialog.ZERO }) { Text("对点归零", fontSize = 16.sp) }
        }
        OutlinedButton(onClick = { dialog = BottomDialog.KNOWN }) { Text("已知高程") }
        OutlinedButton(onClick = { dialog = BottomDialog.CAL }, enabled = o?.calibration == null) { Text("零偏标定") }
        OutlinedButton(onClick = { dialog = BottomDialog.CHECKPOINT }) { Text("检查点") }
        Text(
            state.message.ifEmpty {
                when (z?.state) {
                    ZeroState.DONE -> "已归零：已知点 %.3f m · %s".format(z.benchmarkM, z.message)
                    ZeroState.FAILED -> "归零失败：${z.message}"
                    ZeroState.COLLECTING -> "归零中：${z.message}"
                    else -> "未归零（显示椭球高）"
                }
            },
            fontSize = 14.sp, maxLines = 2, overflow = TextOverflow.Ellipsis,
            color = if (state.message.isEmpty() && z?.state == ZeroState.FAILED) Palette.invalid
                else if (state.message.isNotEmpty()) Palette.ink else Palette.muted,
            modifier = Modifier.weight(1f),
        )
        if (state.mode == HeightMode.RTK_LED) {
            Text("左右", fontSize = 14.sp, color = Palette.muted)
            SingleChoiceSegmentedButtonRow {
                val modes = listOf(SideMode.INDEPENDENT to "各用各的天线", SideMode.JOINT to "联合（IMU 横坡）")
                modes.forEachIndexed { i, (m, label) ->
                    SegmentedButton(
                        selected = state.sideMode == m, onClick = { vm.setSideMode(m) },
                        shape = SegmentedButtonDefaults.itemShape(i, modes.size),
                    ) { Text(label) }
                }
            }
        } else {
            Text("左右 = 中心 + IMU 姿态", fontSize = 13.sp, color = Palette.muted)
        }
    }
    when (dialog) {
        BottomDialog.ZERO -> ZeroDialog(onDismiss = { dialog = null }) { dur, bench -> dialog = null; vm.startZero(dur, bench) }
        BottomDialog.KNOWN -> KnownHeightDialog(onDismiss = { dialog = null }) { h, p, s -> dialog = null; vm.knownHeight(h, p, s) }
        BottomDialog.CAL -> CalibrationDialog(o?.imu, state.savedBias, onDismiss = { dialog = null },
            onStart = { dialog = null; vm.startCalibration() }, onClear = { dialog = null; vm.clearSavedBias() })
        BottomDialog.CHECKPOINT -> CheckpointDialog(state.checkpointCount, state.checkpointFile, onDismiss = { dialog = null }) { l, k, p ->
            dialog = null; vm.checkpoint(l, k, p)
        }
        null -> {}
    }
}

private enum class BottomDialog { ZERO, KNOWN, CAL, CHECKPOINT }

@Composable
private fun ZeroDialog(onDismiss: () -> Unit, onStart: (Double, Double) -> Unit) {
    var bench by remember { mutableStateOf("0.000") }
    var dur by remember { mutableStateOf("5") }
    val b = bench.toDoubleOrNull()
    val d = dur.toDoubleOrNull()
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("对点归零") },
        text = {
            Column(verticalArrangement = Arrangement.spacedBy(10.dp)) {
                Text("把车停在已知高程点上（车体中心对点），保持静止。采集期间车动了会失败。IMU 主导从这里开始推算。")
                OutlinedTextField(bench, { bench = it }, label = { Text("已知点高程（m）") },
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal), singleLine = true)
                OutlinedTextField(dur, { dur = it }, label = { Text("采集时长（s）") },
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal), singleLine = true)
            }
        },
        confirmButton = { TextButton(enabled = b != null && d != null && d > 0, onClick = { onStart(d!!, b!!) }) { Text("开始") } },
        dismissButton = { TextButton(onClick = onDismiss) { Text("取消") } },
    )
}
