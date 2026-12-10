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
import com.gnssimu.core.SideMode
import com.gnssimu.core.ZeroState

class MainActivity : ComponentActivity() {
    private val vm: FusionViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContent {
            MaterialTheme(colorScheme = lightColorScheme(primary = Palette.left)) {
                val state by vm.state.collectAsStateWithLifecycle()
                MainScreen(state, UiActions(vm::selectSource, vm::setSideMode, vm::startZero, vm::cancelZero))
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
)

@Composable
fun MainScreen(state: UiState, vm: UiActions) {
    val tm = rememberTextMeasurer()
    val o = state.out
    val zeroed = o?.zero?.state == ZeroState.DONE
    Column(Modifier.fillMaxSize().background(Color(0xFFEEF1F4)).padding(12.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
        TopBar(state, vm)
        Row(Modifier.fillMaxWidth().weight(1f), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            HeightPanel("左天线", Palette.left, o?.left, state.leftTrend, zeroed, tm, Modifier.weight(1f).fillMaxHeight())
            AttitudePanel(state, tm, Modifier.weight(0.9f).fillMaxHeight())
            HeightPanel("右天线", Palette.right, o?.right, state.rightTrend, zeroed, tm, Modifier.weight(1f).fillMaxHeight())
        }
        BottomBar(state, vm)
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
        Text(state.sourceStatus, fontSize = 13.sp, color = Palette.muted, maxLines = 1)
        Spacer(Modifier.weight(1f))
        if (state.out?.isStatic == true) {
            Text("静止 · 长时间平均", color = Color.White, fontSize = 13.sp, fontWeight = FontWeight.Bold,
                modifier = Modifier.background(Palette.rtk, RoundedCornerShape(6.dp)).padding(horizontal = 8.dp, vertical = 2.dp))
            Spacer(Modifier.width(12.dp))
        }
        val v = state.out?.forwardMps ?: 0.0
        Text("速度 %.2f m/s".format(v), fontSize = 16.sp, fontFamily = FontFamily.Monospace, color = Palette.ink)
    }
}

@Composable
private fun AttitudePanel(state: UiState, tm: androidx.compose.ui.text.TextMeasurer, modifier: Modifier) {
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
        if (o?.dualMismatch == true) {
            Text(
                "左右天线不一致 ${mmSigned(o.dualMismatchM)}：至少一侧不可信，请暂停高程控制",
                color = Color.White, fontSize = 14.sp, fontWeight = FontWeight.Bold,
                modifier = Modifier.fillMaxWidth().background(Palette.invalid, RoundedCornerShape(6.dp)).padding(8.dp),
            )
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
    var dialog by remember { mutableStateOf(false) }
    val z = state.out?.zero
    Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(12.dp)) {
        if (z?.state == ZeroState.COLLECTING) {
            Button(onClick = vm.cancelZero, colors = ButtonDefaults.buttonColors(containerColor = Palette.hold)) { Text("取消归零") }
            LinearProgressIndicator(progress = { z.progress.toFloat() }, modifier = Modifier.width(200.dp))
        } else {
            Button(onClick = { dialog = true }) { Text("对点归零", fontSize = 16.sp) }
        }
        Text(
            when (z?.state) {
                ZeroState.DONE -> "已归零：已知点 %.3f m · %s".format(z.benchmarkM, z.message)
                ZeroState.FAILED -> "归零失败：${z.message}"
                ZeroState.COLLECTING -> "归零中：${z.message}"
                else -> "未归零（显示椭球高）"
            },
            fontSize = 14.sp, color = if (z?.state == ZeroState.FAILED) Palette.invalid else Palette.muted,
        )
        Spacer(Modifier.weight(1f))
        Text("左右高程", fontSize = 14.sp, color = Palette.muted)
        SingleChoiceSegmentedButtonRow {
            val modes = listOf(SideMode.INDEPENDENT to "各用各的天线", SideMode.JOINT to "联合（IMU 横坡）")
            modes.forEachIndexed { i, (m, label) ->
                SegmentedButton(
                    selected = state.sideMode == m, onClick = { vm.setSideMode(m) },
                    shape = SegmentedButtonDefaults.itemShape(i, modes.size),
                ) { Text(label) }
            }
        }
    }
    if (dialog) ZeroDialog(onDismiss = { dialog = false }) { dur, bench -> dialog = false; vm.startZero(dur, bench) }
}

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
                Text("把车停在已知高程点上，保持静止。采集期间车动了会失败。")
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
