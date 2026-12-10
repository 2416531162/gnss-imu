package com.gnssimu.app

import android.app.Application
import android.content.Context
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.gnssimu.app.source.NoSource
import com.gnssimu.app.source.ReplaySource
import com.gnssimu.app.source.SensorSink
import com.gnssimu.app.source.SensorSource
import com.gnssimu.core.BiasCalResult
import com.gnssimu.core.Checkpoint
import com.gnssimu.core.FusionConfig
import com.gnssimu.core.FusionOutput
import com.gnssimu.core.GnssFix
import com.gnssimu.core.HeightFusion
import com.gnssimu.core.HeightMode
import com.gnssimu.core.ImuSample
import com.gnssimu.core.KnownPoint
import com.gnssimu.core.SideMode
import com.gnssimu.core.SpeedSample
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.io.File

/** 曲线用的一个点（时间秒，原始，融合），高程单位米。 */
data class TrendPoint(val t: Double, val raw: Double, val fused: Double)

/** 已保存的俯仰零偏标定（度）。 */
data class SavedBias(val biasDeg: Double, val sigmaDeg: Double)

data class UiState(
    val out: FusionOutput? = null,
    val leftTrend: List<TrendPoint> = emptyList(),
    val rightTrend: List<TrendPoint> = emptyList(),
    val sourceName: String = "",
    val sourceStatus: String = "",
    val sideMode: SideMode = SideMode.INDEPENDENT,
    val mode: HeightMode = HeightMode.IMU_LED,
    /** 最近一次操作的结果（几秒后清掉）。 */
    val message: String = "",
    /** 标定结束后待确认的结果。 */
    val calResult: BiasCalResult? = null,
    val savedBias: SavedBias? = null,
    val checkpointCount: Int = 0,
    val checkpointFile: String = "",
)

/** 可选的数据源。接上真设备后在这里加一项。 */
enum class SourceKind(val label: String) {
    DEMO_ROUTE("演示：平地路线"),
    DEMO_SLOPE("演示：坡地"),
    NONE("未接设备"),
}

/**
 * 融合在单线程上跑（HeightFusion 不是线程安全的）：数据源回调把数据丢进通道，
 * 融合协程按顺序处理；每 100 ms 出一次界面状态。
 */
@OptIn(ExperimentalCoroutinesApi::class)
class FusionViewModel(app: Application) : AndroidViewModel(app) {

    private val prefs = app.getSharedPreferences("gnss_imu", Context.MODE_PRIVATE)

    /** 车的参数：天线杆臂、IMU 约定等。换车改这里（或做成设置页）。ro2- 车实测俯仰零偏约 −0.5°。 */
    private var config = FusionConfig(
        pitchBiasInitDeg = -0.5,
        mode = runCatching { HeightMode.valueOf(prefs.getString(KEY_MODE, null) ?: "") }.getOrDefault(HeightMode.IMU_LED),
    )
    @Volatile private var savedBias: SavedBias? = prefs.getString(KEY_BIAS, null)?.split(',')?.let { p ->
        val b = p.getOrNull(0)?.toDoubleOrNull(); val s = p.getOrNull(1)?.toDoubleOrNull()
        if (b != null && s != null) SavedBias(b, s) else null
    }
    private var fusion = newFusion(config)

    private val fusionThread = Dispatchers.Default.limitedParallelism(1)
    private val inbox = Channel<(HeightFusion) -> Unit>(Channel.UNLIMITED)

    private val _state = MutableStateFlow(UiState())
    val state: StateFlow<UiState> = _state

    private val leftTrend = ArrayDeque<TrendPoint>()
    private val rightTrend = ArrayDeque<TrendPoint>()
    private val trendSpanS = 60.0

    private var source: SensorSource = NoSource()
    @Volatile private var sourceStatus = ""
    @Volatile private var message = ""
    @Volatile private var messageAt = 0L
    @Volatile private var calResult: BiasCalResult? = null
    @Volatile private var checkpointCount = 0

    /** 检查点文件：Android/data/com.gnssimu.app/files/checkpoints.csv（数据线连电脑可以直接拷）。 */
    private val checkpointFile: File = File(app.getExternalFilesDir(null) ?: app.filesDir, "checkpoints.csv")

    private val sink = object : SensorSink {
        override fun onFix(fix: GnssFix) { inbox.trySend { it.onFix(fix) } }
        override fun onImu(imu: ImuSample) { inbox.trySend { it.onImu(imu) } }
        override fun onSpeed(speed: SpeedSample) { inbox.trySend { it.onSpeed(speed) } }
        override fun onSourceStatus(message: String) { sourceStatus = message }
    }

    init {
        viewModelScope.launch(fusionThread) {
            for (action in inbox) action(fusion)
        }
        viewModelScope.launch(fusionThread) {
            while (isActive) {
                delay(100)
                publish()
            }
        }
        selectSource(SourceKind.DEMO_ROUTE)
    }

    private fun newFusion(cfg: FusionConfig) = HeightFusion(cfg).also { f ->
        savedBias?.let { f.applyPitchBias(it.biasDeg, it.sigmaDeg) }
    }

    private fun say(text: String) { message = text; messageAt = System.currentTimeMillis() }

    private fun publish() {
        val o = fusion.output()
        if (o.t.isFinite()) {
            fun push(q: ArrayDeque<TrendPoint>, raw: Double, fused: Double) {
                if (fused.isFinite()) q.addLast(TrendPoint(o.t, raw, fused))
                while (q.isNotEmpty() && (q.first().t < o.t - trendSpanS || q.first().t > o.t)) q.removeFirst()
            }
            push(leftTrend, o.left.rawM, o.left.heightM)
            push(rightTrend, o.right.rawM, o.right.heightM)
        }
        if (message.isNotEmpty() && System.currentTimeMillis() - messageAt > 8000) message = ""
        _state.value = UiState(
            out = o, leftTrend = leftTrend.toList(), rightTrend = rightTrend.toList(),
            sourceName = source.name, sourceStatus = sourceStatus, sideMode = config.sideMode, mode = fusion.mode,
            message = message, calResult = calResult, savedBias = savedBias,
            checkpointCount = checkpointCount, checkpointFile = checkpointFile.absolutePath,
        )
    }

    fun selectSource(kind: SourceKind) {
        source.stop()
        resetFusion(config)
        source = when (kind) {
            SourceKind.DEMO_ROUTE -> ReplaySource(getApplication(), "route_5356f0d7.csv", kind.label, viewModelScope)
            SourceKind.DEMO_SLOPE -> ReplaySource(getApplication(), "manual_slope_080112.csv", kind.label, viewModelScope)
            SourceKind.NONE -> NoSource()
        }
        source.start(sink)
    }

    /** 换参数要重建融合（归零、标定过程会清掉；保存的零偏标定会重新写入）。 */
    private fun resetFusion(cfg: FusionConfig) {
        config = cfg
        inbox.trySend { _ -> fusion = newFusion(cfg); leftTrend.clear(); rightTrend.clear() }
    }

    fun setSideMode(mode: SideMode) {
        config = config.copy(sideMode = mode)
        inbox.trySend { it.sideMode = mode }
    }

    /** 切换 RTK 主导 / IMU 主导：两种一直同时在跑，切换不影响滤波状态。 */
    fun setMode(mode: HeightMode) {
        config = config.copy(mode = mode)
        prefs.edit().putString(KEY_MODE, mode.name).apply()
        inbox.trySend { it.mode = mode }
    }

    fun startZero(durationS: Double, benchmarkM: Double) {
        inbox.trySend { it.startZero(durationS, benchmarkM) }
    }

    fun cancelZero() {
        inbox.trySend { it.cancelZero() }
    }

    /** 车停在已知点上，输入这个点的高程。 */
    fun knownHeight(heightM: Double, point: KnownPoint, sigmaM: Double) {
        inbox.trySend { say(it.onKnownHeight(heightM, point, sigmaM)) }
    }

    fun startCalibration() {
        calResult = null
        inbox.trySend { it.startBiasCalibration(); say("开始标定：停稳 5 s → 推 ≥ 2 m → 停稳 → 往回推 → 停稳……") }
    }

    fun finishCalibration() {
        inbox.trySend { calResult = it.finishBiasCalibration() }
    }

    fun cancelCalibration() {
        calResult = null
        inbox.trySend { it.cancelBiasCalibration() }
    }

    /** 写入并保存标定结果（以后每次打开都用）。 */
    fun applyCalibration(r: BiasCalResult) {
        if (!r.biasDeg.isFinite()) return
        val b = SavedBias(r.biasDeg, r.sigmaDeg)
        savedBias = b
        calResult = null
        prefs.edit().putString(KEY_BIAS, "${b.biasDeg},${b.sigmaDeg}").apply()
        inbox.trySend { it.applyPitchBias(b.biasDeg, b.sigmaDeg); say("已写入俯仰零偏 %+.3f° ± %.3f°".format(b.biasDeg, b.sigmaDeg)) }
    }

    fun discardCalibration() { calResult = null }

    /** 清掉保存的标定，回到默认零偏（重建融合，归零也会清掉）。 */
    fun clearSavedBias() {
        savedBias = null
        prefs.edit().remove(KEY_BIAS).apply()
        resetFusion(config)
        say("已清除零偏标定")
    }

    /** 记一个检查点，追加到 CSV。 */
    fun checkpoint(label: String, knownM: Double, point: KnownPoint) {
        inbox.trySend { f ->
            val cp = f.checkpoint(label, knownM, point)
            viewModelScope.launch(Dispatchers.IO) {
                runCatching {
                    val fresh = !checkpointFile.exists() || checkpointFile.length() == 0L
                    checkpointFile.appendText((if (fresh) Checkpoint.CSV_HEADER + "\n" else "") + cp.toCsv() + "\n")
                }.onSuccess {
                    checkpointCount++
                    val err = if (knownM.isFinite()) {
                        val v = when (point) { KnownPoint.CENTER -> cp.imuCenterM; KnownPoint.LEFT -> cp.imuLeftM; KnownPoint.RIGHT -> cp.imuRightM }
                        val r = when (point) { KnownPoint.CENTER -> cp.rtkCenterM; KnownPoint.LEFT -> cp.rtkLeftM; KnownPoint.RIGHT -> cp.rtkRightM }
                        "：IMU 主导 %+.1f mm，RTK 主导 %+.1f mm".format((v - knownM) * 1000, (r - knownM) * 1000)
                    } else ""
                    say("已记检查点「$label」$err")
                }.onFailure { say("检查点写入失败：${it.message}") }
            }
        }
    }

    override fun onCleared() {
        source.stop()
        inbox.close()
    }

    private companion object {
        const val KEY_MODE = "mode"
        const val KEY_BIAS = "pitch_bias"
    }
}
