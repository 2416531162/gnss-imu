package com.gnssimu.app

import android.app.Application
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.gnssimu.app.source.NoSource
import com.gnssimu.app.source.ReplaySource
import com.gnssimu.app.source.SensorSink
import com.gnssimu.app.source.SensorSource
import com.gnssimu.core.FusionConfig
import com.gnssimu.core.FusionOutput
import com.gnssimu.core.GnssFix
import com.gnssimu.core.HeightFusion
import com.gnssimu.core.ImuSample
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

/** 曲线用的一个点（时间秒，原始，融合），高程单位米。 */
data class TrendPoint(val t: Double, val raw: Double, val fused: Double)

data class UiState(
    val out: FusionOutput? = null,
    val leftTrend: List<TrendPoint> = emptyList(),
    val rightTrend: List<TrendPoint> = emptyList(),
    val sourceName: String = "",
    val sourceStatus: String = "",
    val sideMode: SideMode = SideMode.INDEPENDENT,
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

    /** 车的参数：天线杆臂、IMU 约定等。换车改这里（或做成设置页）。ro2- 车实测俯仰零偏约 −0.5°。 */
    private var config = FusionConfig(pitchBiasInitDeg = -0.5)
    private var fusion = HeightFusion(config)

    private val fusionThread = Dispatchers.Default.limitedParallelism(1)
    private val inbox = Channel<(HeightFusion) -> Unit>(Channel.UNLIMITED)

    private val _state = MutableStateFlow(UiState())
    val state: StateFlow<UiState> = _state

    private val leftTrend = ArrayDeque<TrendPoint>()
    private val rightTrend = ArrayDeque<TrendPoint>()
    private val trendSpanS = 60.0

    private var source: SensorSource = NoSource()
    @Volatile private var sourceStatus = ""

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
        _state.value = UiState(
            out = o, leftTrend = leftTrend.toList(), rightTrend = rightTrend.toList(),
            sourceName = source.name, sourceStatus = sourceStatus, sideMode = config.sideMode,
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

    /** 换参数要重建融合（零偏、归零都会清掉）。 */
    private fun resetFusion(cfg: FusionConfig) {
        config = cfg
        inbox.trySend { _ -> fusion = HeightFusion(cfg); leftTrend.clear(); rightTrend.clear() }
    }

    fun setSideMode(mode: SideMode) {
        config = config.copy(sideMode = mode)
        inbox.trySend { it.sideMode = mode }
    }

    fun startZero(durationS: Double, benchmarkM: Double) {
        inbox.trySend { it.startZero(durationS, benchmarkM) }
    }

    fun cancelZero() {
        inbox.trySend { it.cancelZero() }
    }

    override fun onCleared() {
        source.stop()
        inbox.close()
    }
}
