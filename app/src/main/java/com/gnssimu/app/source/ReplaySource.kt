package com.gnssimu.app.source

import android.content.Context
import com.gnssimu.core.Replay
import com.gnssimu.core.ReplayEvent
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch

/**
 * 演示：按真实时间循环回放 assets 里的实车数据（ro2- 车 2026-10-11 录的左右天线 + IMU + 轮速）。
 * 每圈时间往后平移，保证融合看到的时间一直递增。
 */
class ReplaySource(
    private val context: Context,
    private val asset: String,
    override val name: String,
    private val scope: CoroutineScope,
) : SensorSource {

    private var job: Job? = null

    override fun start(sink: SensorSink) {
        stop()
        job = scope.launch(Dispatchers.IO) {
            val events = context.assets.open(asset).bufferedReader().use(Replay::parse)
            if (events.isEmpty()) { sink.onSourceStatus("回放文件为空"); return@launch }
            val span = events.last().t - events.first().t + 1.0
            var loop = 0
            while (isActive) {
                sink.onSourceStatus("$name · 第 ${loop + 1} 圈")
                val shift = loop * span - events.first().t
                val wall0 = System.nanoTime() / 1e9
                for (e in events) {
                    val due = e.t - events.first().t
                    val wait = due - (System.nanoTime() / 1e9 - wall0)
                    if (wait > 0.002) delay((wait * 1000).toLong())
                    if (!isActive) break
                    when (e) {
                        is ReplayEvent.Fix -> sink.onFix(e.fix.copy(t = e.t + shift))
                        is ReplayEvent.Imu -> sink.onImu(e.imu.copy(t = e.t + shift))
                        is ReplayEvent.Speed -> sink.onSpeed(e.speed.copy(t = e.t + shift))
                    }
                }
                loop++
            }
        }
    }

    override fun stop() {
        job?.cancel()
        job = null
    }
}

/** 还没接设备时的占位：什么数据都不发。 */
class NoSource : SensorSource {
    override val name = "未接设备"
    override fun start(sink: SensorSink) { sink.onSourceStatus("未接设备：请在 source/ 里实现串口读取") }
    override fun stop() {}
}
