package com.gnssimu.core

import java.io.BufferedReader

/**
 * 回放文件（CSV）：没接设备时用实车录的数据演示和测试。每行按时间排序：
 *   t,G,天线(0左1右),椭球高m,解状态(4/3固定 2浮点 1差分 0单点),sigma_u m,差分龄期 s[,卫星数]
 *   t,I,横滚°,俯仰°,航向°
 *   t,V,前进速度 m/s
 * 以 # 开头的行是注释。
 */
sealed interface ReplayEvent {
    val t: Double
    data class Fix(val fix: GnssFix) : ReplayEvent { override val t get() = fix.t }
    data class Imu(val imu: ImuSample) : ReplayEvent { override val t get() = imu.t }
    data class Speed(val speed: SpeedSample) : ReplayEvent { override val t get() = speed.t }
}

object Replay {
    fun parse(reader: BufferedReader): List<ReplayEvent> = reader.lineSequence()
        .filter { it.isNotBlank() && !it.startsWith("#") }
        .mapNotNull(::parseLine)
        .toList()

    fun parseLine(line: String): ReplayEvent? {
        val p = line.split(',')
        val t = p.getOrNull(0)?.toDoubleOrNull() ?: return null
        return when (p.getOrNull(1)) {
            "G" -> ReplayEvent.Fix(GnssFix(
                t = t,
                side = if (p[2].trim() == "0") Side.LEFT else Side.RIGHT,
                heightM = p[3].toDouble(),
                solution = when (p[4].trim().toInt()) { 4, 3 -> Solution.FIXED; 2 -> Solution.FLOAT; 1 -> Solution.DGPS; 0 -> Solution.SINGLE; else -> Solution.NONE },
                sigmaUM = p.getOrNull(5)?.toDoubleOrNull() ?: Double.NaN,
                diffAgeS = p.getOrNull(6)?.toDoubleOrNull() ?: Double.NaN,
                sats = p.getOrNull(7)?.trim()?.toIntOrNull() ?: -1,
            ))
            "I" -> ReplayEvent.Imu(ImuSample(t, p[2].toDouble(), p[3].toDouble(), p.getOrNull(4)?.toDoubleOrNull() ?: Double.NaN))
            "V" -> ReplayEvent.Speed(SpeedSample(t, p[2].toDouble()))
            else -> null
        }
    }

    fun feed(fusion: HeightFusion, e: ReplayEvent) = when (e) {
        is ReplayEvent.Fix -> fusion.onFix(e.fix)
        is ReplayEvent.Imu -> fusion.onImu(e.imu)
        is ReplayEvent.Speed -> fusion.onSpeed(e.speed)
    }
}
