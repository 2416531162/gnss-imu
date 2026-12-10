package com.gnssimu.core

/**
 * 输入数据类型。所有时间 t 都是同一个单调时钟（秒），由接入方负责对齐：
 * GNSS 的 t 要换算成「测量时刻」（GPS 时间对应的本机时刻），而不是收到串口数据的时刻；
 * 晚到的定位会按测量时刻自动补偿（见 [HeightFusion]）。
 */

/** 左右两根天线。主天线在左、副天线在右（和 ro2- 车上一致，可按实际接线对调）。 */
enum class Side { LEFT, RIGHT }

/** RTK 解算状态。只有 FIXED 参与高程融合。 */
enum class Solution { NONE, SINGLE, DGPS, FLOAT, FIXED;

    companion object {
        /** UM982 / NovAtel 的 pos_type 名称转换。 */
        fun fromNovatel(name: String): Solution = when (name.uppercase()) {
            "NARROW_INT", "WIDE_INT", "L1_INT", "INS_RTKFIXED" -> FIXED
            "NARROW_FLOAT", "L1_FLOAT", "IONOFREE_FLOAT", "INS_RTKFLOAT" -> FLOAT
            "PSRDIFF", "INS_PSRDIFF" -> DGPS
            "SINGLE", "INS_PSRSP" -> SINGLE
            else -> NONE
        }

        /** NMEA GGA 质量位转换。 */
        fun fromGga(quality: Int): Solution = when (quality) {
            4 -> FIXED; 5 -> FLOAT; 2 -> DGPS; 1 -> SINGLE; else -> NONE
        }
    }
}

/**
 * 一根天线的一次定位。
 * @param heightM 天线相位中心的椭球高（米）
 * @param sigmaUM 接收机给的高程 1σ（米），没有就填 NaN（用 [FusionConfig.rMinM]）
 * @param diffAgeS 差分龄期（秒），没有填 NaN（不检查）
 */
data class GnssFix(
    val t: Double,
    val side: Side,
    val heightM: Double,
    val solution: Solution,
    val sigmaUM: Double = Double.NaN,
    val diffAgeS: Double = Double.NaN,
    /** 参与解算的卫星数，不知道填 -1（不检查）。 */
    val sats: Int = -1,
)

/**
 * IMU 姿态，单位度，ROS 前-左-上（REP-103）约定：
 * 横滚为正 = 左侧抬高；俯仰为正 = 车头朝下；航向东 0 逆时针（只做显示）。
 * 用别的约定的 IMU，在接入时换算，或用 [FusionConfig.rollSign] / [FusionConfig.pitchSign]。
 */
data class ImuSample(
    val t: Double,
    val rollDeg: Double,
    val pitchDeg: Double,
    val yawDeg: Double = Double.NaN,
)

/** 车体前进速度（米/秒，倒车为负）。来自轮速，或用 [forwardSpeed] 由 GNSS 速度换算。 */
data class SpeedSample(val t: Double, val forwardMps: Double)

/**
 * GNSS 对地速度换算成前进速度：speed × cos(航迹 − 车头方位)。
 * 两个角都是「北 0 顺时针」的方位角（UM982 BESTVEL 的 trk、双天线 HEADING 都是这个约定）。
 */
fun forwardSpeed(groundSpeedMps: Double, trackDeg: Double, headingDeg: Double): Double =
    groundSpeedMps * kotlin.math.cos(Math.toRadians(trackDeg - headingDeg))

/** 已知高程（水准仪、全站仪、桩点）对应车上的哪个点。 */
enum class KnownPoint { CENTER, LEFT, RIGHT }
