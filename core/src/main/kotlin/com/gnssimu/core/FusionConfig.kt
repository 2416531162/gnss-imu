package com.gnssimu.core

import kotlin.math.cos
import kotlin.math.sin

/**
 * 车体坐标（米），ROS 前-左-上：x 向前，y 向左，z 向上，原点是车体参考点（一般取地面上的车体中心）。
 */
/**
 * 左右控制点高程的来源。
 * - INDEPENDENT：左侧只用左天线、右侧只用右天线（左右各自独立，能直接看出哪根天线有问题）。
 * - JOINT：两根天线平均出车体参考点高程，再按 IMU 横滚 / 俯仰推到左右控制点。
 *   每根天线有约 7 mm 的独立误差，用天线高差算横坡很不准（1 cm / 0.41 m ≈ 1.4°），IMU 横滚准得多，
 *   所以做控制时 JOINT 的左右高差更稳；一侧天线失效时自动只用另一侧。
 */
enum class SideMode { INDEPENDENT, JOINT }

data class BodyPoint(val x: Double, val y: Double, val z: Double)

/**
 * 一侧的几何：天线相位中心位置和要控制 / 显示高程的点（控制点）。
 * 默认控制点 = 天线正下方的地面（x、y 同天线，z = 0）。
 */
data class SideGeometry(val antenna: BodyPoint, val control: BodyPoint = BodyPoint(antenna.x, antenna.y, 0.0))

/**
 * 车体点在世界坐标里相对参考点的高度：R(roll, pitch) · p 的 z 分量（航向不影响高度）。
 * 横滚为正左侧抬高、俯仰为正车头朝下（ROS 约定）。
 */
fun verticalOffset(p: BodyPoint, rollRad: Double, pitchRad: Double): Double =
    -sin(pitchRad) * p.x + cos(pitchRad) * sin(rollRad) * p.y + cos(pitchRad) * cos(rollRad) * p.z

/**
 * 融合参数。默认值是用 ro2- 实车 2026-10-11 的 15 个作业离线调出来的
 * （高频抖动约减半，同一地点跨趟高程差 P95 21 → 13 mm），换车后建议用自己的数据复核。
 */
data class FusionConfig(
    /** 左天线几何。默认 ro2- 车：天线在参考点前 0.24 m、左 0.2075 m、高 0.53 m。 */
    val left: SideGeometry = SideGeometry(BodyPoint(0.24, 0.2075, 0.53)),
    /** 右天线几何。 */
    val right: SideGeometry = SideGeometry(BodyPoint(0.24, -0.2075, 0.53)),

    /** IMU 横滚、俯仰符号（IMU 和 ROS 约定相反时填 -1）。 */
    val rollSign: Double = 1.0,
    val pitchSign: Double = 1.0,
    /** 俯仰安装零偏初值（度，IMU 读数 − 真实俯仰）。ro2- 车实测约 −0.5°；滤波会在线继续估计。 */
    val pitchBiasInitDeg: Double = 0.0,
    /** 零偏初值的不确定度（度，1σ）。 */
    val pitchBiasSigmaDeg: Double = 0.3,
    /** 零偏随时间变化（度 / √分钟）。 */
    val pitchBiasWalkDegPerSqrtMin: Double = 0.02,

    /** 推算误差随行驶路程增长（米 / √米）：坡度、轮速误差。 */
    val qDistM: Double = 0.005,
    /** 推算误差随时间增长（米 / √秒）：停着也会慢慢放开。 */
    val qTimeM: Double = 0.0005,

    /**
     * 静止时推算误差随时间增长（米 / √秒）。刚体静止时真实高程不变，RTK 高程的变化全是误差，
     * 所以静止时把这项调到很小：融合高程 ≈ RTK 的长时间平均，不跟着 RTK 抖和慢漂。
     * 平滑时间常数约 rMin·√(GNSS 周期) / 这个值：0.006·√0.05 / 0.00005 ≈ 27 s（运动时约 2.7 s）。
     */
    val qTimeStaticM: Double = 0.00005,
    /** 静止判定：速度低于这个（米/秒）。必须有速度数据，没有速度数据不判静止。 */
    val staticSpeedMps: Double = 0.02,
    /** 静止判定：最近 [staticWindowS] 秒内横滚、俯仰的变化都小于这个（度）。 */
    val staticAttitudeDeg: Double = 0.1,
    /** 静止判定窗口（秒）：条件持续这么久才算静止；一旦不满足立刻退出静止。 */
    val staticWindowS: Double = 1.0,

    /** RTK 高程观测误差下限（米）。 */
    val rMinM: Double = 0.006,
    /** 接收机报的 sigma_u 乘这个系数作为观测误差（UM982 的 sigma_u 偏保守，约是实际高频噪声的 4 倍）。 */
    val sigmaUScale: Double = 0.25,
    /** sigma_u 超过这个就不用（米）。 */
    val sigmaUMaxM: Double = 0.08,
    /** 差分龄期超过这个就不用（秒）。 */
    val diffAgeMaxS: Double = 2.0,

    /** 跳点门限：新息超过 max(这个, 4σ) 就丢掉这次 RTK 高程（米）。 */
    val gateMinM: Double = 0.05,
    val gateSigmas: Double = 4.0,
    /** 连续丢这么久（秒）说明是滤波错了而不是 RTK 跳了：重置到 RTK。 */
    val resetAfterRejectS: Double = 1.0,

    /** 没有有效 RTK 时最多靠 IMU 推算多久（秒），超过就判无效（控制应冻结）。实测 5 s 推算误差约 2 cm。 */
    val holdMaxS: Double = 1.5,
    /** 速度 / IMU 多久没更新算断了（秒）：断了按静止推算，并照样计入推算时长。 */
    val sensorTimeoutS: Double = 0.5,
    /** 晚到定位的补偿窗口（秒）。 */
    val delayWindowS: Double = 1.0,

    /**
     * 双天线一致性：两侧融合高程换算到车体参考点后应相同，差超过这个（米）说明至少一侧是「假固定」
     * 或杆臂配置错了。实车：RTK 好时左右差 std 约 10 mm、最大约 4 cm；卫星少、sigma_u 4–9 cm 时 P95 达 6–7 cm。
     */
    val dualMismatchMaxM: Double = 0.05,

    /** 左右控制点高程怎么算，见 [SideMode]。 */
    val sideMode: SideMode = SideMode.INDEPENDENT,

    /** 对点归零：停车判定速度（米/秒）。 */
    val zeroStillMps: Double = 0.03,
)
