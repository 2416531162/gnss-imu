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

/**
 * 高程融合方式（两种滤波一直同时在跑，可以随时切换）。
 * - RTK_LED：RTK 主导。跟着 RTK 走，IMU 只做平滑和短时推算（最多 [FusionConfig.holdMaxS]）。适合普通 IMU。
 * - IMU_LED：IMU 主导。从可信高程（归零点、已知点、可信 RTK）出发，按 IMU 俯仰 × 速度一直往前推；
 *   途中有可信 RTK 就按精度加权修正，没有就继续推，不限距离，直到推算精度超过 [FusionConfig.sigmaMaxM]。
 *   RTK 的慢漂（实车约 12.5 mm、10 s）和整趟偏移作为状态估计，不会被当成真实高度变化。适合高精度 IMU。
 */
enum class HeightMode { RTK_LED, IMU_LED }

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

    /** 高程融合方式，见 [HeightMode]。 */
    val mode: HeightMode = HeightMode.RTK_LED,

    // ---------------- IMU 主导（HeightMode.IMU_LED）----------------
    // 参数来自 ro2- 实车数据（SCH16T + ADXL355 姿态模块）：IMU 俯仰误差上限约 0.07°（参照是 RTK，实际应更小），
    // RTK 高程误差 = 白噪声约 2.5 mm + 0.6 s 相关约 5.5 mm + 10 s 相关约 12.5 mm，两根天线相关约 0.5。

    /**
     * IMU 推算随路程增长的随机误差（米 / √米）。实车两趟走同一块地对比相对高差：0.3 mm/√m 比 1 mm/√m 准约 15%
     * （隔 10 m 1.9 vs 2.2 mm），再小基本不变；多路径注入的误差也跟着变小。
     */
    val imuQDistM: Double = 0.0003,
    /** 运动中随时间增长（米 / √秒）。 */
    val imuQTimeM: Double = 0.0002,
    /** 静止时随时间增长（米 / √秒）。 */
    val imuQTimeStaticM: Double = 0.00002,
    /** 没有速度或姿态数据时随时间增长（米 / √秒）：不知道车动没动，很快就超限判不可用。 */
    val imuQNoDataM: Double = 0.01,
    /** 俯仰零偏初值的不确定度（度）。用 [HeightFusion.applyPitchBias] 写入标定结果后按标定精度。 */
    val imuPitchBiasSigmaDeg: Double = 0.05,
    /** 俯仰零偏随时间变化（度 / √分钟）。 */
    val imuPitchBiasWalkDegPerSqrtMin: Double = 0.005,
    /**
     * 速度比例误差 1σ。上下坡时变成高程误差（比如爬 0.5 m 的坡、1% → 5 mm），在坡上 RTK 会慢慢把它估出来。
     * RTK 多普勒速度约 0.5%；没标定的轮速约 3%（ro2- 车实测轮速比多普勒大 0–4%）。
     */
    val speedScaleSigma: Double = 0.01,

    /** RTK 慢漂（每根天线）1σ（米）。 */
    val rtkDriftSigmaM: Double = 0.0125,
    /** RTK 慢漂时间常数（秒）。 */
    val rtkDriftTauS: Double = 10.0,
    /** 两根天线慢漂的相关系数。 */
    val rtkDriftCorr: Double = 0.5,
    /** RTK 整趟偏移（两根天线共有）1σ（米）。实车跨趟约 6.6 mm。归零后由归零点定出来。 */
    val rtkBiasSigmaM: Double = 0.007,
    /**
     * RTK 整趟偏移时间常数（秒）。默认无穷大 = 一趟作业内当常数（不考虑长期漂移，不用定期重新归零）。
     * 设成有限值（比如 3600）就是承认它会慢慢变：归零越久，精度 σ 越大，最后会超限要求重新归零。
     */
    val rtkBiasTauS: Double = Double.POSITIVE_INFINITY,
    /** RTK 按块平均的长度（秒）：20 Hz 的点误差高度相关，块平均后当一次测量。 */
    val rtkBlockS: Double = 1.0,
    /** 块平均后的观测误差下限（米）。 */
    val rtkBlockSigmaM: Double = 0.0045,
    /** 块观测误差 = max(下限, sigma_u × 这个系数)。 */
    val rtkBlockSigmaUScale: Double = 0.17,

    /** 可信 RTK：sigma_u 上限（米）。实车卫星好时 2.4–2.6 cm，卫星少时 3.6–4.7 cm 且左右差到 6–7 cm。 */
    val trustSigmaUMaxM: Double = 0.032,
    /** 可信 RTK：最少卫星数（GnssFix.sats < 0 不检查）。实车好时 37–41 颗，差时 24–31 颗。 */
    val trustMinSats: Int = 33,
    /** 可信 RTK：固定解至少连续这么久（秒），刚重新固定的头几秒不信。 */
    val trustFixHoldS: Double = 5.0,
    /** 可信 RTK：左右天线换算到参考点后（1 s 平滑）的差值上限（米）。实车卫星好时 P95 约 2 cm。 */
    val trustDualMaxM: Double = 0.03,
    /** 可信 RTK 块与推算的差超过 max(这个, [gateSigmas]·σ) 就不采用（米）。 */
    val trustGateMinM: Double = 0.03,
    /**
     * 多路径（RTK 不满足可信条件但还是固定解）时：不丢掉，降权使用。
     * 多路径误差大小用左右天线之差实时估计：两根天线相距 0.4 m，多路径基本独立，
     * 换算到车体中心后本应相同，差值就是两根天线误差之差。实车：开阔地左右差 std 10–16 mm，
     * 坡地（多路径）34 mm、单天线误差约 25–30 mm；更差的一趟 50 mm、单天线 40–50 mm。
     * false = 只用可信 RTK（旧做法），多路径区只靠推算，推到超限就不可用。
     */
    val mpUseDegraded: Boolean = true,
    /** 两根天线多路径误差的相关系数（实车 0.27–0.48），用来从左右差换算单天线误差。 */
    val mpCorr: Double = 0.4,
    /** 左右差均方的平均时间（秒）。 */
    val mpWindowS: Double = 20.0,
    /** 降权块的观测误差 ≥ 多路径估计 × 这个（块内快变部分）。 */
    val mpBlockRatio: Double = 0.35,
    /** 多路径变大时，慢漂状态的方差跟上去的时间（秒）。 */
    val mpAdaptS: Double = 2.0,
    /**
     * 多路径明显时（单天线误差估计 > 1.5 × [rtkDriftSigmaM]）慢漂的相关时间（秒）。
     * 多路径变化比开阔地的慢漂慢（实车坡地的误差到 15–30 s 还在变大），按 10 s 平均会把它当成能平均掉的噪声。
     */
    val mpTauS: Double = 30.0,
    /** 降权 RTK 的 sigma_u 上限（米），超过就不用。 */
    val mpSigmaUMaxM: Double = 0.08,
    /** 可信 RTK 连续这么多块都对不上且方向一致：说明推算错了，按 RTK 重新起算。 */
    val reanchorBlocks: Int = 10,
    /**
     * 推算误差上限（米，1σ）：离开上次可信高程（可信 RTK、已知点、归零点）后 IMU 推算新增的误差超过这个，判不可用。
     * 这就是「能推多远」：不限距离，推到这个精度为止。7.5 mm ≈ 95% 落在 1.5 cm 内。
     * 实际距离取决于零偏精度：标定到 0.01° 约 30 m，没标定（0.05°）约 8 m；跑起来后 RTK 会慢慢把零偏估准，距离变长。
     */
    val sigmaMaxM: Double = 0.0075,
    /**
     * 归零后总精度上限（米，1σ）：含可信高程本身的误差（RTK 相对归零点的偏移，和 RTK 主导同一量级）。
     * 有可信 RTK 一直在修正时总精度约 5–10 mm，不会超；超了说明很久没有可信高程了。
     */
    val sigmaTotalMaxM: Double = 0.015,
    /** 没归零时的总精度上限（米）：这时是绝对椭球高，本身就含 RTK 的整趟偏移（约 1–1.5 cm）。 */
    val sigmaMaxUnzeroedM: Double = 0.025,
    /** 对点归零时把车放到点上的误差（米）。 */
    val zeroSigmaM: Double = 0.001,
    /** 这么久（秒）内采用过可信高程，状态显示「RTK」，否则显示「IMU 推算」。 */
    val trustedRecentS: Double = 2.0,
    /** 外部已知高程（水准仪、全站仪）默认精度（米）。 */
    val knownHeightSigmaM: Double = 0.002,

    // ---------------- 俯仰零偏标定 ----------------
    /** 一次停车至少静止这么久（秒）才算一个标定点。 */
    val calMinStaticS: Double = 5.0,
    /** 一个停车点 RTK 平均高程的误差（米）。有已知高程时用已知高程的精度。 */
    val calStopSigmaM: Double = 0.010,
    /** 两个停车点之间至少走这么远（米）才算一段。 */
    val calMinLegM: Double = 2.0,
)
