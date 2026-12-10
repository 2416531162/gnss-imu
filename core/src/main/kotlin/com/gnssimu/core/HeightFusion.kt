package com.gnssimu.core

import kotlin.math.abs
import kotlin.math.max

/** 一侧高程的状态。 */
enum class SideStatus {
    /** RTK 固定解刚修正过（0.5 s 内），可用于控制。 */
    RTK,
    /** RTK 暂时没有 / 被当跳点丢掉，靠 IMU 推算，未超过 [FusionConfig.holdMaxS]，仍可用于控制。 */
    HOLD,
    /** 不可用：还没初始化或推算太久。控制应冻结。 */
    INVALID,
}

/** 一侧（或中心）的输出。高程单位米。 */
data class SideOutput(
    val status: SideStatus,
    /** 控制点椭球高（融合后）。INVALID 时为最后的值（仅供显示）。 */
    val heightM: Double,
    /** 相对归零点的高程（归零点高程 + 变化量），没归零为 NaN。 */
    val relativeM: Double,
    /** 融合高程 1σ。 */
    val sigmaM: Double,
    /** 最新一次 RTK 原始值换算到控制点（未融合，对比用），没有为 NaN。 */
    val rawM: Double,
    /** 最新一次定位的解状态。 */
    val solution: Solution,
    /** 距最后一次被采用的 RTK 有多久（秒）。 */
    val rtkAgeS: Double,
    /** 不可用 / 降级的原因（中文，直接显示）。 */
    val reason: String,
) {
    val usable: Boolean get() = status != SideStatus.INVALID
}

data class Attitude(
    val rollDeg: Double,
    /** 扣掉估计零偏后的俯仰。 */
    val pitchDeg: Double,
    val yawDeg: Double,
    /** 在线估计的俯仰安装零偏。 */
    val pitchBiasDeg: Double,
    val valid: Boolean,
)

enum class ZeroState { NONE, COLLECTING, DONE, FAILED }

data class ZeroStatus(
    val state: ZeroState,
    /** 进度 0..1 */
    val progress: Double = 0.0,
    /** 归零点已知高程（米，参考点）。 */
    val benchmarkM: Double = 0.0,
    /** 归零时参考点的融合椭球高（米，RTK 主导）。 */
    val referenceM: Double = Double.NaN,
    val message: String = "",
    /** 归零时参考点的融合椭球高（米，IMU 主导）。两种方式各用各的，切换时不跳。 */
    val referenceImuM: Double = Double.NaN,
)

/** IMU 主导滤波的状态（两种方式一直同时在跑，这个总是有）。 */
data class ImuLedStatus(
    val initialized: Boolean,
    /** 参考点高程 1σ（米）。归零后是相对归零点的精度。 */
    val sigmaM: Double,
    /** 离开上次可信高程后 IMU 推算新增的误差（米，1σ），超过 [FusionConfig.sigmaMaxM] 判不可用。 */
    val sigmaDrM: Double,
    /** 距上次采用可信高程（可信 RTK 或已知高程）走过的路程（米）。 */
    val distanceSinceTrustedM: Double,
    /** 距上次采用可信高程的时间（秒）。 */
    val trustedAgeS: Double,
    val acceptedBlocks: Int,
    val rejectedBlocks: Int,
    /** 推算和可信 RTK 持续对不上、按 RTK 重新起算的次数。 */
    val reanchors: Int,
    /** 俯仰零偏估计（度）及精度。 */
    val pitchBiasDeg: Double,
    val pitchBiasSigmaDeg: Double,
    /** 左右天线换算到参考点后的差（1 s 平滑，米）。 */
    val dualDiffM: Double,
    /** 最近一次 RTK 没被采用 / 降权的原因。 */
    val note: String,
    /** 当前估计的单根天线 RTK 高程慢误差（米，1σ），由左右天线之差实时估计。开阔地约 1–1.5 cm，多路径 2.5–5 cm。 */
    val multipathSigmaM: Double = Double.NaN,
    /** 采用的降权（多路径）RTK 块数。 */
    val degradedBlocks: Int = 0,
    /** 距最后一次采用降权 RTK 的时间（秒）。 */
    val degradedAgeS: Double = Double.POSITIVE_INFINITY,
)

data class FusionOutput(
    val t: Double,
    val left: SideOutput,
    val right: SideOutput,
    /** 车体参考点（两侧平均）。 */
    val center: SideOutput,
    /** 左 − 右 控制点高差（米），任一侧不可用为 NaN。 */
    val leftMinusRightM: Double,
    /** 横坡（%）= 左右高差 / 左右控制点间距。 */
    val crossSlopePct: Double,
    val attitude: Attitude,
    val forwardMps: Double,
    /** 静止（有速度数据、速度≈0、姿态稳定持续 [FusionConfig.staticWindowS]）：融合高程按长时间平均处理。 */
    val isStatic: Boolean,
    /** 左右两侧换算到参考点的融合高程之差（米），任一侧没初始化为 NaN。 */
    val dualMismatchM: Double,
    /** 左右不一致超过 [FusionConfig.dualMismatchMaxM]：至少一侧不可信，建议冻结控制。 */
    val dualMismatch: Boolean,
    val zero: ZeroStatus,
    val leftResets: Int,
    val rightResets: Int,
    /** 当前输出用的融合方式。 */
    val mode: HeightMode = HeightMode.RTK_LED,
    val imu: ImuLedStatus? = null,
    /** 俯仰零偏标定进行中时的状态，否则 null。 */
    val calibration: BiasCalResult? = null,
)

/**
 * 检查点：车停在已知点（桩、水准点）上时记一条，事后和实测高程比，验证精度。两种融合方式的值都记。
 * 高程都是相对高程（归零后），没归零是椭球高。
 */
data class Checkpoint(
    val t: Double,
    val label: String,
    val mode: HeightMode,
    /** 已知高程（米），没有为 NaN；对应 [knownPoint]。 */
    val knownM: Double,
    val knownPoint: KnownPoint,
    val zeroed: Boolean,
    val isStatic: Boolean,
    val rtkCenterM: Double, val rtkLeftM: Double, val rtkRightM: Double, val rtkSigmaM: Double,
    val imuCenterM: Double, val imuLeftM: Double, val imuRightM: Double, val imuSigmaM: Double,
    /** 最新 RTK 原始值换算到参考点（未融合）。 */
    val rawCenterM: Double,
    val imuStatus: SideStatus,
    val distanceSinceTrustedM: Double,
    val rollDeg: Double,
    val pitchDeg: Double,
    val pitchBiasDeg: Double,
    val forwardMps: Double,
) {
    fun toCsv(): String {
        fun f(v: Double, d: Int = 4) = if (v.isFinite()) "%.${d}f".format(java.util.Locale.ROOT, v) else ""
        return listOf(
            f(t, 3), label.replace(',', ' '), mode.name, f(knownM), knownPoint.name, zeroed.toString(), isStatic.toString(),
            f(rtkCenterM), f(rtkLeftM), f(rtkRightM), f(rtkSigmaM),
            f(imuCenterM), f(imuLeftM), f(imuRightM), f(imuSigmaM),
            f(rawCenterM), imuStatus.name, f(distanceSinceTrustedM, 2),
            f(rollDeg, 3), f(pitchDeg, 3), f(pitchBiasDeg, 3), f(forwardMps, 3),
        ).joinToString(",")
    }

    companion object {
        const val CSV_HEADER = "t,label,mode,known_m,known_point,zeroed,static," +
            "rtk_center_m,rtk_left_m,rtk_right_m,rtk_sigma_m," +
            "imu_center_m,imu_left_m,imu_right_m,imu_sigma_m," +
            "raw_center_m,imu_status,dist_since_trusted_m,roll_deg,pitch_deg,pitch_bias_deg,speed_mps"
    }
}

/**
 * 左右天线高程 + IMU 姿态融合。线程不安全：从同一个线程喂数据、取输出。
 *
 * 用法：收到数据就调 [onImu] / [onSpeed] / [onFix]，要显示或控制时调 [output]。
 * 两种融合方式（[HeightMode]）一直同时在跑，[mode] 只决定 [output] 输出哪一种，随时可以切换。
 */
class HeightFusion(val cfg: FusionConfig = FusionConfig()) {

    /** 左右控制点高程的来源（只对 RTK 主导有用），可以随时切换（不影响滤波状态）。 */
    var sideMode: SideMode = cfg.sideMode

    /** 输出用哪种融合方式，可以随时切换。 */
    var mode: HeightMode = cfg.mode

    private val left = AntennaHeightFilter(cfg, cfg.left.antenna)
    private val right = AntennaHeightFilter(cfg, cfg.right.antenna)
    private val imuLed = ImuLedFilter(cfg)
    private val calibration = PitchBiasCalibration(cfg)

    private var tNow = Double.NaN
    private var imu: ImuSample? = null
    private var speed: SpeedSample? = null
    private val lastFix = HashMap<Side, GnssFix>()
    private val lastReject = HashMap<Side, String>()

    // 归零
    private var zero = ZeroStatus(ZeroState.NONE)
    private var zeroStartT = Double.NaN
    private var zeroDurationS = 0.0
    private var zeroSum = 0.0
    private var zeroSumImu = 0.0
    private var zeroN = 0
    private var zeroLastT = Double.NaN

    private fun rollRad(): Double = imu?.let { Math.toRadians(it.rollDeg * cfg.rollSign) } ?: Double.NaN
    private fun pitchRad(): Double = imu?.let { Math.toRadians(it.pitchDeg * cfg.pitchSign) } ?: Double.NaN

    private fun imuFresh(t: Double) = imu?.let { t - it.t <= cfg.sensorTimeoutS } ?: false
    private fun speedFresh(t: Double) = speed?.let { t - it.t <= cfg.sensorTimeoutS } ?: false
    private fun speedNow(t: Double): Double = speed?.takeIf { t - it.t <= cfg.sensorTimeoutS }?.forwardMps ?: 0.0

    // ---------------- 静止判定 ----------------
    // 最近 staticWindowS 秒的姿态，用来看横滚、俯仰有没有变化
    private val attT = ArrayDeque<Double>()
    private val attR = ArrayDeque<Double>()
    private val attP = ArrayDeque<Double>()
    private var staticSince = Double.NaN

    /** 当前是否静止。 */
    var isStatic = false; private set

    private fun updateStatic(t: Double) {
        val sp = speed?.takeIf { t - it.t <= cfg.sensorTimeoutS }
        val still = sp != null && abs(sp.forwardMps) < cfg.staticSpeedMps && imuFresh(t) &&
            attT.isNotEmpty() && attT.last() - attT.first() >= cfg.staticWindowS * 0.8 &&
            attR.max() - attR.min() < cfg.staticAttitudeDeg && attP.max() - attP.min() < cfg.staticAttitudeDeg
        if (!still) { staticSince = Double.NaN; isStatic = false; return }
        if (staticSince.isNaN()) staticSince = t
        isStatic = t - staticSince >= cfg.staticWindowS
    }

    private fun advance(t: Double) {
        if (tNow.isNaN()) { tNow = t; return }
        if (t <= tNow) return
        val dt = t - tNow
        val v = speedNow(tNow)
        val fresh = imuFresh(tNow)
        val r = if (fresh) rollRad() else Double.NaN
        val p = if (fresh) pitchRad() else Double.NaN
        updateStatic(tNow)
        val q = if (isStatic) cfg.qTimeStaticM else cfg.qTimeM
        left.propagate(t, dt, v, r, p, q)
        right.propagate(t, dt, v, r, p, q)

        // IMU 主导：静止时速度按 0（零速修正，不让多普勒速度的噪声带着高程走）
        val vImu = if (isStatic) 0.0 else v
        val qImu = when {
            !fresh || !speedFresh(tNow) -> cfg.imuQNoDataM
            isStatic -> cfg.imuQTimeStaticM
            else -> cfg.imuQTimeM
        }
        imuLed.propagate(t, dt, vImu, p, qImu)
        calibration.propagate(t, dt, vImu, p, isStatic)
        tNow = t
        stepZero()
    }

    fun onImu(s: ImuSample) {
        advance(s.t)
        imu = s
        attT.addLast(s.t); attR.addLast(s.rollDeg); attP.addLast(s.pitchDeg)
        while (attT.size > 2 && attT.first() < s.t - cfg.staticWindowS) { attT.removeFirst(); attR.removeFirst(); attP.removeFirst() }
        // 姿态一动就立刻退出静止，不等下一次推算
        if (attR.max() - attR.min() >= cfg.staticAttitudeDeg || attP.max() - attP.min() >= cfg.staticAttitudeDeg) {
            staticSince = Double.NaN; isStatic = false
        }
    }

    fun onSpeed(s: SpeedSample) {
        advance(s.t)
        speed = s
        if (abs(s.forwardMps) >= cfg.staticSpeedMps) { staticSince = Double.NaN; isStatic = false }
    }

    fun onFix(f: GnssFix) {
        advance(f.t)
        lastFix[f.side] = f

        // IMU 主导 / 标定：天线高程换算到参考点（杆臂用 IMU 主导估的零偏）
        val yRef = if (imuFresh(tNow) && f.heightM.isFinite())
            f.heightM - verticalOffset(geometryOf(f.side).antenna, rollRad(), pitchRad() - imuLed.bias) else Double.NaN
        imuLed.onFix(f.side.ordinal, f, yRef)

        val bad = qualityProblem(f)
        if (bad == null && yRef.isFinite()) calibration.onRtk(yRef)

        val filter = filterOf(f.side)
        if (bad != null) { lastReject[f.side] = bad; return }
        if (!filter.update(f)) {
            lastReject[f.side] = "RTK 高程跳 %.1f cm，已丢弃".format(filter.lastInnovation * 100)
        } else {
            lastReject.remove(f.side)
        }
    }

    private fun filterOf(side: Side) = if (side == Side.LEFT) left else right
    private fun geometryOf(side: Side) = if (side == Side.LEFT) cfg.left else cfg.right

    private fun qualityProblem(f: GnssFix): String? = when {
        !f.heightM.isFinite() -> "高程无效"
        f.solution != Solution.FIXED -> "不是固定解（${solutionName(f.solution)}）"
        f.diffAgeS.isFinite() && f.diffAgeS > cfg.diffAgeMaxS -> "差分龄期 %.1f s 过大".format(f.diffAgeS)
        f.sigmaUM.isFinite() && f.sigmaUM > cfg.sigmaUMaxM -> "高程精度 %.1f cm 太差".format(f.sigmaUM * 100)
        else -> null
    }

    private fun rollOr0() = rollRad().takeIf { it.isFinite() } ?: 0.0
    private fun pitchOr0() = pitchRad().takeIf { it.isFinite() } ?: 0.0

    /** 控制点高程 = 天线高程 − 天线相对参考点高度 + 控制点相对参考点高度。 */
    private fun toControl(side: Side, antennaHeight: Double): Double {
        val g = geometryOf(side)
        val r = rollOr0()
        val p = pitchOr0() - filterOf(side).bias
        return antennaHeight - verticalOffset(g.antenna, r, p) + verticalOffset(g.control, r, p)
    }

    /** 参考点高程（两侧各自换算）。 */
    private fun toReference(side: Side, antennaHeight: Double): Double {
        val g = geometryOf(side)
        return antennaHeight - verticalOffset(g.antenna, rollOr0(), pitchOr0() - filterOf(side).bias)
    }

    /** 车上一点（参考点 / 左右控制点）相对参考点的高度，按 IMU 主导估的零偏。 */
    private fun pointOffsetImu(point: KnownPoint): Double = when (point) {
        KnownPoint.CENTER -> 0.0
        KnownPoint.LEFT -> verticalOffset(cfg.left.control, rollOr0(), pitchOr0() - imuLed.bias)
        KnownPoint.RIGHT -> verticalOffset(cfg.right.control, rollOr0(), pitchOr0() - imuLed.bias)
    }

    private fun sideStatus(side: Side): Pair<SideStatus, String> {
        val f = filterOf(side)
        if (!f.initialized) return SideStatus.INVALID to (lastReject[side] ?: "等待 RTK 固定解")
        val age = tNow - f.lastAcceptedT
        val why = lastReject[side]
        return when {
            age <= 0.5 -> SideStatus.RTK to ""
            age <= cfg.holdMaxS -> SideStatus.HOLD to "IMU 推算 %.1f s".format(age) + (why?.let { "：$it" } ?: "")
            else -> SideStatus.INVALID to "RTK 断开 %.1f s".format(age) + (why?.let { "：$it" } ?: "")
        }
    }

    /** 椭球高 → 相对高程。两种方式各用各的归零参考。 */
    private fun relative(abs: Double, imuMode: Boolean): Double {
        if (zero.state != ZeroState.DONE) return Double.NaN
        val ref = if (imuMode) zero.referenceImuM else zero.referenceM
        return abs - ref + zero.benchmarkM
    }

    // ---------------- RTK 主导输出 ----------------

    private fun sideOutput(side: Side): SideOutput {
        val f = filterOf(side)
        val (st, why) = sideStatus(side)
        val h = if (f.initialized) toControl(side, f.z) else Double.NaN
        val lf = lastFix[side]
        return SideOutput(
            status = st, heightM = h, relativeM = relative(h, false), sigmaM = f.sigmaZ,
            rawM = lf?.let { toControl(side, it.heightM) } ?: Double.NaN,
            solution = lf?.solution ?: Solution.NONE,
            rtkAgeS = if (f.initialized) tNow - f.lastAcceptedT else Double.POSITIVE_INFINITY,
            reason = if (!imuFresh(tNow) && f.initialized) "IMU 无数据；$why".trimEnd('；') else why,
        )
    }

    /** 最新 RTK 原始值换算到参考点、两侧平均（对比用）。 */
    private fun rawCenter(): Double {
        val raws = listOf(Side.LEFT, Side.RIGHT).mapNotNull { s -> lastFix[s]?.let { toReference(s, it.heightM) } }
        return if (raws.isEmpty()) Double.NaN else raws.average()
    }

    /** 参考点（中心）：两侧都可用取平均，否则用可用的一侧。 */
    private fun centerOutput(l: SideOutput, r: SideOutput): SideOutput {
        val parts = listOf(Side.LEFT to l, Side.RIGHT to r).filter { it.second.usable }
        if (parts.isEmpty()) {
            return SideOutput(SideStatus.INVALID, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Solution.NONE,
                minOf(l.rtkAgeS, r.rtkAgeS), "两侧都不可用")
        }
        val h = parts.map { toReference(it.first, filterOf(it.first).z) }.average()
        val sigma = if (parts.size == 2) (l.sigmaM + r.sigmaM) / 2 / Math.sqrt(2.0) else parts[0].second.sigmaM
        val status = if (parts.any { it.second.status == SideStatus.RTK }) SideStatus.RTK else SideStatus.HOLD
        return SideOutput(status, h, relative(h, false), sigma, rawCenter(),
            parts.minOf { it.second.solution }, parts.minOf { it.second.rtkAgeS },
            if (parts.size == 1) "只有${if (parts[0].first == Side.LEFT) "左" else "右"}天线可用" else "")
    }

    private fun rtkBias(): Double =
        listOf(left, right).filter { it.initialized }.map { it.bias }.ifEmpty { listOf(left.bias) }.average()

    /** JOINT 模式：控制点高程 = 参考点（两侧平均）+ 控制点相对参考点高度（IMU 姿态）。 */
    private fun jointSide(side: Side, own: SideOutput, c: SideOutput): SideOutput {
        if (!c.usable) return own
        val g = geometryOf(side)
        val h = c.heightM + verticalOffset(g.control, rollOr0(), pitchOr0() - rtkBias())
        return own.copy(status = c.status, heightM = h, relativeM = relative(h, false), sigmaM = c.sigmaM,
            rtkAgeS = c.rtkAgeS, reason = listOf(own.reason, c.reason).filter { it.isNotEmpty() }.joinToString("；"))
    }

    private data class Trio(val left: SideOutput, val right: SideOutput, val center: SideOutput)

    private fun rtkOutputs(): Trio {
        val lOwn = sideOutput(Side.LEFT)
        val rOwn = sideOutput(Side.RIGHT)
        val c = centerOutput(lOwn, rOwn)
        val joint = sideMode == SideMode.JOINT
        return Trio(if (joint) jointSide(Side.LEFT, lOwn, c) else lOwn, if (joint) jointSide(Side.RIGHT, rOwn, c) else rOwn, c)
    }

    // ---------------- IMU 主导输出 ----------------

    /**
     * IMU 主导的可用性不看距离、不看时间，只看精度：
     * - 离开上次可信高程后推算新增的误差 ≤ [FusionConfig.sigmaMaxM]（约 95% 在 1.5 cm 内）就一直可用，推多远都行；
     *   途中采用了可信 RTK 或已知高程就从那里重新算；
     * - 总精度（含可信高程本身的误差）≤ [FusionConfig.sigmaTotalMaxM]（没归零时 [FusionConfig.sigmaMaxUnzeroedM]）；
     * - 没有速度或姿态时不知道车动没动，直接不可用。
     */
    private fun imuStatus(): Pair<SideStatus, String> {
        val dist = imuLed.distSinceAccept
        val sigma = imuLed.sigmaZ
        val dr = imuLed.sigmaDr
        val zeroed = zero.state == ZeroState.DONE
        val totalMax = if (zeroed) cfg.sigmaTotalMaxM else cfg.sigmaMaxUnzeroedM
        val note = imuLed.note.takeIf { it.isNotEmpty() }?.let { "；RTK：$it" } ?: ""
        val hint = if (Math.toDegrees(imuLed.sigmaBias) > 0.02) "，建议标定俯仰零偏" else ""
        return when {
            !imuLed.initialized -> SideStatus.INVALID to "等待可信 RTK / 对点归零 / 已知高程$note"
            !imuFresh(tNow) -> SideStatus.INVALID to "IMU 无数据"
            !speedFresh(tNow) -> SideStatus.INVALID to "没有速度数据（RTK 多普勒速度断了）"
            dr > cfg.sigmaMaxM -> SideStatus.INVALID to
                "推算 %.1f m 无可信高程，推算误差 ±%.1f mm 超限，需要可信 RTK 或已知高程%s".format(dist, dr * 1000, hint)
            sigma > totalMax -> SideStatus.INVALID to
                "精度 ±%.1f mm 超限，需要可信 RTK 或已知高程".format(sigma * 1000) +
                (if (zeroed && zero.message == RESTORED) "（重启后请重新归零）" else hint)
            tNow - imuLed.lastAcceptT <= cfg.trustedRecentS -> SideStatus.RTK to ""
            tNow - imuLed.lastDegradedT <= cfg.trustedRecentS -> SideStatus.HOLD to
                "IMU 推算 + 多路径 RTK 降权修正 · 距上次可信高程 %.1f m · 推算误差 ±%.1f mm（单天线多路径约 ±%.1f cm）".format(
                    dist, dr * 1000, imuLed.multipathSigma * 100)
            else -> SideStatus.HOLD to "IMU 推算 · 距上次可信高程 %.1f m · 推算误差 ±%.1f mm".format(dist, dr * 1000) + note
        }
    }

    private fun imuOutputs(): Trio {
        val (st, why) = imuStatus()
        val z = if (imuLed.initialized) imuLed.z else Double.NaN
        val sigma = imuLed.sigmaZ
        val age = if (imuLed.initialized) tNow - imuLed.lastAcceptT else Double.POSITIVE_INFINITY
        val pb = pitchOr0() - imuLed.bias
        fun raw(side: Side) = lastFix[side]?.let { it.heightM - verticalOffset(geometryOf(side).antenna, rollOr0(), pb) } ?: Double.NaN
        fun side(side: Side, point: KnownPoint): SideOutput {
            val h = z + pointOffsetImu(point)
            val rw = raw(side) + pointOffsetImu(point)
            return SideOutput(st, h, relative(h, true), sigma, rw, lastFix[side]?.solution ?: Solution.NONE, age, why)
        }
        val raws = listOf(raw(Side.LEFT), raw(Side.RIGHT)).filter { it.isFinite() }
        val sols = listOf(Side.LEFT, Side.RIGHT).mapNotNull { lastFix[it]?.solution }
        val c = SideOutput(st, z, relative(z, true), sigma, if (raws.isEmpty()) Double.NaN else raws.average(),
            sols.minOrNull() ?: Solution.NONE, age, why)
        return Trio(side(Side.LEFT, KnownPoint.LEFT), side(Side.RIGHT, KnownPoint.RIGHT), c)
    }

    private fun imuLedStatus() = ImuLedStatus(
        initialized = imuLed.initialized, sigmaM = imuLed.sigmaZ, sigmaDrM = imuLed.sigmaDr,
        distanceSinceTrustedM = imuLed.distSinceAccept,
        trustedAgeS = if (imuLed.initialized) tNow - imuLed.lastAcceptT else Double.POSITIVE_INFINITY,
        acceptedBlocks = imuLed.acceptedBlocks, rejectedBlocks = imuLed.rejectedBlocks, reanchors = imuLed.reanchors,
        pitchBiasDeg = Math.toDegrees(imuLed.bias), pitchBiasSigmaDeg = Math.toDegrees(imuLed.sigmaBias),
        dualDiffM = imuLed.dualDiff, note = imuLed.note,
        multipathSigmaM = imuLed.multipathSigma, degradedBlocks = imuLed.degradedBlocks,
        degradedAgeS = tNow - imuLed.lastDegradedT,
    )

    fun output(): FusionOutput {
        val imuMode = mode == HeightMode.IMU_LED
        val (l, r, c) = if (imuMode) imuOutputs() else rtkOutputs()
        val diff = if (l.usable && r.usable) l.heightM - r.heightM else Double.NaN
        val span = cfg.left.control.y - cfg.right.control.y
        val fresh = imuFresh(tNow)
        val bias = Math.toDegrees(if (imuMode) imuLed.bias else rtkBias())
        // 左右一致性：RTK 主导时不一致要冻结控制；IMU 主导时只是不采用 RTK（高程靠 IMU 推，照样可用）
        val mismatch = when {
            imuMode -> imuLed.dualDiff
            left.initialized && right.initialized -> toReference(Side.LEFT, left.z) - toReference(Side.RIGHT, right.z)
            else -> Double.NaN
        }
        val im = imu
        val att = Attitude(
            rollDeg = im?.rollDeg?.times(cfg.rollSign) ?: Double.NaN,
            pitchDeg = im?.pitchDeg?.times(cfg.pitchSign)?.minus(bias) ?: Double.NaN,
            yawDeg = im?.yawDeg ?: Double.NaN,
            pitchBiasDeg = bias,
            valid = fresh,
        )
        return FusionOutput(
            t = tNow, left = l, right = r, center = c, leftMinusRightM = diff,
            crossSlopePct = if (diff.isFinite() && abs(span) > 1e-6) diff / span * 100 else Double.NaN,
            attitude = att, forwardMps = speedNow(tNow), isStatic = isStatic,
            dualMismatchM = mismatch,
            dualMismatch = !imuMode && mismatch.isFinite() && abs(mismatch) > cfg.dualMismatchMaxM,
            zero = zero,
            leftResets = left.resets, rightResets = right.resets,
            mode = mode, imu = imuLedStatus(),
            calibration = if (calibration.active) calibration.result() else null,
        )
    }

    // ---------------- 对点归零 ----------------

    /**
     * 开始对点归零：车停在已知点上，采集 [durationS] 秒参考点融合高程取平均。
     * 之后输出的 relativeM = 当前高程 − 归零时高程 + [benchmarkM]。期间车动了就失败。
     * IMU 主导：归零完成时把参考点高程「钉」在归零点上（精度 [FusionConfig.zeroSigmaM]），之后从这里往前推。
     */
    fun startZero(durationS: Double = 5.0, benchmarkM: Double = 0.0) {
        zeroStartT = tNow
        zeroDurationS = max(durationS, 0.5)
        zeroSum = 0.0; zeroSumImu = 0.0; zeroN = 0; zeroLastT = Double.NaN
        zero = ZeroStatus(ZeroState.COLLECTING, 0.0, benchmarkM, Double.NaN, "请保持静止")
    }

    fun cancelZero() {
        zero = ZeroStatus(ZeroState.NONE)
    }

    /**
     * 直接恢复以前保存的归零结果（App 重启后用）。
     * RTK 主导可以直接接着用；IMU 主导重启后不知道这期间 RTK 偏移变了多少，精度会超限，要重新归零或输入已知高程。
     */
    fun restoreZero(referenceM: Double, benchmarkM: Double, referenceImuM: Double = referenceM) {
        zero = ZeroStatus(ZeroState.DONE, 1.0, benchmarkM, referenceM, RESTORED, referenceImuM)
    }

    private fun stepZero() {
        if (zero.state != ZeroState.COLLECTING) return
        if (zeroStartT.isNaN()) zeroStartT = tNow
        if (abs(speedNow(tNow)) > cfg.zeroStillMps) {
            zero = zero.copy(state = ZeroState.FAILED, message = "归零时车在动，请停稳后重试"); return
        }
        // 每 0.05 s 取一个样本，避免按 IMU 频率重复计数
        if (zeroLastT.isFinite() && tNow - zeroLastT < 0.05) return
        val l = sideOutput(Side.LEFT); val r = sideOutput(Side.RIGHT)
        if (l.status != SideStatus.RTK && r.status != SideStatus.RTK) {
            if (tNow - zeroStartT > zeroDurationS + 10) {
                zero = zero.copy(state = ZeroState.FAILED, message = "没有 RTK 固定解，无法归零")
            }
            return
        }
        val c = centerOutput(l, r)
        zeroSum += c.heightM
        zeroSumImu += if (imuLed.initialized) imuLed.z else c.heightM
        zeroN++; zeroLastT = tNow
        val progress = (tNow - zeroStartT) / zeroDurationS
        zero = if (progress >= 1.0 && zeroN >= 5) {
            val refImu = zeroSumImu / zeroN
            imuLed.known(refImu, cfg.zeroSigmaM, tNow)
            ZeroStatus(ZeroState.DONE, 1.0, zero.benchmarkM, zeroSum / zeroN, "归零完成（$zeroN 个样本）", refImu)
        } else zero.copy(progress = progress.coerceIn(0.0, 1.0))
    }

    // ---------------- 已知高程 ----------------

    /**
     * 车停在已知高程的点上（水准仪、全站仪、桩），输入这个点的高程（和归零用同一个高程系统）。
     * - 已归零：IMU 主导按精度 [sigmaM] 修正（比 RTK 准得多，修正后推算从这里重新开始）；
     * - 没归零：等于在这里对点归零（立刻完成，不用等 5 s）。
     * RTK 主导跟着 RTK 走，已知高程几秒就被冲掉，所以只对 IMU 主导有用。
     * 正在标定俯仰零偏时，这个点也当标定点用（比 RTK 平均准）。
     * @return 给人看的结果
     */
    fun onKnownHeight(localHeightM: Double, point: KnownPoint = KnownPoint.CENTER, sigmaM: Double = cfg.knownHeightSigmaM): String {
        if (!localHeightM.isFinite()) return "高程无效"
        if (abs(speedNow(tNow)) > cfg.zeroStillMps) return "车在动，请停在已知点上再输入"
        if (point != KnownPoint.CENTER && !imuFresh(tNow)) return "IMU 无数据，无法换算到控制点"
        // 已知点高程 → 参考点
        val localRef = localHeightM - pointOffsetImu(point)
        if (zero.state != ZeroState.DONE) {
            val l = sideOutput(Side.LEFT); val r = sideOutput(Side.RIGHT)
            val c = centerOutput(l, r)
            val refImu = when {
                imuLed.initialized -> imuLed.z
                c.usable -> c.heightM
                else -> return "还没有 RTK 固定解，无法归零"
            }
            val refRtk = if (c.usable) c.heightM else refImu
            imuLed.known(refImu, sigmaM, tNow)
            calibration.onKnown(refImu, sigmaM)
            zero = ZeroStatus(ZeroState.DONE, 1.0, localRef, refRtk, "已按已知高程归零", refImu)
            return "已按已知高程归零"
        }
        val yRef = localRef - zero.benchmarkM + zero.referenceImuM
        val before = if (imuLed.initialized) imuLed.z else Double.NaN
        imuLed.known(yRef, sigmaM, tNow)
        calibration.onKnown(yRef, sigmaM)
        return if (before.isFinite()) "已修正（推算与已知差 %+.1f mm）".format((before - yRef) * 1000) else "已用已知高程起算"
    }

    /** 写入标定好的俯仰安装零偏（度，IMU 读数 − 真实俯仰），两种融合方式都用。 */
    fun applyPitchBias(biasDeg: Double, sigmaDeg: Double) {
        val b = Math.toRadians(biasDeg)
        val s = Math.toRadians(max(sigmaDeg, 0.005))
        imuLed.setBias(b, s)
        left.setBias(b, s)
        right.setBias(b, s)
    }

    // ---------------- 俯仰零偏标定 ----------------

    /** 开始标定，见 [PitchBiasCalibration]：停稳 → 推一段 → 停稳 → 往回推 → 停稳……，每次停 ≥ [FusionConfig.calMinStaticS] 秒。 */
    fun startBiasCalibration() = calibration.start()

    fun cancelBiasCalibration() = calibration.cancel()

    /** 结束标定，返回结果（不自动写入，确认后调 [applyPitchBias]）。 */
    fun finishBiasCalibration(): BiasCalResult = calibration.finish()

    // ---------------- 检查点 ----------------

    /** 记一个检查点（见 [Checkpoint]）。knownM：这个点的实测高程（可选）。 */
    fun checkpoint(label: String, knownM: Double = Double.NaN, point: KnownPoint = KnownPoint.CENTER): Checkpoint {
        val rt = rtkOutputs()
        val im = imuOutputs()
        val zeroed = zero.state == ZeroState.DONE
        fun v(o: SideOutput) = if (zeroed) o.relativeM else o.heightM
        val o = output()
        return Checkpoint(
            t = tNow, label = label, mode = mode, knownM = knownM, knownPoint = point, zeroed = zeroed, isStatic = isStatic,
            rtkCenterM = v(rt.center), rtkLeftM = v(rt.left), rtkRightM = v(rt.right), rtkSigmaM = rt.center.sigmaM,
            imuCenterM = v(im.center), imuLeftM = v(im.left), imuRightM = v(im.right), imuSigmaM = im.center.sigmaM,
            rawCenterM = if (zeroed) relative(rawCenter(), false) else rawCenter(),
            imuStatus = im.center.status, distanceSinceTrustedM = imuLed.distSinceAccept,
            rollDeg = o.attitude.rollDeg, pitchDeg = o.attitude.pitchDeg, pitchBiasDeg = o.attitude.pitchBiasDeg,
            forwardMps = o.forwardMps,
        )
    }

    companion object {
        private const val RESTORED = "已恢复"

        fun solutionName(s: Solution) = when (s) {
            Solution.FIXED -> "固定解"; Solution.FLOAT -> "浮点解"; Solution.DGPS -> "差分"
            Solution.SINGLE -> "单点"; Solution.NONE -> "无解"
        }
    }
}
