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
    /** 归零点已知高程（米）。 */
    val benchmarkM: Double = 0.0,
    /** 归零时参考点的融合椭球高（米）。 */
    val referenceM: Double = Double.NaN,
    val message: String = "",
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
)

/**
 * 左右天线高程 + IMU 姿态融合。线程不安全：从同一个线程喂数据、取输出。
 *
 * 用法：收到数据就调 [onImu] / [onSpeed] / [onFix]，要显示或控制时调 [output]。
 */
class HeightFusion(val cfg: FusionConfig = FusionConfig()) {

    /** 左右控制点高程的来源，可以随时切换（不影响滤波状态）。 */
    var sideMode: SideMode = cfg.sideMode

    private val left = AntennaHeightFilter(cfg, cfg.left.antenna)
    private val right = AntennaHeightFilter(cfg, cfg.right.antenna)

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
    private var zeroN = 0
    private var zeroLastT = Double.NaN

    private fun rollRad(): Double = imu?.let { Math.toRadians(it.rollDeg * cfg.rollSign) } ?: Double.NaN
    private fun pitchRad(): Double = imu?.let { Math.toRadians(it.pitchDeg * cfg.pitchSign) } ?: Double.NaN

    private fun imuFresh(t: Double) = imu?.let { t - it.t <= cfg.sensorTimeoutS } ?: false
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
        val filter = filterOf(f.side)
        val bad = qualityProblem(f)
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

    /** 控制点高程 = 天线高程 − 天线相对参考点高度 + 控制点相对参考点高度。 */
    private fun toControl(side: Side, antennaHeight: Double): Double {
        val g = geometryOf(side)
        val r = rollRad().takeIf { it.isFinite() } ?: 0.0
        val p = (pitchRad().takeIf { it.isFinite() } ?: 0.0) - filterOf(side).bias
        return antennaHeight - verticalOffset(g.antenna, r, p) + verticalOffset(g.control, r, p)
    }

    /** 参考点高程（两侧各自换算）。 */
    private fun toReference(side: Side, antennaHeight: Double): Double {
        val g = geometryOf(side)
        val r = rollRad().takeIf { it.isFinite() } ?: 0.0
        val p = (pitchRad().takeIf { it.isFinite() } ?: 0.0) - filterOf(side).bias
        return antennaHeight - verticalOffset(g.antenna, r, p)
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

    private fun relative(abs: Double): Double =
        if (zero.state == ZeroState.DONE) abs - zero.referenceM + zero.benchmarkM else Double.NaN

    private fun sideOutput(side: Side): SideOutput {
        val f = filterOf(side)
        val (st, why) = sideStatus(side)
        val h = if (f.initialized) toControl(side, f.z) else Double.NaN
        val lf = lastFix[side]
        return SideOutput(
            status = st, heightM = h, relativeM = relative(h), sigmaM = f.sigmaZ,
            rawM = lf?.let { toControl(side, it.heightM) } ?: Double.NaN,
            solution = lf?.solution ?: Solution.NONE,
            rtkAgeS = if (f.initialized) tNow - f.lastAcceptedT else Double.POSITIVE_INFINITY,
            reason = if (!imuFresh(tNow) && f.initialized) "IMU 无数据；$why".trimEnd('；') else why,
        )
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
        val raws = listOf(Side.LEFT, Side.RIGHT).mapNotNull { s -> lastFix[s]?.let { toReference(s, it.heightM) } }
        return SideOutput(status, h, relative(h), sigma, if (raws.isEmpty()) Double.NaN else raws.average(),
            parts.minOf { it.second.solution }, parts.minOf { it.second.rtkAgeS },
            if (parts.size == 1) "只有${if (parts[0].first == Side.LEFT) "左" else "右"}天线可用" else "")
    }

    /** JOINT 模式：控制点高程 = 参考点（两侧平均）+ 控制点相对参考点高度（IMU 姿态）。 */
    private fun jointSide(side: Side, own: SideOutput, c: SideOutput): SideOutput {
        if (!c.usable) return own
        val g = geometryOf(side)
        val r = rollRad().takeIf { it.isFinite() } ?: 0.0
        val bias = listOf(left, right).filter { it.initialized }.map { it.bias }.average()
        val p = (pitchRad().takeIf { it.isFinite() } ?: 0.0) - bias
        val h = c.heightM + verticalOffset(g.control, r, p)
        return own.copy(status = c.status, heightM = h, relativeM = relative(h), sigmaM = c.sigmaM,
            rtkAgeS = c.rtkAgeS, reason = listOf(own.reason, c.reason).filter { it.isNotEmpty() }.joinToString("；"))
    }

    fun output(): FusionOutput {
        val lOwn = sideOutput(Side.LEFT)
        val rOwn = sideOutput(Side.RIGHT)
        val c = centerOutput(lOwn, rOwn)
        val joint = sideMode == SideMode.JOINT
        val l = if (joint) jointSide(Side.LEFT, lOwn, c) else lOwn
        val r = if (joint) jointSide(Side.RIGHT, rOwn, c) else rOwn
        val diff = if (l.usable && r.usable) l.heightM - r.heightM else Double.NaN
        val span = cfg.left.control.y - cfg.right.control.y
        val fresh = imuFresh(tNow)
        val bias = Math.toDegrees(listOf(left, right).filter { it.initialized }.map { it.bias }.ifEmpty { listOf(left.bias) }.average())
        val mismatch = if (left.initialized && right.initialized)
            toReference(Side.LEFT, left.z) - toReference(Side.RIGHT, right.z) else Double.NaN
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
            dualMismatchM = mismatch, dualMismatch = mismatch.isFinite() && abs(mismatch) > cfg.dualMismatchMaxM,
            zero = zero,
            leftResets = left.resets, rightResets = right.resets,
        )
    }

    // ---------------- 对点归零 ----------------

    /**
     * 开始对点归零：车停在已知点上，采集 [durationS] 秒参考点融合高程取平均。
     * 之后输出的 relativeM = 当前高程 − 归零时高程 + [benchmarkM]。期间车动了就失败。
     */
    fun startZero(durationS: Double = 5.0, benchmarkM: Double = 0.0) {
        zeroStartT = tNow
        zeroDurationS = max(durationS, 0.5)
        zeroSum = 0.0; zeroN = 0; zeroLastT = Double.NaN
        zero = ZeroStatus(ZeroState.COLLECTING, 0.0, benchmarkM, Double.NaN, "请保持静止")
    }

    fun cancelZero() {
        zero = ZeroStatus(ZeroState.NONE)
    }

    /** 直接恢复以前保存的归零结果（App 重启后用）。 */
    fun restoreZero(referenceM: Double, benchmarkM: Double) {
        zero = ZeroStatus(ZeroState.DONE, 1.0, benchmarkM, referenceM, "已恢复")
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
        zeroSum += c.heightM; zeroN++; zeroLastT = tNow
        val progress = (tNow - zeroStartT) / zeroDurationS
        zero = if (progress >= 1.0 && zeroN >= 5) {
            ZeroStatus(ZeroState.DONE, 1.0, zero.benchmarkM, zeroSum / zeroN, "归零完成（$zeroN 个样本）")
        } else zero.copy(progress = progress.coerceIn(0.0, 1.0))
    }

    companion object {
        fun solutionName(s: Solution) = when (s) {
            Solution.FIXED -> "固定解"; Solution.FLOAT -> "浮点解"; Solution.DGPS -> "差分"
            Solution.SINGLE -> "单点"; Solution.NONE -> "无解"
        }
    }
}
