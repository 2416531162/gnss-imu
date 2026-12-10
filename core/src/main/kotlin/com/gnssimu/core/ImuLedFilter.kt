package com.gnssimu.core

import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.max
import kotlin.math.sign
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * IMU 主导的高程滤波（[HeightMode.IMU_LED]），左右天线共用一个。
 *
 * 状态 x = [z, b, gL, gR, c, k]：
 *   z  车体参考点的地面高程（米，RTK 椭球高的坐标系）
 *   b  俯仰安装零偏（弧度，IMU 读数 − 真实俯仰）
 *   gL/gR  左 / 右天线 RTK 高程的慢漂（一阶马尔可夫，σ [FusionConfig.rtkDriftSigmaM]、τ [FusionConfig.rtkDriftTauS]，两天线相关）
 *   c  两根天线共有的整趟偏移（一阶马尔可夫，τ 很长）
 *   k  速度比例误差（真实速度 = 速度 × (1 + k)，上坡下坡时变成高程误差）
 *
 * 推算：dz = −v·(1 + k)·sin(θ − b)·dt（v 前进速度，θ IMU 俯仰，车头朝下为正）。
 * 观测：
 *   - 可信 RTK：每根天线 1 s 块平均（扣掉块内的推算变化），y = z + g_i + c + 噪声；
 *   - 多路径下的 RTK（固定解但不满足可信条件）：同样的观测，但慢漂 g 的方差按实时估计的多路径大小放大（降权），
 *     不算「可信高程」，不清零推算误差，也不触发重新起算；
 *   - 已知高程（归零点、水准仪、全站仪）：y = z + 噪声。
 * 修正量由卡尔曼增益决定：推算刚从可信点出发、还很准时 RTK 几乎改不动它；推得越远越听 RTK；
 * 没有可信 RTK 就一直推，不限距离，精度由 [sigmaZ] 给出。
 */
internal class ImuLedFilter(private val cfg: FusionConfig) {

    private companion object {
        const val Z = 0; const val B = 1; const val GL = 2; const val GR = 3; const val C = 4; const val K = 5; const val N = 6
    }

    private val x = DoubleArray(N).also { it[B] = Math.toRadians(cfg.pitchBiasInitDeg) }
    private val p = Array(N) { DoubleArray(N) }
    private var biasSigma = Math.toRadians(cfg.imuPitchBiasSigmaDeg)

    var initialized = false; private set
    /** 最后一次采用可信高程（RTK 块或已知高程）的时刻。 */
    var lastAcceptT = Double.NEGATIVE_INFINITY; private set
    /** 自最后一次采用可信高程以来走过的路程（米）。 */
    var distSinceAccept = 0.0; private set
    var reanchors = 0; private set
    var rejectedBlocks = 0; private set
    var acceptedBlocks = 0; private set
    /** 最近一次 RTK 没被采用的原因（显示用）。 */
    var note = ""; private set
    /** 左右天线换算到参考点后的差（1 s 平滑，米）。 */
    var dualDiff = Double.NaN; private set

    val z: Double get() = x[Z]
    val bias: Double get() = x[B]
    val sigmaZ: Double get() = sqrt(max(p[Z][Z], 0.0))
    val sigmaBias: Double get() = sqrt(max(p[B][B], 0.0))
    /** 上次采用可信高程后的 σz。 */
    var sigmaAtAccept = Double.NaN; private set
    /** 离开上次可信高程后推算新增的误差（米，1σ）。 */
    val sigmaDr: Double get() = if (sigmaAtAccept.isNaN()) sigmaZ else sqrt(max(p[Z][Z] - sigmaAtAccept * sigmaAtAccept, 0.0))

    private var consecutive = 0
    private var consecutiveSign = 0.0

    // 多路径估计：左右差的均方（慢平均），先验是开阔地水平
    private var dualMs = 2 * (1 - cfg.mpCorr) * cfg.rtkDriftSigmaM * cfg.rtkDriftSigmaM
    private var dualMsT = Double.NaN
    /** 当前估计的单根天线 RTK 高程慢误差（米，1σ）：开阔地约 1–1.5 cm，多路径 2.5–5 cm。 */
    val multipathSigma: Double get() = sqrt(dualMs / (2 * (1 - cfg.mpCorr)))
    private fun driftSigma(): Double = max(cfg.rtkDriftSigmaM, multipathSigma)
    /** 最后一次采用降权 RTK 的时刻。 */
    var lastDegradedT = Double.NEGATIVE_INFINITY; private set
    var degradedBlocks = 0; private set

    // 推算累计量及历史：把 RTK 的测量时刻对齐到现在
    private var cum = 0.0
    private var tLast = Double.NaN
    private val histT = ArrayDeque<Double>()
    private val histC = ArrayDeque<Double>()

    private class Block {
        var t0 = Double.NaN; var sum = 0.0; var n = 0; var sigSum = 0.0; var sigN = 0; var degraded = false
        fun reset() { t0 = Double.NaN; sum = 0.0; n = 0; sigSum = 0.0; sigN = 0; degraded = false }
    }
    private val blocks = arrayOf(Block(), Block())
    private val fixedSince = doubleArrayOf(Double.NaN, Double.NaN)
    private val lastFixT = doubleArrayOf(Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY)
    private val lastRefT = doubleArrayOf(Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY)
    private val lastRef = doubleArrayOf(Double.NaN, Double.NaN)
    private var dualT = Double.NaN

    init {
        val sb = biasSigma
        p[B][B] = sb * sb
        p[GL][GL] = cfg.rtkDriftSigmaM * cfg.rtkDriftSigmaM
        p[GR][GR] = p[GL][GL]
        p[GL][GR] = cfg.rtkDriftCorr * p[GL][GL]; p[GR][GL] = p[GL][GR]
        p[C][C] = cfg.rtkBiasSigmaM * cfg.rtkBiasSigmaM
        p[K][K] = cfg.speedScaleSigma * cfg.speedScaleSigma
    }

    /**
     * 推算到 t。pitchRad 为 IMU 俯仰（ROS 约定、未扣零偏），NaN = 没有姿态。
     * qTimeM：随时间增长的推算误差（静止 / 运动 / 没数据时不同）。
     */
    fun propagate(t: Double, dt: Double, v: Double, pitchRad: Double, qTimeM: Double) {
        if (dt <= 0) { record(t); return }
        val fg = exp(-dt / if (multipathSigma > 1.5 * cfg.rtkDriftSigmaM) cfg.mpTauS else cfg.rtkDriftTauS)
        val fc = exp(-dt / cfg.rtkBiasTauS)
        var dz = 0.0
        var dzdb = 0.0
        var dzdk = 0.0
        if (pitchRad.isFinite()) {
            val th = pitchRad - x[B]
            val vk = v * (1 + x[K])
            dz = -vk * sin(th) * dt
            dzdb = vk * cos(th) * dt
            dzdk = -v * sin(th) * dt
        }
        x[Z] += dz; cum += dz
        x[GL] *= fg; x[GR] *= fg; x[C] *= fc

        // P = F P Fᵀ + Q；F = I，但 F[Z][B] = dzdb，F[Z][K] = dzdk，F[GL][GL] = F[GR][GR] = fg，F[C][C] = fc
        val f = DoubleArray(N) { 1.0 }.also { it[GL] = fg; it[GR] = fg; it[C] = fc }
        // 行
        for (j in 0 until N) {
            p[Z][j] = p[Z][j] + dzdb * p[B][j] + dzdk * p[K][j]
            for (i in 1 until N) p[i][j] *= f[i]
        }
        // 列
        for (i in 0 until N) {
            p[i][Z] = p[i][Z] + dzdb * p[i][B] + dzdk * p[i][K]
            for (j in 1 until N) p[i][j] *= f[j]
        }
        val dist = abs(v) * dt
        p[Z][Z] += cfg.imuQDistM * cfg.imuQDistM * dist + qTimeM * qTimeM * dt
        val qb = Math.toRadians(cfg.imuPitchBiasWalkDegPerSqrtMin)
        p[B][B] += qb * qb * dt / 60.0
        // RTK 慢漂：方差按当前多路径估计（开阔地就是 rtkDriftSigmaM）
        val sd = driftSigma()
        val sg2 = sd * sd * (1 - fg * fg)
        p[GL][GL] += sg2; p[GR][GR] += sg2
        p[GL][GR] += cfg.rtkDriftCorr * sg2; p[GR][GL] += cfg.rtkDriftCorr * sg2
        // 刚进多路径区：几秒内把慢漂方差抬到新水平（否则要等 τ 才跟上）
        val up = 1 - exp(-dt / cfg.mpAdaptS)
        for (g in intArrayOf(GL, GR)) if (p[g][g] < sd * sd) p[g][g] += (sd * sd - p[g][g]) * up
        p[C][C] += cfg.rtkBiasSigmaM * cfg.rtkBiasSigmaM * (1 - fc * fc)
        if (initialized) distSinceAccept += dist
        record(t)
    }

    private fun record(t: Double) {
        tLast = t
        histT.addLast(t); histC.addLast(cum)
        val keep = max(cfg.delayWindowS, 2 * cfg.rtkBlockS + 0.5)
        while (histT.size > 2 && histT.first() < t - keep) { histT.removeFirst(); histC.removeFirst() }
    }

    /** 测量时刻 tm 的推算累计量。 */
    private fun cumAt(tm: Double): Double {
        if (histT.isEmpty() || tm >= histT.last()) return cum
        if (tm <= histT.first()) return histC.first()
        var lo = 0
        var hi = histT.size - 1
        while (hi - lo > 1) {
            val mid = (lo + hi) / 2
            if (histT[mid] <= tm) lo = mid else hi = mid
        }
        val fr = (tm - histT[lo]) / (histT[hi] - histT[lo])
        return histC[lo] + fr * (histC[hi] - histC[lo])
    }

    /** 完全不能用的定位；能用返回 null。 */
    private fun unusable(i: Int, fix: GnssFix): String? = when {
        fix.solution != Solution.FIXED -> "不是固定解"
        !fix.heightM.isFinite() -> "高程无效"
        fix.diffAgeS.isFinite() && fix.diffAgeS > cfg.diffAgeMaxS -> "差分龄期 %.1f s".format(fix.diffAgeS)
        fix.sigmaUM.isFinite() && fix.sigmaUM > cfg.mpSigmaUMaxM -> "高程精度 %.1f cm 太差".format(fix.sigmaUM * 100)
        fix.t - fixedSince[i] < cfg.trustFixHoldS -> "刚固定 %.1f s".format(fix.t - fixedSince[i])
        else -> null
    }

    /** 能用但不可信（多路径、卫星少）的原因；可信返回 null。 */
    private fun distrust(i: Int, fix: GnssFix): String? {
        val other = 1 - i
        return when {
            fix.sigmaUM.isFinite() && fix.sigmaUM > cfg.trustSigmaUMaxM -> "高程精度 %.1f cm".format(fix.sigmaUM * 100)
            fix.sats in 0 until cfg.trustMinSats -> "卫星 ${fix.sats} 颗"
            dualDiff.isFinite() && fix.t - lastRefT[other] < 1.0 && abs(dualDiff) > cfg.trustDualMaxM ->
                "左右天线差 %.1f cm".format(dualDiff * 100)
            else -> null
        }
    }

    /**
     * 一次定位。yRef = 这根天线的高程换算到车体参考点（已扣杆臂）。返回 null = 进了平均块，否则是没用的原因。
     */
    fun onFix(i: Int, fix: GnssFix, yRef: Double): String? {
        // 固定解连续多久
        if (fix.solution == Solution.FIXED) {
            if (fixedSince[i].isNaN() || fix.t - lastFixT[i] > 1.0) fixedSince[i] = fix.t
        } else fixedSince[i] = Double.NaN
        lastFixT[i] = fix.t

        // 左右一致性（1 s 平滑）：只用固定解
        if (fix.solution == Solution.FIXED && yRef.isFinite()) {
            lastRef[i] = yRef; lastRefT[i] = fix.t
            val o = 1 - i
            if (fix.t - lastRefT[o] < 0.3) {
                val d = if (i == 0) yRef - lastRef[o] else lastRef[o] - yRef
                val a = if (dualT.isNaN()) 1.0 else ((fix.t - dualT) / 1.0).coerceIn(0.0, 1.0)
                dualDiff = if (dualDiff.isNaN()) d else dualDiff + a * (d - dualDiff)
                dualT = fix.t
                // 多路径估计：左右差的均方，慢平均。跳点（> 20 cm）不算
                if (abs(d) < 0.2) {
                    val am = if (dualMsT.isNaN()) 0.0 else 1 - exp(-(fix.t - dualMsT) / cfg.mpWindowS)
                    dualMs += am * (d * d - dualMs)
                    dualMsT = fix.t
                }
            }
        }

        val blk = blocks[i]
        val bad = if (!yRef.isFinite()) "没有姿态，无法换算杆臂" else unusable(i, fix)
        if (bad != null) {
            blk.reset(); note = bad
            return bad
        }
        val soft = distrust(i, fix)
        if (soft != null) {
            if (!cfg.mpUseDegraded) { blk.reset(); note = soft; return soft }
            blk.degraded = true
            note = "多路径（$soft），RTK 降权使用，单天线误差约 ±%.1f cm".format(multipathSigma * 100)
        }
        if (blk.t0.isNaN()) blk.t0 = fix.t
        blk.sum += yRef - cumAt(fix.t); blk.n++
        if (fix.sigmaUM.isFinite()) { blk.sigSum += fix.sigmaUM; blk.sigN++ }
        if (fix.t - blk.t0 >= cfg.rtkBlockS - 1e-9) {
            if (blk.n >= 3) {
                val y = blk.sum / blk.n + cum
                val sig = if (blk.sigN > 0) blk.sigSum / blk.sigN else Double.NaN
                applyBlock(i, y, sig, fix.t, blk.degraded)
            }
            blk.reset()
        }
        return soft
    }

    private fun applyBlock(i: Int, y: Double, sigmaU: Double, t: Double, degraded: Boolean) {
        var rs = if (sigmaU.isFinite()) max(cfg.rtkBlockSigmaM, sigmaU * cfg.rtkBlockSigmaUScale) else cfg.rtkBlockSigmaM
        if (degraded) rs = max(rs, cfg.mpBlockRatio * multipathSigma)
        val r = rs * rs
        val g = if (i == 0) GL else GR
        if (!initialized) {
            initFrom(y, r, g)
            if (degraded) { lastDegradedT = t; degradedBlocks++ } else { lastAcceptT = t; acceptedBlocks++ }
            sigmaAtAccept = sigmaZ
            return
        }
        val h = DoubleArray(N).also { it[Z] = 1.0; it[g] = 1.0; it[C] = 1.0 }
        val inn = y - (x[Z] + x[g] + x[C])
        val s = quad(h) + r
        if (abs(inn) > max(cfg.trustGateMinM, cfg.gateSigmas * sqrt(s))) {
            rejectedBlocks++
            if (degraded) {
                // 多路径下的大偏差不当证据：不触发重新起算
                note = "多路径 RTK 与推算差 %.1f cm，未采用".format(inn * 100)
                return
            }
            if (sign(inn) == consecutiveSign) consecutive++ else { consecutive = 1; consecutiveSign = sign(inn) }
            note = "可信 RTK 与推算差 %.1f cm，未采用".format(inn * 100)
            if (consecutive >= cfg.reanchorBlocks) reanchor(inn, r, t)
            return
        }
        update(h, inn, r)
        if (degraded) {
            lastDegradedT = t; degradedBlocks++
        } else {
            consecutive = 0
            lastAcceptT = t; distSinceAccept = 0.0; acceptedBlocks++; sigmaAtAccept = sigmaZ
            note = ""
        }
    }

    /** 第一次：z 取 RTK 块，误差就是这根天线当前的慢漂 + 整趟偏移 + 块噪声。 */
    private fun initFrom(y: Double, r: Double, g: Int) {
        initialized = true
        x[Z] = y; x[GL] = 0.0; x[GR] = 0.0; x[C] = 0.0
        val o = if (g == GL) GR else GL
        // 估计误差：ε_z = g_i + c + w，ε_g = −g，ε_c = −c（g、c 用当前方差，多路径时更大）
        p[Z][Z] = p[g][g] + p[C][C] + r
        p[Z][g] = -p[g][g]; p[g][Z] = p[Z][g]
        p[Z][o] = -p[g][o]; p[o][Z] = p[Z][o]
        p[Z][C] = -p[C][C]; p[C][Z] = p[Z][C]
        p[Z][B] = 0.0; p[B][Z] = 0.0
        p[Z][K] = 0.0; p[K][Z] = 0.0
        distSinceAccept = 0.0
    }

    /** 可信 RTK 持续对不上：推算（多半是零偏）错了，按 RTK 重新起算，零偏放开。 */
    private fun reanchor(inn: Double, r: Double, t: Double) {
        x[Z] += inn
        for (k in 0 until N) { p[Z][k] = 0.0; p[k][Z] = 0.0; p[B][k] = 0.0; p[k][B] = 0.0 }
        p[Z][Z] = cfg.rtkDriftSigmaM * cfg.rtkDriftSigmaM + cfg.rtkBiasSigmaM * cfg.rtkBiasSigmaM + r
        p[B][B] = biasSigma * biasSigma
        reanchors++; consecutive = 0
        lastAcceptT = t; distSinceAccept = 0.0; sigmaAtAccept = sigmaZ
        note = "推算与可信 RTK 持续不一致，已按 RTK 重新起算"
    }

    /** 已知高程（参考点，米，RTK 坐标系）。 */
    fun known(yRef: Double, sigmaM: Double, t: Double) {
        val r = sigmaM * sigmaM
        if (!initialized) {
            initialized = true
            x[Z] = yRef
            for (k in 0 until N) { p[Z][k] = 0.0; p[k][Z] = 0.0 }
            p[Z][Z] = r
        } else {
            val h = DoubleArray(N).also { it[Z] = 1.0 }
            update(h, yRef - x[Z], r)
        }
        lastAcceptT = t; distSinceAccept = 0.0; consecutive = 0; sigmaAtAccept = sigmaZ
        note = ""
    }

    /** 写入标定好的俯仰零偏。 */
    fun setBias(rad: Double, sigmaRad: Double) {
        x[B] = rad
        biasSigma = sigmaRad
        for (k in 0 until N) { p[B][k] = 0.0; p[k][B] = 0.0 }
        p[B][B] = sigmaRad * sigmaRad
    }

    private fun quad(h: DoubleArray): Double {
        var s = 0.0
        for (i in 0 until N) for (j in 0 until N) s += h[i] * p[i][j] * h[j]
        return s
    }

    private fun update(h: DoubleArray, inn: Double, r: Double) {
        val ph = DoubleArray(N) { i -> var a = 0.0; for (j in 0 until N) a += p[i][j] * h[j]; a }
        var s = r
        for (i in 0 until N) s += h[i] * ph[i]
        for (i in 0 until N) x[i] += ph[i] / s * inn
        for (i in 0 until N) for (j in 0 until N) p[i][j] -= ph[i] * ph[j] / s
    }
}
