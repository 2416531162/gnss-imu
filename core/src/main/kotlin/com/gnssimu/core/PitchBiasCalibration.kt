package com.gnssimu.core

import kotlin.math.abs
import kotlin.math.sqrt

/** 标定中的一段（两次停车之间）。 */
data class BiasLeg(
    /** 沿车头方向走的路程（米，倒车为负）。 */
    val distanceM: Double,
    /** 两次停车的实测高差（米）。 */
    val measuredDhM: Double,
    /** 按 IMU 俯仰（未扣零偏）推算的高差（米）。 */
    val imuDhM: Double,
    val biasDeg: Double,
    val sigmaDeg: Double,
    /** 两端是已知高程（水准仪 / 全站仪）而不是 RTK 平均。 */
    val known: Boolean,
)

data class BiasCalResult(
    val active: Boolean,
    /** 已记下的停车点数。 */
    val stops: Int,
    val legs: List<BiasLeg>,
    /** 加权平均零偏（度），段数不够为 NaN。 */
    val biasDeg: Double,
    /** 精度（度，1σ，已按各段离散程度放大）。 */
    val sigmaDeg: Double,
    val message: String,
)

/**
 * 俯仰安装零偏标定：在一条线上来回推（可以掉头，也可以倒着推），每段两头各停 ≥ [FusionConfig.calMinStaticS] 秒。
 *
 * 一段从停车点 1 到停车点 2：
 *   实测高差 Δh = ∫ −v·sin(θ − b) dt ≈ ΔA + b·ΔC，A = ∫ −v·sinθ dt，C = ∫ v·cosθ dt
 *   → b = (Δh − ΔA) / ΔC，精度 = 两端高程误差 / |ΔC|
 * 来回推时坡度项方向相反，零偏项不变，所以能分开。停车点的高程用 RTK 平均，或者停车时输入的已知高程（更准）。
 * 10 m 一段、RTK 平均两端时约 0.08°；推 6 段约 0.03°；用水准仪测两端能到 0.01° 级。
 */
internal class PitchBiasCalibration(private val cfg: FusionConfig) {

    private class Stop(val a: Double, val c: Double, val h: Double, val sigma: Double, val known: Boolean, val chain: Int)

    var active = false; private set
    private val stops = ArrayList<Stop>()

    private var a = 0.0
    private var c = 0.0
    /** 推的过程中姿态断了：前后两个停车点不能连成一段。 */
    private var chain = 0

    // 当前这次停车
    private var stopT0 = Double.NaN
    private var stopA = 0.0
    private var stopC = 0.0
    private var hSum = 0.0
    private var hN = 0
    private var knownH = Double.NaN
    private var knownSigma = Double.NaN
    private var lastT = Double.NaN

    fun start() {
        active = true
        stops.clear(); a = 0.0; c = 0.0; chain = 0
        resetStop()
    }

    fun cancel() { active = false; stops.clear(); resetStop() }

    fun finish(): BiasCalResult { closeStop(); active = false; return result() }

    private fun resetStop() { stopT0 = Double.NaN; hSum = 0.0; hN = 0; knownH = Double.NaN; knownSigma = Double.NaN }

    /** 推算一步（俯仰为 IMU 读数、未扣零偏）。 */
    fun propagate(t: Double, dt: Double, v: Double, pitchRad: Double, isStatic: Boolean) {
        if (!active) return
        lastT = t
        if (pitchRad.isFinite() && dt > 0) {
            a += -v * kotlin.math.sin(pitchRad) * dt
            c += v * kotlin.math.cos(pitchRad) * dt
        } else if (v != 0.0 && dt > 0) {
            chain++
        }
        if (isStatic) {
            if (stopT0.isNaN()) { stopT0 = t; stopA = a; stopC = c }
        } else if (stopT0.isFinite()) closeStop()
    }

    /** 静止时的一次 RTK 参考点高程（只用固定解）。 */
    fun onRtk(yRef: Double) {
        if (!active || stopT0.isNaN() || !yRef.isFinite()) return
        hSum += yRef; hN++
    }

    /** 静止时输入的已知高程（参考点，任意固定坐标系，只用高差）。 */
    fun onKnown(yRef: Double, sigma: Double) {
        if (!active || stopT0.isNaN()) return
        knownH = yRef; knownSigma = sigma
    }

    private fun closeStop() {
        if (stopT0.isFinite() && lastT - stopT0 >= cfg.calMinStaticS) {
            when {
                knownH.isFinite() -> stops += Stop(stopA, stopC, knownH, knownSigma, true, chain)
                hN >= 20 -> stops += Stop(stopA, stopC, hSum / hN, cfg.calStopSigmaM, false, chain)
            }
        }
        resetStop()
    }

    fun result(): BiasCalResult {
        val legs = ArrayList<BiasLeg>()
        for (k in 1 until stops.size) {
            val s1 = stops[k - 1]; val s2 = stops[k]
            // 已知高程和 RTK 平均的坐标系差一个 RTK 偏移，不混用；中间姿态断过的也不用
            if (s1.known != s2.known || s1.chain != s2.chain) continue
            val dC = s2.c - s1.c
            if (abs(dC) < cfg.calMinLegM) continue
            val dh = s2.h - s1.h
            val dA = s2.a - s1.a
            val b = (dh - dA) / dC
            val sig = sqrt(s1.sigma * s1.sigma + s2.sigma * s2.sigma) / abs(dC)
            legs += BiasLeg(dC, dh, dA, Math.toDegrees(b), Math.toDegrees(sig), s1.known)
        }
        val stopsNow = stops.size + if (stopT0.isFinite() && lastT - stopT0 >= cfg.calMinStaticS) 1 else 0
        if (legs.isEmpty()) {
            return BiasCalResult(active, stopsNow, legs, Double.NaN, Double.NaN,
                if (stopsNow == 0) "停稳 ${cfg.calMinStaticS.toInt()} s 记第一个点" else "推 ≥ ${cfg.calMinLegM.toInt()} m 再停稳")
        }
        var sw = 0.0; var swb = 0.0
        for (l in legs) { val w = 1 / (l.sigmaDeg * l.sigmaDeg); sw += w; swb += w * l.biasDeg }
        val mean = swb / sw
        var sigma = sqrt(1 / sw)
        if (legs.size >= 2) {
            // 各段离散程度比预计大时按实际放大
            val chi2 = legs.sumOf { (it.biasDeg - mean) * (it.biasDeg - mean) / (it.sigmaDeg * it.sigmaDeg) } / (legs.size - 1)
            if (chi2 > 1) sigma *= sqrt(chi2)
        }
        // 来回推：倒着推回来（路程反号），或掉头推回来（车体看到的坡反号）。
        // 单段就能算出零偏，来回推是为了让速度比例误差、加减速对俯仰的影响互相抵掉。
        val slopes = legs.map { it.imuDhM / it.distanceM }
        val back = (legs.any { it.distanceM > 0 } && legs.any { it.distanceM < 0 }) ||
            (slopes.any { it > 0.002 } && slopes.any { it < -0.002 }) || slopes.all { abs(it) <= 0.002 }
        return BiasCalResult(active, stopsNow, legs, mean, sigma,
            when {
                legs.size < 2 -> "再推一段（往回推，或掉头推回来）"
                !back -> "已标 ${legs.size} 段，建议往回推一段"
                else -> "已标 ${legs.size} 段"
            })
    }
}
