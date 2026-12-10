package com.gnssimu.core

import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * 单根天线的高程滤波：状态 [天线高程 z, 俯仰零偏 b]（米、弧度）。
 *
 * 推算（IMU + 速度）：dz = −v·sin(θ − b)·dt + Δ(R·杆臂).z
 *   第一项是车沿坡走引起的高度变化（θ 俯仰、车头朝下为正），第二项是姿态变化让天线绕参考点转动。
 * 修正（RTK）：z 观测 = 椭球高；超过门限的跳点丢掉，连续丢太久重置。
 * 晚到的定位：记录推算增量的历史，把观测和「测量时刻的状态」比较，修正量加在现在的状态上。
 */
internal class AntennaHeightFilter(private val cfg: FusionConfig, private val antenna: BodyPoint) {

    var initialized = false; private set
    var z = 0.0; private set
    var bias = Math.toRadians(cfg.pitchBiasInitDeg); private set
    // 初始化时用的零偏和精度（标定后由 setBias 改）
    private var biasInit = Math.toRadians(cfg.pitchBiasInitDeg)
    private var biasInitSigma = Math.toRadians(cfg.pitchBiasSigmaDeg)
    private var pzz = 0.0
    private var pzb = 0.0
    private var pbb = 0.0

    /** 最后一次被采用的 RTK 测量时刻。 */
    var lastAcceptedT = Double.NEGATIVE_INFINITY; private set
    private var rejectStartT = Double.NaN
    var resets = 0; private set
    var rejected = 0; private set
    var lastInnovation = Double.NaN; private set

    private var lastLever = Double.NaN

    // 推算增量累计及其历史（时刻, 累计），用于晚到定位补偿
    private var cum = 0.0
    private val histT = ArrayDeque<Double>()
    private val histC = ArrayDeque<Double>()

    /**
     * 推算 dt 秒。rollRad / pitchRad 是 IMU 读数（已换成 ROS 约定、未扣零偏），可为 NaN（没有姿态）。
     * qTimeM：随时间增长的推算误差（静止时用更小的值）。
     */
    fun propagate(t: Double, dt: Double, v: Double, rollRad: Double, pitchRad: Double, qTimeM: Double = cfg.qTimeM) {
        if (!initialized) return
        var dz = 0.0
        val hasAtt = rollRad.isFinite() && pitchRad.isFinite()
        var dzdb = 0.0
        if (hasAtt && dt > 0) {
            val th = pitchRad - bias
            dz += -v * sin(th) * dt
            dzdb = v * cos(th) * dt
            val lever = verticalOffset(antenna, rollRad, th)
            if (lastLever.isFinite()) dz += lever - lastLever
            lastLever = lever
        } else if (!hasAtt) {
            lastLever = Double.NaN
        }
        z += dz
        cum += dz
        // P = F P Fᵀ + Q，F = [[1, dzdb], [0, 1]]
        val nzz = pzz + 2 * dzdb * pzb + dzdb * dzdb * pbb
        val nzb = pzb + dzdb * pbb
        val dist = abs(v) * max(dt, 0.0)
        pzz = nzz + cfg.qDistM * cfg.qDistM * dist + qTimeM * qTimeM * max(dt, 0.0)
        pzb = nzb
        val qb = Math.toRadians(cfg.pitchBiasWalkDegPerSqrtMin)
        pbb += qb * qb * max(dt, 0.0) / 60.0
        record(t)
    }

    private fun record(t: Double) {
        histT.addLast(t); histC.addLast(cum)
        while (histT.size > 2 && histT.first() < t - cfg.delayWindowS) { histT.removeFirst(); histC.removeFirst() }
    }

    /** 测量时刻 tm 到现在推算出的高度变化。 */
    private fun predictedSince(tm: Double): Double {
        if (histT.isEmpty() || tm >= histT.last()) return 0.0
        if (tm <= histT.first()) return cum - histC.first()
        // 二分找区间后线性插值
        var lo = 0
        var hi = histT.size - 1
        while (hi - lo > 1) {
            val mid = (lo + hi) / 2
            if (histT[mid] <= tm) lo = mid else hi = mid
        }
        val f = (tm - histT[lo]) / (histT[hi] - histT[lo])
        return cum - (histC[lo] + f * (histC[hi] - histC[lo]))
    }

    /** 观测误差（米）。 */
    fun measurementSigma(fix: GnssFix): Double =
        if (fix.sigmaUM.isFinite()) max(cfg.rMinM, fix.sigmaUM * cfg.sigmaUScale) else cfg.rMinM

    /**
     * 用一次（已通过质量检查的）RTK 高程修正。返回 true = 采用，false = 当跳点丢掉。
     */
    fun update(fix: GnssFix): Boolean {
        val r = measurementSigma(fix)
        val shift = predictedSince(fix.t)
        if (!initialized) {
            initialized = true
            z = fix.heightM + shift
            bias = biasInit
            pzz = r * r; pzb = 0.0
            pbb = biasInitSigma * biasInitSigma
            lastAcceptedT = fix.t; rejectStartT = Double.NaN; lastInnovation = 0.0
            return true
        }
        val innov = fix.heightM - (z - shift)
        lastInnovation = innov
        val s = pzz + r * r
        if (abs(innov) > max(cfg.gateMinM, cfg.gateSigmas * sqrt(s))) {
            rejected++
            if (rejectStartT.isNaN()) rejectStartT = fix.t
            if (fix.t - rejectStartT >= cfg.resetAfterRejectS) {
                // 一直对不上：错的是滤波（比如推算漂了），重置到 RTK，零偏保留
                z = fix.heightM + shift
                pzz = r * r; pzb = 0.0
                resets++
                lastAcceptedT = fix.t; rejectStartT = Double.NaN
                return true
            }
            return false
        }
        rejectStartT = Double.NaN
        val kz = pzz / s
        val kb = pzb / s
        z += kz * innov
        bias += kb * innov
        val nzz = (1 - kz) * pzz
        val nzb = (1 - kz) * pzb
        val nbb = pbb - kb * pzb
        pzz = nzz; pzb = nzb; pbb = nbb
        lastAcceptedT = max(lastAcceptedT, fix.t)
        return true
    }

    /** 写入标定好的俯仰零偏（弧度）。 */
    fun setBias(rad: Double, sigmaRad: Double) {
        biasInit = rad; biasInitSigma = sigmaRad
        bias = rad
        pzb = 0.0; pbb = sigmaRad * sigmaRad
        lastLever = Double.NaN
    }

    val sigmaZ: Double get() = sqrt(max(pzz, 0.0))
    val sigmaBias: Double get() = sqrt(max(pbb, 0.0))
}
