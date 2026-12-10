package com.gnssimu.core

import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.exp
import kotlin.math.roundToLong
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertTrue

/**
 * 合成数据：车体参考点沿直线走，车头朝 +s，地面高程 ground(s)。
 * RTK 误差按实车拟合：白噪声 2.5 mm + 0.6 s 相关 5.5 mm + 10 s 相关 12.5 mm（两天线相关 0.5）+ 整趟偏移。
 * IMU 100 Hz（俯仰 = 真实 + 安装零偏 + 0.003° 噪声），速度和两根天线 20 Hz。
 */
private class Sim(
    cfg: FusionConfig,
    seed: Long = 1,
    val biasDeg: Double = -0.5,
    val ground: (Double) -> Double = { 0.0 },
) {
    val fusion = HeightFusion(cfg)
    private val rnd = java.util.Random(seed)
    var t = 0.0
    var s = 0.0
    /** IMU 看不到的高度变化。 */
    var lift = 0.0
    private val c = 0.004
    private val gSlow = DoubleArray(2)
    private val gFast = DoubleArray(2)
    /** 每根天线额外的偏移（模拟假固定）。 */
    val extra = DoubleArray(2)
    var sats = 38
    var speedOn = true
    private var k = 0L

    fun z() = ground(s) + lift
    private fun pitchTrue() = -atan((ground(s + 0.05) - ground(s - 0.05)) / 0.1)

    private fun gm(x: Double, sigma: Double, tau: Double, dt: Double, w: Double): Double {
        val f = exp(-dt / tau)
        return x * f + sigma * sqrt(1 - f * f) * w
    }

    fun run(dur: Double, v: Double) {
        val dt = 0.01
        repeat((dur / dt).roundToLong().toInt()) {
            t += dt; s += v * dt; k++
            val th = pitchTrue()
            fusion.onImu(ImuSample(t, 0.0, Math.toDegrees(th) + biasDeg + rnd.nextGaussian() * 0.003))
            if (k % 5 == 0L) {
                if (speedOn) fusion.onSpeed(SpeedSample(t, v + rnd.nextGaussian() * 0.005))
                val w1 = rnd.nextGaussian(); val w2 = rnd.nextGaussian()
                gSlow[0] = gm(gSlow[0], 0.0125, 10.0, 0.05, w1)
                gSlow[1] = gm(gSlow[1], 0.0125, 10.0, 0.05, 0.5 * w1 + sqrt(0.75) * w2)
                for (i in 0..1) {
                    gFast[i] = gm(gFast[i], 0.0055, 0.6, 0.05, rnd.nextGaussian())
                    val ant = if (i == 0) fusion.cfg.left.antenna else fusion.cfg.right.antenna
                    val h = z() + verticalOffset(ant, 0.0, th) + c + gSlow[i] + gFast[i] + 0.0025 * rnd.nextGaussian() + extra[i]
                    fusion.onFix(GnssFix(t, if (i == 0) Side.LEFT else Side.RIGHT, h, Solution.FIXED, 0.025, 1.0, sats))
                }
            }
        }
    }

    /** 停 8 s（等可信 RTK），再对点归零（归零点高程 = 真实地面高程）。 */
    fun zeroHere() {
        run(8.0, 0.0)
        fusion.startZero(5.0, z())
        run(6.0, 0.0)
        assertEquals(ZeroState.DONE, fusion.output().zero.state)
    }

    /** 参考点相对高程误差。 */
    fun err(o: FusionOutput = fusion.output()) = o.center.relativeM - z()
}

/** 起伏地面：2% 坡 + 3 cm 起伏。 */
private val hilly: (Double) -> Double = { s -> 0.02 * s + 0.03 * sin(s / 3) }

private val imuCfg = FusionConfig(mode = HeightMode.IMU_LED, pitchBiasInitDeg = -0.5)

/** IMU 主导模式。 */
class ImuLedTest {

    /** 没有可信 RTK 时一直推，超过 10 m 只要精度够就照样可用，误差在 1.5 cm 内 */
    @Test
    fun noTrustedRtk_keepsDeadReckoningBeyond10m() {
        val sim = Sim(imuCfg, ground = hilly)
        sim.fusion.applyPitchBias(-0.5, 0.01)   // 标定过
        sim.zeroHere()
        sim.sats = 28                            // 卫星少：固定解但不可信
        var maxErr = 0.0
        var at10 = 0.0
        repeat(60) {
            sim.run(1.0, 0.3)
            maxErr = maxOf(maxErr, abs(sim.err()))
            if (sim.s in 10.0..10.3) at10 = sim.err()
        }
        val o = sim.fusion.output()
        val imu = assertNotNull(o.imu)
        println("推 %.1f m 无可信 RTK：10 m 处误差 %+.1f mm，全程最大 %.1f mm，σ %.1f mm，状态 %s（%s）".format(
            imu.distanceSinceTrustedM, at10 * 1e3, maxErr * 1e3, imu.sigmaM * 1e3, o.center.status, o.center.reason))
        assertTrue(imu.distanceSinceTrustedM > 17)
        assertEquals(SideStatus.HOLD, o.center.status)
        assertTrue(maxErr < 0.008, "最大误差 $maxErr")
        assertTrue(imu.sigmaDrM < imuCfg.sigmaMaxM)
    }

    /** 推得够远精度超限就判不可用；在已知点输入高程后恢复，精度回到毫米级 */
    @Test
    fun sigmaLimit_thenKnownHeightRestores() {
        val sim = Sim(imuCfg, ground = hilly)   // 没标定：零偏精度 0.05°
        sim.zeroHere()
        sim.sats = 28
        var invalidAt = Double.NaN
        repeat(100) {
            sim.run(1.0, 0.3)
            val o = sim.fusion.output()
            if (invalidAt.isNaN() && o.center.status == SideStatus.INVALID) invalidAt = o.imu!!.distanceSinceTrustedM
        }
        println("未标定零偏：推到 %.1f m 精度超限，原因：%s".format(invalidAt, sim.fusion.output().center.reason))
        assertTrue(invalidAt in 5.0..25.0, "超限距离 $invalidAt")
        sim.run(3.0, 0.0)
        val msg = sim.fusion.onKnownHeight(sim.z())
        sim.run(0.5, 0.0)
        val o = sim.fusion.output()
        println("输入已知高程：$msg → σ %.1f mm，误差 %+.1f mm".format(o.imu!!.sigmaM * 1e3, sim.err(o) * 1e3))
        assertTrue(o.center.usable)
        assertTrue(o.imu!!.sigmaM < 0.003)
        assertTrue(abs(sim.err(o)) < 0.003)
        assertTrue(o.imu!!.distanceSinceTrustedM < 0.1)
    }

    /** 可信 RTK 一路修正（零偏没标定）：推几十米一直可用，误差在 RTK 主导的量级 */
    @Test
    fun trustedRtk_keepsSigmaBounded() {
        val sim = Sim(imuCfg, ground = hilly)
        sim.zeroHere()
        var maxErr = 0.0
        var maxSigma = 0.0
        repeat(150) {
            sim.run(1.0, 0.3)
            val o = sim.fusion.output()
            maxErr = maxOf(maxErr, abs(sim.err(o)))
            maxSigma = maxOf(maxSigma, o.imu!!.sigmaM)
            assertTrue(o.center.usable, "第 $it s 不可用：${o.center.reason}")
        }
        val o = sim.fusion.output()
        println("可信 RTK 下推 %.0f m：最大误差 %.1f mm，最大 σ %.1f mm，零偏 %.3f° ± %.3f°，采用 %d 块".format(
            sim.s, maxErr * 1e3, maxSigma * 1e3, o.imu!!.pitchBiasDeg, o.imu!!.pitchBiasSigmaDeg, o.imu!!.acceptedBlocks))
        assertTrue(maxErr < 0.015, "最大误差 $maxErr")
        assertTrue(maxSigma < imuCfg.sigmaTotalMaxM)
    }

    /** 一根天线假固定（整体偏 6 cm）：左右对不上，RTK 降权使用，高程靠 IMU，照样准；不报冻结 */
    @Test
    fun falseFixOnOneAntenna_rtkNotUsed() {
        val sim = Sim(imuCfg, ground = hilly)
        sim.fusion.applyPitchBias(-0.5, 0.01)
        sim.zeroHere()
        sim.extra[1] = 0.06
        repeat(30) { sim.run(1.0, 0.3) }
        val o = sim.fusion.output()
        println("右天线偏 6 cm：误差 %+.1f mm，左右差 %.1f cm，%s".format(sim.err(o) * 1e3, o.dualMismatchM * 100, o.center.reason))
        assertTrue(abs(sim.err(o)) < 0.006)
        assertTrue(o.center.reason.contains("多路径"), o.center.reason)
        assertTrue(o.imu!!.multipathSigmaM > 0.03)
        assertTrue(!o.dualMismatch)
        // 对比：RTK 主导会被拉偏约 3 cm
        sim.fusion.mode = HeightMode.RTK_LED
        val r = sim.fusion.output()
        println("同一时刻 RTK 主导：误差 %+.1f mm，报不一致 %s".format((r.center.relativeM - sim.z()) * 1e3, r.dualMismatch))
        assertTrue(r.dualMismatch)
    }

    /** 可信 RTK 持续大幅对不上（IMU 看不到的高度变化）：按 RTK 重新起算 */
    @Test
    fun persistentDisagreement_reanchors() {
        val sim = Sim(imuCfg, ground = hilly)
        sim.zeroHere()
        sim.run(5.0, 0.3)
        sim.lift = 0.10
        repeat(20) { sim.run(1.0, 0.3) }
        val o = sim.fusion.output()
        println("突变 10 cm：重新起算 %d 次，误差 %+.1f mm".format(o.imu!!.reanchors, sim.err(o) * 1e3))
        assertTrue(o.imu!!.reanchors >= 1)
        assertTrue(abs(sim.err(o)) < 0.025)
    }

    /** 没有速度数据：不知道车动没动，不可用 */
    @Test
    fun noSpeed_invalid() {
        val sim = Sim(imuCfg, ground = hilly)
        sim.zeroHere()
        assertTrue(sim.fusion.output().center.usable)
        sim.speedOn = false
        sim.run(1.0, 0.0)
        val o = sim.fusion.output()
        assertEquals(SideStatus.INVALID, o.center.status)
        assertTrue(o.center.reason.contains("速度"), o.center.reason)
    }

    /** 静止时高程基本不动（零速修正），切换方式不跳 */
    @Test
    fun static_isFlat_andModeSwitchDoesNotJump() {
        val sim = Sim(imuCfg)
        sim.zeroHere()
        val v = ArrayList<Double>()
        repeat(60) { sim.run(1.0, 0.0); v += sim.fusion.output().center.relativeM }
        val pp = v.max() - v.min()
        println("静止 60 s：IMU 主导峰峰 %.2f mm".format(pp * 1e3))
        assertTrue(pp < 0.004)
        val a = sim.fusion.output().center.relativeM
        sim.fusion.mode = HeightMode.RTK_LED
        val b = sim.fusion.output().center.relativeM
        println("切换到 RTK 主导：%+.1f mm".format((b - a) * 1e3))
        assertTrue(abs(b - a) < 0.015)
    }

    /** 左右控制点 = 参考点 + IMU 横滚 / 俯仰换算，左右差只来自姿态 */
    @Test
    fun sidesFollowAttitude() {
        val sim = Sim(imuCfg, ground = hilly)
        sim.zeroHere()
        val o = sim.fusion.output()
        assertEquals(0.0, o.leftMinusRightM, 1e-6)  // 横滚 0
        val p = Math.toRadians(o.attitude.pitchDeg)  // 已扣零偏
        assertEquals(o.center.heightM + verticalOffset(imuCfg.left.control, 0.0, p), o.left.heightM, 1e-9)
    }

    /** 俯仰零偏标定：来回推两趟，RTK 平均当停车点 */
    @Test
    fun biasCalibration_withRtkStops() {
        val cfg = imuCfg.copy(pitchBiasInitDeg = 0.0)
        val sim = Sim(cfg, seed = 7, biasDeg = -0.5, ground = { s -> 0.03 * s })
        sim.run(8.0, 0.0)
        sim.fusion.startBiasCalibration()
        sim.run(7.0, 0.0)
        for (v in listOf(0.3, -0.3, 0.3, -0.3)) { sim.run(34.0, v); sim.run(7.0, 0.0) }
        val r = sim.fusion.finishBiasCalibration()
        println("标定（RTK 停车点）：%.3f° ± %.3f°，%d 段：%s".format(r.biasDeg, r.sigmaDeg, r.legs.size,
            r.legs.joinToString { "%.1f m → %.3f°".format(it.distanceM, it.biasDeg) }))
        assertEquals(4, r.legs.size)
        assertEquals(-0.5, r.biasDeg, 0.15)
        assertTrue(r.sigmaDeg < 0.1)
    }

    /** 俯仰零偏标定：每个停车点输入已知高程，精度高一个量级 */
    @Test
    fun biasCalibration_withKnownHeights() {
        val cfg = imuCfg.copy(pitchBiasInitDeg = 0.0)
        val sim = Sim(cfg, seed = 8, biasDeg = -0.5, ground = { s -> 0.03 * s })
        sim.run(8.0, 0.0)
        sim.fusion.startBiasCalibration()
        fun stop() { sim.run(3.0, 0.0); sim.fusion.onKnownHeight(sim.z(), sigmaM = 0.001); sim.run(4.0, 0.0) }
        stop()
        for (v in listOf(0.3, -0.3)) { sim.run(34.0, v); stop() }
        val r = sim.fusion.finishBiasCalibration()
        println("标定（已知高程）：%.3f° ± %.3f°，%d 段".format(r.biasDeg, r.sigmaDeg, r.legs.size))
        assertEquals(2, r.legs.size)
        assertTrue(r.legs.all { it.known })
        assertEquals(-0.5, r.biasDeg, 0.03)
        sim.fusion.applyPitchBias(r.biasDeg, r.sigmaDeg)
        assertEquals(r.biasDeg, sim.fusion.output().imu!!.pitchBiasDeg, 1e-9)
    }

    /** 检查点 CSV：列数和表头一致 */
    @Test
    fun checkpoint_csv() {
        val sim = Sim(imuCfg, ground = hilly)
        sim.zeroHere()
        sim.run(10.0, 0.3)
        val cp = sim.fusion.checkpoint("桩1, 左", knownM = sim.z())
        val cols = cp.toCsv().split(',')
        assertEquals(Checkpoint.CSV_HEADER.split(',').size, cols.size)
        assertEquals("桩1  左", cols[1])
        assertTrue(abs(cp.imuCenterM - sim.z()) < 0.01)
    }
}

/** 实车回放（ro2- 作业 5356f0d7、坡地）跑 IMU 主导。回放里的速度是轮速（比例误差约 3%）。 */
class ImuLedReplayTest {

    private fun load(name: String): List<ReplayEvent> =
        javaClass.getResourceAsStream("/$name.csv")!!.bufferedReader().use(Replay::parse)

    private fun hfStd(x: List<Double>): Double {
        val k = 10
        val res = (60 until x.size - k).map { i -> val w = x.subList(maxOf(0, i - k), minOf(x.size, i + k + 1)).sorted(); x[i] - w[w.size / 2] }
        val m = res.average()
        return sqrt(res.sumOf { (it - m) * (it - m) } / res.size)
    }

    private class Run(val raw: List<Double>, val rtk: List<Double>, val imu: List<Double>, val st: List<SideStatus>,
                      val reasons: List<String>, val gapDist: Double)

    /** 回放，两种方式并排记录（参考点）。gapAfterS：从这一刻起 RTK 改成浮点解，走够 10 m 恢复。 */
    private fun replay(name: String, cfg: FusionConfig, gapAfterS: Double = Double.POSITIVE_INFINITY, setup: (HeightFusion) -> Unit = {}): Run {
        val ev = load(name)
        val t0 = ev.first().t
        val f = HeightFusion(cfg).also(setup)
        val raw = ArrayList<Double>(); val rtk = ArrayList<Double>(); val imu = ArrayList<Double>()
        val st = ArrayList<SideStatus>(); val reasons = ArrayList<String>()
        var gapDist = 0.0; var gapEnd = Double.NaN; var lastV = Double.NaN; var lastRaw = Double.NaN
        for (e0 in ev) {
            val inGap = e0.t - t0 > gapAfterS && gapEnd.isNaN()
            val e = if (inGap && e0 is ReplayEvent.Fix) ReplayEvent.Fix(e0.fix.copy(solution = Solution.FLOAT)) else e0
            Replay.feed(f, e)
            if (e is ReplayEvent.Speed) {
                if (inGap && lastV.isFinite()) gapDist += abs(e.speed.forwardMps) * (e.t - lastV)
                lastV = e.t
            }
            if (inGap && gapDist >= 10) gapEnd = e.t
            if (e is ReplayEvent.Fix && e.fix.side == Side.LEFT) {
                f.mode = HeightMode.IMU_LED
                val a = f.output()
                f.mode = HeightMode.RTK_LED
                val b = f.output()
                if (e0 is ReplayEvent.Fix && e0.fix.solution == Solution.FIXED) lastRaw = b.center.rawM
                raw += lastRaw; rtk += b.center.heightM; imu += a.center.heightM; st += a.center.status; reasons += a.center.reason
            }
        }
        return Run(raw, rtk, imu, st, reasons, gapDist)
    }

    private fun smooth(x: List<Double>) = List(x.size) { i -> x.subList(maxOf(0, i - 10), minOf(x.size, i + 11)).filter { it.isFinite() }.average() }

    /** 平地路线（RTK 好）：IMU 主导抖动更小、和 RTK 1 s 均值差在 RTK 慢漂量级；中途断 RTK 10 m 照样可用（零偏标定过） */
    @Test
    fun route_gap10m_staysUsable() {
        val r = replay("route_5356f0d7", imuCfg, gapAfterS = 40.0) { it.applyPitchBias(-0.52, 0.02) }
        val sm = smooth(r.raw)
        // RTK 主导在断 RTK 时无效（NaN），对比只取三者都有值的时刻
        val idx = (200 until r.raw.size).filter { r.imu[it].isFinite() && sm[it].isFinite() && r.rtk[it].isFinite() && r.raw[it].isFinite() }
        val rms = sqrt(idx.map { (r.imu[it] - sm[it]).let { d -> d * d } }.average())
        val rmsRtk = sqrt(idx.map { (r.rtk[it] - sm[it]).let { d -> d * d } }.average())
        val usable = (200 until r.st.size).count { r.st[it] != SideStatus.INVALID } / (r.st.size - 200).toDouble()
        val hfImu = hfStd(idx.map { r.imu[it] }); val hfRtk = hfStd(idx.map { r.rtk[it] }); val hfRaw = hfStd(idx.map { r.raw[it] })
        println("平地路线：高频 原始 %.2f / RTK 主导 %.2f / IMU 主导 %.2f mm；对 RTK 1 s 均值 RMS：RTK 主导 %.1f / IMU 主导 %.1f mm；断 RTK %.1f m；IMU 主导可用 %.1f%%".format(
            hfRaw * 1e3, hfRtk * 1e3, hfImu * 1e3, rmsRtk * 1e3, rms * 1e3, r.gapDist, usable * 100))
        assertTrue(r.gapDist >= 10)
        assertTrue(hfImu < hfRtk)
        assertTrue(rms < 0.015)
        assertTrue(usable > 0.95, "可用比例 $usable")
    }

    /**
     * 坡地（多路径：sigma_u 3.3–4.7 cm、左右差到 7 cm，单天线误差约 2.5–3 cm）：开头静止时对点归零，之后一路多路径。
     * RTK 降权使用，高程靠 IMU 推算；推算误差到上限（约 15–20 m）之前可用。没有真值，只看行为：
     * 识别出多路径、降权使用、不发生重新起算。精度见 [MultipathTest]。
     */
    @Test
    fun slope_multipath_degradedUse() {
        val ev = load("manual_slope_080112")
        val f = HeightFusion(imuCfg).also { it.applyPitchBias(-0.52, 0.02) }
        val t0 = ev.first().t
        var zeroed = false
        var usable = 0; var n = 0; var invalidAt = Double.NaN; var maxMp = 0.0
        for (e in ev) {
            Replay.feed(f, e)
            if (!zeroed && e.t - t0 > 4.0) { f.startZero(4.0, 0.0); zeroed = true }
            if (e is ReplayEvent.Fix && e.fix.side == Side.LEFT && f.output().zero.state == ZeroState.DONE) {
                val o = f.output(); n++
                if (o.center.usable) usable++ else if (invalidAt.isNaN()) invalidAt = o.imu!!.distanceSinceTrustedM
                maxMp = maxOf(maxMp, o.imu!!.multipathSigmaM)
            }
        }
        val o = f.output()
        println("坡地（多路径）：归零后可用 %.0f%%，推到 %.1f m 精度超限；单天线多路径最大 ±%.1f cm；RTK 可信 %d 块、降权 %d 块、未用 %d 块；重新起算 %d 次".format(
            usable * 100.0 / n, invalidAt, maxMp * 100, o.imu!!.acceptedBlocks, o.imu!!.degradedBlocks, o.imu!!.rejectedBlocks, o.imu!!.reanchors))
        assertEquals(ZeroState.DONE, o.zero.state)
        assertTrue(maxMp > 0.02)
        assertTrue(o.imu!!.degradedBlocks > o.imu!!.acceptedBlocks)
        assertEquals(0, o.imu!!.reanchors)
        assertTrue(invalidAt > 10.0, "超限距离 $invalidAt")
    }
}
