package com.gnssimu.core

import kotlin.math.abs
import kotlin.math.sqrt
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue

/** 用 ro2- 实车数据（2026-10-11）回放验证。 */
class HeightFusionTest {

    private fun load(name: String): List<ReplayEvent> =
        javaClass.getResourceAsStream("/$name.csv")!!.bufferedReader().use(Replay::parse)

    /** ro2- 车：俯仰零偏实测约 −0.5°。 */
    private val carCfg = FusionConfig(pitchBiasInitDeg = -0.5)

    private class Trace(val t: DoubleArray, val raw: DoubleArray, val fused: DoubleArray, val status: List<SideStatus>)

    /** 回放，并在每次该侧定位到来后记录 (原始, 融合)。 */
    private fun run(events: List<ReplayEvent>, cfg: FusionConfig = carCfg, side: Side = Side.LEFT,
                    fusion: HeightFusion = HeightFusion(cfg), mutate: (ReplayEvent) -> ReplayEvent? = { it }): Trace {
        val t = ArrayList<Double>(); val raw = ArrayList<Double>(); val fused = ArrayList<Double>(); val st = ArrayList<SideStatus>()
        for (e0 in events) {
            val e = mutate(e0) ?: continue
            Replay.feed(fusion, e)
            if (e is ReplayEvent.Fix && e.fix.side == side && e.fix.solution == Solution.FIXED) {
                val o = fusion.output()
                val s = if (side == Side.LEFT) o.left else o.right
                t += e.t; raw += s.rawM; fused += s.heightM; st += s.status
            }
        }
        return Trace(t.toDoubleArray(), raw.toDoubleArray(), fused.toDoubleArray(), st)
    }

    /** 高频抖动：减去 21 点（约 1 s）滑动中位数后的标准差。 */
    private fun hfStd(x: DoubleArray, from: Int = 60): Double {
        val k = 10
        val res = (from until x.size - k).map { i ->
            val w = x.copyOfRange(maxOf(0, i - k), minOf(x.size, i + k + 1)).sorted()
            x[i] - w[w.size / 2]
        }
        val m = res.average()
        return sqrt(res.sumOf { (it - m) * (it - m) } / res.size)
    }

    private fun rms(a: DoubleArray, b: DoubleArray, from: Int = 60) =
        sqrt((from until a.size).sumOf { (a[it] - b[it]) * (a[it] - b[it]) } / (a.size - from))

    /** 实车路线作业：左右两侧高频抖动都明显下降 */
    @Test
    fun routeJob_bothSides_highFrequencyNoiseDrops() {
        val ev = load("route_5356f0d7")
        for (side in Side.values()) {
            val tr = run(ev, side = side)
            assertTrue(tr.fused.all { it.isFinite() })
            val r = hfStd(tr.raw); val f = hfStd(tr.fused)
            println("$side 高频抖动 原始 %.2f mm → 融合 %.2f mm".format(r * 1e3, f * 1e3))
            assertTrue(f < 0.65 * r, "融合后抖动应降到原始的 65% 以下：$r → $f")
            val ok = tr.status.count { it == SideStatus.RTK } / tr.status.size.toDouble()
            assertTrue(ok > 0.97, "固定解期间应几乎都是 RTK 状态，实际 $ok")
            // 融合不应偏离 RTK 的慢变化：和 1 s 均值比 RMS < 8 mm
            val smooth = DoubleArray(tr.raw.size) { i -> tr.raw.copyOfRange(maxOf(0, i - 10), minOf(tr.raw.size, i + 11)).average() }
            val dev = rms(tr.fused, smooth)
            println("$side 融合 vs RTK 1 s 均值 RMS %.2f mm".format(dev * 1e3))
            assertTrue(dev < 0.008)
        }
    }

    /** 坡地手动驾驶：IMU 推算跟得上真实坡度 */
    @Test
    fun slopeDrive_imuPredictionFollowsTerrain() {
        val ev = load("manual_slope_080112")
        val tr = run(ev)
        val smooth = DoubleArray(tr.raw.size) { i -> tr.raw.copyOfRange(maxOf(0, i - 10), minOf(tr.raw.size, i + 11)).average() }
        val dev = rms(tr.fused, smooth)
        println("坡地：高差范围 %.0f mm，融合 vs RTK 1 s 均值 RMS %.2f mm，高频 %.2f → %.2f mm".format(
            (tr.raw.max() - tr.raw.min()) * 1e3, dev * 1e3, hfStd(tr.raw) * 1e3, hfStd(tr.fused) * 1e3))
        assertTrue(dev < 0.015)  // 参照值是带噪声的 RTK 1 s 均值，本身就有几毫米误差和跳点
        assertTrue(hfStd(tr.fused) < 0.75 * hfStd(tr.raw))
    }

    /** 俯仰零偏从 0 开始能在线估到约 -0_5 度 */
    @Test
    fun pitchBias_convergesToAboutMinusHalfDegree() {
        val f = HeightFusion(FusionConfig(pitchBiasInitDeg = 0.0))
        run(load("route_5356f0d7"), fusion = f)
        val b = f.output().attitude.pitchBiasDeg
        println("估计零偏 %.2f°".format(b))
        assertTrue(b in -0.8..-0.25, "零偏 $b")
    }

    /** 定位晚到 150 ms 也按测量时刻补偿，结果基本一样 */
    @Test
    fun lateFixes_areCompensatedByMeasurementTime() {
        val ev = load("route_5356f0d7")
        val base = run(ev)
        // 定位在测量后 150 ms 才送到：排到更晚的 IMU / 速度之后
        val delayed = ev.map { if (it is ReplayEvent.Fix) Pair(it.t + 0.15, it) else Pair(it.t, it) }.sortedBy { it.first }.map { it.second }
        val tr = run(delayed)
        val n = minOf(base.fused.size, tr.fused.size)
        val d = rms(base.fused.copyOf(n), tr.fused.copyOf(n))
        println("晚到 150 ms 与准时的差 RMS %.2f mm".format(d * 1e3))
        assertTrue(d < 0.002)
    }

    /** 单点跳 8 cm 被丢掉，持续跳变超过 1 s 重置跟上 */
    @Test
    fun jumps_singleSpikeRejected_persistentStepResets() {
        val ev = load("route_5356f0d7")
        val base = run(ev)
        val tSpike = base.t[600]
        val spiked = run(ev) { e -> if (e is ReplayEvent.Fix && abs(e.t - tSpike) < 1e-6) ReplayEvent.Fix(e.fix.copy(heightM = e.fix.heightM + 0.08)) else e }
        val maxDiff = base.fused.indices.maxOf { abs(base.fused[it] - spiked.fused[it]) }
        println("单点跳 8 cm，输出最大变化 %.2f mm".format(maxDiff * 1e3))
        assertTrue(maxDiff < 0.003)

        // 从 tStep 开始左天线整体抬高 10 cm（比如换了基站）
        val tStep = base.t[800]
        val f = HeightFusion(carCfg)
        val stepped = run(ev, fusion = f) { e -> if (e is ReplayEvent.Fix && e.fix.side == Side.LEFT && e.t >= tStep) ReplayEvent.Fix(e.fix.copy(heightM = e.fix.heightM + 0.10)) else e }
        val i = stepped.t.indexOfFirst { it >= tStep + 1.5 }
        val err = abs(stepped.fused[i] - (base.fused[i] + 0.10))
        println("持续跳 10 cm，1.5 s 后误差 %.1f mm，重置 %d 次".format(err * 1e3, f.output().leftResets))
        assertTrue(err < 0.01)
        assertTrue(f.output().leftResets >= 1)
    }

    /** RTK 断开：1_5 s 内 HOLD 可用，之后 INVALID */
    @Test
    fun rtkLoss_holdThenInvalidAfterHoldMax() {
        val ev = load("route_5356f0d7")
        val t0 = ev.first { it is ReplayEvent.Fix }.t + 30
        val f = HeightFusion(carCfg)
        var holdSeen = false; var invalidAt = Double.NaN
        for (e in ev) {
            if (e is ReplayEvent.Fix && e.t in t0..(t0 + 4)) {
                Replay.feed(f, ReplayEvent.Fix(e.fix.copy(solution = Solution.FLOAT))); continue
            }
            Replay.feed(f, e)
            if (e.t in t0..(t0 + 4)) {
                val o = f.output().left
                if (o.status == SideStatus.HOLD) { holdSeen = true; assertTrue(o.usable) }
                if (o.status == SideStatus.INVALID && invalidAt.isNaN()) { invalidAt = e.t; println("断开后 %.2f s 判无效：%s".format(e.t - t0, o.reason)) }
            }
        }
        assertTrue(holdSeen)
        assertTrue(invalidAt - t0 in 1.4..2.2)
        assertEquals(SideStatus.RTK, f.output().left.status)
    }

    /** 对点归零：静止时相对高程等于已知高程，车动了归零失败 */
    @Test
    fun zeroing_staticGivesBenchmark_movingFails() {
        val ev = load("route_5356f0d7")
        // 文件里第 4–10 s 车是停着的
        val f = HeightFusion(carCfg)
        val start = ev.first().t
        var started = false
        for (e in ev) {
            if (e.t > start + 9) break
            Replay.feed(f, e)
            if (!started && e.t > start + 4.5) { f.startZero(durationS = 3.0, benchmarkM = 10.000); started = true }
        }
        val o = f.output()
        println("归零：${o.zero.message}，相对高程 %.4f m".format(o.center.relativeM))
        assertEquals(ZeroState.DONE, o.zero.state)
        assertEquals(10.0, o.center.relativeM, 0.01)
        assertEquals(o.left.heightM - o.right.heightM, o.left.relativeM - o.right.relativeM, 1e-9)

        val g = HeightFusion(carCfg)
        var zs = false
        for (e in ev) {
            Replay.feed(g, e)
            if (!zs && g.output().forwardMps > 0.2) { g.startZero(3.0); zs = true }
            if (zs && g.output().zero.state != ZeroState.COLLECTING) break
        }
        assertEquals(ZeroState.FAILED, g.output().zero.state)
    }

    /** 双天线一致性：正常时左右差几毫米；一侧整体偏 8 cm 报不一致 */
    @Test
    fun dualMismatch_flagsWhenOneAntennaIsOff() {
        val ev = load("route_5356f0d7")
        val f = HeightFusion(carCfg)
        var worst = 0.0
        for (e in ev) { Replay.feed(f, e); val m = f.output().dualMismatchM; if (m.isFinite() && e.t > ev.first().t + 3) worst = maxOf(worst, abs(m)) }
        println("正常时左右不一致最大 %.1f mm".format(worst * 1e3))
        assertTrue(worst < 0.05)

        val g = HeightFusion(carCfg)
        val tBad = ev.first().t + 40
        for (e in ev) {
            Replay.feed(g, if (e is ReplayEvent.Fix && e.fix.side == Side.RIGHT && e.t > tBad) ReplayEvent.Fix(e.fix.copy(heightM = e.fix.heightM + 0.08)) else e)
        }
        val o = g.output()
        println("右天线偏 8 cm：不一致 %.1f mm，报警 %s".format(o.dualMismatchM * 1e3, o.dualMismatch))
        assertTrue(o.dualMismatch)
    }

    /** JOINT 模式：左右高差完全由 IMU 横滚决定，比两根天线各自的高差稳得多 */
    @Test
    fun jointMode_leftRightDifferenceFollowsImuRoll() {
        val ev = load("route_5356f0d7")
        val ind = HeightFusion(carCfg); val jnt = HeightFusion(carCfg.copy(sideMode = SideMode.JOINT))
        val dI = ArrayList<Double>(); val dJ = ArrayList<Double>()
        for (e in ev) {
            Replay.feed(ind, e); Replay.feed(jnt, e)
            if (e is ReplayEvent.Fix && e.t > ev.first().t + 5) {
                val a = ind.output(); val b = jnt.output()
                if (a.leftMinusRightM.isFinite() && b.leftMinusRightM.isFinite()) { dI += a.leftMinusRightM; dJ += b.leftMinusRightM }
            }
        }
        fun std(x: List<Double>): Double { val m = x.average(); return sqrt(x.sumOf { (it - m) * (it - m) } / x.size) }
        println("左右高差波动 std：独立 %.1f mm，联合 %.1f mm".format(std(dI) * 1e3, std(dJ) * 1e3))
        assertTrue(std(dJ) < 0.5 * std(dI))
        val o = jnt.output()
        // 左右控制点的中点在参考点前 0.24 m：平均高度 = 参考点 + 俯仰引起的高度
        val mid = verticalOffset(BodyPoint(0.24, 0.0, 0.0), Math.toRadians(o.attitude.rollDeg), Math.toRadians(o.attitude.pitchDeg))
        assertEquals(o.center.heightM + mid, (o.left.heightM + o.right.heightM) / 2, 1e-6)
    }

    /**
     * 刚体静止：RTK 高程带 4 mm 抖动 + 1 cm、周期 60 s 的慢漂，融合高程应基本不动
     * （长时间平均），不跟着 RTK 抖；车一动马上退出静止。
     */
    @Test
    fun staticRigidBody_heightStaysNearlyConstant() {
        val f = HeightFusion(FusionConfig())
        val rnd = java.util.Random(1)
        val truth = 10.0
        val out = ArrayList<Double>(); val raw = ArrayList<Double>()
        var t = 0.0
        while (t < 300.0) {
            f.onImu(ImuSample(t, 0.3, -0.4, 30.0))
            if ((t * 50).toLong() % 5 == 0L) f.onSpeed(SpeedSample(t, 0.0))
            if ((t * 50).toLong() % 3 == 0L) {
                val drift = 0.01 * kotlin.math.sin(2 * Math.PI * t / 60.0)
                for (side in Side.values()) {
                    val h = truth + 0.53 + drift + 0.004 * rnd.nextGaussian()
                    f.onFix(GnssFix(t, side, h, Solution.FIXED, 0.026, 1.0))
                    if (side == Side.LEFT) raw += h - 0.53
                }
                if (t > 30) out += f.output().left.heightM
            }
            t += 0.02
        }
        val o = f.output()
        assertTrue(o.isStatic)
        fun pp(x: List<Double>) = x.max() - x.min()
        println("静止 300 s：RTK 峰峰 %.1f mm → 融合峰峰 %.1f mm".format(pp(raw.drop(500)) * 1e3, pp(out) * 1e3))
        assertTrue(pp(out) < 0.4 * pp(raw.drop(500)))

        f.onSpeed(SpeedSample(t, 0.3))
        assertTrue(!f.output().isStatic)
    }

    /** 杆臂几何：横滚为正左侧抬高，俯仰为正车头朝下 */
    fun leverGeometry_signConventions() {
        val left = BodyPoint(0.0, 0.2, 0.0); val front = BodyPoint(0.5, 0.0, 0.0)
        assertTrue(verticalOffset(left, Math.toRadians(5.0), 0.0) > 0)
        assertTrue(verticalOffset(front, 0.0, Math.toRadians(5.0)) < 0)
        assertEquals(0.53, verticalOffset(BodyPoint(0.0, 0.0, 0.53), 0.0, 0.0), 1e-12)
    }

    /** GNSS 速度换算前进速度，倒车为负 */
    @Test
    fun forwardSpeed_reverseIsNegative() {
        assertEquals(1.0, forwardSpeed(1.0, 90.0, 90.0), 1e-12)
        assertEquals(-1.0, forwardSpeed(1.0, 270.0, 90.0), 1e-12)
    }
}
