package com.gnssimu.core

import java.io.File
import kotlin.math.abs
import kotlin.test.Test
import kotlin.test.assertTrue

/**
 * 多路径注入：把坡地实测的多路径误差（RTK − IMU 推算）叠加到开阔地作业的 RTK 上，
 * 比较「加了多路径」和「没加」两次回放的输出差多少 —— 就是多路径把输出带偏了多少。
 * 两次都在开头同一时刻对点归零（归零时多路径也在，和现场一样）。
 */
class MultipathTest {

    private class Mp(val t: DoubleArray, val eL: DoubleArray, val eR: DoubleArray, val suL: DoubleArray, val suR: DoubleArray, val sats: IntArray) {
        val dur get() = t.last() - t.first()
        private fun idx(tq: Double): Int {
            val x = t.first() + ((tq % dur) + dur) % dur
            var i = java.util.Arrays.binarySearch(t, x); if (i < 0) i = -i - 1
            return i.coerceIn(0, t.size - 1)
        }
        fun apply(f: GnssFix, tRel: Double): GnssFix {
            val i = idx(tRel)
            val left = f.side == Side.LEFT
            return f.copy(heightM = f.heightM + if (left) eL[i] else eR[i], sigmaUM = if (left) suL[i] else suR[i], sats = sats[i])
        }
    }

    private fun loadMp(name: String): Mp {
        val rows = javaClass.getResourceAsStream("/$name.csv")!!.bufferedReader().readLines().filter { !it.startsWith("#") && it.isNotBlank() }
            .map { it.split(',') }
        return Mp(rows.map { it[0].toDouble() }.toDoubleArray(), rows.map { it[1].toDouble() }.toDoubleArray(),
            rows.map { it[2].toDouble() }.toDoubleArray(), rows.map { it[3].toDouble() }.toDoubleArray(),
            rows.map { it[4].toDouble() }.toDoubleArray(), rows.map { it[5].toInt() }.toIntArray())
    }

    class Stats(val p95: Double, val max: Double, val usable: Double, val p95All: Double = Double.NaN, val maxAll: Double = Double.NaN)
    class Result(val rtk: Stats, val imu: Stats)

    private fun p95(x: List<Double>) = if (x.isEmpty()) Double.NaN else x.map { abs(it) }.sorted()[(0.95 * (x.size - 1)).toInt()]

    /** 回放一次，返回 (时刻 → [RTK 主导, IMU 主导] 中心相对高程，可用标志)。 */
    var diag = false

    private fun run(ev: List<ReplayEvent>, cfg: FusionConfig, zeroAt: Double, mp: Mp?, setup: (HeightFusion) -> Unit): List<DoubleArray> {
        val f = HeightFusion(cfg).also(setup)
        val t0 = ev.first().t
        var zeroed = false
        val out = ArrayList<DoubleArray>()
        for (e0 in ev) {
            val e = if (mp != null && e0 is ReplayEvent.Fix) ReplayEvent.Fix(mp.apply(e0.fix, e0.t - t0)) else e0
            Replay.feed(f, e)
            if (!zeroed && e.t >= zeroAt) { f.startZero(3.0, 0.0); zeroed = true }
            if (e is ReplayEvent.Fix && e.fix.side == Side.LEFT && f.output().zero.state == ZeroState.DONE) {
                f.mode = HeightMode.RTK_LED; val a = f.output()
                f.mode = HeightMode.IMU_LED; val b = f.output()
                out += doubleArrayOf(e.t, a.center.relativeM, if (a.center.usable) 1.0 else 0.0, b.center.relativeM, if (b.center.usable) 1.0 else 0.0,
                    b.imu!!.sigmaM, b.imu!!.distanceSinceTrustedM, b.imu!!.sigmaDrM, b.imu!!.multipathSigmaM)
                if (mp != null && diag && out.size % 100 == 0) println("  t=%.0f %s σ=%.1f dr=%.1f mp=%.1f %s".format(e.t - t0, b.center.status, b.imu!!.sigmaM * 1e3,
                    b.imu!!.sigmaDrM * 1e3, b.imu!!.multipathSigmaM * 1e3, b.center.reason))
            }
        }
        return out
    }

    /** 第一次连续静止满 4.5 s、RTK 可用的那段的开头 + 1 s（用干净数据找），没有返回 NaN。 */
    private fun zeroTime(ev: List<ReplayEvent>, cfg: FusionConfig): Double {
        val f = HeightFusion(cfg)
        var since = Double.NaN
        for (e in ev) {
            Replay.feed(f, e)
            val o = f.output()
            if (o.isStatic && o.center.usable) { if (since.isNaN()) since = e.t; if (e.t - since >= 4.5) return since + 1.0 } else since = Double.NaN
        }
        return Double.NaN
    }

    fun evaluate(ev: List<ReplayEvent>, mpName: String, cfg: FusionConfig, setup: (HeightFusion) -> Unit = {}): Result {
        val mp = loadMp(mpName)
        val z = zeroTime(ev, cfg)
        if (z.isNaN()) return Result(Stats(Double.NaN, Double.NaN, Double.NaN), Stats(Double.NaN, Double.NaN, Double.NaN))
        val clean = run(ev, cfg, z, null, setup)
        val dirty = run(ev, cfg, z, mp, setup)
        val n = minOf(clean.size, dirty.size)
        fun stats(col: Int, okCol: Int): Stats {
            val d = (0 until n).filter { dirty[it][okCol] > 0 && clean[it][col].isFinite() && dirty[it][col].isFinite() }.map { dirty[it][col] - clean[it][col] }
            val all = (0 until n).filter { clean[it][col].isFinite() && dirty[it][col].isFinite() }.map { dirty[it][col] - clean[it][col] }
            return Stats(p95(d), d.maxOfOrNull { abs(it) } ?: Double.NaN, (0 until n).count { dirty[it][okCol] > 0 } / n.toDouble(), p95(all),
                all.maxOfOrNull { abs(it) } ?: Double.NaN)
        }
        return Result(stats(1, 2), stats(3, 4))
    }

    private val cfg = FusionConfig(pitchBiasInitDeg = -0.5)

    /** 仓库里的平地路线做底：IMU 主导被多路径带偏的 P95 < 15 mm，且不到 RTK 主导的 40% */
    @Test
    fun multipathInjection_route() {
        val ev = javaClass.getResourceAsStream("/route_5356f0d7.csv")!!.bufferedReader().use(Replay::parse)
        for (mp in listOf("mp_080112", "mp_075907")) {
            val r = evaluate(ev, mp, cfg) { it.applyPitchBias(-0.52, 0.02) }
            println("平地路线 + $mp：多路径把输出带偏 P95：RTK 主导 %.1f mm，IMU 主导 %.1f mm（IMU 主导可用 %.0f%%）".format(
                r.rtk.p95All * 1e3, r.imu.p95All * 1e3, r.imu.usable * 100))
            assertTrue(r.imu.p95All < 0.015, "IMU 主导 ${r.imu.p95All}")
            assertTrue(r.imu.p95All < 0.4 * r.rtk.p95All)
        }
    }

    /** 多组底数据对比（MP_BASE_DIR 指向更多回放文件时才跑满；MP_VARIANTS 可对比参数）。 */
    @Test
    fun multipathInjection() {
        val bases = ArrayList<Pair<String, List<ReplayEvent>>>()
        bases += "route_5356f0d7" to javaClass.getResourceAsStream("/route_5356f0d7.csv")!!.bufferedReader().use(Replay::parse)
        System.getenv("MP_BASE_DIR")?.let { dir ->
            File(dir).listFiles { f -> f.name.endsWith(".csv") }!!.sorted().forEach { bases += it.nameWithoutExtension to it.bufferedReader().use(Replay::parse) }
        }
        val variants = (System.getenv("MP_VARIANTS")?.split(';')?.map { v ->
            val kv = v.split('=')
            v to when (kv[0]) {
                "trusted" -> cfg.copy(mpUseDegraded = false)
                "tau" -> cfg.copy(mpTauS = kv[1].toDouble())
                "ratio" -> cfg.copy(mpBlockRatio = kv[1].toDouble())
                "corr" -> cfg.copy(mpCorr = kv[1].toDouble())
                else -> cfg
            }
        }) ?: listOf("只用可信 RTK" to cfg.copy(mpUseDegraded = false), "多路径降权" to cfg)
        val summary = ArrayList<String>()
        for (mp in listOf("mp_080112", "mp_075907")) {
            for ((vname, c) in variants) {
                println("== 注入 $mp · IMU 主导：$vname ==")
                println("底数据          RTK主导 P95/最大 mm 可用%   | IMU主导 P95/最大 mm 可用%  全程P95/最大")
                val all = ArrayList<Double>(); val use = ArrayList<Double>(); val mx = ArrayList<Double>()
                for ((name, ev) in bases) {
                    diag = System.getenv("MP_DIAG") == name && vname == "多路径降权"
                    val r = evaluate(ev, mp, c) { it.applyPitchBias(-0.52, 0.02) }
                    if (r.rtk.p95.isNaN()) continue
                    all += r.imu.p95All; use += r.imu.usable; mx += r.imu.maxAll
                    println("%-14s  %5.1f / %5.1f  %5.1f%%  | %5.1f / %5.1f  %5.1f%%  %5.1f / %5.1f".format(name,
                        r.rtk.p95 * 1e3, r.rtk.max * 1e3, r.rtk.usable * 100, r.imu.p95 * 1e3, r.imu.max * 1e3, r.imu.usable * 100, r.imu.p95All * 1e3, r.imu.maxAll * 1e3))
                }
                summary += "%s %-16s 全程 P95 平均 %5.1f 最差 %5.1f mm，全程最大 %5.1f mm，可用 %4.1f%%".format(mp, vname, all.average() * 1e3, all.max() * 1e3, mx.max() * 1e3, use.average() * 100)
            }
        }
        summary.forEach(::println)
    }
}
