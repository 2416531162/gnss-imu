package com.gnssimu.app

import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onRoot
import com.github.takahirom.roborazzi.captureRoboImage
import com.gnssimu.core.FusionConfig
import com.gnssimu.core.HeightFusion
import com.gnssimu.core.HeightMode
import com.gnssimu.core.Solution
import com.gnssimu.core.Replay
import com.gnssimu.core.ReplayEvent
import com.gnssimu.core.SideMode
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode
import java.io.File

/** 用实车回放数据跑到某个时刻，把主界面渲染成图片（app/build/outputs/roborazzi/）。 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
@Config(qualifiers = "w1280dp-h800dp-land-mdpi", sdk = [34])
class ScreenshotTest {
    @get:Rule val compose = createComposeRule()

    private fun stateAt(file: String, seconds: Double, zero: Boolean, mode: SideMode,
                        heightMode: HeightMode = HeightMode.RTK_LED, floatAfterS: Double = Double.POSITIVE_INFINITY): UiState {
        val ev = File("../core/src/test/resources/$file").bufferedReader().use(Replay::parse)
        val f = HeightFusion(FusionConfig(pitchBiasInitDeg = -0.5, mode = heightMode)).apply { sideMode = mode }
        val left = ArrayList<TrendPoint>(); val right = ArrayList<TrendPoint>()
        val t0 = ev.first().t
        var lastPub = Double.NEGATIVE_INFINITY
        var zeroStarted = false
        for (e0 in ev) {
            if (e0.t > t0 + seconds) break
            // 模拟 RTK 变差：之后的定位都是浮点解
            val e = if (e0 is ReplayEvent.Fix && e0.t > t0 + floatAfterS) ReplayEvent.Fix(e0.fix.copy(solution = Solution.FLOAT)) else e0
            Replay.feed(f, e)
            if (zero && !zeroStarted && e.t > t0 + 4.5) { f.startZero(3.0, 100.0); zeroStarted = true }
            if (e is ReplayEvent.Imu && e.t - lastPub >= 0.1) {
                lastPub = e.t
                val o = f.output()
                if (o.left.heightM.isFinite()) left += TrendPoint(o.t, o.left.rawM, o.left.heightM)
                if (o.right.heightM.isFinite()) right += TrendPoint(o.t, o.right.rawM, o.right.heightM)
            }
        }
        val o = f.output()
        return UiState(o, left.filter { it.t > o.t - 60 }, right.filter { it.t > o.t - 60 }, "演示：平地路线", "第 1 圈", mode, f.mode)
    }

    @Test
    fun routeZeroed() {
        val s = stateAt("route_5356f0d7.csv", 70.0, zero = true, mode = SideMode.INDEPENDENT)
        compose.setContent { androidx.compose.material3.MaterialTheme { MainScreen(s, UiActions()) } }
        compose.onRoot().captureRoboImage("build/outputs/roborazzi/route_zeroed.png")
    }

    /** IMU 主导：归零后第 50 s 起 RTK 变浮点解，一直推算 */
    @Test
    fun routeImuLedDeadReckoning() {
        val s = stateAt("route_5356f0d7.csv", 62.0, zero = true, mode = SideMode.INDEPENDENT,
            heightMode = HeightMode.IMU_LED, floatAfterS = 50.0)
        compose.setContent { androidx.compose.material3.MaterialTheme { MainScreen(s, UiActions()) } }
        compose.onRoot().captureRoboImage("build/outputs/roborazzi/route_imu_led.png")
    }

    @Test
    fun slopeNotZeroedJoint() {
        val s = stateAt("manual_slope_080112.csv", 45.0, zero = false, mode = SideMode.JOINT)
        compose.setContent { androidx.compose.material3.MaterialTheme { MainScreen(s, UiActions()) } }
        compose.onRoot().captureRoboImage("build/outputs/roborazzi/slope_joint.png")
    }
}
