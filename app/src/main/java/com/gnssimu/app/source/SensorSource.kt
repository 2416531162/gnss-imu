package com.gnssimu.app.source

import com.gnssimu.core.GnssFix
import com.gnssimu.core.ImuSample
import com.gnssimu.core.SpeedSample

/**
 * 数据接入接口。卫星（左右天线）和 IMU 的读取由接入方实现，比如：
 *   - UM982 串口（USB 转串口 / 蓝牙）：解析主天线 BESTPOS、副天线 BESTNAVH（或 GGA），
 *     每次定位调 [SensorSink.onFix]，side 按天线位置填 LEFT / RIGHT；
 *     BESTVEL 的地速、航迹配合双天线航向用 [com.gnssimu.core.forwardSpeed] 换成前进速度调 [SensorSink.onSpeed]
 *   - IMU（HDA536T / SCH16T 等）：横滚、俯仰换成 ROS 前-左-上约定（横滚正 = 左高，俯仰正 = 车头低）调 [SensorSink.onImu]
 *
 * 时间：所有 t 用同一个单调时钟（秒），比如 SystemClock.elapsedRealtimeNanos() / 1e9。
 * GNSS 的 t 填测量时刻（= 收到时刻 − 接收机输出延迟），晚到的融合会自动按测量时刻补偿。
 *
 * 回调可以在任意线程调用，[SensorSink] 的实现负责转到融合线程。
 */
interface SensorSource {
    /** 显示在顶栏的名字。 */
    val name: String

    fun start(sink: SensorSink)

    fun stop()
}

interface SensorSink {
    fun onFix(fix: GnssFix)
    fun onImu(imu: ImuSample)
    fun onSpeed(speed: SpeedSample)
    /** 数据源状态提示（连接中、断开……），显示在顶栏。 */
    fun onSourceStatus(message: String) {}
}
