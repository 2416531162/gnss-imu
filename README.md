# GNSS 双天线高程 + IMU 姿态（安卓）

左右两根 RTK 天线的高程和 IMU 姿态融合、显示。卫星和 IMU 的读取由接入方实现（见 `app/.../source/SensorSource.kt`）。

## 结构

- `core/`：纯 Kotlin 算法，不依赖 Android
  - `HeightFusion`：入口。`onFix` / `onImu` / `onSpeed` 喂数据，`output()` 取结果
  - `AntennaHeightFilter`：每根天线一个滤波，状态是 [天线高程, 俯仰零偏]
  - `FusionConfig`：天线杆臂、IMU 约定和各项门限，默认值来自 ro2- 实车数据
  - `Replay`：回放 CSV。`core/src/test/resources/` 里有两段实车数据
- `app/`：Jetpack Compose 界面（横屏）。左右两侧是天线高程面板，中间是 IMU 姿态仪，底栏有对点归零和左右模式切换

## 算法

- **推算**：高程变化 = −速度 × sin(俯仰 − 零偏) × dt，加上姿态变化引起的天线杆臂高度变化
- **修正**：用 RTK 固定解的高程修正。超过 max(5 cm, 4σ) 的跳点丢掉，连续丢 1 s 就重置到 RTK
- **只用固定解**：差分龄期 > 2 s 或 sigma_u > 8 cm 的不用。没有 RTK 时最多靠 IMU 推算 1.5 s，之后判无效，控制应冻结
- **静止（刚体静止，有速度数据）**：真实高程不变，RTK 的变化都是误差。此时推算噪声降到 1/10，融合高程变成 RTK 的长时间平均（时间常数约 27 s），不跟着 RTK 抖
- **双天线一致性**：两侧换算到参考点后相差超过 5 cm 就报警，说明至少一侧是"假固定"
- **左右模式**：
  - 独立：每侧只用自己那根天线
  - 联合：两根天线平均出中心高程，再按 IMU 横滚推到左右两侧。左右高差的波动从 12.6 降到 3.7 mm
- **对点归零**：车停在已知点上采集几秒，之后显示的高程 = 当前高程 − 归零时高程 + 已知点高程

## 坐标约定

ROS 前-左-上：横滚为正 = 左高，俯仰为正 = 车头低。时间统一用一个单调时钟（秒），GNSS 填测量时刻。

## 运行

```bash
./gradlew -PcoreOnly :core:test     # 只跑算法测试，不需要 Android SDK
./gradlew :app:assembleDebug        # 编译 APK
```
