# HeightJump 导航转向问题记录

2026-11-24 的现场反馈是室内正常，室外从遥控切到导航后持续左绕，RViz 中的路径看起来是直线。**后一个包确认有定位积压，持续左绕的原因仍未确认。**

## 已确认的问题

| 2026-11-23 原始 bag | 实测 | 判断 |
|---|---|---|
| `17-46-45` | 跟踪开始后约 10 Hz，源扫描年龄 P95 为 116 ms，队列为零。车头与首条路径近端方向相差约 33°。 | 航向误差能解释起步转向。跟踪开始后的前约 20 秒，IMU 和 odom 均未显示持续绕圈。 |
| `17-54-49` | 10 Hz 雷达输入，odom 只有 7.31 Hz。到包尾，位姿落后源扫描约 58 秒。高程图抽样的源扫描年龄 P95 为 55.5 秒。 | 定位跟不上输入，位姿和高程都在用旧观测，足以严重影响跟踪。 |

`17-54-49` 中，原始 IMU 在 62–69 秒测到转动，odom 到 100–110 秒才发布来自那段扫描的约 32° 航向变化。odom、TF 和点云使用发布时间打戳，因此消息看起来新，不代表观测新。

- **转向指令在速度平滑前就有。** `/command/cmd_twist` 与最终 `/cmd_vel` 转向方向一致的样本分别为 455/455 和 2914/2930。两包缺少恢复动作状态和平滑中间话题，暂时无法区分每条转向来自 MPPI 还是恢复，也无法单独验证底盘响应。
- **两包的 odom 速度反馈都为零。** 控制器订阅 `/aft_mapped_to_init`，其中 `twist` 六个分量始终为零。它是否造成绕圈尚未验证。[控制器配置](../../src/fishbot_navigation2/config/nav2_params_height_jump.yaml#L111)

## 链路与复测

```text
雷达 + IMU → FAST-LIVO2 → odom、TF 和配准点云
配准点云 → 高程图 → HeightJump 判定
目标点 + 静态地图 + 车身位姿 → NavFn → 全局路径
全局路径 + odom / TF + HeightJump 判定 → MPPI
MPPI → /command/cmd_twist → 速度平滑 → keep_zero → /cmd_vel
```

优化版 `0b4da338` 隔离回放时 odom 达 **10.00 Hz**，单帧平均 **60.72 ms**，实车全栈待验证。复测先看**源扫描年龄和队列**。如果数据新鲜但仍绕圈，再看 `base_link` 航向误差是否收敛，以及控制器收到的速度反馈和原始转向指令。[导航参数](../../src/fishbot_navigation2/config/nav2_params_height_jump.yaml#L143) · [速度话题重映射](../../src/fishbot_navigation2/launch/navigation2.launch.py#L24)

<details>
<summary>原始证据与统计口径</summary>

`17-46-45` 的更新间隔最大值为 144 ms，统计窗口是跟踪开始后约 21 秒。`17-54-49` 的 LIO 单轮平均 125.04 ms，位姿年龄约 11.8 → 57.8 秒（P95 55.6 秒），高程用 214 张可匹配点云时间戳的地图追溯到源扫描。速度比较匹配 `/cmd_vel` 之前 160 ms 内最近的原始指令，两条消息均满足 `|angular.z| > 0.075 rad/s`。

- [17-46-45 bag 元数据](../../nav_experiment_toolkit/bags/nav_elevation/nav_elevation_timing_2026-11-23_17-46-45/metadata.yaml) · [LIO 计时 CSV](/home/nvidia/fastlivo_timing/session_20261123_174350.xF7B2a/run_1795427034681921634_39694/events.csv)
- [17-54-49 bag 元数据](../../nav_experiment_toolkit/bags/nav_elevation/nav_elevation_timing_2026-11-23_17-54-49/metadata.yaml) · [LIO 计时 CSV](/home/nvidia/fastlivo_timing/session_20261123_175350.WB7q8F/run_1795427635216454120_45922/events.csv)
- [优化版隔离回放报告](/home/nvidia/fastlivo_timing/replays/replay_optimized_latestbag_20261124_01/REPORT.md)

</details>
