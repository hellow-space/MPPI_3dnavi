# 实机原始输入时间检查：普通 CLI 与轻量订阅同时对照

2026-11-11。用户观察 `/livox/imu` 的 `topic delay` 约 2～3 ms，而 `/livox/lidar` 约 0.4～0.8 s。本轮在正在运行的传感器域42中只读订阅，无运动指令发布、无参数修改。

后续定位负载对照见 [定位链路与点云负载分析](localization_load_comparison.md)。本次为阶段性分析记录，尚未实施定位修复。

## 结论

**这次点云约 0.7 s 的 CLI 读数主要来自测量订阅路径的开销，不能当作雷达原始流整体延迟。** 两个测量进程同时运行约16 s：普通 `ros2 topic delay` 再现约 0.74～0.76 s，直接读取序列化消息头的轻量订阅则收到160帧、约10.01 Hz，帧头年龄中位数约0.132 s。

这纠正了前文直接用普通 `topic delay` 测量大型 CustomMsg 的不足。原始 IMU 消息小，工具影响小；点云每帧约2万个 CustomPoint，完整转成 Python 消息对象存在明显开销。

## 同期结果

| 测量 | 结果 |
|---|---:|
| 普通 `topic delay /livox/lidar` | 末段平均约0.74～0.76 s |
| 轻量点云订阅 | 160帧，10.014 Hz |
| 点云帧头年龄 P50 / P95 / 最大 | 131.77 / 155.61 / 213.56 ms |
| 一帧点云内最大采样偏移中位数 | 99.85 ms |
| 帧末相对接收年龄 P50 / P95 / 最大 | 31.90 / 55.55 / 114.66 ms |
| 原始 IMU 轻量订阅 | 约200.26 Hz |
| IMU header 年龄 P50 / P95 / 最大 | 0.99 / 6.29 / 26.41 ms |

本机驱动的点云 header/timebase 取帧首基准时间。因此帧头年龄约132 ms，包含约100 ms扫描跨度；相对帧末年龄约32 ms。这里的帧末年龄按驱动消息给出的 `timebase + max(offset_time)` 重建，仍受该时间源语义影响，不是独立硬件发射/接收延迟标定。

轻量订阅使用 `raw=True`，只读 CDR 消息头与定长 offset_time 数组，不创建2万个 Python点对象；点云订阅深度1以避免保留长队列。同步收到完整10Hz，说明这次并非靠大量丢帧才得到较小延迟。

Humble 的普通 delay 命令使用完整 Python 消息订阅和 `qos_profile_sensor_data`，默认深度5。完整反序列化、回调排队和工具调度均可增加显示年龄。其结果是**该工具回调执行时的数据年龄**，不能直接分离驱动发布延迟。

另取一帧，使用 ROS 原生 `deserialize_message` 核对轻量解析出的 sec、nanosec、timebase、point_num、最大offset_time，均一致；完整 Python 反序列化耗时保存在 `decoder_validation.json`。这避免了轻量解析偏移错误造成虚假的低年龄。

## 与旧故障包的区别

用户随后确认当前机器狗静止。进一步只读采样当前 `mat_out.txt` 的最新完整状态行，利用当前定位进程日志的首次 LiDAR 时间重建扫描时刻，连续21次、约20秒得到“当前墙钟减最新已完成扫描时间”范围 **0.113～0.210 s**，首末约0.113/0.136 s，没有出现旧包的持续增长。该值包含最新状态之后至采样时的等待，不是精确的逐帧发布延迟。原始记录见 `current_processed_scan_age.csv`。

当前 Nav2 进程曾多次报告无进展、优化器失败并进入 spin，最终该任务失败。静止期间任务仍在运行可以触发无进展检查，不能据此声称定位失败或机器狗运动跟踪失稳；优化器失败还需独立检查候选地形和任务状态。当前高程快照仅约18.8%为有限高程，机器人中心邻域全unknown，部分1～1.5 m射线能遇到≥0.30 m高差。快照晚于任务失败，不能据此断定当时失败根因；见 `current_terrain_check.json` 和 `current_terrain_snapshot.npz`。

下一步继续聚焦定位内部的实际处理扫描年龄、降采样后点数、匹配迭代与各阶段耗时，确认室外何处超过实时处理预算；无需先发送导航目标。若后续另做导航验证，再同步记录原始输入与控制权切换。当前没有直接运行运动指令或修改导航行为。

这次原始 IMU 很新，定位日志采样时的 IMU 回调年龄约30 ms、LiDAR回调年龄约125 ms，并未重现旧包的几十秒输入时间差。短窗口不能替代完整负载、长时间运行的验收。

旧包22～85 s的定位扫描年龄来自 odom 与内部状态日志逐条匹配及扫描时间重建，不是普通 `topic delay` 的大消息读数；旧包结论不因本轮测量工具问题而失效。

`/aft_mapped_to_init` 在本轮仍约10Hz发布；其 header 年龄依旧只表示 now 标记后的消息年龄，不能据此单独证明状态测量新鲜。

## 复现

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/wsnew/ws_livox/install/setup.bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd /home/nvidia/MPPI_3dnavi
python3 docs/analysis/live_input_check_2026-11-11/probe.py --seconds 16
```

与普通 `ros2 topic delay /livox/lidar --window 30` 在另一个终端同时对比。此脚本专用于实机系统时间下的原始流，不应直接用于未对齐时钟的历史回放。

证据：`raw_probe_metrics.json`、`raw_probe.log`、`cli_delay.log`、`decoder_validation.json`。普通命令由 timeout 在16秒后主动停止，退出码124为预期停止结果。
