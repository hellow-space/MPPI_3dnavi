# HeightJump 优化版启动与计时

## 启停

先结束旧会话。如果原版在运行，用 `./scripts/stop_all_height_jump.sh`。然后启动优化版。

```bash
cd /home/nvidia/MPPI_3dnavi
./scripts/start_all_height_jump_timing.sh
```

在项目目录运行以下命令停止优化版。

```bash
./scripts/stop_all_height_jump_timing.sh
```

两支脚本支持 `--dry-run` 预览。停止脚本默认等待 30 秒，超时会保留会话；可设 `TIMING_STOP_TIMEOUT_SECONDS=60` 延长等待。

## 日志与判断

`LIVO TIMING` 窗口会打印 CSV 路径，默认在 `/home/nvidia/fastlivo_timing/session_*/run_*/events.csv`。可在启动前设置 `FASTLIVO_TIMING_DIR` 改变目录。正常停止后日志留在原处。汇总时把示例路径换成实际的 CSV 路径。

```bash
python3 /home/nvidia/wsnew/ws_livox/src/FAST-LIVO2-master/scripts/summarize_timing.py \
  /实际路径/events.csv > summary.json
```

室内、室外各录一次，记下遥控切到导航的时间。对比 odom 更新频率、源扫描年龄、雷达队列和单帧耗时 P95。[绕圈问题与复测重点](height_jump_navigation_turning_2026-11-24.md)

## 当前版本

计时脚本选用独立安装 `on_optimized_0b4da33`，并在启动前核对二进制、配置和 launch。版本使用 8 个 OpenMP 线程、`filter_size_surf=0.15`，包含当次 TF 标定。优化版已完成 `17-54-49` 的 LiDAR/IMU 隔离回放，实车全栈待验证。[构建身份](/home/nvidia/.cache/fastlivo_timing_install/on_optimized_0b4da33/share/fast_livo/FASTLIVO_BUILD_ID) · [回放报告](/home/nvidia/fastlivo_timing/replays/replay_optimized_latestbag_20261124_01/REPORT.md)

<details>
<summary>维护记录</summary>

- 构建使用 Release 和 `ENABLE_LIO_DIAGNOSTICS=ON`。构建目录为 `/home/nvidia/fastlivo_timing/builds/optimized_0b4da33`，运行时日志还引用隔离源码目录 `/home/nvidia/fastlivo_timing/workspaces/optimized_0b4da33`。
- 链接时提示 OpenCV 4.10 和 `cv_bridge` 的 4.5d 可能冲突。在 ROS overlay 下检查无未解析库。

</details>
