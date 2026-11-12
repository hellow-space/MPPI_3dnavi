# HeightJump 计时版启动与停止

该入口保留原来的雷达/定位 → 高程图 → HeightJump 导航三阶段流程。
原版 `scripts/start_all_height_jump.sh` 与 `stop_all_height_jump.sh` 保持原样。
仅 FAST-LIVO2 选用独立诊断安装 `/home/nvidia/.cache/fastlivo_timing_install/on`；
launch、配置文件和 TF 与原安装一致，不覆盖原可执行文件。

先结束原来那套程序；原版用 `./scripts/stop_all_height_jump.sh`。
计时版发现 `livo_system`、`livo_system_timing`、`mppi_nav_height_jump` 会话
或 FAST-LIVO2 进程尚在运行时拒绝重复启动。

```bash
cd /home/nvidia/MPPI_3dnavi
./scripts/start_all_height_jump_timing.sh
```

本次实验的路径会打印在终端，默认结构：

```text
/home/nvidia/fastlivo_timing/session_日期_时间.随机字符/run_时间_进程号/events.csv
```

可以在启动前设置 `FASTLIVO_TIMING_DIR=/另一个目录` 更改日志根目录。
定位窗口标题为 `LIVO TIMING`，tmux 会话为 `livo_system_timing`。
节点成功创建记录器时会打印 CSV 路径；若窗格退出，应查看该窗格错误输出。
等待时间仍只负责错开启动，并不证明节点已经就绪。

停止计时版：

```bash
cd /home/nvidia/MPPI_3dnavi
./scripts/stop_all_height_jump_timing.sh
```

停止顺序为导航 → 高程图 → 雷达/定位/PCL。定位会话各进程收到 Ctrl+C；
脚本确认 launch 退出才关闭会话。最多等待 30 秒，超时返回失败、保留会话，
不直接强杀。可用 `TIMING_STOP_TIMEOUT_SECONDS=60` 延长等待时间。
ROS launch 自身仍保留其原有退出超时机制；崩溃、断电和被强杀不能保证 CSV 尾部完整。
正常停止后，CSV 留在原目录，不自动删除或移动。
停止前会核对计时会话是否存在；若原版定位会话存在则拒绝停止，避免用错脚本
误停原版的公共导航和高程图。计时会话不存在时直接返回，不触碰公共组件。

两支脚本均支持 `--dry-run`，仅打印流程，不启动或停止任何组件。
计时版的独立定位会话请用配套计时版 stop 关闭。

单个 CSV 的离线汇总（替换实际文件路径）：

```bash
python3 /home/nvidia/wsnew/ws_livox/src/FAST-LIVO2-master/scripts/summarize_timing.py \
  /home/nvidia/fastlivo_timing/session_实际目录/run_实际目录/events.csv \
  --skip-seconds 30 > summary.json
```

室内、室外分别单独启动/停止一次，保持配置、点云输入频率和导航流程一致。
记录手控与导航的切换时段；对比完整周期与各分段 P95、队列增长及 scan age。
计时版包含记录开销，不能用它的单次结果声称原版完全没有该耗时。

验证：Bash 语法检查、模拟启动/停止（含超时与重复启动）、真实环境只读包前缀
与依赖检查；未执行实机 ROS 节点启动或机器人运动。
