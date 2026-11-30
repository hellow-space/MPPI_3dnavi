# 脚本归档

## 旧导航入口

| 脚本 | 原用途 | 当前推荐入口 |
| --- | --- | --- |
| `start_navigation.sh` | 启动使用 `2d_params.yaml` 的二维导航和 `keep_zero`，不启动 TF 辅助节点 | `../navigation.sh start 2d` |
| `stop_navigation.sh` | 停止旧 `mppi_nav` 会话 | 新入口配套使用 `../navigation.sh stop 2d` |
| `lalla.sh` | 分别打开导航和 `keep_zero` 窗口，导航使用默认 `nav2_params.yaml` | `../navigation.sh start 2d` |

上述替代入口还会启动 TF 辅助节点；如果外部已提供相同 TF，需先核对后再使用。

HeightJump 和 HeightObstacle 继续使用上级目录内各自的 start/stop 脚本。

如需恢复旧入口，将相应文件移回 `scripts/`。历史分析文档中的旧路径保留作为当时的记录。

## 旧录包入口

- [rosbag/record_nav_baseline.sh](rosbag/record_nav_baseline.sh) 录制精简话题，仍保存到 `rosbag_recording/bags/nav_baseline/`。
- [rosbag/inspect_bag.sh](rosbag/inspect_bag.sh) 指向工具包的查包命令。日常录包和查包请参考[导航实验工具包](../../nav_experiment_toolkit/README.md)。

## 仿真工具

- [sim/fake_odom.py](sim/fake_odom.py) 根据速度指令生成模拟里程计和 TF。
- [sim/odom_tf.py](sim/odom_tf.py) 将仿真的 `/odom` 转成 `odom → base_link` TF。
- [sim/pointcloud.py](sim/pointcloud.py) 生成模拟点云并发布到 `/points`。
