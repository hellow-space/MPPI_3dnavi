# HeightJump 计时版启动与停止

按用户要求，基于现有 start_all_height_jump.sh 新增计时版及配套停止脚本。
原启动/停止脚本与算法、配置保持原样；独立诊断安装已存在，无需重新编译。

实现方式：保留雷达/定位、高程图、导航三阶段；新定位 tmux 会话
`livo_system_timing` 内显式加载原环境并将诊断安装前缀置首。
每个窗格以 exec 运行 ros2，设置 remain-on-exit，停止脚本能够等待进程退出。
替换原安装会影响日常启动，因此采用独立脚本与安装前缀。

- [x] 新建模拟命令测试：预览无副作用、诊断前缀、重复启动、正常停止、退出超时保留会话。
- [x] 新增 scripts/start_all_height_jump_timing.sh：预检、独立日志目录、三阶段启动。
- [x] 新增 scripts/stop_all_height_jump_timing.sh：停止导航/高程图、向诊断会话 Ctrl+C、等退出后关会话；超时返回失败，不强杀。
- [x] Bash 语法、模拟测试、真实只读包路径核对；新增使用说明。

验证期间不启动雷达、ROS 节点、Docker 或导航。已有用户配置修改不属于本改动。

验证记录：8 项模拟测试通过；原有 HeightJump 导航脚本测试通过；新脚本 Bash
语法通过。实际执行定位窗格环境准备代码（将最终 launch 替换成环境打印），
确认带空格目录引用、诊断前缀与 ROS_DOMAIN_ID=42。只读 ldd 无缺失依赖，
launch 与两个配置和原安装字节一致。

独立真实 tmux 测试使用临时 socket 与模拟 Python 进程：Ctrl+C 后模拟进程完成
最后写盘，stop 随后关闭会话；未运行 ROS 节点或真实 Docker。

独立只读审查发现一个 Important：未核对计时会话就停公共导航/容器。
已补充两项测试观察 RED，再增加停止前归属检查观察 GREEN，8/8 通过。
