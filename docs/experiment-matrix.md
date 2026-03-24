# 实验矩阵

本文档用于毕业设计答辩和实验复现。所有实验默认在同一套仿真底盘、同一张地图、同一套导航参数下进行，只改变障碍物布局，便于横向对比。

## 统一记录指标

- 目标点完成次数
- 避障触发次数
- 最小安全距离
- 任务总耗时

## 标准启动命令

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch mobile_robot_bringup full_system.launch.py
```

默认世界文件是 `src/mobile_robot_sim/worlds/indoor_demo.sdf`，默认导航地图是 `src/mobile_robot_navigation/maps/demo_map.yaml`。

当前仓库内置且已经和 `Nav2` 静态地图对齐的资产只有这一组：

- 世界：`src/mobile_robot_sim/worlds/indoor_demo.sdf`
- 地图：`src/mobile_robot_navigation/maps/demo_map.yaml`
- 栅格图：`src/mobile_robot_navigation/maps/demo_map.pgm`

如果只改世界文件、不同时更新地图，导航实验结果会失真。

## 场景设计

| 场景 | 布置方式 | 主要目的 | 观察重点 |
| --- | --- | --- | --- |
| 空旷场景 | 地图中不放静态障碍，保留足够通行空间 | 验证基础导航和底盘运动是否正常 | 是否能稳定到达目标点，是否存在无障碍误停 |
| 单障碍场景 | 在目标点路径前方放置 1 个静态障碍 | 验证前向近距离触发和限速效果 | 避障触发次数、最小安全距离、是否能绕行或停车后继续执行 |
| 多障碍场景 | 在走廊或目标点附近放置多个静态障碍 | 验证融合层在复杂静态环境中的稳定性 | 是否出现频繁抖动、卡住、重复触发 |
| 左右不对称障碍场景（可选） | 左右两侧障碍距离明显不一致，前方留出可通行区域 | 突出双红外对侧向风险的补盲能力 | 转向偏置是否符合预期，是否优先选择更安全的一侧 |

## 场景切换方式

1. 如果要做正式导航实验，必须成对准备 `world + map` 资产，不能只改 `indoor_demo.sdf`。
2. 当前仓库默认支持的是“多障碍场景”，直接使用现有 `indoor_demo.sdf + demo_map.*` 即可。
3. 如果要扩展成空旷、单障碍或左右不对称场景，建议按下面方式准备新资产：
   - 复制 `src/mobile_robot_sim/worlds/indoor_demo.sdf` 为新的场景世界文件。
   - 按场景需求调整 `obstacle_1`、`obstacle_2`、`obstacle_3` 的保留、删除或 `pose`。
   - 基于新的世界文件重新生成匹配的 `.pgm/.yaml` 地图。
   - 启动时同时切换世界文件和导航地图文件。
4. 如果当前只想验证安全层或 teleop，而不做 Nav2 导航对比，可以临时修改世界文件后只做非导航实验，但不要把这类结果和正式导航实验混在一起。

## 复现说明

1. 使用同一张 `demo_map` 和同一套 `Nav2` 参数。
2. 每个场景至少跑 3 次，记录平均值和极值。
3. 每次实验都保留开始时间、结束时间和最终指标摘要。
4. 指标记录器位于 `src/mobile_robot_safety/mobile_robot_safety/metrics_logger.py`，当前提供的是离线数据结构；需要由实验脚本、人工记录表或后续 ROS 包装层把运行时事件整理成 `MissionMetrics.as_dict()` 摘要。
5. 如果需要论文截图，建议保存 RViz 目标点轨迹、障碍物布局和最终指标表。

## 建议写法

答辩时可直接按以下顺序汇报：

1. 先展示空旷场景，确认系统基础可用。
2. 再展示单障碍场景，说明安全层会在近距离触发。
3. 接着展示多障碍场景，说明系统在复杂静态环境下仍可运行。
4. 如时间允许，补充左右不对称障碍场景，强调双红外的补盲价值。
