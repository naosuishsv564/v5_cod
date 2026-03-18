# ROS 四轮小车融合避障仿真实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 构建一个基于 `ROS 2 Jazzy + Gazebo Harmonic + Nav2` 的四轮差速小车仿真工程，支持键盘遥控、`RViz` 目标点导航，以及“1 超声波 + 2 倾斜红外”的融合安全避障。

**Architecture:** 工程拆成 5 个职责清晰的 ROS 包：机器人模型、仿真场景、融合安全层、导航配置、统一 bringup。`Nav2` 负责目标点导航，`twist_mux` 统一 teleop 和导航速度来源，融合节点对输出速度做近距离安全裁剪后再交给 `diff_drive_controller`。

**Tech Stack:** ROS 2 Jazzy, Gazebo Harmonic, `ros2_control`, `diff_drive_controller`, Nav2, xacro/URDF, Python, YAML, `pytest`, `launch_testing`, `colcon`.

---

## 计划文件结构

本计划假定在仓库根目录 `/home/hz/v5_cod` 下创建标准 ROS 工作区结构：

- `src/mobile_robot_description/`
  负责 `xacro` 机器人模型、四轮几何、传感器挂载、`ros2_control` 控制器配置、RViz 显示配置。
- `src/mobile_robot_sim/`
  负责 Gazebo 世界、障碍物场景、机器人生成、仿真专用 launch。
- `src/mobile_robot_safety/`
  负责传感器预处理、加权融合、风险分层、速度安全裁剪、实验指标记录。
- `src/mobile_robot_navigation/`
  负责预置地图、`Nav2` 参数、导航 launch、导航相关配置。
- `src/mobile_robot_bringup/`
  负责统一启动入口、`twist_mux`、teleop 接入、全系统一键启动。
- `docs/`
  负责实验矩阵、答辩演示清单、复现实验说明。

命令流约定如下：

- `teleop_twist_keyboard` 发布到 `/cmd_vel_teleop`
- `Nav2` 发布到 `/cmd_vel_nav`
- `twist_mux` 输出到 `/cmd_vel_raw`
- `mobile_robot_safety` 读取 `/cmd_vel_raw` 与 3 路传感器，输出 `/cmd_vel`
- `diff_drive_controller` 订阅 `/cmd_vel`

这样手动模式和导航模式都会经过同一层安全保护。

### Task 1: 搭建 ROS 工作区与包骨架

**Files:**
- Create: `src/mobile_robot_description/package.xml`
- Create: `src/mobile_robot_description/CMakeLists.txt`
- Create: `src/mobile_robot_sim/package.xml`
- Create: `src/mobile_robot_sim/CMakeLists.txt`
- Create: `src/mobile_robot_navigation/package.xml`
- Create: `src/mobile_robot_navigation/CMakeLists.txt`
- Create: `src/mobile_robot_bringup/package.xml`
- Create: `src/mobile_robot_bringup/CMakeLists.txt`
- Create: `src/mobile_robot_safety/package.xml`
- Create: `src/mobile_robot_safety/setup.py`
- Create: `src/mobile_robot_safety/setup.cfg`
- Create: `src/mobile_robot_safety/resource/mobile_robot_safety`
- Create: `src/mobile_robot_safety/mobile_robot_safety/__init__.py`

- [ ] **Step 1: 记录当前 `src/` 目录为空的基线**

Run: `colcon list --base-paths src`
Expected: 没有包输出，或提示未找到 ROS 包。

- [ ] **Step 2: 创建 4 个 `ament_cmake` 包的最小骨架**

为 `mobile_robot_description`、`mobile_robot_sim`、`mobile_robot_navigation`、`mobile_robot_bringup` 写入最小 `package.xml` 和 `CMakeLists.txt`，先只声明依赖和安装目录。

```xml
<package format="3">
  <name>mobile_robot_description</name>
  <version>0.1.0</version>
  <description>Four-wheel robot description and ros2_control config.</description>
  <maintainer email="a1181522561@outlook.com">hz</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <exec_depend>xacro</exec_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>ros2_control</exec_depend>
  <exec_depend>ros2_controllers</exec_depend>
</package>
```

```cmake
cmake_minimum_required(VERSION 3.8)
project(mobile_robot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf ros2_control rviz
  DESTINATION share/${PROJECT_NAME})

ament_package()
```

- [ ] **Step 3: 创建 `mobile_robot_safety` Python 包骨架**

写入最小 `package.xml`、`setup.py`、`setup.cfg` 和资源文件。

```python
from setuptools import find_packages, setup

package_name = "mobile_robot_safety"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
)
```

- [ ] **Step 4: 创建空目录，固定后续实现边界**

创建这些目录：

- `src/mobile_robot_description/urdf`
- `src/mobile_robot_description/ros2_control`
- `src/mobile_robot_description/rviz`
- `src/mobile_robot_description/test`
- `src/mobile_robot_sim/worlds`
- `src/mobile_robot_sim/launch`
- `src/mobile_robot_sim/test`
- `src/mobile_robot_navigation/config`
- `src/mobile_robot_navigation/maps`
- `src/mobile_robot_navigation/launch`
- `src/mobile_robot_navigation/test`
- `src/mobile_robot_bringup/launch`
- `src/mobile_robot_bringup/config`
- `src/mobile_robot_safety/mobile_robot_safety`
- `src/mobile_robot_safety/test`

- [ ] **Step 5: 验证包发现结果**

Run: `colcon list --base-paths src`
Expected: 输出这 5 个包名：

- `mobile_robot_description`
- `mobile_robot_sim`
- `mobile_robot_navigation`
- `mobile_robot_bringup`
- `mobile_robot_safety`

- [ ] **Step 6: 提交骨架**

```bash
git add src
git commit -m "chore: scaffold ROS simulation workspace"
```

### Task 2: 实现机器人模型、四轮几何和控制器配置

**Files:**
- Create: `src/mobile_robot_description/urdf/mobile_robot.urdf.xacro`
- Create: `src/mobile_robot_description/ros2_control/controllers.yaml`
- Create: `src/mobile_robot_description/rviz/mobile_robot.rviz`
- Create: `src/mobile_robot_description/test/test_description_geometry.py`
- Modify: `src/mobile_robot_description/CMakeLists.txt`
- Modify: `src/mobile_robot_description/package.xml`

- [ ] **Step 1: 写机器人几何和轮地接触的失败测试**

先写一个纯 Python 测试，要求生成的 `xacro` 至少满足：

- 存在 4 个车轮关节
- 存在 1 个超声波和 2 个红外链接
- 轮半径、轮轴高度和底盘离地间隙的关系满足“生成后车轮不悬空”

```python
def test_robot_has_expected_links(tmp_path):
    urdf_xml = render_xacro(tmp_path)
    assert "left_front_wheel_joint" in urdf_xml
    assert "right_rear_wheel_joint" in urdf_xml
    assert "ultrasonic_link" in urdf_xml
    assert "ir_left_link" in urdf_xml
    assert "ir_right_link" in urdf_xml


def test_wheel_contact_geometry(tmp_path):
    props = extract_geometry(render_xacro(tmp_path))
    assert props["wheel_radius"] > 0.0
    assert props["base_clearance"] >= 0.0
    assert props["wheel_axis_height"] == props["wheel_radius"]
```

- [ ] **Step 2: 运行测试，确认当前失败**

Run: `pytest src/mobile_robot_description/test/test_description_geometry.py -v`
Expected: FAIL，报错文件不存在或 `render_xacro` 依赖资源缺失。

- [ ] **Step 3: 写最小可用机器人模型**

实现 `mobile_robot.urdf.xacro`，至少包含：

- `base_footprint` 和 `base_link`
- 4 个轮子链接与关节
- 1 个超声波传感器链接
- 2 个左右前斜红外链接
- `ros2_control` 硬件与 `diff_drive_controller` 对接所需关节名

关键几何约束先固定为：

```xml
<xacro:property name="wheel_radius" value="0.06"/>
<xacro:property name="wheel_width" value="0.03"/>
<xacro:property name="base_clearance" value="0.01"/>
<xacro:property name="base_length" value="0.34"/>
<xacro:property name="base_width" value="0.26"/>
```

通过 `base_link` 相对 `base_footprint` 的高度与轮轴高度关系，保证车轮底部和地面平齐。

- [ ] **Step 4: 写控制器配置**

在 `controllers.yaml` 中创建：

- `joint_state_broadcaster`
- `diff_drive_controller`

最小配置示例：

```yaml
diff_drive_controller:
  ros__parameters:
    left_wheel_names: ["left_front_wheel_joint", "left_rear_wheel_joint"]
    right_wheel_names: ["right_front_wheel_joint", "right_rear_wheel_joint"]
    wheel_separation: 0.26
    wheel_radius: 0.06
    publish_rate: 50.0
    cmd_vel_timeout: 0.5
    base_frame_id: base_link
    odom_frame_id: odom
```

- [ ] **Step 5: 验证模型生成和语法正确**

Run: `pytest src/mobile_robot_description/test/test_description_geometry.py -v`
Expected: PASS

Run: `xacro src/mobile_robot_description/urdf/mobile_robot.urdf.xacro > /tmp/mobile_robot.urdf`
Expected: 生成 `/tmp/mobile_robot.urdf`

Run: `check_urdf /tmp/mobile_robot.urdf`
Expected: 输出 `robot name is ...` 且退出码为 0

- [ ] **Step 6: 构建描述包**

Run: `colcon build --packages-select mobile_robot_description`
Expected: `Finished <<< mobile_robot_description`

- [ ] **Step 7: 提交机器人模型**

```bash
git add src/mobile_robot_description
git commit -m "feat: add four-wheel robot description"
```

### Task 3: 搭建 Gazebo 场景、生成流程和键盘遥控

**Files:**
- Create: `src/mobile_robot_sim/worlds/indoor_demo.sdf`
- Create: `src/mobile_robot_sim/launch/sim.launch.py`
- Create: `src/mobile_robot_sim/test/test_sim_assets.py`
- Create: `src/mobile_robot_bringup/launch/teleop_only.launch.py`
- Create: `src/mobile_robot_bringup/config/twist_mux.yaml`
- Modify: `src/mobile_robot_sim/CMakeLists.txt`
- Modify: `src/mobile_robot_sim/package.xml`
- Modify: `src/mobile_robot_bringup/CMakeLists.txt`
- Modify: `src/mobile_robot_bringup/package.xml`

- [ ] **Step 1: 写仿真资源失败测试**

先写测试，要求：

- 场景文件中包含地面和平面障碍物
- `sim.launch.py` 会启动 Gazebo、`robot_state_publisher`、控制器和机器人生成
- 生成位姿显式给出 `z` 值，用于避免轮子落地前瞬时穿模

```python
def test_world_contains_obstacles():
    world = Path("src/mobile_robot_sim/worlds/indoor_demo.sdf").read_text()
    assert "GroundPlane" in world or "<plane>" in world
    assert world.count("obstacle_") >= 3


def test_spawn_launch_sets_spawn_height():
    launch_text = Path("src/mobile_robot_sim/launch/sim.launch.py").read_text()
    assert "spawn_z" in launch_text
```

- [ ] **Step 2: 运行测试，确认失败**

Run: `pytest src/mobile_robot_sim/test/test_sim_assets.py -v`
Expected: FAIL，资源文件尚不存在。

- [ ] **Step 3: 创建最小室内世界和仿真 launch**

`indoor_demo.sdf` 至少包含：

- 地面
- 墙体或围栏
- 3 个静态箱体障碍物

`sim.launch.py` 至少负责：

- 启动 `ros_gz_sim`
- 发布机器人描述
- 生成机器人
- 加载 `joint_state_broadcaster`
- 加载 `diff_drive_controller`

生成参数明确包含：

```python
DeclareLaunchArgument("spawn_z", default_value="0.02")
```

- [ ] **Step 4: 加入 teleop 和速度仲裁**

`teleop_only.launch.py` 启动：

- Gazebo 仿真
- `teleop_twist_keyboard`
- `twist_mux`

`twist_mux.yaml` 至少包含两个输入：

```yaml
topics:
  teleop:
    topic: /cmd_vel_teleop
    timeout: 0.5
    priority: 100
  nav:
    topic: /cmd_vel_nav
    timeout: 0.5
    priority: 50
```

- [ ] **Step 5: 重新运行资产测试**

Run: `pytest src/mobile_robot_sim/test/test_sim_assets.py -v`
Expected: PASS

- [ ] **Step 6: 手工验证轮地接触和键盘遥控**

Run: `ros2 launch mobile_robot_bringup teleop_only.launch.py`
Expected:

- Gazebo 中小车四个轮子落在地面上，没有悬空
- 键盘前进/后退/转向可以驱动车体
- `/odom` 持续发布

- [ ] **Step 7: 提交仿真和 teleop**

```bash
git add src/mobile_robot_sim src/mobile_robot_bringup
git commit -m "feat: add Gazebo simulation and teleop bringup"
```

### Task 4: 实现融合算法核心和风险分层

**Files:**
- Create: `src/mobile_robot_safety/mobile_robot_safety/filters.py`
- Create: `src/mobile_robot_safety/mobile_robot_safety/risk_model.py`
- Create: `src/mobile_robot_safety/test/test_filters.py`
- Create: `src/mobile_robot_safety/test/test_risk_model.py`
- Modify: `src/mobile_robot_safety/package.xml`
- Modify: `src/mobile_robot_safety/setup.py`

- [ ] **Step 1: 写融合核心失败测试**

先把纯函数测出来，不带 ROS 节点逻辑。测试覆盖：

- 无效值剔除
- 简单平滑
- 前向障碍触发减速
- 超近距离障碍触发紧急停车
- 左右风险不对称时给出保守转向偏置

```python
def test_emergency_stop_on_close_front_obstacle():
    fused = fuse_ranges(front=0.15, left=0.40, right=0.42)
    risk = classify_risk(fused)
    assert risk.level == "emergency_stop"


def test_left_obstacle_biases_turn_right():
    fused = fuse_ranges(front=0.55, left=0.18, right=0.60)
    risk = classify_risk(fused)
    assert risk.turn_bias < 0.0
```

- [ ] **Step 2: 运行测试，确认失败**

Run: `pytest src/mobile_robot_safety/test/test_filters.py src/mobile_robot_safety/test/test_risk_model.py -v`
Expected: FAIL，导入的函数尚不存在。

- [ ] **Step 3: 实现最小可用预处理函数**

在 `filters.py` 中实现：

- `clip_range(value, min_range, max_range)`
- `reject_invalid(values)`
- `smooth_window(values)`

在 `risk_model.py` 中实现：

- `fuse_ranges(front, left, right)`
- `classify_risk(fused_state)`
- `limit_linear_speed(risk_level, cmd_linear_x)`

- [ ] **Step 4: 重新运行单元测试**

Run: `pytest src/mobile_robot_safety/test/test_filters.py src/mobile_robot_safety/test/test_risk_model.py -v`
Expected: PASS

- [ ] **Step 5: 构建安全包**

Run: `colcon build --packages-select mobile_robot_safety`
Expected: `Finished <<< mobile_robot_safety`

- [ ] **Step 6: 提交融合核心**

```bash
git add src/mobile_robot_safety
git commit -m "feat: implement fusion risk model"
```

### Task 5: 把融合逻辑接到速度命令链路上

**Files:**
- Create: `src/mobile_robot_safety/mobile_robot_safety/fusion_node.py`
- Create: `src/mobile_robot_safety/config/fusion_params.yaml`
- Create: `src/mobile_robot_safety/test/test_command_shaping.py`
- Modify: `src/mobile_robot_safety/setup.py`
- Modify: `src/mobile_robot_bringup/config/twist_mux.yaml`
- Modify: `src/mobile_robot_bringup/launch/teleop_only.launch.py`

- [ ] **Step 1: 写命令裁剪失败测试**

重点测试节点内部的“命令整形”函数，而不是先测 ROS 通信：

```python
def test_warning_risk_caps_forward_speed():
    limited = shape_command(risk_level="warning", turn_bias=0.0, linear_x=0.4, angular_z=0.0)
    assert limited.linear_x < 0.4


def test_emergency_stop_zeroes_forward_motion():
    limited = shape_command(risk_level="emergency_stop", turn_bias=0.0, linear_x=0.2, angular_z=0.3)
    assert limited.linear_x == 0.0
```

- [ ] **Step 2: 运行测试，确认失败**

Run: `pytest src/mobile_robot_safety/test/test_command_shaping.py -v`
Expected: FAIL，`shape_command` 尚不存在。

- [ ] **Step 3: 实现 ROS 节点**

`fusion_node.py` 至少负责：

- 订阅超声波和双红外话题
- 订阅 `/cmd_vel_raw`
- 发布 `/cmd_vel`
- 发布调试信息，例如 `/fusion_risk_state`

参数文件 `fusion_params.yaml` 先固定：

```yaml
mobile_robot_safety:
  ros__parameters:
    warning_distance: 0.45
    danger_distance: 0.25
    emergency_distance: 0.18
    max_warning_speed: 0.15
```

- [ ] **Step 4: 通过单元测试和构建验证节点**

Run: `pytest src/mobile_robot_safety/test/test_command_shaping.py -v`
Expected: PASS

Run: `colcon build --packages-select mobile_robot_safety mobile_robot_bringup`
Expected: 两个包都构建成功

- [ ] **Step 5: 手工验证安全层接管**

Run: `ros2 launch mobile_robot_bringup teleop_only.launch.py`
Expected:

- 键盘控制能驱动车体
- 靠近障碍物时前进速度被削减或直接停车
- 远离障碍物后可恢复运动

- [ ] **Step 6: 提交安全命令链路**

```bash
git add src/mobile_robot_safety src/mobile_robot_bringup
git commit -m "feat: wire safety layer into command pipeline"
```

### Task 6: 集成导航、地图和 RViz 点目标流程

**Files:**
- Create: `src/mobile_robot_navigation/maps/demo_map.yaml`
- Create: `src/mobile_robot_navigation/maps/demo_map.pgm`
- Create: `src/mobile_robot_navigation/config/nav2_params.yaml`
- Create: `src/mobile_robot_navigation/launch/navigation.launch.py`
- Create: `src/mobile_robot_bringup/launch/full_system.launch.py`
- Create: `src/mobile_robot_navigation/test/test_navigation_assets.py`
- Modify: `src/mobile_robot_navigation/CMakeLists.txt`
- Modify: `src/mobile_robot_navigation/package.xml`
- Modify: `src/mobile_robot_bringup/CMakeLists.txt`
- Modify: `src/mobile_robot_bringup/package.xml`

- [ ] **Step 1: 写导航资产失败测试**

测试至少覆盖：

- 地图 YAML 存在且指向 `demo_map.pgm`
- `nav2_params.yaml` 包含 `amcl`、`bt_navigator`、`controller_server`
- `full_system.launch.py` 同时启动仿真、导航、`twist_mux` 和融合节点

```python
def test_nav2_params_have_required_servers():
    params = Path("src/mobile_robot_navigation/config/nav2_params.yaml").read_text()
    assert "amcl:" in params
    assert "bt_navigator:" in params
    assert "controller_server:" in params
```

- [ ] **Step 2: 运行测试，确认失败**

Run: `pytest src/mobile_robot_navigation/test/test_navigation_assets.py -v`
Expected: FAIL，导航文件尚不存在。

- [ ] **Step 3: 写最小可用地图和 Nav2 配置**

要求：

- 地图是一个简单、可复现的室内环境
- `demo_map.yaml` 指向 `demo_map.pgm`
- `navigation.launch.py` 把 `Nav2` 的输出 `cmd_vel` 重映射到 `/cmd_vel_nav`

示例：

```yaml
image: demo_map.pgm
resolution: 0.05
origin: [0.0, 0.0, 0.0]
occupied_thresh: 0.65
free_thresh: 0.196
negate: 0
```

- [ ] **Step 4: 写总入口 launch**

`full_system.launch.py` 统一启动：

- Gazebo 世界
- 机器人模型和控制器
- `twist_mux`
- 融合安全节点
- Nav2
- RViz

- [ ] **Step 5: 运行导航资产测试和构建**

Run: `pytest src/mobile_robot_navigation/test/test_navigation_assets.py -v`
Expected: PASS

Run: `colcon build --packages-select mobile_robot_navigation mobile_robot_bringup`
Expected: 两个包都构建成功

- [ ] **Step 6: 手工验证多次目标点导航**

Run: `ros2 launch mobile_robot_bringup full_system.launch.py`
Expected:

- RViz 中能发送目标点
- 小车能前往第一个目标点
- 到达后再次发送第二个目标点，小车继续前往
- 接近障碍物时，融合层会减速、停车或保守修正

- [ ] **Step 7: 提交导航集成**

```bash
git add src/mobile_robot_navigation src/mobile_robot_bringup
git commit -m "feat: add navigation bringup and demo map"
```

### Task 7: 增加实验指标记录和答辩复现文档

**Files:**
- Create: `src/mobile_robot_safety/mobile_robot_safety/metrics_logger.py`
- Create: `src/mobile_robot_safety/test/test_metrics_logger.py`
- Create: `docs/experiment-matrix.md`
- Create: `docs/demo-checklist.md`
- Modify: `src/mobile_robot_safety/setup.py`

- [ ] **Step 1: 写实验指标记录失败测试**

测试指标记录器至少能统计：

- 目标点完成次数
- 避障触发次数
- 最小安全距离
- 任务总耗时

```python
def test_metrics_logger_tracks_min_distance():
    logger = MissionMetrics()
    logger.observe_distance(0.42)
    logger.observe_distance(0.18)
    assert logger.min_distance == 0.18
```

- [ ] **Step 2: 运行测试，确认失败**

Run: `pytest src/mobile_robot_safety/test/test_metrics_logger.py -v`
Expected: FAIL，`MissionMetrics` 尚不存在。

- [ ] **Step 3: 实现最小指标记录器**

`metrics_logger.py` 先实现离线可测的数据结构，再由 ROS 节点包装使用。不要一上来耦合订阅逻辑。

- [ ] **Step 4: 写答辩和实验文档**

`docs/experiment-matrix.md` 至少列出：

- 空旷场景
- 单障碍场景
- 多障碍场景
- 可选的左右不对称障碍场景

`docs/demo-checklist.md` 至少列出：

- 轮地接触检查
- teleop 检查
- 目标点导航检查
- 融合避障触发检查
- 第二目标点连续执行检查

- [ ] **Step 5: 运行测试并做全包验证**

Run: `pytest src/mobile_robot_safety/test/test_metrics_logger.py -v`
Expected: PASS

Run: `colcon build`
Expected: 所有本地包构建成功

Run: `colcon test`
Expected: 本地测试全部通过

- [ ] **Step 6: 提交实验支撑材料**

```bash
git add src/mobile_robot_safety docs
git commit -m "feat: add experiment logging and demo docs"
```

## 最终验收清单

在开始答辩排练前，逐条确认：

- [ ] Gazebo 中四个车轮稳定接地，无悬空、无明显陷地
- [ ] `teleop_twist_keyboard` 能控制前进、后退、转向
- [ ] `/odom` 正常发布，机器人姿态在 RViz 中同步
- [ ] RViz 目标点导航可连续执行两次以上
- [ ] 接近障碍物时，融合层会减速、停车或保守修正
- [ ] 至少完成“仅超声波”和“超声波+双红外融合”的两组对比
- [ ] 生成实验记录，可支持论文结果章节

## 风险提醒

- 如果四轮底盘参数先不定死，后面 `odom`、控制器和碰撞都会一起漂，优先把 Task 2 做扎实。
- 如果一开始就把复杂绕障写进融合层，很容易和 `Nav2` 冲突，先把融合层限制为“速度安全裁剪 + 轻度转向修正”。
- 如果地图和世界不一致，导航会看起来“像是避障失败”，实际上是资产管理失败，所以 Task 3 和 Task 6 必须成对检查。
