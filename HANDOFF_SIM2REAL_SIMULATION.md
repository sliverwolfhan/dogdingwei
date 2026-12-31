# 交接文档：`dogdingwei` 定位栈现状与 `AT_sim2real` MuJoCo 闭环仿真联调指南

> 以下为旧版交接记录。当前六桩起终台间距 2.70 m，沟壑间距 1.16 m，里程计目标 200 Hz。双场景实机接口、时限与仿真入口请以 [README](README.md) 和[现场标定流程](src/docs/SOP_STONES_LOCALIZATION.md)为准。

> 本文档面向接手后续 **仿真闭环联调** 的开发/AI 助手，完整汇总已完成交付物 `dogdingwei` 工作空间的架构契约、已验证/未验证边界、`AT_sim2real`（`static-map` 分支）仿真源码剖析、关键避坑清单及分阶段闭环实施路线。

---

## 一、任务背景与当前进展

1. **需求基线**：
   - 远端仓库：`https://github.com/wzhzlh/AT_sim2real.git`
   - **注意分支名**：远端实际分支名为 **`static-map`**（连字符 `-`，**不是** `static_map`），基线提交 `b85420d`（`lidamd提交`）。
   - 核心需求文档：该分支根目录 `lida.md`（以及源码 `src/rl_sar/include/dog_w1_stones.hpp`、`src/rl_sar/src/dog_w1_stones.cpp`、`src/rl_sar/src/rl_real_dog_w1.cpp`、`src/rl_sar/src/rl_sim_ros2_control.cpp`、`src/rl_sar/fsm_robot/fsm_dog_w1.hpp`）。
   - 目标场景：`AT_sim2real` 中 `dog_w1` 轮足狗按键 `5` 的固定六桩模式。控制器仅订阅唯一外部定位话题 `/dog_w1/stones_odom`（`nav_msgs/msg/Odometry`）。

2. **已完成交付物**：
   - 独立 ROS 2 Humble 工作空间：`dogdingwei`（从 `robocon1/z-localization` 剥离并深度改造，**未改动原 `robocon1` 仓库内任何文件**）。
   - 全量 5 包（`localization_interfaces`、`livox_ros_driver2`、`frontend`、`backend`、`bringup`）编译通过；全量自动化测试实测 **`341 tests, 0 errors, 0 failures, 0 skipped`**。
   - 已完成合成 `livox_ros_driver2/msg/CustomMsg`（10 Hz 含 100.5 ms 抖动、20 Hz 1:1）、单 `.pcd` 多高度（趴/站/高站立）冷启动、前端故障恢复及隔离域故障注入自检（`leaked_jump_frames=0`）。

3. **尚未验证部分（下一阶段重点）**：
   - 尚未与 `AT_sim2real:static-map` 的 MuJoCo 仿真进行闭环过桩联调（本阶段目标）；
   - 尚未在真机 Livox Mid-360 与实车 `dog_w1` 上联机实测。

---

## 二、`dogdingwei` 架构与已锁定的 8 项设计契约

以下 8 项核心设计已与用户逐项确认，**请保持契约一致，勿随意回退或改名**：

1. **原生集成到 `backend_node`**：
   - 由 `backend_node` 直接发布 `/dog_w1/stones_odom` 与 `/dog_w1/stones_diagnostics`，零额外 DDS 跳转，直读后端先验配准结果与前端 `FrontendFrame.lidar_updated / matches`。
2. **倒装 Mid-360 + 内部 IMU 外参链（单一真相源）**：
   - `dog_w1.urdf` / `dog_w1.xml` 标称 `base -> mid360`：`t = (0.15, 0.0, 0.20) m`，绕 `X` 轴旋转 `180°`（`R = diag(1, -1, -1)`）。
   - Mid-360 内部 IMU 相对雷达光心（`src/config/lio.yaml` `sensor.body_from_lidar.translation: [-0.011, -0.02329, 0.04412]`），即雷达系下 IMU 原点位于 `(+0.011, +0.02329, -0.04412) m`。
   - 倒装叠加后，`base` 指向 `imu` 向量在 `base` 系为 `(+0.161, -0.02329, +0.24412) m`。
   - `src/config/backend.yaml` 中 `common.body.offset` 定义为 `imu -> base`（表达在 `base` 系），默认值已设为：
     - `rotation: {roll_deg: 180.0, pitch_deg: 0.0, yaw_deg: 0.0}`
     - `offset: {x: -0.161, y: 0.02329, z: -0.24412}`
   - 杆臂速度补偿已在 `src/backend/src/body.cpp` 与 `src/backend/src/stones_output.cpp` 中完成且仅补偿一次：
     $$\omega_B = R_{B,I}\omega_I, \qquad v_{B,\text{in }B} = R_{B,I}v_{I,\text{in }I} + \omega_B \times \text{offset}_B$$
3. **内置 `livox_ros_driver2` 与驱动开关**：
   - 统一启动入口 `src/bringup/launch/dogdingwei.launch.py` 支持 `driver:=true/false`、`publish_freq:=10.0/20.0`、`input_type:=livox/pointcloud2`（与 `xfer_format` 及 `point_time_field / point_time_absolute` 自动同步）。
   - **仿真联调时传 `driver:=false use_sim_time:=true`**。
4. **完整关键帧地图包 + 4-DOF 保重力对齐 + 运行时 `map_to_stones` 微调**：
   - `mode:=mapping` 默认保存到目录 `src/maps/stones_raw_bundle`（不含 `.pcd` 后缀，保留关键帧与局部云）。
   - 4-DOF 工具 `ros2 run backend align_stones_map` 严格保持重力 Z 竖直（`roll=pitch=0`），支持多地标 CSV、起/终台两点法、显式 `tx/ty/tz/yaw_deg`，兼容地图包目录与单 `.pcd`。
   - `src/config/backend.yaml` 支持运行时 `output.stones.map_to_stones`（默认全零），且 `startup_hint` 坐标按 `stones_start` 配置并自动经 `T_stones_map^{-1}` 映回 `map` 系。
5. **趴地 / 站立双姿态起台冷启动 + 防对称 180° 翻转**：
   - `startup_hint.enabled: true`、`force_until_matched: true`、`allow_yaw_sweep_fallback: false`、`max_yaw_error_deg: 35.0`；
   - `use_z: false`、`max_z_error: 0.40`、`z_offsets: [0.0, -0.15, 0.15, 0.25]`，自动复用 ZLIO 重力对齐 roll/pitch；
   - `prior_map.bundle.sensor_heights: [0.45, 0.70, 0.95]`、`fov_down_deg: -52.0`、`fov_up_deg: 7.0`；
   - **`common.scan_context.lidar_height: 2.0`**（重要：不可改回 `0.70` 或 `0.35`，否则高站立 `0.95 m` 层地面与桩顶会被 `max(0, z + lidar_height)` 截断清零，已实测导致 90° 误匹配）。
6. **近距 0.04–0.05 m 精细分辨率 + 雷达系 3D CropBox + 100 Hz 输出**：
   - `dogdingwei.launch.py` 前端 `output_resolution` 默认 `0.04 m`，`src/config/lio.yaml` `sampling.initial_size: 0.05` / `minimum_size: 0.04`、`map.voxel_size: 0.25`、`window.maximum_interval: 0.12`、`minimum_interval: 0.03`；
   - `src/config/lio.yaml` `sensor.crop_box`（雷达系，早于 `body_from_lidar` 执行）：`min: [-0.65, -0.34, -0.08]`、`max: [0.22, 0.34, 0.48]`，屏蔽自身机身与四腿轮（实算后轮相对雷达在 `(-0.41, ±0.20, +0.37~0.45) m`），保留前方近距桩面；
   - `/dog_w1/stones_odom` 默认限频 `100.0 Hz`（`output.stones.max_rate_hz`）。
7. **平衡严格型安全看门狗与故障锁存**：
   - 过桩途中禁用自动重定位：`automatic_when_suspect: false`、`automatic_when_lost: false`、`global_fallback_candidates: 0`；
   - `innovation.conflicts_before_suspect: 3`、`max_consecutive_bad_lidar_frames: 3`（容忍 1–2 帧瞬时腿部遮挡）；
   - 触发以下任一条件立即**停发 `/dog_w1/stones_odom` 并锁存**（绝不刷新时间戳发冻结位姿）：
     - 后端进入 `SUSPECT` / `LOST` 或中途意外 epoch 切换；
     - LiDAR 有效更新断流 `> 0.35 s`（`lidar_timeout_sec`）；
     - 先验配准成功间隔 `> 1.2 s`（`prior_registration_timeout_sec`；`trajectory.keyframe.max_interval: 0.25` 保证静置期持续配准）；
     - 单步跳变 `> 0.06 m` 或 `> 5.0°`（在限频前逐帧检查 + 发布步进复核）；
     - 时间戳倒退、冻结 `> 0.10 s`、数据年龄 `> 0.08 s` 或超前 `> 0.015 s`、非有限值/退化四元数；
   - 解除锁存须显式调用 `/dog_w1/stones_reset`（`std_srvs/srv/Trigger`；若前端处于 `Failed/Interrupted` 会自动联动协调重置）或 `/localization_reset`。
8. **对外 ROS 2 接口与工具清单**：

| 接口 / 脚本 | 类型 / 路径 | 说明 |
|---|---|---|
| `/dog_w1/stones_odom` | `nav_msgs/msg/Odometry` | `SensorDataQoS().keep_last(1)`，`frame_id="stones_start"`，`child_frame_id="base"`，100 Hz |
| `/dog_w1/stones_diagnostics` | `std_msgs/msg/String` | `Reliable + TransientLocal`，JSON 诊断（状态、龄期、频率、锁存原因、包络检查） |
| `/dog_w1/stones_reset` | `std_srvs/srv/Trigger` | 清除看门狗锁存并重武装起台冷启动先验（前端停机时自动发起协调重置） |
| `/localization_reset` | `std_srvs/srv/Trigger` | 完整重置前端 ZLIO 与后端状态 |
| `scripts/evaluate_stones_odom.py` | 评估脚本 | 支持离线 `--bag` / 实时 `--live`、`--stationary`、`--reference <csv>`，输出 Markdown 验收报告 |
| `scripts/fault_injection_replay.py` | 故障回放脚本 | 支持隔离域 5 类故障回放（断流、旧时间戳、错坐标系、零四元数、跳变）及 `--launch-backend --self-verify` |
| `src/docs/SOP_STONES_LOCALIZATION.md` | 现场 SOP | 网络/时钟/外参/建图/4-DOF 对齐/6 步验收完整指引 |

---

## 三、本机环境与必读避坑事项

1. **宿主机 `anyio` pytest 插件冲突（编译与测试前必做）**：
   - 若本机用户目录安装了与 ROS 2 Humble 系统 `pytest 6.2.5` 冲突的 `anyio/pytest_plugin.py`：
   - **重要**：不仅 `colcon test` 会失败，`colcon build` 配置阶段的 `ament_cmake_pytest` 也会因此静默跳过注册全部 Python 测试目标！
   - 编译或测试 `dogdingwei` 前务必执行：
     ```bash
     export PYTEST_ADDOPTS="-p no:anyio"
     ```
2. **禁止用文件读取工具直接读取 `.pcd` 二进制点云**：
   - 会触发 `image/x-photo-cd` MIME 报错；查看 `.pcd` 头请用 shell 命令（如 `head -n 20 xxx.pcd`）。
3. **不要破坏已有同级目录**：
   - `../robocon1`：**不要修改**；
   - `../AT_sim2real`：本地已有克隆停留在 `main` 分支且含未提交改动，**不要覆盖或强行 checkout**！请将 `static-map` 分支克隆到独立目录，例如：
     ```bash
     git clone --branch static-map --single-branch https://github.com/wzhzlh/AT_sim2real.git ../AT_sim2real_static_map
     ```
4. **严格 YAML Schema 校验**：
   - `dogdingwei` 的 `backend`（`src/backend/apps/parameters.cpp`）和 `frontend`（`src/frontend/src/config.cpp`）均对未知 YAML 键直接抛异常退出；任何新增 YAML 参数必须同步在 C++ 参数解析器注册，并保持行尾中文注释（含单位）。

---

## 四、`AT_sim2real`（`static-map` 分支）仿真源码剖析与关键对接陷阱

通过逐行核查 `AT_sim2real:static-map` 源码，整理出与 `dogdingwei` 联调时最关键的 **5 个源码事实与陷阱**：

### 1. 仿真控制器目前硬编码走 `/simulator/floating_base_state`，不走 `/dog_w1/stones_odom`
- 位置：`src/rl_sar/src/rl_sim_ros2_control.cpp` 第 `60` 行：
  ```cpp
  stones_.Subscribe(get_node(), *this, true); // 第三参 sim = true
  ```
- 对比 `src/rl_sar/include/dog_w1_stones.hpp:34-35` 与 `src/rl_sar/src/dog_w1_stones.cpp:97-106` 中 `sim=true` 与 `sim=false` 的 4 项硬编码差异：

| 项目 | `sim == true`（当前仿真） | `sim == false`（实机 / 对接 `dogdingwei`） |
|---|---|---|
| 订阅话题 | `/simulator/floating_base_state` | `/dog_w1/stones_odom` |
| `header.frame_id` 校验 | `"odom"` | `"stones_start"`（无前导 `/`） |
| 位置偏移换算 | `pos.x - 2.98, pos.y - 1.90, pos.z` | 直接用 `pos.x, pos.y, pos.z`（不减偏移） |
| `twist.twist.linear` 坐标系 | 视作**世界系**直接写入 `mjData->qvel` | 视作**机体系**，执行 `velocity = rot * velocity` 转入世界系 |

- **改动建议**：在 `AT_sim2real` 的 `rl_sim_ros2_control` 中新增一个默认 `false` 的 ROS 参数（例如 `use_stones_odom`，并在 `sim2sim_ros2_control.launch.py` 暴露 `use_stones_odom:=false/true`）。当 `use_stones_odom:=true` 时调用 `stones_.Subscribe(get_node(), *this, false)`，即可在 MuJoCo 仿真中**原汁原味走通整条实机 `DogW1Stones::Read()` 校验与机体系速度旋转链路**！

### 2. `static-map` 分支的 MuJoCo 仿真目前**没有**发布 3D LiDAR 点云与倒装 Mid-360 IMU
- 虽然 `docs/dog_w1_sim2sim.md` 提及旧版 `lidar:=true` 插件，但在 `static-map` 分支中：
  - `src/rl_sar/launch/sim2sim_ros2_control.launch.py` 已不再包含雷达参数；
  - `src/mujoco_ros2_control/mujoco_ros2_control_plugins/mujoco_ros2_control_plugins.xml` 仅注册了 `CameraPlugin`；
  - `dog_w1.xml` 中已定义两个关键 `<site>`：
    - `<site name="mid360" type="cylinder" pos="0.15 0 0.20" quat="0 1 0 0"/>`（精确倒装 `roll=180°`！）
    - `<site name="imu" pos="0.1 0 0"/>`（**机身正装 IMU**，不是 Mid-360 内置倒装 IMU！**切勿把机身 IMU 直接喂给 `dogdingwei`**！）
- 不过，仿真运行时持续发布 500 Hz 精度的：
  - `/clock`（仿真时钟）
  - `/simulator/floating_base_state`（`base` 在 MuJoCo 世界系下的真实 6-DOF 位姿、线速度与角速度）
  - `/joint_states`（16 关节位置/速度）
- 因此非常容易基于同份 MJCF 模型（`scene.xml` + `dog_w1.xml`）搭建一个**MuJoCo 倒装 Mid-360 雷达 + 内置 IMU 仿真传感器桥**（详见第五节 Stage 2）。

### 3. 场景选择：务必用 `scene.xml`，不要用 `scene_stones.xml` 做 LiDAR 定位
- `scene_stones.xml` 只有无限大平面 `ground` + `plum_piles` 8 个 `0.20 m` 高低矮方块，四周空旷无墙体，LiDAR 几何严重退化。
- **`scene.xml`** 共含 **231 个 `<geom>`**（14 m × 6 m 综合赛场，含围栏、轮胎阵、斜坡、墙体、栏杆及位于 `(2.98, 1.90, 0)` 的同款 `plum_piles` 六桩区），且 `sim2sim_ros2_control.launch.py` 在 `robot_name:=dog_w1 scene_name:=scene` 下会自动将出生点设为 `(2.98, 1.90, 0.55)`（对应 `stones_start` 原点 `(0, 0, 0.55)`），已验证基线过桩终点 `x = 3.046 m`。
- **注意**：`scene.xml` 高度特征若仍偏矮（无高墙/天花板），可在测试副本中核查特征覆盖与 `min_coverage_sectors: 5` 是否容易满足；如实际场地在室内，必要时可仅在仿真传感器用场景副本外围补标准围墙，或先直接用原版 `scene.xml` 实测几何退化情况并如实记录！

### 4. `ROS_LOCALHOST_ONLY=1` 与 `use_sim_time:=true` 必须两端一致
- `src/rl_sar/launch/sim2sim_ros2_control.launch.py:165` 强制设置了：
  ```python
  SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")
  ```
  并且全局启用 `use_sim_time: True`。
- 因此所有与仿真联调的进程（传感器桥、`dogdingwei.launch.py`、`evaluate_stones_odom.py`、`ros2 topic`）都**必须**在 `ROS_LOCALHOST_ONLY=1`、同一 `ROS_DOMAIN_ID` 下运行，且 `dogdingwei.launch.py` 必须传 `use_sim_time:=true`。

### 5. `steady_clock` 墙钟超时 vs `sim_speed_factor` 慢放陷阱（极易踩坑！）
- 以下两处超时检测使用操作系统**单调墙钟 (`std::chrono::steady_clock`)** 而非 ROS 仿真时钟 `/clock`：
  1. `AT_sim2real` `DogW1Stones::Read()`（`dog_w1_stones.cpp:93`）：距上次收包墙钟间隔 `> 100 ms` 判失效；
  2. `dogdingwei` `StonesWatchdog`（`stones_output.cpp`）：`lidar_timeout_sec: 0.35`、`prior_registration_timeout_sec: 1.2` 使用 `steady_clock`。
- **后果**：如果仿真以 `sim_speed_factor:=0.25` 慢放（或电脑 CPU 吃紧导致 RTF < 0.3），墙钟过 0.35 s 时仿真时间只走了 0.08 s（还不够 1 帧 10 Hz 雷达周期），看门狗与控制器会误报断流超时！
- **对策**：
  - 优先在 `headless:=true sim_speed_factor:=1.0` 下保持 RTF ≈ 1.0 运行；
  - 若因为射线投射计算导致 RTF 低于 `0.8`，优先优化射线投射性能（如用 C++ `mujoco` / `mj_multiRay` 插件或 OpenMP 多线程，而非纯 Python 逐条 `mj_ray` 循环！），切勿在最终报告中偷偷放宽 `dogdingwei` 默认超时参数来掩盖卡顿。

### 6. 控制端敏感度提醒（调试误差时优先排查项）
- `dog_w1_stones.cpp:257-265` 的 200 Hz 支撑力控制直接按 `h = feet[i].z() - 0.2765` 计算 `1000*(h - 0.001) + 20*vel[5]`：
  - `base.z` 误差 `1 cm` ⇒ 注入 `10 N` 虚假支撑力；
  - `vz` 噪声 `0.1 m/s` ⇒ 注入 `2 N` 虚假阻尼；
- 起台首次推进硬检（`dog_w1_stones.cpp:109-110`）：
  - `x ∈ [-0.08, 0.31]`, `y ∈ [-0.09, +0.09]`, `z ∈ [0.28, 0.75]`, `f.x ≥ 0.90`, `|f.y| ≤ 0.18`；
  - 进入按键 `5` 并按 `W` 后，须满足 `x > 0.05`、`abs(y) < 0.1`、`abs(yaw) < 0.1` 才开始推进内部参考里程（见 `docs/dog_w1_sim2sim.md:22`）。

---

## 五、给下一个 AI 的分阶段实施路线（Step-by-Step Roadmap）

### Stage 0：拉取 `AT_sim2real:static-map` 并跑通官方真值基线
1. 独立克隆并编译（不触碰同级 `../AT_sim2real` 与 `../robocon1`）：
   ```bash
   git clone --branch static-map --single-branch https://github.com/wzhzlh/AT_sim2real.git \
     ../AT_sim2real_static_map
   cd ../AT_sim2real_static_map
   source /opt/ros/humble/setup.bash
   export PYTEST_ADDOPTS="-p no:anyio"
   colcon build --symlink-install --packages-up-to rl_sar dog_w1_description
   ```
2. 先运行官方单测与无界面真值基线，确认原仓库在本机可完整过桩：
   ```bash
   source install/setup.bash
   ctest --test-dir build/rl_sar -R test_rl_sim_controller --output-on-failure
   # 启动仿真（headless:=true keyboard:=false），通过 /rl_sim/keyboard 发 "0" -> 等站稳 -> "5" -> "W"
   ros2 launch rl_sar sim2sim_ros2_control.launch.py \
     robot_name:=dog_w1 scene_name:=scene headless:=true keyboard:=false
   ```
   预期基线：终点 `x ≈ 3.046 m`、最低 `z ≈ 0.433 m`、最大 `|y| ≈ 0.098 m`，终台自动停稳。

### Stage 1：打通 `RLSimController` 的 `/dog_w1/stones_odom` 实机路径 + 故障拒绝联调
1. 在 `AT_sim2real_static_map` 的 `rl_sim_ros2_control.cpp` / `sim2sim_ros2_control.launch.py` 增加可选参数 `use_stones_odom`（默认 `false` 保持向后兼容）：
   - 当 `use_stones_odom:=true` 时，`stones_.Subscribe(get_node(), *this, /*sim=*/false)`；
   - 如此 `RLSimController` 会订阅 `/dog_w1/stones_odom` 并完整执行 `lida.md` §4/§6 全部检查。
2. 先用 `dogdingwei` 的故障回放脚本做控制器联调（`ROS_LOCALHOST_ONLY=1` + 隔离 `ROS_DOMAIN_ID`）：
   - `scripts/fault_injection_replay.py --scenario all` 验证 `RLSimController` 在 `use_stones_odom:=true` 下能正确拒绝旧时间戳、错误 `frame_id`、零四元数及断流超 100 ms 并退回站立。

### Stage 2：构建 MuJoCo 倒装 Mid-360 激光雷达 + 内置 IMU 仿真桥
推荐使用 **C++（优先，确保 10/20 Hz 射线投射不拖慢 RTF）** 或高效 `mujoco.mj_multiRay` 节点实现（建议作为辅助仿真测试包放在 `AT_sim2real_static_map` 内或独立脚本，**不要污染 `dogdingwei` 实车默认配置**）：

1. **同步 MuJoCo 状态**：
   - 方案 A（最快最准）：给 `mujoco_ros2_control_plugins` 增加轻量 C++ 插件 `Mid360SimPlugin`，在物理步回调快照 `mjData` 后在后台线程 `mj_multiRay` 投射并发布；
   - 方案 B（零改插件）：独立节点加载同一份 `scene.xml`，订阅 `/simulator/floating_base_state` + `/joint_states`，填入 `mjData->qpos` 并 `mj_kinematics`，调用 `mj_multiRay`。
2. **精确模拟倒装 Mid-360 传感器物理（5 个必核对细节）**：
   - **点云话题与格式**：发布 `/livox/lidar`（`livox_ros_driver2/msg/CustomMsg`，10 Hz 或 20 Hz；或 `sensor_msgs/msg/PointCloud2` 配合 `input_type:=pointcloud2` + `point_time_field:=timestamp` + `point_time_absolute:=false/true`）。
   - **雷达位姿与视场**：严格取 `mid360` site 位姿（`pos=(0.15, 0, 0.20)`、`roll=180°`），点云坐标表达在**雷达系 `L`** 下（`+X` 前、`+Y` 右、`+Z` 下）。Mid-360 视场为水平 360°、雷达系仰角 `-7° ~ +52°`（倒装后对应世界系 `-52° ~ +7°`）。**保留对狗自身腿/轮 geoms 的射线命中**，以真实检验 `dogdingwei` 的 `sensor.crop_box` 自遮挡剔除效果！
   - **内置 IMU 位置与姿态**：IMU 位于雷达系 `t_{L,I} = (+0.011, +0.02329, -0.04412) m`，姿态与雷达系一致（即倒装 `roll=180°`）。
   - **内置 IMU 加速度计与单位（最容易写错！）**：
     - 真实比力在世界系为 $f_W = a_{I,W} - g_W$（其中 $g_W = (0, 0, -9.81)\ \text{m/s}^2$，静止水平时 $f_W = (0, 0, +9.81)$）；
     - 投影到倒装 IMU 系：$f_I = R_{I,W} f_W$（静止水平倒装时 $f_I = (0, 0, -9.81)\ \text{m/s}^2$！）；
     - 若由 `base` 状态推导 IMU 加速度，需包含杆臂效应：$a_{I,W} = a_{B,W} + \alpha_W \times r_{B\to I,W} + \omega_W \times (\omega_W \times r_{B\to I,W})$（或直接在 MuJoCo `mj_rnePostConstraint` / 挂在 `mid360` 偏移处添加 `<site name="mid360_imu" pos="0.161 -0.02329 0.24412" quat="0 1 0 0"/>` + `<accelerometer>` + `<gyro>` 传感器由 MuJoCo 原生计算精确比力与角速度！**强烈推荐在临时仿真模型副本加 `mid360_imu` site + `<gyro>` + `<accelerometer>`，零手推公式误差！**）；
     - **加速度缩放对齐**：`dogdingwei.launch.py` 默认 `imu_acceleration_scale:=9.81`（适配 `livox_ros_driver2` 输出 `g` 为单位）。若仿真 `/livox/imu` 发布 `g`（除以 `9.81`），则 `dogdingwei` 用默认参数即可；若直接发布 `m/s²`，启动 `dogdingwei` 时传 `imu_acceleration_scale:=1.0`。
   - **逐点时间戳与 `/clock`**：所有消息 `header.stamp` 必须取仿真 `/clock`；`CustomMsg` 的 `timebase`（ns）与每点 `offset_time`（ns）须覆盖单帧扫描时长（如 100 ms 内递增），检验 ZLIO 运动去畸变。

### Stage 3：构建仿真先验地图并验证 4-DOF 对齐链路
建议两条路径都验证：
1. **快速路径（单 `.pcd` 自动合成多高度地图包）**：
   - 从 `scene.xml` 仅针对静态环境 geoms（排除 `base` 及所有机器人连杆）采样生成静态点云，平移 `(-2.98, -1.90, 0)` 到 `stones_start` 系保存为 `src/maps/sim_scene_stones.pcd`；
   - 启动 `dogdingwei`（在 `dogdingwei` 工作空间根目录执行）：
     ```bash
     export ROS_LOCALHOST_ONLY=1
     source /opt/ros/humble/setup.bash
     source install/setup.bash
     ros2 launch bringup dogdingwei.launch.py \
       mode:=localization driver:=false use_sim_time:=true \
       prior_map:=src/maps/sim_scene_stones.pcd
     ```
2. **完整实车流程演练（建图 → `align_stones_map` 4-DOF 对齐 → 定位）**：
   - 以 `mode:=mapping driver:=false use_sim_time:=true save_directory:=src/maps/sim_raw_bundle` 在仿真中控狗（先低姿/起立前、再站立走过六桩）建图并保存完整地图包；
   - 使用 `ros2 run backend align_stones_map --in src/maps/sim_raw_bundle --out src/maps/sim_aligned_bundle --correspondences <landmarks.csv>` 完成 4-DOF 对齐，核对 RMSE 与重力保持指标 `|R*e_z - e_z| == 0`；
   - 再以 `prior_map:=src/maps/sim_aligned_bundle` 启动正式定位。

### Stage 4：全闭环过桩与 `lida.md` §7/§8 量化验收
1. 启动三端闭环（均 `ROS_LOCALHOST_ONLY=1`，同一 `ROS_DOMAIN_ID`）：
   - 终端 1：`AT_sim2real` 仿真（`robot_name:=dog_w1 scene_name:=scene use_stones_odom:=true headless:=true keyboard:=false`）
   - 终端 2：MuJoCo 倒装 Mid-360 雷达 + IMU 仿真桥
   - 终端 3：`dogdingwei.launch.py mode:=localization driver:=false use_sim_time:=true prior_map:=...`
2. 录制完整 `rosbag2`：
   ```bash
   ros2 bag record /dog_w1/stones_odom /dog_w1/stones_diagnostics /simulator/floating_base_state
   ```
3. 执行自动验证序列（建议覆盖以下 5 项测试并输出对比报告）：
   - **T1 趴地 → 起立全过程连续跟踪**：出生/趴姿下等待 `/dog_w1/stones_diagnostics` 收敛至 `NORMAL` → 发 `0` 起立 → 验证起立高度变化过程中无跳变、无失锁，站稳后 `within_start_box == true`；
   - **T2 60 s 静置稳定性测试**：站稳静置 60 s，用 `scripts/evaluate_stones_odom.py --bag <bag> --stationary --reference <gt.csv>` 核对输出频率（50–100 Hz）、最大间隔（≤ 50 ms）、年龄 P95/max、60 s 静止速度 P95（≤ 0.02 m/s）；
   - **T3 完整闭环过桩（按键 `5` → `W`，重复 ≥ 3 次冷启动）**：对比 `/dog_w1/stones_odom` 与真值 `/simulator/floating_base_state - (2.98, 1.90, 0)`，统计 x/y/z 位置误差 P95（目标 ≤ 0.01 m）、roll/pitch/yaw 误差 P95（目标 ≤ 1°）、机体系速度误差与终台停车坐标（对比真值基线 `x ≈ 3.046 m`），并对比 `10 Hz` vs `20 Hz` 点云频率；
   - **T4 原地旋转 / 俯仰外参杆臂检查**：检验无虚假平移与速度尖峰；
   - **T5 过桩中途故障注入闭环**：过桩中途人为停止 `/livox/lidar`（断流）或注入扫描跳变 → 验证 `dogdingwei` 在 0.35 s 内锁存停发 `/dog_w1/stones_odom` → `RLSimController` 在 100 ms 内自动清零轮速并安全退回站立；随后撤回起台调用 `/dog_w1/stones_reset` 验证可重新收敛恢复。

---

## 六、验收红线与协作提醒

- **严禁靠调大容差绕过问题**：若闭环仿真中发现精度不达标（如 `z` 漂移、步态震动引起点云抖动、自车 CropBox 误裁或残留、高频延迟偏大），必须定位根因修复算法/配置/外参，严禁放宽 `lida.md` 或看门狗安全阈值来“硬过”。
- **保持参数单一真相源**：不要在多个 YAML 中复制参数；若为仿真联调需要覆写参数（如 `imu_acceleration_scale:=1.0`），优先通过 launch 参数覆盖，不要把实车默认配置改坏。
- **诚实汇报**：清晰区分 MuJoCo 仿真闭环通过项与真机未测项（真实 Mid-360 噪声/非重复扫描纹理、真机安装公差、物理下位机轮速环等仍需真机验收）。
