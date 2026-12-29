# dogdingwei — `dog_w1` 固定六桩激光惯性定位工作空间

本工作空间面向 `AT_sim2real` 实机按键 `5` 固定六桩模式（需求基线：`lida.md`），基于 Livox Mid-360 激光雷达与内置 IMU，原生向控制器发布 `/dog_w1/stones_odom`（`stones_start -> base`，100 Hz，Best Effort / Keep Last 1）及 `/dog_w1/stones_diagnostics` 质量诊断。

---

## 1. 工作空间结构

```text
dogdingwei/
├── scripts/
│   ├── evaluate_stones_odom.py     # lida.md §6/§7/§8 离线 rosbag2 与实时联调评估脚本
│   └── fault_injection_replay.py   # lida.md §8 步骤 6 五类故障注入与看门狗拦截验证脚本
└── src/
    ├── cmake/                      # 共享编译告警配置（Warnings.cmake）
    ├── config/
    │   ├── backend.yaml            # 后端先验地图定位、倒装外参、起台冷启动、安全看门狗与输出唯一参数源
    │   ├── lio.yaml                # ZLIO 前端 0.04–0.05 m 近距精细降采样、3D 自车 CropBox 与 IMU 参数
    │   ├── livox_driver.yaml       # 内置 livox_ros_driver2 话题/帧率（10/20 Hz）参数
    │   └── mid360_net.json         # Mid-360 雷达/主机 IP 与 UDP 端口配置（现场可直接修改）
    ├── docs/
    │   ├── NEWCOMER_NEW_ROBOT_GUIDE.md # 新人/全新机器狗从零跑通全流程指南（硬件/依赖/新狗改参/建图/对齐/验收）
    │   └── SOP_STONES_LOCALIZATION.md  # 完整现场 SOP（网络/时钟/外参/建图/4-DOF 对齐/联调验收）
    ├── maps/                       # 原始建图地图包与 4-DOF 对齐后的场地地图包目录
    ├── localization_interfaces/    # 前端-后端强类型 ROS 2 消息
    ├── livox_ros_driver2/          # 内置 Mid-360 驱动（支持 launch 一键开关）
    ├── frontend/                   # ZLIO 激光惯性里程计（新增 3D 自车 CropBox 屏蔽）
    ├── backend/                    # 先验图优化定位 + 原生 stones_odom 看门狗 + align_stones_map 工具
    └── bringup/                    # 统一启动入口 dogdingwei.launch.py（兼容别名 bringup.launch.py）
```

---

## 2. 编译与单测

```bash
source /opt/ros/humble/setup.bash
# 在 dogdingwei 工作空间根目录执行
colcon build --symlink-install
```

运行全部单元测试与工具/启动配置测试：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

> 提示：若宿主机用户目录安装了与系统 `pytest` 冲突的 `anyio` 插件，不仅会导致 `colcon test` 收集或运行 Python 用例失败，还会使 `colcon build` 配置阶段的 `ament_cmake_pytest`（`pytest --version` 检测）失败并静默跳过全部 pytest 测试目标的注册。此时请在**编译与测试前**先导出 `PYTEST_ADDOPTS="-p no:anyio"`（若此前已未带该变量编译过，请加 `--cmake-force-configure` 重新注册测试）：
> ```bash
> export PYTEST_ADDOPTS="-p no:anyio"
> colcon build --symlink-install --cmake-force-configure
> colcon test --event-handlers console_direct+
> colcon test-result --all
> ```

---

## 3. 核心启动命令

### 3.1 正式六桩先验地图定位（默认内置 Mid-360 驱动）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch bringup dogdingwei.launch.py \
  mode:=localization \
  prior_map:=src/maps/stones_aligned_bundle
```

常用启动覆盖参数：
- `driver:=false`：外部已单独运行 `livox_ros_driver2` 时关闭内置驱动；
- `publish_freq:=20.0`：切换 Mid-360 点云发布频率为 `20 Hz`（默认 `10.0 Hz`）；
- `mid360_config:=<custom_mid360.json>`：指定现场自定义雷达 IP 配置；
- `backend_config:=<backend.yaml>` / `frontend_config:=<lio.yaml>`：覆盖参数文件。

### 3.2 现场建图模式（关闭时自动保存完整关键帧地图包）

```bash
ros2 launch bringup dogdingwei.launch.py \
  mode:=mapping \
  save_directory:=src/maps/stones_raw_bundle
```

建图完成后按 `Ctrl+C` 正常退出，等待终端打印保存完成。随后使用 `align_stones_map` 将地图包按 4-DOF（严格保持重力竖直）对齐到 `stones_start`（详见 [src/docs/SOP_STONES_LOCALIZATION.md](src/docs/SOP_STONES_LOCALIZATION.md)）。

---

## 4. 对外 ROS 2 接口契约

| 类型 | 名称 | 消息/服务类型 | QoS / 说明 |
| --- | --- | --- | --- |
| 发布 | `/dog_w1/stones_odom` | `nav_msgs/msg/Odometry` | `SensorDataQoS().keep_last(1)`，100 Hz，`frame_id="stones_start"`，`child_frame_id="base"`；失锁/超时/跳变立即停发并锁存 |
| 发布 | `/dog_w1/stones_diagnostics` | `std_msgs/msg/String` | `Reliable + TransientLocal`，JSON 格式，上报定位状态、LiDAR/先验配准龄期、故障锁存原因、包络检查 |
| 服务 | `/dog_w1/stones_reset` | `std_srvs/srv/Trigger` | 故障锁存后人工复位：复位看门狗锁存并将后端重新初始化至起台冷启动先验 |
| 服务 | `/localization_reset` | `std_srvs/srv/Trigger` | 完整复位前端 ZLIO 与后端状态（含看门狗锁存清零） |

---

## 5. 快速验收命令

1. **检查话题频率、QoS 与内容**（无需启动电机）：
   ```bash
   ros2 topic info /dog_w1/stones_odom --verbose
   ros2 topic echo /dog_w1/stones_odom --once --qos-reliability best_effort
   ros2 topic hz /dog_w1/stones_odom
   ros2 topic echo /dog_w1/stones_diagnostics --once
   ```
2. **离线 rosbag2 / 实时指标评估（对应 `lida.md` §6/§7/§8）**：
   ```bash
   python3 scripts/evaluate_stones_odom.py --bag <bag_dir> --stationary --report-out report.md
   python3 scripts/evaluate_stones_odom.py --live --duration 60 --stationary --report-out live_60s.md
   ```
3. **隔离域 5 类故障回放与看门狗拦截验证（对应 `lida.md` §8 步骤 6）**：
   ```bash
   ROS_DOMAIN_ID=99 python3 scripts/fault_injection_replay.py --scenario all
   ROS_DOMAIN_ID=99 python3 scripts/fault_injection_replay.py --scenario jump_backend --launch-backend --self-verify
   ```
