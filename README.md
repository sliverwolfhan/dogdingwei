# dogdingwei — dog_w1 梅花桩与沟壑激光惯性定位

倒装 Livox Mid-360 和内置 IMU 提供机身三维位姿与速度。定位使用场地先验点云。动作网络所用的静态高程图和障碍位置已固化在对应的 TorchScript 中。更换场地后要分别核对这两种地图。

| 任务 | 启动选择 | 机身位姿 | 原点与方向 | AT_sim2real 开关 |
| --- | --- | --- | --- | --- |
| 梅花桩 | `course:=stones`（默认） | `/dog_w1/stones_odom` | `stones_start` 起台中心地面投影，朝终台为 +X | `direct_stones:=true`，按键 5 |
| 沟壑 | `course:=gap` | `/dog_w1/gap_odom` | `gap_start` 启动区 2 中心地面投影，朝对岸为 +X | `direct_gap:=true`，按键 4 |

两种输出都以 `base` 为子坐标系，+Y 向左、+Z 向上，速度用机身坐标表示。实机两开关互斥且默认关闭。禁止用仿真先验启动实机。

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
    │   ├── backend.yaml            # 共享外参、起台冷启动、看门狗和地图配准基线
    │   ├── backend_stones.yaml     # 六桩侧壁配准，继承 backend.yaml
    │   ├── backend_gap.yaml        # 沟壑起点、地图和话题，继承 backend.yaml
    │   ├── lio_stones.yaml         # 六桩定位的启动配准、联合优化和 IMU 噪声参数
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

若系统尚未安装 Livox SDK2，在工作空间根目录执行一次以下命令。驱动运行时需要保留 `.livox-sdk2/`。

```bash
git clone https://github.com/Livox-SDK/Livox-SDK2.git build/Livox-SDK2
git -C build/Livox-SDK2 checkout c0796f04c143143899c87a773d9f6b7136453c0b
cmake -S build/Livox-SDK2 -B build/sdk2-build -DCMAKE_INSTALL_PREFIX="$PWD/.livox-sdk2"
cmake --build build/sdk2-build -j4
cmake --install build/sdk2-build
```

后端需要 GTSAM 4.2.x。若未安装系统包，可在 Ubuntu 22.04 x86_64、ROS Humble 下用以下命令恢复工作区本地依赖及 CMake 缓存。运行后端时需保留 `build/gtsam/`。

```bash
source /opt/ros/humble/setup.bash
mkdir -p build
(cd build && apt download ros-humble-gtsam && dpkg-deb -x ros-humble-gtsam_*.deb gtsam)
gtsam_lib="$PWD/build/gtsam/opt/ros/humble/lib"
colcon build --packages-up-to backend --cmake-args \
  -DGTSAM_DIR="$gtsam_lib/cmake/GTSAM" \
  -DCMAKE_INSTALL_RPATH="$gtsam_lib/x86_64-linux-gnu" \
  -DMPI_C_ADDITIONAL_INCLUDE_DIRS=/usr/lib/x86_64-linux-gnu/openmpi/include
```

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

沟壑使用单独的现场地图包和起台提示。完成[现场测量与对齐](src/docs/SOP_STONES_LOCALIZATION.md)后，从本工作空间运行以下命令。

```bash
ros2 launch bringup dogdingwei.launch.py course:=gap prior_map:=src/maps/gap_aligned_bundle
```

定位模式按场地选择配置。六桩使用 `lio_stones.yaml` 和 `backend_stones.yaml`，先验体素 20 mm，前端输出与配准输入体素 22 mm。沟壑使用 `backend_gap.yaml`，先验及配准输入体素 30 mm，前端输出体素 40 mm。两者共享 `backend.yaml` 中的机身外参和保护门限。显式指定 `frontend_config` 或 `backend_config` 会替换对应的默认配置。

六桩前端从同目录的 `lio.yaml` 继承传感器外参、裁剪范围和运行地图设置，仅覆盖初始化和滤波。粗配准网格为 0.10 m，联合优化根体素为 0.24 m。沟壑和建图仍使用 `lio.yaml`。这些滤波参数仅经过仿真验证，实机的惯性测量单元（IMU）噪声和场地标定需单独核验。

常用启动覆盖参数：
- `driver:=false`：外部已单独运行 `livox_ros_driver2` 时关闭内置驱动；
- `publish_freq:=20.0`：将 Mid-360 点云打包频率设为默认的 `20 Hz`，可用 `10.0` 对照；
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

下表列出梅花桩接口。沟壑模式将话题、复位服务及坐标系名中的 `stones` 换为 `gap`，全局复位服务不变。接收超时或位姿年龄超过 20 ms、超前超过 2 ms 时，控制器拒绝该帧。后端年龄上限为 15 ms。

| 类型 | 名称 | 消息/服务类型 | QoS / 说明 |
| --- | --- | --- | --- |
| 发布 | `/dog_w1/stones_odom` | `nav_msgs/msg/Odometry` | `SensorDataQoS().keep_last(1)`，200 Hz，`frame_id="stones_start"`，`child_frame_id="base"`；失锁/超时/跳变立即停发并锁存 |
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

## MuJoCo 独立动力学与激光惯性定位闭环

本机需已编译相邻的 AT_sim2real 和本工作空间，并为 ROS 2 的 Python 环境提供 MuJoCo 3.3.7、NumPy 和 SciPy。以下命令只在本机隔离域启动定位前后端、仿真点云、IMU 和控制器。运行时该域应无其他驱动和时钟发布者。仿真时间与墙钟速度不同。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=187
export ROS_LOCALHOST_ONLY=1
export OMP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=1
python3 scripts/mujoco_lio_replay.py gap ~/.cache/dogw1-lio --prepare --closed-loop
python3 scripts/mujoco_lio_replay.py stones ~/.cache/dogw1-lio --prepare --closed-loop
```

首次运行生成地图。复测同一场景去掉 `--prepare`，用 `--seed 4103` 改变射线序列。每个任务目录保存定位日志、动力学轨迹和策略输入与真值对照表。程序成功退出要求动力学通过且两个定位节点正常关闭。梅花桩另存原始里程计 `.odom.csv`、策略输入 `.pose.csv` 和逐物理步支撑记录 `.support.csv`。从启动到末次推理，按里程计源时间插值对齐 500 Hz 轨迹，并另按策略推理时间比较控制端位置。两路横向绝对误差 P95 均须不超过 5 mm，任一指定支撑轮在换步窗口内失载也会使验收失败。其余位置轴和偏航分别报告，目标为 5 mm 和 0.3°。

现场录包使用 `scripts/evaluate_stones_odom.py --course gap` 或 `--course stones` 并提供独立参考真值。
