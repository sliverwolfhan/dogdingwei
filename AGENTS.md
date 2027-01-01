# AGENTS.md — `dogdingwei` 工程协作与开发规范

> 本项目为 **`dog_w1` 梅花桩（`stones`）与沟壑（`gap`）激光惯性定位 ROS 2 工程**，包含前端里程计 `frontend`（ZLIO）、后端先验图优化定位与看门狗 `backend`、强类型接口 `localization_interfaces`、内置雷达驱动 `livox_ros_driver2` 及统一启动入口 `bringup`。
> 本文件按优先级分层组织：**第一部分（P0 核心铁律）具有最高优先级，每次任务必须无条件优先遵守**；**第二、三部分（P1）为工程与领域补充规范**。修改代码前请先阅读。
>
> **新对话快速上手**：了解当前架构、目录地图、对外接口契约、启动命令与验收流程，请优先阅读 [README.md](README.md)、[src/docs/NEWCOMER_NEW_ROBOT_GUIDE.md](src/docs/NEWCOMER_NEW_ROBOT_GUIDE.md) 与 [src/docs/SOP_STONES_LOCALIZATION.md](src/docs/SOP_STONES_LOCALIZATION.md)，无需从头遍历全仓代码。

---

## 一、核心原则（最高优先级 · P0）

> [!IMPORTANT]
> 以下 4 条规则具有最高优先级，与后文其他条目冲突时以本节为准。

1. **参数单一真相源（禁止复制粘贴配置）**
   - 新增任何参数前，**必须先全仓检索已有 `*.yaml`**，确认是否已存在相同或相近物理量；
   - 若已存在，**必须通过 launch 或 YAML `extends` 继承复用既有配置源**，禁止在第二个 YAML 中再复制一份，确保调参只需修改一个文件；
   - 本仓库既有唯一真相源：
     - 后端主配置（机身外参 `common.body`、坐标系 `map_frame` / `body.frame`、先验与建图路径/体素、配准/跟踪/恢复/看门狗）：`src/config/backend.yaml`（场景覆盖：`src/config/backend_stones.yaml`、`src/config/backend_gap.yaml`，均 `extends: backend.yaml`）
     - 前端主配置（雷达-IMU 外参 `sensor.body_from_lidar`、重力 `sensor.gravity`、3D 自车 `crop_box`、滤波/地图/采样及 `sampling.output_resolution`）：`src/config/lio.yaml`（场景覆盖：`src/config/lio_mapping.yaml`、`src/config/lio_stones.yaml`，均 `extends: lio.yaml`）
     - 内置 Livox Mid-360 驱动配置（`xfer_format`、`publish_freq`、`user_config_file`）：`src/config/livox_driver.yaml`（网络 IP/端口：`src/config/mid360_net.json`）
2. **ROS 2 优先用 YAML 覆盖 C++ 默认参数**
   - 凡可能现场调节的参数（帧率、体素、路径、阈值等），**必须**放在 YAML 中并通过 `declare_parameter` 读取覆盖默认值，避免写入 `.launch.py` 或为了调参反复重编译；
   - **所有新增 YAML 参数必须在行尾附简短中文注释（写明含义与单位）**，且 launch 传参顺序须保持 `C++ 默认 < YAML < 命令行覆盖`（launch 留空时不得硬编码数值覆盖 YAML）。
3. **先彻底理解需求，再给出透明方案**
   - 必须完全理解用户需求后再出方案与改代码；
   - 对于不明显的设计选择，**必须主动解释原因与取舍**；
   - 对于不确定的内容，**必须明确指出**，严禁含糊或臆测。
4. **诚实验证，交付必须附验证指引**
   - 每次交付必须明确告知用户**需要运行哪些命令、检查哪些输出或现象**；
   - 未实际执行过的编译、仿真或测试**绝不声称已通过**；**绝不能将未经验证的代码（尤其是未联机实测的真机链路）描述为“已经可以正常运行”**。

---

## 二、测试与回归原则（P1）

- **回归测试精简且适度**：根据 Bug 复发风险决定测试范围；对于影响范围较小的修复，不搭建复杂测试环境或冗余测试矩阵。
- **测试追加到现有测试文件**：修改某个模块时，直接将对应测试追加到该模块既有测试文件中（如 `src/frontend/test/unit/config_test.cpp`、`src/backend/test/unit/stones_test.cpp`、`src/backend/test/ros/test_launch_config.py`、`src/bringup/test/test_composition.py`），不要为单个小修新建孤立测试文件。
- **治本原则**：测试或仿真失败时必须定位并修复代码根因，严禁通过放宽判定容差、屏蔽告警或硬编码特判来“绕过”问题。

---

## 三、ROS 2 工程与领域规范（次级补充 · P1）

### 3.1 改动边界与协作原则
- **单一职责改动**：一次改动只解决一个问题，不将功能修复与无关的重构、格式化混在一起。
- **跨包接口影响确认**：修改跨包共享接口（如 `localization_interfaces`、Topic/Service 名称、帧名或参数名）前，必须全仓确认下游影响，避免破坏已有 launch 文件、评估脚本与控制器对接（`/dog_w1/stones_odom`、`/dog_w1/gap_odom` 等）。
- **禁改范围**：严禁修改第三方驱动 `src/livox_ros_driver2/` 或自动生成的代码；未经用户明确要求，不得改动标定外参（`common.body` / `sensor.body_from_lidar`）与安全看门狗门限（`output.stones.watchdog.*`）。
- **无 AI 署名**：提交信息与代码注释中不添加 AI 署名（如 `Co-authored-by`）。

### 3.2 ROS 2 上位机与实时控制红线
- **高频回调轻量化**：高频链路（200 Hz IMU 预测与 `/dog_w1/stones_odom`、`/dog_w1/gap_odom` 输出，20 Hz 点云解码与先验配准）内避免不必要的堆内存扩容、文件/阻塞 I/O 与抛异常；高频日志必须使用节流宏（`RCLCPP_*_THROTTLE`）。
- **初始化与安全兜底**：参数校验与资源预分配在节点构造/初始化阶段完成；失锁、定位非 `NORMAL`、通信/配准超时、位姿跳变、时间戳异常或出现 `NaN`/`Inf` 时，看门狗必须立即停发并锁存，严禁继续输出上一帧或野值位姿。
- **TF 与 QoS 一致性**：
  - `frontend`（`zlio_node`）广播局部预测 TF（默认 `odom -> imu`，由 `publish_tf` 控制），`backend`（`backend_node`）负责全局定位 TF，严禁额外节点重复广播同一变换；
  - 订阅/发布复用项目既有 QoS（高频传感器与 `/dog_w1/stones_odom` 用 `SensorDataQoS`，`stones_odom` 为 `keep_last(1)`；会话/诊断等锁存状态用 `Reliable + TransientLocal`），不随意硬编码导致 QoS 不兼容。
- **构建与编译验证**：
  - 修改 C++ / ROS 2 包后使用 `colcon build --symlink-install --packages-select <pkg> --cmake-args -DCMAKE_BUILD_TYPE=Release`（或 `--packages-up-to <pkg>`）验证；
  - 仅修改已 symlink 的 YAML 或 Launch 文件时无需重新编译，但须做语法校验（`yaml.safe_load` / `py_compile`）；注意 `install/bringup/share/bringup/launch/dogdingwei.launch.py` 为普通拷贝时仍需重编 `bringup`；
  - 若宿主机 `~/.local` 存在与系统 `pytest` 冲突的 `anyio` 插件，测试时传 `-p no:anyio` 或在编译/测试前导出 `PYTEST_ADDOPTS="-p no:anyio"`；
  - 在边缘计算板（如 Jetson Orin）或编译重度模板包时，通过 `MAKEFLAGS=-j<n>` 限制并行度避免 OOM。

### 3.3 坐标系与物理单位契约
- **统一国际单位制**：全部使用 `m`、`rad`、`m/s`、`rad/s`；对外机身位姿与速度统一使用 `child_frame_id="base"`（前 `+x`、左 `+y`、上 `+z`），原点分别为 `stones_start` / `gap_start`（均无前导斜杠）。
- **参考系与四元数显式区分**：
  - 严格区分传感器系（如 ZLIO `/frontend/frame` 的 `child_frame_id="imu"`）与机身基准系（`base`），跨系计算必须显式应用外参旋转与偏心杆臂补偿；
  - 注意四元数存储顺序差异（ROS 2 消息为 `xyzw`，Eigen 构造函数 `Quaterniond(w, x, y, z)` 为 `wxyz`），转换处须写清。
- **安全阈值不随意放宽**：未经用户确认，不得擅自调大配置文件中的速度上限、修正幅度上限、看门狗超时或放宽安全容差。

---

## 四、交付前强制自检清单

- [ ] **参数复用与注释**：是否已全仓检索 `*.yaml` 避免重复定义，参数是否已收归 YAML（未硬编码进 `.launch.py`），且所有新增 YAML 参数都附了行尾中文注释（含单位）？
- [ ] **方案透明**：不明显的设计取舍与不确定项是否已向用户明确说明？
- [ ] **诚实验证**：回复中声称通过的编译/单测/回放/仿真是否均已实际运行，未在实车验证的部分是否已明确标出？
- [ ] **改动干净**：是否未越界修改禁改文件，且已给出清晰的用户复现/验证命令与预期现象？
