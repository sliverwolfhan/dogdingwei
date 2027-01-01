# 新人上手指南：给一台全新机器狗从零跑通 `dogdingwei` 定位程序

> **适用读者**：刚接手本项目的新同学，手上有一台**全新的机器狗**、一颗 **Livox Mid-360 激光雷达**和一台 **Ubuntu 22.04 机载工控机**，希望从零完成接线、装环境、改参数、建图、对齐、定位验收，直到把稳定的定位话题喂给机器狗控制器。
>
> **补充参考**：若需查阅固定六桩项目的完整现场验收 SOP，请配合阅读 [SOP_STONES_LOCALIZATION.md](SOP_STONES_LOCALIZATION.md)。

---

## 总览：从零到跑通总共要做哪 8 件事？

```mermaid
flowchart TD
    S1["1. 硬件安装与网口配置<br/>固定 Mid-360 · 配静态 IP · 改 mid360_net.json"]
    S2["2. 装依赖、拉代码、编译<br/>ROS 2 Humble · Livox-SDK2 · GTSAM 4.2 · colcon build"]
    S3["3. 新狗专属 4 项必改参数<br/>雷达外参 · 自车 CropBox · 机身高度/起台 · 输出话题"]
    S4["4. 通电体检（驱动 + 前端）<br/>确认 /livox/lidar 10Hz · /livox/imu 200Hz · 无自车杂点"]
    S5["5. 采集先验地图（建图模式）<br/>mode:=mapping · Ctrl+C 保存地图包"]
    S6["6. 地图坐标系对齐<br/>快速试跑: startup_hint:=false<br/>正式任务: align_stones_map 4-DOF 对齐"]
    S7["7. 启动定位 + 不开电机 5 项验收<br/>诊断 NORMAL · 方向/速度系 · 杆臂 · 60s 静置"]
    S8["8. 对接机器狗控制器 & 掌握看门狗恢复<br/>订阅 /dog_w1/stones_odom · 故障锁存与复位"]

    S1 --> S2 --> S3 --> S4 --> S5 --> S6 --> S7 --> S8
```

下面按顺序一步一步执行；**每一步都标明了“做完怎么确认成功”**，不要跳步。

---

## 第 1 步：硬件安装、网络配置与时钟同步

### 1.1 机械安装注意事项
1. **支架必须刚性牢固**：Mid-360 内部自带 IMU，本程序用雷达 + 内置 IMU 做紧耦合定位。如果雷达支架晃动、软连接或减震垫太软，会导致点云去畸变和 IMU 积分异常，定位发散。
2. **记录装向与位置**：装好后记清楚雷达相对机身基准点 `base`（通常是机身几何中心、前 `+X`、左 `+Y`、上 `+Z`）是**正装、倒装还是斜装**，并用卷尺/卡尺量出安装坐标（第 3 步要用）。
3. **尽量减少视野遮挡**：避免电源线、天线、支架挡在雷达视窗正前方。

### 1.2 供电与网线连接
1. 给 Mid-360 接通额定电源（9–27 V 直流，建议使用稳定电源模块，避免大电流电机启动时拉低雷达供电导致掉线）。
2. 用网线将 Mid-360 与机载工控机的有线网口直连（或通过千兆交换机连接）。

### 1.3 配置工控机静态 IP 与 `mid360_net.json`
1. **查雷达 IP**：Livox Mid-360 默认出厂静态 IP 一般是 `192.168.1.1xx`（末尾两位为机身二维码旁 SN 码的后两位，例如 SN 后两位是 `54`，则 IP 为 `192.168.1.154`）。
2. **配工控机有线网卡静态 IP**：设为与雷达同网段、但不冲突的地址，例如 `192.168.1.150`，子网掩码 `255.255.255.0`（`/24`）。
3. **修改 [src/config/mid360_net.json](../config/mid360_net.json)**：
   - 将 `MID360.host_net_info` 里的 **4 个 IP 字段**（`cmd_data_ip`、`push_msg_ip`、`point_data_ip`、`imu_data_ip`）全部改为**工控机实际静态 IP**；
   - 将 `lidar_configs[0].ip` 改为**新雷达的实际 IP**；
   - **`extrinsic_parameter` 保持全 `0.0`**！不要在驱动 JSON 里填外参，外参统一由 `src/config/backend.yaml` 管理，避免重复变换。
4. **验证网络连通**：
   ```bash
   ping -c 4 192.168.1.154   # 替换成你的新雷达实际 IP
   ```
   若开启了 `ufw` 防火墙，需放行与雷达通信的 UDP 端口 `56100:56501`（或关闭雷达网口侧防火墙）。

### 1.4 时钟同步要求（很关键！）
- **强烈推荐同机部署**：把 `dogdingwei` 定位程序和机器狗控制程序跑在**同一台机载工控机**上。此时两者共享系统时钟，且未接外部 PTP 主时钟时 `livox_ros_driver2` 自动用本机 ROS 时间打标，不会出现钟差。
- **若定位和控制分在两台电脑上**：必须部署 `chrony` 或 `linuxptp`（`ptp4l + phc2sys`）将两机时钟差控制在 `±2 ms` 以内；如接入硬件 PTP 主时钟，务必确认不是 TAI 与 UTC 差 37 秒，否则看门狗和控制器会因数据超期直接拒收。

> **本步验收**：`ping <雷达IP>` 延迟 `< 1 ms` 且无丢包，`src/config/mid360_net.json` 中的主机 IP 与雷达 IP 已修改完毕。

---

## 第 2 步：准备系统环境、安装依赖与编译

### 2.1 系统前提
- 操作系统：**Ubuntu 22.04 LTS**
- ROS 版本：**ROS 2 Humble**（确保 `/opt/ros/humble/setup.bash` 存在）

### 2.2 安装系统与 ROS 2 依赖
```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git pkg-config \
  libpcl-dev libeigen3-dev libnanoflann-dev libtbb-dev libyaml-cpp-dev libapr1-dev \
  python3-colcon-common-extensions python3-yaml python3-numpy python3-pytest \
  ros-humble-gtsam \
  ros-humble-pcl-conversions ros-humble-tf2-eigen ros-humble-message-filters \
  ros-humble-rviz2 ros-humble-rosbag2 ros-humble-sensor-msgs-py
```

> **版本注意**：`backend` 强制要求 **GTSAM 4.2.x**（不支持 4.3+），直接安装 `ros-humble-gtsam` 即可获得 4.2.0，无需自己费时从源码编译 GTSAM。

### 2.3 编译并安装 Livox-SDK2（驱动必需）
内置的 `livox_ros_driver2` 依赖系统 `/usr/local/lib/liblivox_lidar_sdk_shared.so` 与 `livox_lidar_api.h`，新机必须先装一次：
```bash
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2
mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig
```

### 2.4 拉取 `dogdingwei` 并编译
```bash
git clone https://github.com/sliverwolfhan/dogdingwei.git
cd dogdingwei
source /opt/ros/humble/setup.bash

# 防止用户目录 python 环境中的 anyio 插件与系统 pytest 冲突导致测试被静默跳过
export PYTEST_ADDOPTS="-p no:anyio"

colcon build --symlink-install
```

### 2.5 运行单元测试确认编译健康
```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTEST_ADDOPTS="-p no:anyio"
colcon test --event-handlers console_direct+
colcon test-result --all
```

> **重要运维常识（省去大量排查时间）**：
> - 用 `--symlink-install` 编译后，修改 `src/config/*.yaml` 和 `src/config/mid360_net.json` 会**直接生效，无需重新编译**；
> - 但如果修改了 `src/backend/launch/*.launch.py` 或 `src/bringup/launch/*.launch.py`（CMake 按拷贝安装），**必须**重新执行一次：
>   ```bash
>   colcon build --symlink-install --packages-select backend bringup
>   ```

> **本步验收**：5 个包（`localization_interfaces`、`livox_ros_driver2`、`frontend`、`backend`、`bringup`）全部编译成功，`colcon test-result --all` 为 `0 errors, 0 failures`。

---

## 第 3 步：【最核心】针对“新机器狗”必须修改的 4 组参数

仓库当前的默认参数是为 `dog_w1`（倒装 Mid-360、机身尺寸、六桩起台）标定的。**换一台新机器狗，以下 4 组参数必须逐项核对并按新狗实测值修改**，否则必然出现方向反、转弯飘、扫到自己腿、或者定位不上的问题！

> **注意**：`frontend` 和 `backend` 都开启了**严格的 YAML 键名检查**——拼错任何一个字段名或私自添加未定义字段，启动时会直接报错退出。请只在现有字段上修改数值。

### 3.1 必改项 1：雷达安装外参（[src/config/backend.yaml](../config/backend.yaml) → `common.body`）

#### 先统一坐标系定义
- **机身坐标系 `base`**：机器狗控制器所认的基准原点（通常在机身几何中心或 URDF 的 `base_link`），右手系：**`+X` 朝机头前、`+Y` 朝机身左、`+Z` 朝上**。
- **雷达光心 `L` 到内部 IMU `I`**：Livox Mid-360 硬件固定偏移（在雷达系 `L` 下）为
  $$t_{L,I}^{(L)} = (+0.011,\ +0.02329,\ -0.04412)\ \text{m}, \qquad R_{L,I} = I$$
  该项已经写死在 [src/config/lio.yaml](../config/lio.yaml) 的 `sensor.body_from_lidar` 中，**只要你用的仍是 Mid-360，就不要改 `lio.yaml` 里的 `body_from_lidar`**。

#### 怎么算新狗该填的 `common.body.rotation` 和 `common.body.offset`？
先从新狗的 CAD/URDF 或用卷尺实测出 **`base` 指向 Mid-360 雷达光学中心 `L`** 的位置 $t_{B,L} = (dx, dy, dz)$（单位：米，表达在 `base` 系）以及雷达装向旋转 $R_{B,L}$（与 URDF `<origin rpy="r p y"/>` 同一套 ZYX 欧拉角定义：$R_{B,L} = R_z(\text{yaw}) R_y(\text{pitch}) R_x(\text{roll})$）。

然后按下面公式算出两项并填入 `src/config/backend.yaml`：
1. `common.body.rotation`：直接填 $R_{B,L}$ 对应的角度（`roll_deg`, `pitch_deg`, `yaw_deg`）；
2. 计算 `base -> imu` 向量：$r_{B\to I}^{(B)} = t_{B,L} + R_{B,L} \cdot (0.011,\ 0.02329,\ -0.04412)^T$；
3. `common.body.offset`：**取负号！** 填入 $r_{I\to B}^{(B)} = -r_{B\to I}^{(B)}$（代码定义为“从 IMU 指向 `base`，表达在 `base` 系”）。

**两种最常见装法可直接套公式**：

| 装法 | `common.body.rotation` | `common.body.offset`（`x, y, z`，单位 m） | 附：若加载单 `.pcd` 需同步改 `prior_map.bundle` 视场角 |
| --- | --- | --- | --- |
| **正装**（顶盖朝上，出线口朝后/`+X` 朝前） | `roll_deg: 0.0`<br>`pitch_deg: 0.0`<br>`yaw_deg: 0.0` | `x: -(dx + 0.011)`<br>`y: -(dy + 0.02329)`<br>`z: -(dz - 0.04412)` | `fov_down_deg: -7.0`<br>`fov_up_deg: 52.0` |
| **倒装**（绕 X 轴翻 180°，像 `dog_w1`，`+X` 朝前） | `roll_deg: 180.0`<br>`pitch_deg: 0.0`<br>`yaw_deg: 0.0` | `x: -(dx + 0.011)`<br>`y: -(dy - 0.02329)`<br>`z: -(dz + 0.04412)` | `fov_down_deg: -52.0`<br>`fov_up_deg: 7.0` |

> **斜装/侧装示例**：如果新狗是正装后向前低头倾了 `20°`（绕机身 `+Y` 轴转 `+20°`），则 `pitch_deg: 20.0`，用 $R_y(20^\circ)$ 乘以 $(0.011, 0.02329, -0.04412)^T$ 再加 $(dx, dy, dz)$ 并取负号即可。

#### 也可以用后端内置的自动外参标定脚本：`body_calibration.launch.py`
如果不知道新狗的精确 CAD 图纸，或雷达支架有肉眼难测的安装倾角（例如斜装/加工误差 > 1°），可以直接使用后端自带的两阶段自动标定入口 [src/backend/launch/body_calibration.launch.py](../backend/launch/body_calibration.launch.py)：

1. **终端 1** 先启动定位或建图（只要在发布 `/odometry` 和 `map -> odom` TF 即可，例如建图模式）：
   ```bash
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ros2 launch bringup dogdingwei.launch.py mode:=mapping save_directory:=src/maps/calib_tmp_bundle
   ```
2. **终端 2** 启动自动外参标定节点（注意**务必用 `ros2 launch`**，不要直接 `ros2 run backend body_calibration_node`，否则默认话题是旧的 `/Odometry` 与 `camera_init` 会一直等待）：
   ```bash
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ros2 launch backend body_calibration.launch.py
   ```
3. 按终端提示完成两阶段标定：
   - **Stage 1（自动标 `common.body.rotation`）**：把机器狗放平、机头朝向 `map +X`（若朝向不是 `0°`，启动时加 `target_yaw_deg:=<实际角度>`）静止约 `5 s`（≥ 80 个样本），终端自动打印可直接抄进 YAML 的 `roll_deg / pitch_deg / yaw_deg`。
   - **Stage 2（自动标水平杆臂 `common.body.offset.x / y`）**：让机器狗原地缓慢旋转累计超过 `180°`（≥ 80 个样本），终端会持续拟合圆心并打印 `body.offset.x / y` 及残差 `residual_rms`。
   - 标定完成后按 `Ctrl+C` 退出，并删掉临时目录 `rm -rf src/maps/calib_tmp_bundle`。

> **机器狗用 `body_calibration.launch.py` 必看的 2 个注意点（原脚本按轮式底盘设计）**：
> 1. **脚本的 `z` 固定输出 `0.0`，机器狗必须自己实测填入 `offset.z`！** 纯平面原地旋转根本观测不到竖直方向杆臂，而机器狗走路存在俯仰/滚转，不能把 `offset.z` 留在 `0.0`，必须按上方公式实测雷达相对 `base_link` 的高度差填入 `offset.z`。
> 2. **如果机器狗的 `base_link` 不是原地转弯的旋转中心 $C$ 怎么办？**
>    - **Stage 1（旋转角 `roll/pitch/yaw`）不受任何影响**，刚体上所有点的姿态完全一致，直接采用；
>    - **Stage 2（水平 `offset.x / y`）**拟合的其实是 **IMU 到实际旋转圆心 $C$ 的水平偏移** $r_{I\to C}^{(B)}$，**不是**到 `base_link` 的偏移！有两种处理方式：
>      - **方式 1（加已知偏置修正，最省事）**：照常让狗绕自身旋转中心 $C$ 转超 `180°` 得到脚本输出的 $(x_c, y_c)$，再加上 CAD/卷尺量出的“从旋转中心 $C$ 指向 `base_link`”的水平偏置 $(dx_{C\to B},\ dy_{C\to B})$（表达在 `base_link` 系）：
>        $$\text{offset}.x = x_c + dx_{C\to B}, \qquad \text{offset}.y = y_c + dy_{C\to B}$$
>      - **方式 2（手工绕 `base_link` 竖轴转）**：关电机，在 `base_link` 正下方地面贴十字标记，手动搬着狗始终让 `base_link` 压在十字标正上方原地转超 `180°`，此时脚本输出的 `x, y` 直接就是 `base_link` 的水平杆臂。
>    - **核心原则**：定位算法本身完全不要求 `base_link` 在旋转中心，只要 `common.body.offset` 精确指向**控制器所认的 `base_link`**（不要为凑旋转中心擅自换参考点），位姿与速度杆臂补偿就是严格正确的。

### 3.2 必改项 2：自车 3D 点云剔除盒 CropBox（[src/config/lio.yaml](../config/lio.yaml) → `sensor.crop_box`）

机器狗走路时，机身、支架、四条腿甚至轮子都会落在 Mid-360 视野内。如果不把狗自身点云裁掉，前端会把晃动的腿当成静态环境，导致**建图重影、里程计漂移、看门狗误触发**。

1. `sensor.crop_box` 定义在**原始雷达坐标系 `L`** 下（在去畸变之前执行）：
   - **正装时**：`+x` 向前、`+y` 向左、`+z` 向上；
   - **倒装（`roll=180°`）时**：`+x` 向前、`+y` 向右、`+z` 向下。
2. 拿卷尺以雷达中心为原点，量出能刚好包住新狗**整个机身 + 支架 + 四条腿活动包络**的最小盒 `[x_min, y_min, z_min]` 和最大盒 `[x_max, y_max, z_max]`，填入：
   ```yaml
   sensor:
     minimum_range: 0.25 # 若雷达前方紧贴支架，可适当调大到 0.30；需要看近距桩面则保持 0.25
     crop_box:
       enabled: true
       min: [-0.65, -0.34, -0.08] # 按新狗实测轮廓改！
       max: [0.22, 0.34, 0.48]    # 按新狗实测轮廓改！前方别裁太远以免切掉近处障碍物
   ```
3. **怎么确认改对了**：第 4 步通电后在 RViz 看点云，确保狗自身和四条腿的点云干干净净消失，同时地面与前方障碍物清晰保留。

### 3.3 必改项 3：新狗身高与起台冷启动参数（[src/config/backend.yaml](../config/backend.yaml) → `startup_hint`）

根据你的使用场景二选一：

- **场景 A：新狗要跑固定六桩 / 固定起点起台任务**
  修改 `src/config/backend.yaml` 的 `startup_hint` 段和 `prior_map.bundle.sensor_heights`：
  - `startup_hint.x / y / yaw_deg`：起点位置与机头朝向（六桩默认 `0.0, 0.0, 0.0`）；
  - `startup_hint.z`：起台顶面高度 + **新狗常规站立时 `base` 离起台面的高度**（例如台高 `0.20 m` + 新狗站高 `0.35 m` → 填 `0.55`）；
  - `startup_hint.max_z_error` 与 `z_offsets`：确保能覆盖新狗从**趴地**到**最高站立**的整个高度跨度（默认 `max_z_error: 0.40`，`z_offsets: [0.0, -0.15, 0.15, 0.25]`）；
  - `prior_map.bundle.sensor_heights`（仅加载单 `.pcd` 文件时生效）：填新狗从趴地到最高站立对应的 **IMU 离地高度**（即 `base.z + base_to_imu_z`）的三档典型值；
  - **切勿改动** `common.scan_context.lidar_height: 2.0`（低于身高会导致地面点被截断、引发描述子 90° 误匹配）。
- **场景 B：普通室内/走廊/未知起点自由测试**
  配置文件可以不动，第 6 步启动定位时直接在命令行加 `startup_hint:=false` 即可关闭起台约束，使用 360° 全局重定位。

### 3.4 必改项 4：对外输出话题与坐标系（[src/config/backend.yaml](../config/backend.yaml) → `output.stones`）

- 如果对接 `AT_sim2real` 固定六桩控制器：**不要改**，保持默认：
  - `odom_topic: /dog_w1/stones_odom`
  - `frame_id: stones_start`
  - `child_frame_id: base`
  - `max_rate_hz: 100.0`
- 如果新狗是自研控制程序，希望用自定义话题名或坐标系名，直接在 `output.stones` 下修改对应字段即可；看门狗阈值（`output.stones.watchdog`）建议先保持默认，跑稳后再按需求微调。

---

## 第 4 步：上电体检（先确认驱动、IMU、前端与 CropBox 正常）

先不要急着建图或对接控制器，先确认雷达数据流和前端工作正常。

打开**终端 1**（先用建图模式 + RViz 预览，该模式默认关闭 `/dog_w1/stones_odom` 不会误喂控制器）：
```bash
cd dogdingwei
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch bringup dogdingwei.launch.py \
  mode:=mapping \
  save_directory:=src/maps/test_check_bundle \
  rviz:=true
```

打开**终端 2**检查 3 件事：
```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# 1. 检查点云频率（默认约 10 Hz；若启动传了 publish_freq:=20.0 则约 20 Hz）
ros2 topic hz /livox/lidar

# 2. 检查内置 IMU 频率（Mid-360 应稳定在约 200 Hz）
ros2 topic hz /livox/imu

# 3. 检查前端是否顺利完成静止初始化并输出里程计
ros2 topic hz /frontend/odometry
```

同时观察终端 1 和 RViz：
1. 机器狗**静止放稳 2–3 秒**后，终端应打印 `first synchronized front-end frame: ... points=...`；
2. 观察点云里狗机身和四条腿的位置有没有自车杂点；如果有，按 `Ctrl+C` 停掉，回去调大 [src/config/lio.yaml](../config/lio.yaml) 的 `sensor.crop_box`，再重开确认（改完 yaml 无需重编译）；
3. 轻轻端起或推动机器狗走 1–2 米，看 RViz 轨迹是否丝滑跟随、没有乱飞。

检查完成后按 `Ctrl+C` 退出，并删掉这次测试用的临时目录 `rm -rf src/maps/test_check_bundle`。

> **本步验收**：`/livox/lidar` 稳定 10 Hz、`/livox/imu` 稳定 200 Hz、前端正常出帧、RViz 里无自车机身/腿部残留杂点。

---

## 第 5 步：采集场地先验地图（建图模式）

### 5.1 启动建图
```bash
cd dogdingwei
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch bringup dogdingwei.launch.py \
  mode:=mapping \
  save_directory:=src/maps/stones_raw_bundle \
  rviz:=true
```
- **体素密度调节**：建图模式默认使用 `0.15 m` 体素与较宽松的关键帧间隔（避免原地积压过多点云）。如果觉得点还是太多或想更精细，可附带 `map_voxel_resolution:=0.20` 或 `0.10`；如果机载电脑 CPU 吃紧，把 `rviz:=true` 改成 `rviz:=false`。

### 5.2 采集操作规范（直接决定后续定位精度！）
1. **静置启动**：启动后让机器狗在起点保持完全静止 **3 秒以上**，等终端确认前端完成初始化再移动。
2. **慢速平稳**：遥控或搬运机器狗以低速平稳移动，**避免原地猛甩头和剧烈磕碰**。
3. **双高度覆盖（非常重要！）**：如果后续希望机器狗**趴地**和**站立**都能直接冷启动定位，请用**低姿（趴地/低站）**和**高姿（正常站立）**各沿场地走一遍（至少覆盖起点和关键通道），让地图包里的关键帧描述子同时包含两个视角的几何特征。
4. **尽量形成回环并清空行人**：尽量从起点走到终点再走回起点闭合回环；建图期间不要让人在雷达附近走来走去。
5. **正确保存退出**：采完后在终端按一次 **`Ctrl+C`**，**等待程序自己打印保存完成并退出**（绝对不要直接关电源或 `kill -9`，否则地图包写不完整！）。

### 5.3 检查建图产物
确认 `src/maps/stones_raw_bundle/` 目录下至少包含：
- `keyframes.txt`
- `clouds/`（关键帧局部点云 `.pcd`）
- `sc_descriptors.bin`（Scan Context 描述子）
- `map.pcd`（合并后的全局点云，用来看图和对齐选点）

> **可选去动态杂点**：如果建图时不小心扫进了路过的行人，可以用内置工具离线清理后再做对齐：
> ```bash
> ros2 run backend clean_map_bundle \
>   --in src/maps/stones_raw_bundle \
>   --out src/maps/stones_clean_bundle
> ```

> **本步验收**：`src/maps/stones_raw_bundle` 目录生成完整，用 CloudCompare / RViz 打开 `map.pcd` 可清晰看到场地地面、墙体与障碍物，无重影和扭曲。

---

## 第 6 步：地图坐标系对齐（两条路线按需选择）

### 路线 A：新狗刚搭好，想先在房间/走廊里快速跑通定位看效果
不需要对齐场地坐标，直接加载刚建好的原始地图包，**但启动命令里必须加 `startup_hint:=false`**：
```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch bringup dogdingwei.launch.py \
  mode:=localization \
  prior_map:=src/maps/stones_raw_bundle \
  startup_hint:=false \
  rviz:=true
```
> **为什么要加 `startup_hint:=false`？**
> 默认配置是为对齐到 `stones_start` 的正式六桩场地准备的，它要求开机时机器人在起台中心 `(0, 0)` 且 `imu.z ≈ 0.69 m`、朝向 `0° ± 35°`。未对齐的原始地图包起点通常在 `z ≈ 0 m`，不加 `startup_hint:=false` 会被位置先验守卫一直拒收并报 `startup_hint position-prior verification failed`。加上 `startup_hint:=false` 后会自动放开 360° 全局重定位。

### 路线 B：正式跑固定六桩 / 需要严格对齐到场地坐标系 `stones_start`
正式过桩要求定位输出严格位于 `stones_start` 系（原点在起台中心地面投影、`+X` 严格指向终台、`+Y` 向左、`+Z` 竖直向上），且场地轴线偏角 `< 0.18°`。**严禁使用 6-DOF ICP 破坏重力竖直**，必须使用内置 4-DOF 工具 `align_stones_map`。

#### 方式 1（推荐，精度最高）：多地标 CSV 4-DOF 最小二乘对齐
1. 用 CloudCompare（或 RViz）打开 `src/maps/stones_raw_bundle/map.pcd`，依次拾取**起台、1–6 号桩、终台顶面中心**的 `(map_x, map_y, map_z)` 坐标，保存为 `src/maps/landmarks.csv`：
   ```csv
   name,map_x,map_y,map_z
   start_platform,0.120,-0.045,0.012
   stone_1_left,0.919,0.157,0.011
   stone_2_right,1.220,-0.242,0.013
   stone_3_left,1.518,0.158,0.012
   stone_4_right,1.819,-0.241,0.012
   stone_5_left,2.118,0.159,0.013
   stone_6_right,2.420,-0.240,0.012
   end_platform,3.219,-0.041,0.012
   ```
   - 4 列格式会自动匹配下表的标准六桩坐标；如果新场地桩位与标准值不同，请使用 7 列格式 `name,map_x,map_y,map_z,stones_x,stones_y,stones_z` 填入你的实测真值。

   | 地标名 (`name`) | 标准 `stones_start` 坐标 `(x, y, z)`（单位 m） |
   | --- | --- |
   | `start_platform` | `(0.00, 0.00, 0.20)` |
   | `stone_1_left` | `(0.80, +0.20, 0.20)` |
   | `stone_2_right` | `(1.10, -0.20, 0.20)` |
   | `stone_3_left` | `(1.40, +0.20, 0.20)` |
   | `stone_4_right` | `(1.70, -0.20, 0.20)` |
   | `stone_5_left` | `(2.00, +0.20, 0.20)` |
   | `stone_6_right` | `(2.30, -0.20, 0.20)` |
   | `end_platform` | `(3.10, 0.00, 0.20)` |

2. 运行 4-DOF 对齐生成正式先验地图包：
   ```bash
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ros2 run backend align_stones_map \
     --in src/maps/stones_raw_bundle \
     --out src/maps/stones_aligned_bundle \
     --correspondences src/maps/landmarks.csv
   ```
3. 查看终端打印的 `RMSE`、`XY RMSE`、`Z RMSE` 和每个桩的残差（理想应在厘米级以内；若某颗桩残差特别大，检查是不是选错点或物理桩摆歪了）。

#### 方式 2（快速）：起台 + 终台两点对齐
如果只想先快速对齐验证，只需拾取起台顶面中心 `(sx, sy, sz)` 和终台顶面中心 `(ex, ey, ez)`：
```bash
ros2 run backend align_stones_map \
  --in src/maps/stones_raw_bundle \
  --out src/maps/stones_aligned_bundle \
  --start-top <sx> <sy> <sz> \
  --end-top <ex> <ey> <ez> \
  --platform-top-z 0.20
```
（若同时实测了地面高度 `<gz>`，追加 `--ground-z <gz>`。）

> **小技巧（场地微移免重新建图）**：以后如果比赛场地整体挪动了几厘米但周围环境没变，无需重新建图，只需去掉 `--in/--out` 跑一次 `align_stones_map`，把终端打印的 `x, y, z, yaw_deg` 填进 `src/config/backend.yaml` 的 `output.stones.map_to_stones` 即可。

---

## 第 7 步：正式启动定位 & 上电机前必做的 5 项验收

### 7.1 正式一键启动命令（驱动 + 前端 + 后端）
将新狗放到起台中心、机头大致朝向终台 `+X` 方向（偏航误差在 `±25°` 以内，趴地或站立均可），执行：
```bash
cd dogdingwei
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch bringup dogdingwei.launch.py \
  mode:=localization \
  prior_map:=src/maps/stones_aligned_bundle
```
- **注意传目录名**：`prior_map:=src/maps/stones_aligned_bundle`（传**文件夹路径**，不要加 `/map.pcd`！只有当你确实只有第三方给的单个 `.pcd` 文件时才传 `.pcd` 路径）。
- **常用可选参数**：
  - `publish_freq:=20.0`：切换 Mid-360 为 20 Hz 对比测试（默认 10 Hz）；
  - `driver:=false`：外部已经单独起了 `livox_ros_driver2` 时关闭内置驱动；
  - `rviz:=true`：调试可视化（正式跑实机任务时建议关闭，避免占机载工控机 CPU）。

### 7.2 上电机前必须全部通过的 5 项体检（手搬狗即可测）

#### 体检 1：查诊断状态（最直观的健康仪表盘）
```bash
ros2 topic echo /dog_w1/stones_diagnostics --once
```
逐项确认 JSON 输出满足：
- `"backend_status": "NORMAL"`（若还是 `"INITIALIZING"`，稍等几秒看是否收敛）
- `"stones_active": true`
- `"fault_latched": false`
- `"within_start_box": true`（仅正式对齐起台时检查）
- `"age_ms"` `< 30`（且不为负值）
- `"output_hz"` 在 `50`–`100` 之间（默认接近 `100`）

#### 体检 2：查对外话题频率、QoS 与内容
```bash
ros2 topic info /dog_w1/stones_odom --verbose
ros2 topic hz /dog_w1/stones_odom
ros2 topic echo /dog_w1/stones_odom --once --qos-reliability best_effort
```
确认：
- 发布方 QoS 为 `BEST_EFFORT`、`KEEP_LAST (1)`；
- `header.frame_id` 为 `stones_start`（**无前导斜杠**），`child_frame_id` 为 `base`；
- 位置坐标与狗实际所处位置吻合（在起台中心时 `x ≈ 0, y ≈ 0, z ≈ 你的起台+机身高度`）。

#### 体检 3：方向、单位与速度坐标系（防止外参装反！）
用手稳稳搬动机器狗（动作缓慢，避免触发单步跳变保护）：
1. 朝终台前推 0.5 m → `pose.position.x` 应增加约 `+0.5`；
2. 朝机身左侧平移 0.3 m → `pose.position.y` 应增加约 `+0.3`；
3. 垂直向上抬高 0.2 m → `pose.position.z` 应增加约 `+0.2`；
4. 逆时针向左转头 → `base_pose_stones` 的第 6 个数（yaw_deg）应为**正**；
5. **关键速度系检验**：把机头左转 90° 后沿着**机头前方**匀速推，观察 `pose.position.y` 增大，同时 **`twist.twist.linear.x` 为正**（说明线速度正确表达在**机体系 `base`**，而不是世界系）。

#### 体检 4：外参杆臂补偿验证（检验 `common.body.offset` 准不准）
让机器狗的 **`base_link` 原点**基本留在原地（可在 `base_link` 正下方地面贴个标记点），用手绕着 `base_link` 这条竖轴原地左右旋转 30°、前后俯仰 10°：
- **合格**：`pose.position` 几乎原地不动，`twist.twist.linear` 接近 0，无明显尖峰；
- **注意（若 `base_link` 不是狗自身原地转弯的旋转中心 $C$）**：如果让狗靠四条腿自己原地转，则 `base_link` 物理上本来就会画半径 $d = \|r_{C\to B}\|$ 的圆弧（转 180° 位移约 $2d$）并带有切向速度 $v_B = \omega \times r_{C\to B}$，这属于正常物理现象，不要误判为外参错误；请用手专门绕 `base_link` 轴转来验证，或核对转 180° 后位移是否等于 $2d$；
- **异常排查**：
  - 绕 `base_link` 转动时位置仍明显画圆弧或线速度冒大尖峰 → `common.body.offset` 数值量错了，或**正负号写反了**；
  - 抬高机身时 `z` 反而变小、或左转时 `yaw` 变负 → `common.body.rotation` 的倒装/正装角度配错了。

#### 体检 5：60 秒静置指标评估（一键生成验收报告）
让狗在起台静止不动 60 秒，运行自带评估脚本：
```bash
python3 scripts/evaluate_stones_odom.py --live --duration 60 --stationary --report-out live_60s.md
cat live_60s.md
```
重点看报告里的硬指标：
- 频率 `50–100 Hz`，最大帧间隔 `≤ 50 ms`；
- 数据年龄 P95 `≤ 30 ms`、Max `≤ 50 ms`，无负值；
- 静止三轴线速度 P95 `≤ 0.02 m/s`。

---

## 第 8 步：对接机器狗控制器 & 运行时故障恢复

### 8.1 定位栈对外接口契约一览
只要第 7 步的那一条 `ros2 launch bringup dogdingwei.launch.py ...` 启动并进入 `NORMAL`，**定位侧需要提供给控制器的全部话题与服务就已经就绪**，无需额外起其他转换节点：

| 类型 | 名称 | ROS 2 类型 | 说明 |
| --- | --- | --- | --- |
| 发布 | `/dog_w1/stones_odom` | `nav_msgs/msg/Odometry` | **控制器唯一需要订阅的话题**：`SensorDataQoS().keep_last(1)`（Best Effort），100 Hz，`frame_id="stones_start"`，`child_frame_id="base"`，线/角速度均在 **`base` 机体系** |
| 发布 | `/dog_w1/stones_diagnostics` | `std_msgs/msg/String` | `Reliable + TransientLocal`，JSON 诊断（状态、频率、龄期、看门狗锁存原因） |
| 服务 | `/dog_w1/stones_reset` | `std_srvs/srv/Trigger` | 故障锁存后显式复位看门狗并重新在起台冷启动 |
| 服务 | `/localization_reset` | `std_srvs/srv/Trigger` | 完整复位前端 ZLIO 与后端状态（雷达断电重连后使用） |

> 如果定位节点和机器狗控制器跑在两台电脑上，请确保两机处于同一个 `ROS_DOMAIN_ID`、同一局域网、且已做时钟同步。

### 8.2 看门狗保护与故障锁存恢复（现场必懂！）
为了保证机器狗过桩安全，本程序内置了**平衡严格型安全看门狗**：
- 容忍 1–2 帧瞬时遮挡不会误停；
- 但一旦出现：**定位退化到 `SUSPECT`/`LOST`、雷达断流 `> 0.35 s`、先验配准超时 `> 1.2 s`、单步位置跳变 `> 0.06 m` 或姿态跳变 `> 5°`、时间戳异常/停滞**，后端会**立刻停发 `/dog_w1/stones_odom` 并锁存故障**（并在 `/dog_w1/stones_diagnostics` 的 `fault_reason` 里写明原因），让控制器在 100 ms 内安全停车，绝不把错误跳变位姿发给腿部控制器。

**锁存后如何恢复？**
1. **严禁在障碍/桩列中途强行复位！** 必须先停止任务，把狗放回起台安全位置；
2. 先看一眼报错原因：`ros2 topic echo /dog_w1/stones_diagnostics --once`；
3. 调用复位服务解锁并重新进入起台冷启动：
   ```bash
   ros2 service call /dog_w1/stones_reset std_srvs/srv/Trigger {}
   ```
   （如果刚才发生过雷达掉电重连或前端异常停机，直接调全局复位：`ros2 service call /localization_reset std_srvs/srv/Trigger {}`。）
4. 再次查看 `/dog_w1/stones_diagnostics`，确认恢复为 `backend_status == "NORMAL"` 且 `fault_latched == false` 后再重新启动任务。

---

## 第 9 步：新人高频踩坑速查表（FAQ）

| 现象 / 报错 | 最常见原因 | 解决办法 |
| --- | --- | --- |
| `colcon test` 报错或全部跳过 pytest 用例 | 用户目录装了与系统冲突的 `anyio` pytest 插件 | 编译与测试前先执行 `export PYTEST_ADDOPTS="-p no:anyio"`；若之前没带该变量编译过，加 `--cmake-force-configure` 重编 |
| 改了 `dogdingwei.launch.py` 或 `backend.launch.py` 没生效 | `.launch.py` 在 CMake 中是拷贝安装而非软链 | 执行 `colcon build --symlink-install --packages-select backend bringup` |
| 启动报 `Prior map does not exist: .../map.pcd` | 还没建图/对齐，或误把 `.pcd` 拼到了目录后面 | 传地图包**目录路径**，如 `prior_map:=src/maps/stones_aligned_bundle`；未建图请先用 `mode:=mapping` |
| 定位一直刷 `startup_hint position-prior verification failed` | 1) 用未对齐的原始地图但没关 `startup_hint`；<br>2) 狗没放起台中心/偏航超 35°/新狗身高与 `startup_hint.z` 差超 0.40 m | 原始图测试加 `startup_hint:=false`；正式对齐图则把狗摆正回起台，并按新狗身高更新 `backend.yaml` 的 `startup_hint.z` |
| `/livox/lidar` 没数据（0 Hz） | 工控机网卡静态 IP 没配好，或 `mid360_net.json` 里的 4 个 `host_net_info` IP / 雷达 IP 填错，或防火墙拦截 UDP | 先 `ping <雷达IP>`；核对 `src/config/mid360_net.json` 的 4 个 host IP 和 `lidar_configs[0].ip`；放行 UDP `56100–56501` |
| `ros2 topic echo /dog_w1/stones_odom` 啥也不打印 | 1) 没指定 `best_effort` QoS；<br>2) 后端还在 `INITIALIZING` 或看门狗已锁存 | 加上 `--qos-reliability best_effort`，并用 `ros2 topic echo /dog_w1/stones_diagnostics --once` 看当前状态与 `fault_reason` |
| 一转弯定位就飘、位置画圆弧或速度跳变 | `common.body.offset` 正负号写反、数值没量准，或 `crop_box` 没把腿和机身裁干净 | 回第 3.1 / 3.2 步重新核对外参符号（必须是 `imu -> base`）并在 RViz 检查 `crop_box` |
| 建图点云太密不好处理 / 机载电脑卡顿 | 体素太小或实车跑任务时在机载电脑开了 RViz | 建图默认体素已设为 `0.15 m`，可再传 `map_voxel_resolution:=0.20`；正式定位关闭 `rviz:=false` |
| 启动直接抛 YAML 未知键异常 | 手改 `backend.yaml` 或 `lio.yaml` 时拼错键名或加了自定义字段 | 用 `git diff src/config/` 核对拼写，只修改已存在的参数键 |
ros2 launch bringup dogdingwei.launch.py mode:=localization prior_map:=src/maps/stones_aligned_bundle/map.pcd