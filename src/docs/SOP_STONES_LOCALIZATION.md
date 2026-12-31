# `dog_w1` 固定六桩雷达定位现场标定、建图、对齐与联调 SOP

> 适用范围：`AT_sim2real` 实机按键 `5` 固定六桩模式（对应 `lida.md` 全部对接与联调要求）。
> 本文档提供从雷达上电、外参复核、建图、4-DOF 场地对齐、启动恢复到 6 步联调验收的可复现操作步骤。

---

## 一、雷达网络配置与采样频率切换（10 Hz / 20 Hz）

1. **修改雷达与本机 IP**：编辑 `src/config/mid360_net.json`：
   - `host_net_info.*_ip`：运行定位与驱动的工控机网卡静态 IP（默认 `192.168.1.50`）；
   - `lidar_configs[0].ip`：Livox Mid-360 实际 IP（通常为 `192.168.1.1xx`，末尾两位为雷达 SN 后两位）。
2. **默认 20 Hz 与 10 Hz 对照**：
   - 默认以 `20 Hz` 打包点云，与闭环仿真一致。独立核对 IMU 频率和控制机接收延迟。
   - 切换至 `10 Hz` 可增加单帧点数，切换后需重新测量时延和动态误差。
     ```bash
     ros2 launch bringup dogdingwei.launch.py mode:=localization publish_freq:=10.0
     ```
   - 也可以在外部独立启动驱动时传入 `driver:=false` 禁用内置驱动。

---

## 二、时钟同步方案与时间戳核验

当前控制器每帧检查接收间隔和时间戳。
- 单调时钟接收间隔 `≤ 20 ms`（联调目标 `≤ 10 ms`）；
- `−2 ms ≤ 控制机 ROS 当前时间 − header.stamp ≤ 20 ms`（联调目标 P95 `≤ 5 ms`，Max `≤ 15 ms`，单列负值）。

### 2.1 同机部署（推荐默认方案）
- `dogdingwei` 与 `AT_sim2real` 控制器运行在同一台机载计算机上，共享系统 `CLOCK_REALTIME` 时钟；
- Mid-360 未接入外部硬件 PTP 主时钟时，`livox_ros_driver2` 自动使用本机 ROS 系统时间对点云与 IMU 打标，天然消除跨机钟差；
- 禁止在同一电脑同时开启两个发布 `/dog_w1/stones_odom` 的定位实例。

### 2.2 跨机或硬件 PTP 部署注意事项
- 若将定位与控制器拆分到两台主机，必须在两机间部署 `chrony` 或 `linuxptp`（`ptp4l + phc2sys`），使两机时钟偏移稳定在 `±2 ms` 以内；
- **严防 TAI/UTC 37 秒偏差**：若 Mid-360 接入 PTP grandmaster 且主时钟发布 TAI 时间，而控制器使用 UTC 系统时钟，将导致 `data_age` 恒定偏移 ±37 s 并立即被看门狗与控制器拒绝。接入 PTP 前务必先用 `scripts/evaluate_stones_odom.py --live --duration 10` 检查 `data_age_ms` 的 P50/P95/min 是否落在 `[0, 30] ms` 且无负值。

---

## 三、倒装 Mid-360 外参与杆臂速度补偿复核

### 3.1 标称参数推导（已填入 `src/config/backend.yaml` 唯一真相源）

1. 由 `AT_sim2real` 的 `dog_w1.urdf` 得机身基准点 `base` 到雷达外壳原点 `mid360` 的标称外参：
   - $t_{B,L} = (+0.15, 0.00, +0.20)\ \text{m}$，绕机身 X 轴旋转 `180°`（倒装），即 $R_{B,L} = \text{diag}(1, -1, -1)$；
2. Livox Mid-360 官方手册定义雷达光学原点 `L` 到内部 IMU 原点 `I` 的固定偏移（表达在雷达系 `L` 下）：
   - $t_{L,I}^{(L)} = (+0.011, +0.02329, -0.04412)\ \text{m}$，姿态一致（$R_{L,I} = I$）；
3. 叠加得到 `base -> imu` 标称位置（表达在机身系 `B` 下）：
   $$r_{B \to I}^{(B)} = t_{B,L} + R_{B,L} t_{L,I}^{(L)} = (0.15, 0, 0.20) + (+0.011, -0.02329, +0.04412) = (+0.161, -0.02329, +0.24412)\ \text{m}$$
4. `backend.yaml` 的 `common.body.offset` 定义为从传感器原点 `I` 指向机身原点 `B` 的机身系向量 $r_{I \to B}^{(B)} = -r_{B \to I}^{(B)}$，因此标称配置为：
   - `common.body.rotation`: `{roll_deg: 180.0, pitch_deg: 0.0, yaw_deg: 0.0}`（ZLIO `imu` 到 `base` 的旋转 $R_{B,I}$）
   - `common.body.offset`: `{x: -0.161, y: 0.02329, z: -0.24412}`（单位 m）
5. `backend_node` 原生输出 `/dog_w1/stones_odom` 时自动执行一次且仅一次完整 6-DOF 外参 + 杆臂速度补偿：
   $$T_{S,B} = T_{S,M} \cdot T_{M,I} \cdot T_{I,B}, \qquad \omega_B = R_{B,I}\omega_I, \qquad v_B = R_{B,I}v_I + \omega_B \times r_{I \to B}^{(B)}$$
   该公式与 `lida.md` §5 的 $v_B = R_{S,B}^T v_{I}^{(S)} - \omega_B \times r_{B \to I}^{(B)}$ 严格等价。

### 3.2 实车必做的外参复核与精标定步骤（`lida.md` §8 步骤 4）
- **静态实测核对**：用卷尺/卡尺实测 Mid-360 安装中心相对机器人 `base` 基准点的实际 `(dx, dy, dz)` 及倒装偏航/安装倾角，更新 `src/config/backend.yaml` 中的 `common.body.offset` 与 `common.body.rotation`；
- **原地转体杆臂验证**：将机器人固定在起台已知点，绕 `base` 基准点原地左右旋转 30° 与俯仰 10°，观察 `/dog_w1/stones_odom`：
  - 若出现明显虚假平移（弧线）或 `twist.twist.linear` 速度尖峰，说明 `offset` 存在误差；
  - 若抬升机身时 `z` 减小、或左转时 `yaw` 为负，说明 `common.body.rotation` 倒装角有误；
- **数据驱动精标定（可选）**：当 `body` 安装倾角存在机械加工误差（> 1°）时，可用内置 `ros2 run backend body_calibration_node` 采集多姿态旋转与水平静止段，精确估计 `common.body.rotation` 后回填 `src/config/backend.yaml`。

---

## 四、现场建图与 3D 自车 CropBox 调节

### 4.1 3D 自车 CropBox 核对（`src/config/lio.yaml`）
- 默认配置位于 `src/config/lio.yaml` 的 `sensor.crop_box`（表达在原始 `mid360` 倒装雷达系下，即 `+X` 前、`-Y` 左、`-Z` 上，在 `Input::addScan` 阶段早于 `body_from_lidar` 外参变换执行）：
  - `min: [-0.65, -0.34, -0.08]`，`max: [0.22, 0.34, 0.48]`；
  - 向上（`-Z`）仅裁至 `-0.08 m` 避开支架遮挡，向下（`+Z`）裁至 `+0.48 m` 屏蔽机身躯干、四条腿及轮端，同时 `x_max = +0.22 m` 保留前方近距离桩面与起台边缘。
- 若实车腿长/支架改动导致近距点云被误裁或自车点残留，可在 RViz 中查看前端可视化话题 `/frontend/cloud_registered`（通过 `ros2 launch frontend frontend.launch.py` 启动 `zlio_visualizer`）或开启 `src/config/backend.yaml` 的 `output.world_cloud.enabled: true` 查看 `/localization/lio_world_cloud`，仅调整 `src/config/lio.yaml` 中的 `crop_box.min/max`（无需重编译）。

### 4.2 双高度覆盖建图 SOP（支持趴地 + 站立冷启动）
1. 在确认固定六桩与起/终台已按 `lida.md` §3 实测复核后，启动建图模式：
   ```bash
   ros2 launch bringup dogdingwei.launch.py \
     mode:=mapping \
     save_directory:=src/maps/stones_raw_bundle
   ```
2. **采集路线建议**：
   - 将机器人静止于起台中心等待 ZLIO 静止初始化完成（约 2–3 s）；
   - **低高度（趴地/低姿，机身 `base.z ≈ 0.28–0.35 m`，对应 `imu.z ≈ 0.52–0.59 m`）** 在起台缓慢小幅平移/微转，并沿六桩通道正反慢速平稳推进至终台，再返回起台；
   - **高高度（常规站立 `base.z ≈ 0.45 m` 至高站立 `base.z ≈ 0.70 m`，对应 `imu.z ≈ 0.69–0.94 m`）** 重复起台 → 六桩通道 → 终台 → 起台一次，确保地图包内关键帧与 `ScanContext` 描述子同时覆盖趴地与站立两个视角高度；
   - 尽量保持周围无行人走动；建图结束按 `Ctrl+C`，确认终端输出地图包保存成功。
3. **检查原始地图包**：`src/maps/stones_raw_bundle` 下应包含 `keyframes.txt`、`clouds/*.pcd`、`map.pcd` 与 `sc_descriptors.bin`；若地图中存在临时动态杂点，可先执行 `clean_map_bundle` 离线去动态点。

---

## 五、4-DOF 重力保持对齐到 `stones_start`（严格保证 Z 轴竖直）

以起台中心为原点，终台中心位于 2.70 m 处。轴线偏转 1° 会在终台引入约 4.71 cm 横向误差；为将轴线误差控制在 1 cm 内，要求轴线偏角 `< 0.18°`。**严禁**使用 6-DOF ICP 破坏重力对齐（否则会引入虚假 roll/pitch），统一使用内置 4-DOF（SE(2)+Z）工具 `align_stones_map`。

### 5.1 方式 A：多地标 4-DOF 最小二乘对齐（推荐，精度最高）
1. 在点云查看器（如 CloudCompare / RViz）中打开 `src/maps/stones_raw_bundle/map.pcd`，拾取起台、1–6 号桩及终台顶面中心坐标，整理为 4 列 CSV 文件（例如 `src/maps/landmarks.csv`）：
   ```csv
   name,map_x,map_y,map_z
   start_platform,0.120,-0.045,0.012
   stone_1_left,0.719,0.157,0.011
   stone_2_right,1.020,-0.242,0.013
   stone_3_left,1.318,0.158,0.012
   stone_4_right,1.619,-0.241,0.012
   stone_5_left,1.918,0.159,0.013
   stone_6_right,2.220,-0.240,0.012
   end_platform,2.819,-0.041,0.012
   ```
   - 4 列模式匹配本版六桩标称坐标，桩心 X 为 0.60、0.90、1.20、1.50、1.80、2.10 m，Y 从 +0.20 m 开始左右交替，顶部 Z 为 0.20 m。转成策略坐标时控制器会统一加 0.20 m 的 X 偏置；若现场实测桩位与标称存在微小差异，也可使用 7 列格式 `name,map_x,map_y,map_z,stones_x,stones_y,stones_z` 填入实测场地真值。
2. 执行 4-DOF 对齐并生成完整地图包（同步更新关键帧位姿、`map.pcd` 与描述子）：
   ```bash
   ros2 run backend align_stones_map \
     --in src/maps/stones_raw_bundle \
     --out src/maps/stones_aligned_bundle \
     --correspondences src/maps/landmarks.csv
   ```
3. 核对终端输出的 `RMSE`、`XY RMSE`、`Z RMSE` 与每颗桩残差（单桩残差异常大时优先检查物理桩位是否偏移）。

### 5.2 方式 B：起台 + 终台两点快速对齐
```bash
ros2 run backend align_stones_map \
  --in src/maps/stones_raw_bundle \
  --out src/maps/stones_aligned_bundle \
  --start-top <sx> <sy> <sz> \
  --end-top <ex> <ey> <ez> \
  --platform-top-z 0.20
```
若已实测场地地面高度 `<gz>`，可附加 `--ground-z <gz>` 直接锚定 `z = 0` 地面基准。

### 沟壑地图对齐

单独执行 `ros2 launch bringup dogdingwei.launch.py course:=gap mode:=mapping save_directory:=src/maps/gap_raw_bundle` 建图。测量黄色启动区 2 与对岸平台的顶面中心，分别代入下列命令。检查两中心相距 1.16 m，顶高 0.36 m，沟沿位于 X = 0.40 和 0.76 m。现场尺寸不符时先核对场地与模型。

```bash
ros2 run backend align_stones_map \
  --in src/maps/gap_raw_bundle \
  --out src/maps/gap_aligned_bundle \
  --start-top <sx> <sy> <sz> \
  --end-top <ex> <ey> <ez> \
  --expected-distance 1.16 --platform-top-z 0.36
```

沟壑以 `gap_start` 发布，不加 X 偏置。下文中的 `/dog_w1/stones_*` 对应替换为 `/dog_w1/gap_*`，评估脚本加 `--course gap`。按键 4 需在控制器端显式启用。两种模式都先核对起点包络，要求 |X| ≤ 0.08 m、|Y| ≤ 0.09 m，机身前向单位向量的 X 分量 ≥ 0.90、Y 分量绝对值 ≤ 0.18。

### 5.3 场地整体微移免重做地图：运行时 `map_to_stones` 微调
- 省略 `--in/--out` 运行 `align_stones_map` 可进入仅解算模式，直接打印 `src/config/backend.yaml` 的 `output.stones.map_to_stones` 配置段（`x, y, z, yaw_deg`）；
- 当场地整体轻微挪动而环境结构未变时，仅需把解算出的微调偏置填入 `src/config/backend.yaml` 的 `output.stones.map_to_stones`（默认全零），无需重新建图或重建地图包。
- 若已有第三方生成的单 `.pcd` 静态地图，既可用 `align_stones_map --in raw.pcd --out aligned.pcd ...` 对齐，也可直接将 `prior_map` 指向单 `.pcd` 文件（后端会使用 `prior_map.bundle.sensor_heights: [0.45, 0.70, 0.95]` 自动构建覆盖趴/站双姿态的多高度层查询描述子）。

---

## 六、上台冷启动、看门狗锁存与恢复流程

1. **上台冷启动（支持趴地或站立双姿态）**：
   - 将机器人置于起台中心（大致对准 `+X` 终台方向，偏航误差在 `±25°` 内），无论是趴地（`base.z ≈ 0.28–0.35 m`）还是站立（`base.z ≈ 0.45–0.70 m`）姿态均可直接启动定位节点；
   - `src/config/backend.yaml` 默认开启 `startup_hint`（`(0, 0, yaw=0)`，`allow_yaw_sweep_fallback: false` + `max_yaw_error_deg: 35.0` 防止对称桩列 90°/180° 翻转，`use_z: false` + `max_z_error: 0.40 m` + `z_offsets: [0.0, -0.15, 0.15, 0.25]` 覆盖趴/站全高度差，并自动复用 ZLIO 重力对齐横滚/俯仰初值）；
   - 通过 `ros2 topic echo /dog_w1/stones_diagnostics --once` 确认 `backend_status == "NORMAL"`、`fault_latched == false`、`within_start_box == true` 后，方可由控制侧按键 `5` 进入过桩。
2. **安全看门狗行为（平衡严格型）**：
   - 过桩途中已禁用自动全局重定位（`automatic_when_suspect: false`、`automatic_when_lost: false`、`global_fallback_candidates: 0`）；
   - 容忍 1–2 帧瞬时腿部遮挡（`conflicts_before_suspect: 3`、`max_consecutive_bad_lidar_frames: 3`）；
   - 一旦触发 `SUSPECT/LOST`、LiDAR 断流 `> 0.35 s`、先验配准超时 `> 1.2 s`、单步跳变 `> 0.06 m` 或 `> 5°`、时间戳回退/冻结/超期/超前或数据非有限值，节点将**立即停发 `/dog_w1/stones_odom` 并锁存故障状态**，同时在 `/dog_w1/stones_diagnostics` 上报 `fault_reason`（控制器在接收间隔超过 20 ms 后拒绝陈旧位姿并请求回站立，悬腿中断仍有失稳风险）。
3. **故障锁存后的显式恢复**：
   - 严禁在桩列中途重置原点。必须先停止过桩并将机器人撤回起台安全位置；
   - 调用复位服务清除看门狗锁存并重新进入起台冷启动先验（若前端 ZLIO 处于 `Failed/Interrupted` 停机状态，该服务会自动发起协调重置并在新代次落位后解锁；若尚在 `reset.min_gap` 冷却期内则会明确返回 `success=false` 并保持锁存）：
     ```bash
     ros2 service call /dog_w1/stones_reset std_srvs/srv/Trigger {}
     ```
   - 若前端 ZLIO 仍需人工强制重启（如雷达断电重连），可直接调用全局重置服务：
     ```bash
     ros2 service call /localization_reset std_srvs/srv/Trigger {}
     ```

---

## 七、`lida.md` §8 六步联调与交付清单

在控制机上按顺序完成全部 6 步验证并保留录包与报告：

| 步骤 | 执行方式与验证命令 | 验收判定 |
| --- | --- | --- |
| 1. 静态对齐与 60 s 静置 | 机器人在起台已知标记点静置 60 s；录制 `ros2 bag record /dog_w1/stones_odom /dog_w1/stones_diagnostics`；执行 `python3 scripts/evaluate_stones_odom.py --bag <bag> --stationary --reference <static_ref.csv> --report-out step1_static.md`；重复冷启动 3 次 | 频率 190–210 Hz，最大间隔 ≤ 10 ms，年龄 P95 ≤ 5 ms / Max ≤ 15 ms（负值单列），静止三轴速度 P95 ≤ 0.02 m/s，重复冷启动坐标一致 |
| 2. 方向与单位 | 在起台/平地沿 `+X/+Y/+Z` 移动已知距离并左转 | 朝终台 `x` 增，向左 `y` 增，抬高 `z` 增，左转 `yaw` 为正 |
| 3. 速度坐标系 | 离线将机头左转 90° 后沿机头方向匀速推动 | 场地 `y` 增大，`twist.twist.linear.x` 主要为正（机体系前向） |
| 4. 外参杆臂 | 绕已知机身 `base` 基准点原地旋转与俯仰 | 无虚假弧线平移、无速度尖峰、高度方向正确 |
| 5. 整程定位 | 用测量工装沿六桩路线移动至终台，录制整程 rosbag2，使用 `evaluate_stones_odom.py --bag <bag> --reference <ref.csv> --field-axis-error-deg <deg> --report-out step5_full.md` | 起/中/终台坐标误差 P95 ≤ 0.005 m，姿态 P95 ≤ 0.3°，场地轴线偏角 ≤ 0.18°，全程无重置/跳桩/失锁 |
| 6. 故障回放 | 在隔离域执行：`ROS_DOMAIN_ID=99 python3 scripts/fault_injection_replay.py --scenario all`（测控制器拒绝）及 `ROS_DOMAIN_ID=99 python3 scripts/fault_injection_replay.py --scenario jump_backend --launch-backend --self-verify`（一键拉起隔离 `backend_node` 验证雷达侧拦截跳变/断流/回退与复位恢复） | 控制器正确拒绝前 4 类故障；`backend_node` 拦截跳变且不泄漏至 `/dog_w1/stones_odom` |

**交付物核对清单（对应 `lida.md` §8）**：
- [ ] 定位工作空间代码、依赖与中文注释 YAML 参数（`dogdingwei` 工作空间）；
- [ ] 实测外参记录（`src/config/backend.yaml` 的 `common.body.rotation` / `offset` 与测量记录）；
- [ ] 场地对齐地图包与 `align_stones_map` 残差记录；
- [ ] 正常过桩与失锁触发的样例 `rosbag2`；
- [ ] `evaluate_stones_odom.py` 生成的误差与延迟报告（若仅做静态标记测试，报告已自动注明动态精度为未测）。
