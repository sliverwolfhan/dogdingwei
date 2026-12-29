# 六桩与沟壑现场地图包

本目录用于存放建图产出与对齐后的场地地图包：

- `stones_raw_bundle/`：建图模式（`mode:=mapping`）保存的原始关键帧地图包（含 `keyframes.txt`、`clouds/`、`sc_descriptors.bin`、`map.pcd`）。
- `stones_aligned_bundle/`：经 `align_stones_map` 执行 4-DOF 重力保持对齐至 `stones_start` 后的先验地图包（默认定位模式加载路径）。
- `gap_raw_bundle/` 和 `gap_aligned_bundle/` 对应沟壑原始与对齐地图。以启动区 2 中心为水平原点，对岸平台中心为 (1.16, 0, 0.36) m。仿真地图另存到本机缓存目录。
- 亦支持直接将单个对齐后的 `.pcd` 路径传给 `prior_map:=src/maps/stones_aligned.pcd`，后端将自动按 `src/config/backend.yaml` 中的 `prior_map.bundle.sensor_heights: [0.45, 0.70, 0.95]` 生成覆盖趴/站双姿态的多高度层缓存地图包。

具体建图与对齐步骤请见 `src/docs/SOP_STONES_LOCALIZATION.md`。
