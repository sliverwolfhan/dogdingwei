#!/usr/bin/env python3
"""dog_w1 双场景定位联调评估脚本（对应 AT_sim2real lida.md §4 / §6 / §7 / §8）。

支持两种数据源：
  1. 离线 rosbag2 目录（--bag <bag_dir>），同时解析 /dog_w1/stones_odom 与 /dog_w1/stones_diagnostics；
  2. 在线 ROS 2 实时订阅（--live --duration <sec>），使用与控制器一致的 SensorDataQoS().keep_last(1)。

输出内容：
  - lida.md §4/§6 控制器硬性检查（frame_id、有限值、四元数模长、接收间隔 <= 20 ms、数据年龄 [-2, 20] ms、全程包络、首帧起台包络）
  - lida.md §7 联调指标（190–210 Hz 频率、最大间隔 <= 10 ms、年龄 P95 <= 5 ms / max <= 15 ms 且单列负值、连续性与跳变统计）
  - 可选 --stationary 静止漂移与三轴速度 P95 <= 0.02 m/s 评估
  - 可选 --reference <csv> 独立参考真值位置（<= 0.005 m）与姿态（<= 0.3°）误差评估
  - 可选 --report-out <path.md|path.json> 导出 lida.md §8 交付报告（未提供动态参考时显式标明动态精度未测）
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time
from typing import Any

import numpy as np


def quat_to_rotmat(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def quat_to_rpy_deg(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    R = quat_to_rotmat(qx, qy, qz, qw)
    roll = math.atan2(R[2, 1], R[2, 2])
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    yaw = math.atan2(R[1, 0], R[0, 0])
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def angle_diff_deg(a_deg: float, b_deg: float) -> float:
    d = (a_deg - b_deg + 180.0) % 360.0 - 180.0
    return d


def quat_angular_distance_deg(q1: tuple[float, float, float, float],
                              q2: tuple[float, float, float, float]) -> float:
    n1 = math.sqrt(sum(v * v for v in q1))
    n2 = math.sqrt(sum(v * v for v in q2))
    if n1 <= 1e-12 or n2 <= 1e-12:
        return float("nan")
    dot = abs(sum((a / n1) * (b / n2) for a, b in zip(q1, q2)))
    dot = max(0.0, min(1.0, dot))
    return math.degrees(2.0 * math.acos(dot))


def extract_odom_sample(msg: Any, recv_ns: int) -> dict[str, Any]:
    stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
    pos = msg.pose.pose.position
    ori = msg.pose.pose.orientation
    lin = msg.twist.twist.linear
    ang = msg.twist.twist.angular
    return {
        "recv_ns": int(recv_ns),
        "stamp_ns": stamp_ns,
        "frame_id": str(msg.header.frame_id),
        "child_frame_id": str(msg.child_frame_id),
        "x": float(pos.x),
        "y": float(pos.y),
        "z": float(pos.z),
        "qx": float(ori.x),
        "qy": float(ori.y),
        "qz": float(ori.z),
        "qw": float(ori.w),
        "vx": float(lin.x),
        "vy": float(lin.y),
        "vz": float(lin.z),
        "wx": float(ang.x),
        "wy": float(ang.y),
        "wz": float(ang.z),
    }


def detect_bag_storage_id(bag_dir: Path) -> str:
    metadata = bag_dir / "metadata.yaml"
    if metadata.is_file():
        try:
            import yaml

            data = yaml.safe_load(metadata.read_text(encoding="utf-8"))
            storage = data.get("rosbag2_bagfile_information", {}).get("storage_identifier")
            if isinstance(storage, str) and storage:
                return storage
        except Exception:
            pass
    if any(bag_dir.glob("*.mcap")):
        return "mcap"
    return "sqlite3"


def load_from_bag(
    bag_path: Path, odom_topic: str, diag_topic: str
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    storage_id = detect_bag_storage_id(bag_path)
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=storage_id)
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )
    reader.open(storage_options, converter_options)

    odom_samples: list[dict[str, Any]] = []
    diag_samples: list[dict[str, Any]] = []

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic == odom_topic:
            msg = deserialize_message(data, Odometry)
            odom_samples.append(extract_odom_sample(msg, t_ns))
        elif topic == diag_topic:
            msg = deserialize_message(data, String)
            try:
                payload = json.loads(msg.data)
            except Exception:
                payload = {"raw": msg.data}
            payload["_recv_ns"] = int(t_ns)
            diag_samples.append(payload)

    return odom_samples, diag_samples


def collect_live(
    duration_sec: float, odom_topic: str, diag_topic: str
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    rclpy.init()
    node = Node("evaluate_stones_odom")
    odom_samples: list[dict[str, Any]] = []
    diag_samples: list[dict[str, Any]] = []

    odom_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    diag_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )

    def on_odom(msg: Odometry) -> None:
        recv_ns = node.get_clock().now().nanoseconds
        sample = extract_odom_sample(msg, recv_ns)
        sample["recv_mono_ns"] = time.monotonic_ns()
        odom_samples.append(sample)

    def on_diag(msg: String) -> None:
        recv_ns = node.get_clock().now().nanoseconds
        try:
            payload = json.loads(msg.data)
        except Exception:
            payload = {"raw": msg.data}
        payload["_recv_ns"] = int(recv_ns)
        diag_samples.append(payload)

    node.create_subscription(Odometry, odom_topic, on_odom, odom_qos)
    node.create_subscription(String, diag_topic, on_diag, diag_qos)

    deadline = time.monotonic() + max(0.1, duration_sec)
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return odom_samples, diag_samples


def _parse_optional_float(row: dict[str, Any], key: str) -> float | None:
    raw = row.get(key)
    if raw is None:
        return None
    text = str(raw).strip()
    if not text:
        return None
    return float(text)


def evaluate_reference(
    odom_samples: list[dict[str, Any]],
    ref_csv: Path,
    max_sync_dt_sec: float,
) -> dict[str, Any]:
    rows: list[dict[str, float | None]] = []
    has_time = False
    with ref_csv.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(
            line for line in f if line.strip() and not line.lstrip().startswith("#")
        )
        fieldnames = set(reader.fieldnames or [])
        has_time = "t_sec" in fieldnames
        for row in reader:
            item: dict[str, float | None] = {
                "x": float(row["x"]),
                "y": float(row["y"]),
                "z": float(row["z"]),
                "roll_deg": _parse_optional_float(row, "roll_deg"),
                "pitch_deg": _parse_optional_float(row, "pitch_deg"),
                "yaw_deg": _parse_optional_float(row, "yaw_deg"),
            }
            if has_time:
                item["t_sec"] = float(row["t_sec"])
            rows.append(item)

    if not rows:
        raise ValueError(f"参考文件无有效数据行: {ref_csv}")

    if not has_time and len(rows) != 1:
        raise ValueError("参考 CSV 若含多行，必须包含 t_sec 列用于时间对齐")

    mode = "static_single_point" if not has_time else "time_synchronized_reference"
    has_att_any = any(
        r["roll_deg"] is not None or r["pitch_deg"] is not None or r["yaw_deg"] is not None
        for r in rows
    )

    ex: list[float] = []
    ey: list[float] = []
    ez: list[float] = []
    eroll: list[float] = []
    epitch: list[float] = []
    eyaw: list[float] = []

    def record_pair(s: dict[str, Any], ref: dict[str, float | None]) -> None:
        assert ref["x"] is not None and ref["y"] is not None and ref["z"] is not None
        ex.append(abs(s["x"] - ref["x"]))
        ey.append(abs(s["y"] - ref["y"]))
        ez.append(abs(s["z"] - ref["z"]))
        if ref["roll_deg"] is not None or ref["pitch_deg"] is not None or ref["yaw_deg"] is not None:
            r, p, y = quat_to_rpy_deg(s["qx"], s["qy"], s["qz"], s["qw"])
            if ref["roll_deg"] is not None:
                eroll.append(abs(angle_diff_deg(r, ref["roll_deg"])))
            if ref["pitch_deg"] is not None:
                epitch.append(abs(angle_diff_deg(p, ref["pitch_deg"])))
            if ref["yaw_deg"] is not None:
                eyaw.append(abs(angle_diff_deg(y, ref["yaw_deg"])))

    if not has_time:
        ref = rows[0]
        for s in odom_samples:
            record_pair(s, ref)
    else:
        ref_times = np.array([float(r["t_sec"]) for r in rows], dtype=np.float64)
        for s in odom_samples:
            t_s = s["stamp_ns"] * 1e-9
            idx = int(np.argmin(np.abs(ref_times - t_s)))
            if abs(ref_times[idx] - t_s) > max_sync_dt_sec:
                continue
            record_pair(s, rows[idx])

    def stats(arr: list[float]) -> dict[str, float] | None:
        if not arr:
            return None
        a = np.asarray(arr, dtype=np.float64)
        return {
            "p50": float(np.percentile(a, 50)),
            "p95": float(np.percentile(a, 95)),
            "max": float(np.max(a)),
        }

    nan_stat = {"p50": float("nan"), "p95": float("nan"), "max": float("nan")}
    if not ex:
        return {
            "mode": mode,
            "matched_samples": 0,
            "has_attitude_reference": has_att_any,
            "pos_abs_err_m": {"x": nan_stat, "y": nan_stat, "z": nan_stat},
            "att_abs_err_deg": (
                {"roll": nan_stat, "pitch": nan_stat, "yaw": nan_stat} if has_att_any else None
            ),
            "pass_pos_p95_le_0_005m": False,
            "pass_att_p95_le_0_3_deg": False if has_att_any else None,
        }

    pos_stats = {"x": stats(ex), "y": stats(ey), "z": stats(ez)}
    att_axes = {"roll": stats(eroll), "pitch": stats(epitch), "yaw": stats(eyaw)}
    att_present = any(v is not None for v in att_axes.values())
    att_pass: bool | None = (
        all(v["p95"] <= 0.3 for v in att_axes.values() if v is not None)
        if att_present
        else None
    )

    return {
        "mode": mode,
        "matched_samples": len(ex),
        "has_attitude_reference": att_present,
        "pos_abs_err_m": pos_stats,
        "att_abs_err_deg": att_axes if att_present else None,
        "pass_pos_p95_le_0_005m": all(
            v is not None and v["p95"] <= 0.005 for v in pos_stats.values()
        ),
        "pass_att_p95_le_0_3_deg": att_pass,
    }


def evaluate_samples(
    odom_samples: list[dict[str, Any]],
    diag_samples: list[dict[str, Any]],
    *,
    stationary: bool,
    ref_csv: Path | None,
    max_sync_dt_sec: float,
    field_axis_error_deg: float | None,
    max_step_pos_m: float,
    max_step_yaw_deg: float,
    lidar_rate_hz: float,
    source_desc: str,
    require_start_box: bool = False,
    course: str = "stones",
) -> dict[str, Any]:
    if len(odom_samples) < 2:
        raise ValueError(f"有效里程计样本数不足 ({len(odom_samples)} < 2)，无法评估")

    recv_ns = np.array([s["recv_ns"] for s in odom_samples], dtype=np.int64)
    gap_clock_ns = np.array(
        [s.get("recv_mono_ns", s["recv_ns"]) for s in odom_samples], dtype=np.int64
    )
    stamp_ns = np.array([s["stamp_ns"] for s in odom_samples], dtype=np.int64)

    duration_sec = float(gap_clock_ns[-1] - gap_clock_ns[0]) * 1e-9
    hz = float(len(odom_samples) - 1) / duration_sec if duration_sec > 0.0 else 0.0

    dt_recv_ms = np.diff(gap_clock_ns).astype(np.float64) * 1e-6
    age_ms = (recv_ns - stamp_ns).astype(np.float64) * 1e-6

    neg_age_indices = np.where(age_ms < 0.0)[0]
    neg_age_samples = [
        {
            "index": int(idx),
            "stamp_sec": float(stamp_ns[idx]) * 1e-9,
            "age_ms": float(age_ms[idx]),
        }
        for idx in neg_age_indices[:20]
    ]

    age_hard_violations = int(np.sum((age_ms < -2.0) | (age_ms > 20.0)))
    gap_target_violations = int(np.sum(dt_recv_ms > 10.0))
    gap_hard_violations = int(np.sum(dt_recv_ms > 20.0))

    bad_frame_id = 0
    bad_child_frame_id = 0
    non_finite_count = 0
    bad_quat_norm = 0
    max_quat_norm_err = 0.0
    corridor_y_violations = 0
    corridor_z_violations = 0

    xs, ys, zs = [], [], []
    vxs, vys, vzs = [], [], []
    yaws_deg = []

    stamp_rollback_count = 0
    stamp_frozen_count = 0
    step_pos_jumps = 0
    step_rot_jumps = 0
    max_step_pos = 0.0
    max_step_rot_deg = 0.0
    last_finite: dict[str, Any] | None = None

    for i, s in enumerate(odom_samples):
        if s["frame_id"] != f"{course}_start":
            bad_frame_id += 1
        if s["child_frame_id"] != "base":
            bad_child_frame_id += 1

        if i > 0:
            prev_any = odom_samples[i - 1]
            if s["stamp_ns"] < prev_any["stamp_ns"]:
                stamp_rollback_count += 1
            elif s["stamp_ns"] == prev_any["stamp_ns"]:
                stamp_frozen_count += 1

        vals = (
            s["x"], s["y"], s["z"], s["qx"], s["qy"], s["qz"], s["qw"],
            s["vx"], s["vy"], s["vz"], s["wx"], s["wy"], s["wz"],
        )
        if not all(math.isfinite(v) for v in vals):
            non_finite_count += 1
            continue

        qnorm = math.sqrt(s["qx"] ** 2 + s["qy"] ** 2 + s["qz"] ** 2 + s["qw"] ** 2)
        qerr = abs(qnorm - 1.0)
        max_quat_norm_err = max(max_quat_norm_err, qerr)
        if qerr >= 0.05:
            bad_quat_norm += 1

        if abs(s["y"]) > 0.25:
            corridor_y_violations += 1
        if s["z"] < 0.28 or s["z"] > 0.75:
            corridor_z_violations += 1

        xs.append(s["x"])
        ys.append(s["y"])
        zs.append(s["z"])
        vxs.append(s["vx"])
        vys.append(s["vy"])
        vzs.append(s["vz"])
        _, _, yaw_d = quat_to_rpy_deg(s["qx"], s["qy"], s["qz"], s["qw"])
        yaws_deg.append(yaw_d)

        if last_finite is not None:
            dp = math.sqrt(
                (s["x"] - last_finite["x"]) ** 2
                + (s["y"] - last_finite["y"]) ** 2
                + (s["z"] - last_finite["z"]) ** 2
            )
            max_step_pos = max(max_step_pos, dp)
            if dp > max_step_pos_m:
                step_pos_jumps += 1

            dang = quat_angular_distance_deg(
                (last_finite["qx"], last_finite["qy"], last_finite["qz"], last_finite["qw"]),
                (s["qx"], s["qy"], s["qz"], s["qw"]),
            )
            if math.isfinite(dang):
                max_step_rot_deg = max(max_step_rot_deg, dang)
                if dang > max_step_yaw_deg:
                    step_rot_jumps += 1
        last_finite = s

    # 首帧起台硬性检查（lida.md §6）
    first = odom_samples[0]
    first_finite = all(
        math.isfinite(first[k]) for k in ("x", "y", "z", "qx", "qy", "qz", "qw")
    )
    if first_finite:
        R0 = quat_to_rotmat(first["qx"], first["qy"], first["qz"], first["qw"])
        fx0, fy0 = float(R0[0, 0]), float(R0[1, 0])
        start_box_ok = (
            (-0.08 <= first["x"] <= 0.08)
            and (abs(first["y"]) <= 0.09)
            and (0.28 <= first["z"] <= 0.75)
            and (fx0 >= 0.90)
            and (abs(fy0) <= 0.18)
        )
    else:
        fx0, fy0 = float("nan"), float("nan")
        start_box_ok = False

    stationary_report: dict[str, Any] | None = None
    if stationary:
        if xs:
            vx_abs = np.abs(np.asarray(vxs, dtype=np.float64))
            vy_abs = np.abs(np.asarray(vys, dtype=np.float64))
            vz_abs = np.abs(np.asarray(vzs, dtype=np.float64))
            dx = float(max(xs) - min(xs))
            dy = float(max(ys) - min(ys))
            dz = float(max(zs) - min(zs))
            d3 = float(
                max(
                    math.sqrt((x - xs[0]) ** 2 + (y - ys[0]) ** 2 + (z - zs[0]) ** 2)
                    for x, y, z in zip(xs, ys, zs)
                )
            )
            dyaw = float(max(abs(angle_diff_deg(y, yaws_deg[0])) for y in yaws_deg))
            p95_vx = float(np.percentile(vx_abs, 95))
            p95_vy = float(np.percentile(vy_abs, 95))
            p95_vz = float(np.percentile(vz_abs, 95))
            peak_vx, peak_vy, peak_vz = (
                float(np.max(vx_abs)),
                float(np.max(vy_abs)),
                float(np.max(vz_abs)),
            )
            pass_vel = max(p95_vx, p95_vy, p95_vz) <= 0.02
        else:
            dx = dy = dz = d3 = dyaw = float("nan")
            p95_vx = p95_vy = p95_vz = float("nan")
            peak_vx = peak_vy = peak_vz = float("nan")
            pass_vel = False
        stationary_report = {
            "duration_sec": duration_sec,
            "meets_60s_recommendation": duration_sec >= 59.0,
            "drift_span_m": {"x": dx, "y": dy, "z": dz, "max_3d_from_start": d3},
            "max_yaw_drift_deg": dyaw,
            "vel_abs_p95_mps": {"vx": p95_vx, "vy": p95_vy, "vz": p95_vz},
            "vel_abs_peak_mps": {"vx": peak_vx, "vy": peak_vy, "vz": peak_vz},
            "pass_vel_p95_le_0_02mps": pass_vel,
        }

    ref_report: dict[str, Any] | None = None
    if ref_csv is not None:
        finite_samples = [
            s
            for s in odom_samples
            if all(math.isfinite(s[k]) for k in ("x", "y", "z", "qx", "qy", "qz", "qw"))
        ]
        ref_report = evaluate_reference(finite_samples, ref_csv, max_sync_dt_sec)

    diag_summary = {
        "count": len(diag_samples),
        "fault_latched_events": sum(1 for d in diag_samples if d.get("fault_latched") is True),
        "fault_reasons": sorted(
            {str(d.get("fault_reason")) for d in diag_samples if d.get("fault_reason")}
        ),
        "statuses": sorted(
            {
                str(d.get("backend_status", d.get("status")))
                for d in diag_samples
                if d.get("backend_status", d.get("status")) is not None
            }
        ),
        "max_relocalization_events": max(
            (int(d.get("relocalization_events", 0)) for d in diag_samples),
            default=0,
        ),
    }

    checks: dict[str, bool] = {
        f"hard_frame_id_{course}_start": bad_frame_id == 0,
        "hard_child_frame_id_base": bad_child_frame_id == 0,
        "hard_finite_values": (non_finite_count == 0 and len(xs) > 0),
        "hard_quat_norm_lt_0_05": (len(xs) > 0 and bad_quat_norm == 0),
        "hard_recv_gap_le_20ms": gap_hard_violations == 0,
        "hard_data_age_in_minus2_to_20ms": age_hard_violations == 0,
        "hard_corridor_y_z": (
            len(xs) > 0 and corridor_y_violations == 0 and corridor_z_violations == 0
        ),
        "target_rate_190_to_210hz": (190.0 <= hz <= 210.0),
        "target_max_gap_le_10ms": gap_target_violations == 0,
        "target_age_p95_le_5ms": float(np.percentile(age_ms, 95)) <= 5.0,
        "target_age_max_le_15ms": float(np.max(age_ms)) <= 15.0,
        "target_no_timestamp_rollback": stamp_rollback_count == 0,
        "target_no_frozen_timestamp": stamp_frozen_count == 0,
        "target_no_step_jumps": (step_pos_jumps == 0 and step_rot_jumps == 0),
    }
    if diag_samples:
        checks["target_no_midcourse_fault_or_reloc"] = (
            diag_summary["fault_latched_events"] == 0
            and diag_summary["max_relocalization_events"] <= 1
        )
    if require_start_box:
        checks["hard_first_frame_start_box"] = start_box_ok
    if stationary_report is not None:
        checks["target_stationary_vel_p95_le_0_02mps"] = stationary_report["pass_vel_p95_le_0_02mps"]
    if ref_report is not None:
        checks["target_reference_coverage"] = ref_report["matched_samples"] == len(finite_samples)
        checks["target_ref_pos_p95_le_0_005m"] = ref_report["pass_pos_p95_le_0_005m"]
        if ref_report["pass_att_p95_le_0_3_deg"] is not None:
            checks["target_ref_att_p95_le_0_3_deg"] = ref_report["pass_att_p95_le_0_3_deg"]
    if field_axis_error_deg is not None:
        checks["target_field_axis_error_le_0_18deg"] = abs(field_axis_error_deg) <= 0.18

    dynamic_accuracy_status = (
        "已与同步参考真值对比，结果见精度分项"
        if (ref_report is not None and ref_report["mode"] == "time_synchronized_reference")
        else "未测（仅提供静态标记或无独立动态参考真值）"
    )

    return {
        "metadata": {
            "source": source_desc,
            "reference_point": "base (URDF 机身基准点，含倒装 Mid-360 与内部 IMU 杆臂补偿)",
            "frame_id": f"{course}_start",
            "child_frame_id": "base",
            "effective_lidar_observation_hz_nominal": lidar_rate_hz,
            "fusion_output_hz_measured": round(hz, 2),
            "dynamic_accuracy_note": dynamic_accuracy_status,
        },
        "timing": {
            "sample_count": len(odom_samples),
            "duration_sec": duration_sec,
            "output_hz": hz,
            "recv_gap_ms": {
                "p50": float(np.percentile(dt_recv_ms, 50)),
                "p95": float(np.percentile(dt_recv_ms, 95)),
                "max": float(np.max(dt_recv_ms)),
                "gt_10ms_count": gap_target_violations,
                "gt_20ms_count": gap_hard_violations,
            },
            "data_age_ms": {
                "min": float(np.min(age_ms)),
                "p50": float(np.percentile(age_ms, 50)),
                "p95": float(np.percentile(age_ms, 95)),
                "max": float(np.max(age_ms)),
                "hard_limit_violations": age_hard_violations,
                "negative_age_count": int(len(neg_age_indices)),
                "negative_age_min_ms": float(np.min(age_ms[neg_age_indices])) if len(neg_age_indices) else None,
                "negative_age_samples_first20": neg_age_samples,
            },
        },
        "contract_and_continuity": {
            "bad_frame_id": bad_frame_id,
            "bad_child_frame_id": bad_child_frame_id,
            "non_finite_count": non_finite_count,
            "bad_quat_norm": bad_quat_norm,
            "max_quat_norm_err": max_quat_norm_err,
            "corridor_y_violations": corridor_y_violations,
            "corridor_z_violations": corridor_z_violations,
            "first_frame_start_box_ok": start_box_ok,
            "first_frame_pose": {
                "x": first["x"], "y": first["y"], "z": first["z"], "fx": fx0, "fy": fy0
            },
            "stamp_rollback_count": stamp_rollback_count,
            "stamp_frozen_count": stamp_frozen_count,
            "step_pos_jumps_gt_threshold": step_pos_jumps,
            "max_step_pos_m": max_step_pos,
            "step_rot_jumps_gt_threshold": step_rot_jumps,
            "max_step_rot_deg": max_step_rot_deg,
            "range_m": {
                "x": [min(xs), max(xs)] if xs else [None, None],
                "y": [min(ys), max(ys)] if ys else [None, None],
                "z": [min(zs), max(zs)] if zs else [None, None],
            },
        },
        "stationary": stationary_report,
        "reference": ref_report,
        "field_axis_error_deg": field_axis_error_deg,
        "diagnostics": diag_summary,
        "checks": checks,
        "overall_pass": all(checks.values()),
    }


def render_markdown_report(result: dict[str, Any]) -> str:
    meta = result["metadata"]
    t = result["timing"]
    c = result["contract_and_continuity"]
    age = t["data_age_ms"]
    gap = t["recv_gap_ms"]

    neg_min_str = (
        f"{age['negative_age_min_ms']:.2f}" if age["negative_age_min_ms"] is not None else "无"
    )

    lines = [
        "# dog_w1 双场景定位联调评估报告",
        "",
        "## 1. 基础声明（lida.md §8）",
        f"- **数据源**: `{meta['source']}`",
        f"- **输出参考点 / 坐标系**: `{meta['child_frame_id']}` in `{meta['frame_id']}` ({meta['reference_point']})",
        f"- **点云标称观测频率**: `{meta['effective_lidar_observation_hz_nominal']:.1f} Hz`",
        f"- **融合预测输出频率（实测）**: `{meta['fusion_output_hz_measured']:.2f} Hz`",
        f"- **动态精度说明**: {meta['dynamic_accuracy_note']}",
        f"- **总判定**: **{'PASS' if result['overall_pass'] else 'FAIL'}**",
        "",
        "## 2. 时序与延迟（lida.md §6 & §7）",
        "| 指标 | 实测值 | 建议目标 / 硬限 |",
        "| --- | --- | --- |",
        f"| 样本数 / 时长 | {t['sample_count']} 帧 / {t['duration_sec']:.2f} s | — |",
        f"| 输出频率 | {t['output_hz']:.2f} Hz | 190–210 Hz |",
        f"| 接收间隔 P50 / P95 / Max | {gap['p50']:.2f} / {gap['p95']:.2f} / {gap['max']:.2f} ms | Max ≤ 10 ms（硬限 ≤ 20 ms） |",
        f"| 数据年龄 P50 / P95 / Max | {age['p50']:.2f} / {age['p95']:.2f} / {age['max']:.2f} ms | P95 ≤ 5 ms，Max ≤ 15 ms（硬限 [-2, 20] ms） |",
        f"| 负年龄帧（单列） | {age['negative_age_count']} 帧（最小 {neg_min_str} ms） | 应无超前负值（硬限 ≥ -2 ms） |",
        "",
        "## 3. 消息契约与连续性",
        f"- `frame_id != {meta['frame_id']}`: {c['bad_frame_id']}， `child_frame_id != base`: {c['bad_child_frame_id']}",
        f"- 非有限值帧: {c['non_finite_count']}，四元数模长偏差最大: {c['max_quat_norm_err']:.6f}（超 0.05 帧数: {c['bad_quat_norm']}）",
        f"- 全程包络超界: `|y|>0.25`={c['corridor_y_violations']}，`z∉[0.28,0.75]`={c['corridor_z_violations']}",
        f"- 首帧起台检查（x∈[-0.08,0.08], |y|≤0.09, fx≥0.90, |fy|≤0.18）: {'通过' if c['first_frame_start_box_ok'] else '未满足（若非起台录包请忽略）'}",
        f"- 时间倒退: {c['stamp_rollback_count']}，时间冻结: {c['stamp_frozen_count']}，位置跳变: {c['step_pos_jumps_gt_threshold']}（最大步进 {c['max_step_pos_m']:.4f} m），姿态跳变: {c['step_rot_jumps_gt_threshold']}（最大步进 {c['max_step_rot_deg']:.2f}°）",
        f"- 诊断摘要: 收到 {result['diagnostics']['count']} 条，状态={result['diagnostics']['statuses']}，累计重定位={result['diagnostics']['max_relocalization_events']}，锁存故障次数={result['diagnostics']['fault_latched_events']}，原因={result['diagnostics']['fault_reasons']}",
    ]

    if result["stationary"] is not None:
        st = result["stationary"]
        lines += [
            "",
            "## 4. 静止稳定性（lida.md §7）",
            f"- 静置时长: {st['duration_sec']:.2f} s（推荐 ≥ 60 s）",
            f"- 位置漂移跨度 (x, y, z / 3D最大): ({st['drift_span_m']['x']:.4f}, {st['drift_span_m']['y']:.4f}, {st['drift_span_m']['z']:.4f} / {st['drift_span_m']['max_3d_from_start']:.4f}) m，航向最大漂移: {st['max_yaw_drift_deg']:.3f}°",
            f"- 静止线速度 |v| P95 (vx, vy, vz): ({st['vel_abs_p95_mps']['vx']:.4f}, {st['vel_abs_p95_mps']['vy']:.4f}, {st['vel_abs_p95_mps']['vz']:.4f}) m/s（目标 ≤ 0.02 m/s）",
            f"- 静止线速度 |v| 峰值 (vx, vy, vz): ({st['vel_abs_peak_mps']['vx']:.4f}, {st['vel_abs_peak_mps']['vy']:.4f}, {st['vel_abs_peak_mps']['vz']:.4f}) m/s",
        ]

    if result["reference"] is not None:
        ref = result["reference"]
        att = ref.get("att_abs_err_deg")
        lines += [
            "",
            f"## 5. 独立参考精度（模式: `{ref['mode']}`，匹配样本 {ref['matched_samples']}）",
            f"- 位置绝对误差 P95 (x, y, z): ({ref['pos_abs_err_m']['x']['p95']:.4f}, {ref['pos_abs_err_m']['y']['p95']:.4f}, {ref['pos_abs_err_m']['z']['p95']:.4f}) m（目标 ≤ 0.005 m）",
            f"- 位置绝对误差 Max (x, y, z): ({ref['pos_abs_err_m']['x']['max']:.4f}, {ref['pos_abs_err_m']['y']['max']:.4f}, {ref['pos_abs_err_m']['z']['max']:.4f}) m",
        ]
        if att is not None:
            fmt_att = lambda axis: (f"{att[axis]['p95']:.3f}°" if att.get(axis) is not None else "未提供")
            lines.append(
                f"- 姿态绝对误差 P95 (roll, pitch, yaw): ({fmt_att('roll')}, {fmt_att('pitch')}, {fmt_att('yaw')})（目标 ≤ 0.3°）"
            )
        else:
            lines.append("- 姿态绝对误差: 未提供姿态参考真值（仅评估位置）")

    lines += ["", "## 逐项判定"]
    for key, passed in result["checks"].items():
        lines.append(f"- `[{'PASS' if passed else 'FAIL'}]` `{key}`")

    return "\n".join(lines) + "\n"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="评估梅花桩或沟壑定位输出的时序、坐标与精度"
    )
    src = parser.add_mutually_exclusive_group(required=True)
    src.add_argument("--bag", type=Path, help="离线 rosbag2 目录路径")
    src.add_argument("--live", action="store_true", help="实时订阅 ROS 2 话题评估")
    parser.add_argument("--duration", type=float, default=10.0, help="--live 模式采集时长（秒）")
    parser.add_argument("--course", choices=["gap", "stones"], default="stones")
    parser.add_argument("--odom-topic", help="定位里程计话题")
    parser.add_argument("--diag-topic", help="诊断 JSON 话题")
    parser.add_argument("--stationary", action="store_true", help="启用静止漂移与三轴速度 P95 评估")
    parser.add_argument("--reference", type=Path, default=None, help="独立参考真值 CSV（静态单行或含 t_sec 列）")
    parser.add_argument("--max-sync-dt", type=float, default=0.005, help="参考真值时间匹配最大差（秒）")
    parser.add_argument("--field-axis-error-deg", type=float, default=None, help="实测场地轴线偏角（deg，目标 ≤ 0.18°）")
    parser.add_argument("--max-step-pos", type=float, default=0.06, help="单步位置跳变判定阈值（m）")
    parser.add_argument("--max-step-yaw", type=float, default=5.0, help="单步姿态跳变判定阈值（deg）")
    parser.add_argument("--lidar-rate", type=float, default=20.0, help="报告中注明的点云观测标称频率（Hz）")
    parser.add_argument(
        "--require-start-box",
        action="store_true",
        help="将首帧起台包络（lida.md §6 首次推进前范围）纳入总判定",
    )
    parser.add_argument("--report-out", type=Path, default=None, help="导出评估报告路径（.md 或 .json）")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    args.odom_topic = args.odom_topic or f"/dog_w1/{args.course}_odom"
    args.diag_topic = args.diag_topic or f"/dog_w1/{args.course}_diagnostics"
    if args.bag is not None:
        if not args.bag.exists():
            print(f"错误: rosbag2 路径不存在: {args.bag}", file=sys.stderr)
            return 2
        odom_samples, diag_samples = load_from_bag(args.bag, args.odom_topic, args.diag_topic)
        source_desc = f"rosbag2:{args.bag}"
    else:
        odom_samples, diag_samples = collect_live(args.duration, args.odom_topic, args.diag_topic)
        source_desc = f"live:{args.odom_topic} ({args.duration:.1f}s)"

    try:
        result = evaluate_samples(
            odom_samples,
            diag_samples,
            stationary=args.stationary,
            ref_csv=args.reference,
            max_sync_dt_sec=args.max_sync_dt,
            field_axis_error_deg=args.field_axis_error_deg,
            max_step_pos_m=args.max_step_pos,
            max_step_yaw_deg=args.max_step_yaw,
            lidar_rate_hz=args.lidar_rate,
            source_desc=source_desc,
            course=args.course,
            require_start_box=args.require_start_box,
        )
    except ValueError as exc:
        print(f"评估失败: {exc}", file=sys.stderr)
        return 1

    md = render_markdown_report(result)
    print(md)

    if args.report_out is not None:
        args.report_out.parent.mkdir(parents=True, exist_ok=True)
        if args.report_out.suffix.lower() == ".json":
            args.report_out.write_text(
                json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
            )
        else:
            args.report_out.write_text(md, encoding="utf-8")
        print(f"报告已保存至: {args.report_out}")

    return 0 if result["overall_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
