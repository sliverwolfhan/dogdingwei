#!/usr/bin/env python3
"""dog_w1 六桩与沟壑定位 5 类故障注入与离线回放脚本（对应 AT_sim2real lida.md §8 步骤 6）。

以下以默认的梅花桩为例，--course gap 切换到沟壑话题和起台。
  1. dropout       — /dog_w1/stones_odom 断流（验证控制器 >20 ms 超时拒绝）
  2. stale_stamp   — /dog_w1/stones_odom 陈旧时间戳（验证控制器 >20 ms 年龄拒绝）
  3. wrong_frame   — /dog_w1/stones_odom 错误坐标系（frame_id="map"，验证控制器拒绝）
  4. zero_quat     — /dog_w1/stones_odom 零四元数（验证控制器 |q|-1 拒绝）
  5. jump_backend  — 向运行中的 backend_node 注入重定位/位姿跳变、LiDAR 断流与时间戳回退，
                     验证定位侧看门狗拦截、停发锁存以及 /dog_w1/stones_reset 显式恢复。

安全护栏：默认要求设置非零隔离 ROS_DOMAIN_ID（例如 ROS_DOMAIN_ID=99），防止误发到实机控制域。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import struct
import sys
import time
from typing import Any

import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger


def ns_to_time_msg(ns: int) -> Time:
    msg = Time()
    msg.sec = int(ns // 1_000_000_000)
    msg.nanosec = int(ns % 1_000_000_000)
    return msg


def make_nominal_stones_odom(
    stamp_ns: int,
    *,
    frame_id: str = "stones_start",
    child_frame_id: str = "base",
    x: float = 0.0,
    y: float = 0.0,
    z: float = 0.45,
    q: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
) -> Odometry:
    msg = Odometry()
    msg.header.stamp = ns_to_time_msg(stamp_ns)
    msg.header.frame_id = frame_id
    msg.child_frame_id = child_frame_id
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.position.z = z
    msg.pose.pose.orientation.x = q[0]
    msg.pose.pose.orientation.y = q[1]
    msg.pose.pose.orientation.z = q[2]
    msg.pose.pose.orientation.w = q[3]
    return msg


def make_dummy_cloud(stamp_ns: int, frame_id: str = "imu") -> PointCloud2:
    pts = [
        (2.0, -1.0, 0.2),
        (2.0, 1.0, 0.2),
        (2.5, 0.0, 0.5),
        (-2.0, -1.0, 0.2),
        (-2.0, 1.0, 0.2),
        (0.5, 2.0, 0.3),
        (0.5, -2.0, 0.3),
        (1.5, 0.5, -0.2),
    ]
    cloud = PointCloud2()
    cloud.header.stamp = ns_to_time_msg(stamp_ns)
    cloud.header.frame_id = frame_id
    cloud.height = 1
    cloud.width = len(pts)
    cloud.is_bigendian = False
    cloud.is_dense = True
    cloud.point_step = 12
    cloud.row_step = 12 * len(pts)
    cloud.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    cloud.data = b"".join(struct.pack("<fff", *p) for p in pts)
    return cloud


def make_sensor_qos(depth: int) -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


def run_controller_fault_scenario(
    node: Node,
    scenario: str,
    odom_topic: str,
    normal_sec: float,
    fault_sec: float,
    rate_hz: float,
    stale_offset_ms: float,
    course: str,
) -> int:
    qos = make_sensor_qos(1)
    pub = node.create_publisher(Odometry, odom_topic, qos)
    dt = 1.0 / max(1.0, rate_hz)
    z = 0.606 if course == "gap" else 0.446
    frame = f"{course}_start"

    def spin_publish(duration_s: float, mode: str) -> int:
        sent = 0
        t_end = time.monotonic() + duration_s
        while rclpy.ok() and time.monotonic() < t_end:
            now_ns = node.get_clock().now().nanoseconds
            if mode == "normal":
                pub.publish(make_nominal_stones_odom(now_ns, frame_id=frame, z=z))
                sent += 1
            elif mode == "dropout":
                pass
            elif mode == "stale_stamp":
                stale_ns = now_ns - int(stale_offset_ms * 1_000_000)
                pub.publish(make_nominal_stones_odom(stale_ns, frame_id=frame, z=z))
                sent += 1
            elif mode == "wrong_frame":
                pub.publish(make_nominal_stones_odom(now_ns, frame_id="map", z=z))
                sent += 1
            elif mode == "zero_quat":
                pub.publish(make_nominal_stones_odom(now_ns, frame_id=frame, z=z, q=(0.0, 0.0, 0.0, 0.0)))
                sent += 1
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(dt)
        return sent

    print(f"[{scenario}] 阶段 1/3：发布正常 {odom_topic} ({normal_sec:.2f} s @ {rate_hz:.0f} Hz)...")
    n1 = spin_publish(normal_sec, "normal")
    print(f"[{scenario}] 阶段 2/3：注入故障 '{scenario}' ({fault_sec:.2f} s)...")
    n2 = spin_publish(fault_sec, scenario)
    print(f"[{scenario}] 阶段 3/3：恢复正常流 ({normal_sec * 0.5:.2f} s)...")
    n3 = spin_publish(normal_sec * 0.5, "normal")
    print(f"[{scenario}] 完成：normal={n1}, fault_frames={n2}, recovery={n3}")
    return 0


def run_jump_backend_scenario(node: Node, args: argparse.Namespace) -> int:
    from localization_interfaces.msg import FrontendFrame, FrontendOdometry, FrontendSession

    session_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    sensor_qos = make_sensor_qos(50)
    odom_sub_qos = make_sensor_qos(1)
    diag_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )

    pub_session = node.create_publisher(FrontendSession, args.session_topic, session_qos)
    pub_frame = node.create_publisher(FrontendFrame, args.frame_topic, sensor_qos)
    pub_pred = node.create_publisher(FrontendOdometry, args.prediction_topic, sensor_qos)
    reset_client = node.create_client(Trigger, args.reset_service)

    received_odoms: list[tuple[float, Odometry]] = []
    latest_diag: dict[str, Any] = {}

    def on_odom(msg: Odometry) -> None:
        received_odoms.append((time.monotonic(), msg))

    def on_diag(msg: String) -> None:
        nonlocal latest_diag
        try:
            latest_diag = json.loads(msg.data)
        except Exception:
            latest_diag = {"raw": msg.data}

    node.create_subscription(Odometry, args.odom_topic, on_odom, odom_sub_qos)
    node.create_subscription(String, args.diag_topic, on_diag, diag_qos)

    instance_id = 777001
    epoch = 0
    sequence = 1

    # 发布 ZLIO 会话身份（latch）
    sess = FrontendSession()
    sess.instance_id = instance_id
    sess.epoch = epoch
    sess.reset_required = False
    sess.failed = False
    pub_session.publish(sess)

    # 倒装雷达默认外参：roll=180 deg, offset=(-0.161, +0.02329, -0.24412)
    # IMU 在 map 系中取 roll=180 deg，使 base 保持水平正向并位于起台中心
    base_z = 0.606 if args.course == "gap" else 0.446
    imu_x = 0.161
    imu_y = -0.02329
    imu_z = base_z + 0.24412
    imu_q = (1.0, 0.0, 0.0, 0.0)  # roll = 180 deg

    def make_imu_odom(stamp_ns: int, x: float, y: float, z: float) -> Odometry:
        o = Odometry()
        o.header.stamp = ns_to_time_msg(stamp_ns)
        o.header.frame_id = "odom"
        o.child_frame_id = "imu"
        o.pose.pose.position.x = x
        o.pose.pose.position.y = y
        o.pose.pose.position.z = z
        o.pose.pose.orientation.x = imu_q[0]
        o.pose.pose.orientation.y = imu_q[1]
        o.pose.pose.orientation.z = imu_q[2]
        o.pose.pose.orientation.w = imu_q[3]
        return o

    def publish_step(
        *,
        stamp_ns: int,
        x: float,
        y: float,
        z: float,
        send_frame: bool,
        lidar_updated: bool = True,
        matches: int = 120,
    ) -> None:
        nonlocal sequence
        odom = make_imu_odom(stamp_ns, x, y, z)
        if send_frame:
            fr = FrontendFrame()
            fr.instance_id = instance_id
            fr.epoch = epoch
            fr.sequence = sequence
            sequence += 1
            fr.begin = ns_to_time_msg(stamp_ns - 50_000_000)
            fr.odometry = odom
            fr.cloud = make_dummy_cloud(stamp_ns, "imu")
            fr.matches = matches
            fr.lidar_updated = lidar_updated
            pub_frame.publish(fr)
        pred = FrontendOdometry()
        pred.instance_id = instance_id
        pred.epoch = epoch
        pred.odometry = odom
        pub_pred.publish(pred)

    def stream_healthy(duration_s: float, x: float = imu_x) -> None:
        t_end = time.monotonic() + duration_s
        step = 0
        while rclpy.ok() and time.monotonic() < t_end:
            now_ns = node.get_clock().now().nanoseconds
            publish_step(stamp_ns=now_ns, x=x, y=imu_y, z=imu_z, send_frame=(step % 10 == 0))
            step += 1
            rclpy.spin_once(node, timeout_sec=0.005)
            time.sleep(0.01)

    def call_stones_reset() -> bool:
        if not reset_client.wait_for_service(timeout_sec=3.0):
            print(f"[jump_backend] 错误: {args.reset_service} 服务不可用", file=sys.stderr)
            return False
        fut = reset_client.call_async(Trigger.Request())
        deadline = time.monotonic() + 3.0
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
        if not fut.done():
            return False
        resp = fut.result()
        print(f"[jump_backend] {args.reset_service} => success={resp.success}, msg={resp.message}")
        return bool(resp.success)

    print(f"[jump_backend] 等待与 backend_node 建立匹配并输出健康 {args.odom_topic}...")
    stream_healthy(1.2)
    baseline_count = len(received_odoms)
    if baseline_count < 10:
        print(
            f"[jump_backend] 失败: 仅收到 {baseline_count} 帧健康 {args.odom_topic}，"
            f"请确认 backend_node 正在同一 ROS_DOMAIN_ID 运行且处于有效跟踪状态 (diag={latest_diag})",
            file=sys.stderr,
        )
        return 1
    baseline_x = received_odoms[-1][1].pose.pose.position.x
    print(f"[jump_backend] 健康基线建立: 收到 {baseline_count} 帧, base.x={baseline_x:.4f} m")

    all_ok = True

    # 5a) 注入 +0.15 m 位姿跳变（远大于 0.06 m 阈值）
    print("[jump_backend] 探针 5a: 注入 +0.15 m 单步位姿跳变...")
    before_jump_idx = len(received_odoms)
    jumped_x = imu_x + 0.15
    for i in range(40):
        now_ns = node.get_clock().now().nanoseconds
        publish_step(stamp_ns=now_ns, x=jumped_x, y=imu_y, z=imu_z, send_frame=(i % 10 == 0))
        rclpy.spin_once(node, timeout_sec=0.005)
        time.sleep(0.01)

    leaked_jump = [
        m.pose.pose.position.x
        for _, m in received_odoms[before_jump_idx:]
        if abs(m.pose.pose.position.x - baseline_x) > 0.06
    ]
    jump_latched = bool(latest_diag.get("fault_latched")) and "jump" in str(
        latest_diag.get("fault_reason", "")
    )
    print(
        f"[jump_backend] 探针 5a 结果: leaked_jump_frames={len(leaked_jump)}, "
        f"fault_latched={latest_diag.get('fault_latched')}, reason={latest_diag.get('fault_reason')}"
    )
    if leaked_jump or not jump_latched:
        all_ok = False

    # 5b) 显式重置后注入 LiDAR 断流（仅发 100 Hz 预测，停止发 FrontendFrame > 0.5 s）
    print(f"[jump_backend] 探针 5b: 调用 {args.reset_service} 恢复后注入 LiDAR 断流 (>0.35 s)...")
    if not call_stones_reset():
        return 1
    received_odoms.clear()
    stream_healthy(0.6, x=jumped_x)
    resumed_count = len(received_odoms)
    print(f"[jump_backend] 重置后恢复收到 {resumed_count} 帧")
    if resumed_count < 5:
        all_ok = False

    t_drop_start = time.monotonic()
    while rclpy.ok() and time.monotonic() - t_drop_start < 0.7:
        now_ns = node.get_clock().now().nanoseconds
        publish_step(stamp_ns=now_ns, x=jumped_x, y=imu_y, z=imu_z, send_frame=False)
        rclpy.spin_once(node, timeout_sec=0.005)
        time.sleep(0.01)

    lidar_latched = bool(latest_diag.get("fault_latched")) and "lidar" in str(
        latest_diag.get("fault_reason", "")
    )
    print(
        f"[jump_backend] 探针 5b 结果: fault_latched={latest_diag.get('fault_latched')}, "
        f"reason={latest_diag.get('fault_reason')}"
    )
    if not lidar_latched:
        all_ok = False

    # 5c) 显式重置后注入时间戳回退（在 15 ms 有效期内倒退 5 ms）
    print(f"[jump_backend] 探针 5c: 调用 {args.reset_service} 恢复后注入时间戳回退 (-5 ms)...")
    if not call_stones_reset():
        return 1
    received_odoms.clear()
    stream_healthy(0.5, x=jumped_x)
    anchor_ns = node.get_clock().now().nanoseconds
    publish_step(stamp_ns=anchor_ns, x=jumped_x, y=imu_y, z=imu_z, send_frame=False)
    time.sleep(0.003)
    rollback_ns = anchor_ns - 5_000_000
    for _ in range(15):
        publish_step(stamp_ns=rollback_ns, x=jumped_x, y=imu_y, z=imu_z, send_frame=False)
        rclpy.spin_once(node, timeout_sec=0.005)
        time.sleep(0.01)

    rb_latched = bool(latest_diag.get("fault_latched")) and "timestamp rollback" in str(
        latest_diag.get("fault_reason", "")
    )
    print(
        f"[jump_backend] 探针 5c 结果: fault_latched={latest_diag.get('fault_latched')}, "
        f"reason={latest_diag.get('fault_reason')}"
    )
    if not rb_latched:
        all_ok = False

    print(f"[jump_backend] 综合自检: {'PASS' if all_ok else 'FAIL'}")
    if args.self_verify and not all_ok:
        return 1
    return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="dog_w1 六桩与沟壑定位 5 类故障注入与离线回放（lida.md §8 步骤 6）"
    )
    parser.add_argument(
        "--scenario",
        choices=("dropout", "stale_stamp", "wrong_frame", "zero_quat", "jump_backend", "all"),
        required=True,
        help="故障场景名称（all 顺序执行前四类控制器拒绝测试）",
    )
    parser.add_argument("--course", choices=["stones", "gap"], default="stones")
    parser.add_argument("--odom-topic", help="定位里程计话题")
    parser.add_argument("--diag-topic", help="诊断 JSON 话题")
    parser.add_argument("--session-topic", default="/frontend/session", help="ZLIO 前端会话话题")
    parser.add_argument("--frame-topic", default="/frontend/frame", help="ZLIO 前端原子帧话题")
    parser.add_argument("--prediction-topic", default="/frontend/odometry", help="ZLIO 前端高频预测话题")
    parser.add_argument("--normal-sec", type=float, default=1.5, help="正常段时长（秒）")
    parser.add_argument("--fault-sec", type=float, default=0.6, help="故障注入时长（秒）")
    parser.add_argument("--rate-hz", type=float, default=200.0, help="前四类场景发布频率（Hz）")
    parser.add_argument("--stale-offset-ms", type=float, default=250.0, help="陈旧时间戳回退偏移（ms）")
    parser.add_argument("--self-verify", action="store_true", help="jump_backend 模式下任一拦截失败即返回非零")
    parser.add_argument(
        "--launch-backend",
        action="store_true",
        help="jump_backend 模式下自动在同一隔离域启动独立 backend_node（mode:=mapping stones_enabled:=true）并在结束后回收",
    )
    parser.add_argument(
        "--allow-default-domain",
        action="store_true",
        help="显式允许在默认 ROS_DOMAIN_ID=0 运行（联调请优先设置隔离域如 ROS_DOMAIN_ID=99）",
    )
    parser.add_argument(
        "--use-sim-time",
        action="store_true",
        help="启用 ROS 仿真时钟 /clock（对接 use_sim_time:=true 的仿真控制器时必开）",
    )
    return parser.parse_args()


def main() -> int:
    import subprocess
    import tempfile

    args = parse_args()
    args.odom_topic = args.odom_topic or f"/dog_w1/{args.course}_odom"
    args.diag_topic = args.diag_topic or f"/dog_w1/{args.course}_diagnostics"
    args.reset_service = f"/dog_w1/{args.course}_reset"
    domain_env = os.environ.get("ROS_DOMAIN_ID", "").strip()
    if not args.allow_default_domain and (not domain_env or domain_env == "0"):
        print(
            "安全拒绝: 为防止故障帧误入实机控制域，请设置非零隔离域后运行，例如:\n"
            "  ROS_DOMAIN_ID=99 python3 scripts/fault_injection_replay.py --scenario ...\n"
            "若确认处于离线安全环境，可附加 --allow-default-domain。",
            file=sys.stderr,
        )
        return 2

    backend_proc = None
    tmp_dir_obj = None
    if args.scenario == "jump_backend" and args.launch_backend:
        from ament_index_python.packages import get_package_share_directory
        config = os.path.join(get_package_share_directory("backend"), "config",
                              "backend_gap.yaml" if args.course == "gap" else "backend.yaml")
        tmp_dir_obj = tempfile.TemporaryDirectory(prefix="stones_fault_backend_")
        print(
            f"[jump_backend] 正在隔离域 ROS_DOMAIN_ID={domain_env or '0'} 启动独立 backend_node "
            "(mode:=mapping stones_enabled:=true)..."
        )
        backend_proc = subprocess.Popen(
            [
                "ros2",
                "launch",
                "backend",
                "backend.launch.py",
                f"config_file:={config}",
                "mode:=mapping",
                "stones_enabled:=true",
                f"save_directory:={tmp_dir_obj.name}/unused_map",
                "rviz:=false",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

    rclpy.init()
    node_kwargs = {}
    if args.use_sim_time:
        from rclpy.parameter import Parameter

        node_kwargs["parameter_overrides"] = [
            Parameter("use_sim_time", Parameter.Type.BOOL, True)
        ]
    node = Node("stones_fault_injection_replay", **node_kwargs)
    if args.use_sim_time:
        wait_deadline = time.monotonic() + 10.0
        while rclpy.ok() and node.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(node, timeout_sec=0.02)
            if time.monotonic() > wait_deadline:
                print("错误: 等待仿真 /clock 超过 10 s", file=sys.stderr)
                node.destroy_node()
                rclpy.shutdown()
                return 1
    try:
        if backend_proc is not None:
            probe_cli = node.create_client(Trigger, args.reset_service)
            deadline = time.monotonic() + 10.0
            while time.monotonic() < deadline:
                if backend_proc.poll() is not None:
                    print(
                        f"[jump_backend] 错误: 隔离 backend_node 提前退出 (rc={backend_proc.returncode})",
                        file=sys.stderr,
                    )
                    return 1
                if probe_cli.wait_for_service(timeout_sec=0.2):
                    break
            else:
                print("[jump_backend] 错误: 等待隔离 backend_node 就绪超时 (10 s)", file=sys.stderr)
                return 1
            node.destroy_client(probe_cli)
        if args.scenario == "jump_backend":
            return run_jump_backend_scenario(node, args)
        scenarios = (
            ("dropout", "stale_stamp", "wrong_frame", "zero_quat")
            if args.scenario == "all"
            else (args.scenario,)
        )
        for sc in scenarios:
            rc = run_controller_fault_scenario(
                node,
                sc,
                args.odom_topic,
                args.normal_sec,
                args.fault_sec,
                args.rate_hz,
                args.stale_offset_ms,
                args.course,
            )
            if rc != 0:
                return rc
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if backend_proc is not None:
            backend_proc.terminate()
            try:
                backend_proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                backend_proc.kill()
                backend_proc.wait()
        if tmp_dir_obj is not None:
            tmp_dir_obj.cleanup()


if __name__ == "__main__":
    raise SystemExit(main())
