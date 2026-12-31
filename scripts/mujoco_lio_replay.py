"""用独立动力学轨迹生成理想化扫描和 IMU。只允许在隔离的仿真域回放。"""
import argparse
from pathlib import Path
import os
import signal
import subprocess
import time

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.ndimage import gaussian_filter1d
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2, PointField
from nav_msgs.msg import Odometry
from std_msgs.msg import String

parser = argparse.ArgumentParser()
parser.add_argument("course", choices=["gap", "stones"])
parser.add_argument("output", type=Path)
parser.add_argument("--prepare", action="store_true", help="独立采集静态先验并创建仿真地图包")
parser.add_argument("--survey-sides", action="store_true", help="仅建图时增加桩列两侧的静态扫描，补充侧壁约束")
parser.add_argument("--offline", action="store_true", help="与 --prepare 一起使用，另外生成离线传感器序列")
parser.add_argument("--closed-loop", action="store_true", help="运行实际定位前后端和独立动力学控制器")
parser.add_argument("--seed", type=int, default=725)
parser.add_argument("--sim", type=Path, default=Path(__file__).resolve().parents[2] / "AT_sim2real")
parser.add_argument("--realtime", action="store_true", help="按 5 ms 传感器节拍尽量实时回放，保留断流保护")
parser.add_argument("--cloud-hz", type=int, choices=(20, 25, 50), help="闭环雷达整帧打包频率，保持每秒射线数不变")
parser.add_argument("--perturb", action="store_true", help="随机起点 ±20 mm、偏航 ±3°、摩擦 0.70～1.00")
parser.add_argument("--sensor", nargs=2, type=float, metavar=("RANGE_MM", "DROP"), help="测距标准差、整帧点云丢失率，同时添加 IMU 偏置和白噪声")
args = parser.parse_args()
if (args.perturb or args.sensor or args.realtime or args.cloud_hz) and not args.closed_loop:
    parser.error("扰动仅用于 --closed-loop")
course = args.course
folder = args.output.resolve() / course
if args.survey_sides and (not args.prepare or course!="stones"):
    parser.error("--survey-sides 仅用于梅花桩 --prepare")
if args.offline and not args.prepare:
    parser.error("--offline 需要 --prepare")
origin = np.array([3.18, 1.9, 0.] if course == "stones" else [-6., -2., 0.])
if args.prepare:
    folder.mkdir(exist_ok=True, parents=True)
    model = mj.MjModel.from_xml_path(str(args.sim / "src/rl_sar_zoo/dog_w1_description/mjcf/scene.xml"))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    model.geom_group[:] = (model.body_weldid[model.geom_bodyid] != 0).astype(int)
    groups = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    q = []
    if args.offline:
        rows = np.loadtxt(args.sim / "artifacts/dog_w1_scene" / course / "center.csv", delimiter=",")
        # 跳过重置后的自由落体，补足静态初始化，按 5 ms 对齐采样。
        ts = np.arange(-5., rows[-1, 1] - .10, .005)
        q = np.array([np.interp(np.maximum(ts, 0.) + .10, rows[:, 1], col) for col in rows[:, 2:9].T]).T
        q = gaussian_filter1d(q, 1.5, axis=0)
        base = Rotation.from_quat(q[:, [4, 5, 6, 3]])
        imu = base * Rotation.from_quat([1., 0., 0., 0.])
        imu_pos = q[:, :3] + base.apply([.161, -.02329, .24412])
        accel = imu.inv().apply(np.gradient(np.gradient(imu_pos, .005, axis=0), .005, axis=0) + [0., 0., 9.81])
        gyro = (imu[:-2].inv() * imu[2:]).as_rotvec() / .01
        gyro = np.pad(gyro, ((1, 1), (0, 0)), mode="edge")
        truth = np.c_[q[:, :3] - origin, base.as_quat(), accel, gyro]
        np.save(folder / "motion.npy", truth)
    # 每 5 ms 一批射线。单独采集静态先验，点云不包含机器人自身网格。
    rng = np.random.default_rng(725)
    n = 1000
    ids, distances = np.empty(n, np.int32), np.empty(n)
    clouds, prior = [], []
    # 保持原来两次中线采样的随机序列，补扫使用另一条随机序列。
    survey = np.random.default_rng(726)
    for i in range(-900 if args.survey_sides else -180, len(q)):
        gen = survey if i < -180 else rng
        angle = gen.uniform(-np.pi, np.pi, n)
        elev = gen.uniform(-.12, .90, n)
        vec = np.c_[np.cos(elev) * np.cos(angle), np.cos(elev) * np.sin(angle), np.sin(elev)]
        if i < 0:
            xyz = origin + [(-i % 90) / 89 * (2.7 if course == "stones" else 1.16), 0., (.65 if course == "stones" else .81) + .12 * (i < -90)]
            if i < -180:
                strip = (-i-181)//90
                xyz = origin + [(-i % 90)/89*3., (.42 if strip < 4 else -.42), .48+.10*(strip%4)]
            rays = vec * [1., -1., -1.]
        else:
            xyz = q[i, :3] + base[i].apply([.15, 0., .20])
            rays = imu[i].apply(vec)
        mj.mj_multiRay(model, data, xyz, rays.ravel(), groups, 1, -1, ids, distances, n, 15.)
        valid = (distances > .25) & (distances < 15.)
        if i < 0:
            points = (xyz - origin) + rays[valid] * distances[valid, None]
            if i < -180:
                # 两侧补扫只取地面与桩顶之间的立面，避免水平面重复采样拖慢重定位。
                points = points[(points[:, 2] > .005) & (points[:, 2] < .195)]
            prior.append(points)
        else:
            points = np.zeros(valid.sum(), dtype=[("xyz", "<f4", 3), ("offset_time", "<u4")])
            points["xyz"] = vec[valid] * distances[valid, None]
            points["offset_time"] = (i % 10) * 5000000
            clouds.append(points)
            if i % 10 == 9:
                np.concatenate(clouds).tofile(folder / f"{i}.bin")
                clouds.clear()
    xyz = np.concatenate(prior)
    with (folder / "prior.pcd").open("wb") as f:
        f.write(f"VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(xyz)}\nHEIGHT 1\nPOINTS {len(xyz)}\nDATA binary\n".encode())
        np.c_[xyz, np.ones(len(xyz))].astype("<f4").tofile(f)
    # 描述子与 backend.yaml 的 Scan Context 参数须一致。只写到用户指定的仿真目录。
    subprocess.run([
        "ros2", "run", "backend", "build_pcd_map_bundle", "--input", str(folder / "prior.pcd"),
        "--out-bundle", str(folder / "fine"), "--x-min", "0", "--x-max", "3.2" if course == "stones" else "1.6",
        "--y-min", "-0.2", "--y-max", "0.2", "--sensor-z", "0.69" if course == "stones" else "0.85",
        "--bundle-step", "0.4", "--bundle-yaws", "0", "--map-voxel", "0.02", "--scan-voxel", "0.022",
        "--min-distance", "0.25", "--max-distance", "15", "--fov-down", "-52", "--fov-up", "7",
        "--sc-rings", "30", "--sc-sectors", "90", "--sc-max-radius", "15", "--sc-downsample", "0.08",
        "--sc-lidar-height", "2", "--sc-augment-count", "3", "--sc-lateral-shift", "0.5",
        "--sc-min-bin-points", "1",
    ], check=True)
    if not args.closed_loop:
        raise SystemExit

if os.environ.get("ROS_DOMAIN_ID") != "187" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
    raise SystemExit("仅在 ROS_DOMAIN_ID=187 且 ROS_LOCALHOST_ONLY=1 下回放")
if args.closed_loop:
    if not (folder / "fine/keyframes.txt").exists():
        parser.error("缺少仿真先验地图，请先指定 --prepare")
    name = f"lio_{args.seed}"
    trace = folder / f"{name}.csv"
    runner = args.sim / "build/rl_sar/dog_w1_gap"
    with (folder / f"{name}_ros.log").open("w") as log, (folder / f"{name}.log").open("w") as task_log:
        launch = subprocess.Popen([
            "ros2", "launch", "bringup", "dogdingwei.launch.py", "driver:=false", "input_type:=pointcloud2",
            f"course:={course}", "use_sim_time:=true", "imu_acceleration_scale:=1.0", f"prior_map:={folder / 'fine'}",
        ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            time.sleep(2.)
            if launch.poll() is not None:
                raise SystemExit(f"定位节点启动失败，检查 {log.name}")
            cmd = [str(runner)] + (["--stones"] if course == "stones" else [])
            cmd.append("--lio")
            if args.realtime:
                cmd.append("--realtime")
            cmd.extend(["--cloud-hz", str(args.cloud_hz or (25 if course == "stones" else 20))])
            if args.perturb:
                cmd.append("--perturb")
            if args.sensor:
                cmd.extend(["--sensor", *map(str, args.sensor)])
            result = subprocess.Popen(cmd + ["1", str(args.seed), str(trace)],
                                      stdout=task_log, stderr=subprocess.STDOUT)
            # 物理步结束后传感器立即停发，勿将 ROS 析构耗时算成运动期间的断流。
            # 仍检查全部定位日志和仿真退出码，任何已发生的锁存都判为失败。
            deadline = time.monotonic() + 150.
            with Path(task_log.name).open() as status:
                while result.poll() is None:
                    if time.monotonic() >= deadline:
                        result.kill()
                        result.wait()
                        raise subprocess.TimeoutExpired(cmd, 150)
                    if any(line.startswith("通过 ") for line in status):
                        break
                    time.sleep(.01)
        finally:
            if launch.poll() is None:
                launch.send_signal(signal.SIGINT)
                try:
                    launch.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGTERM)
                    launch.wait(timeout=5)
    try:
        result.wait(timeout=10)
    except subprocess.TimeoutExpired:
        result.kill()
        result.wait()
        raise
    print(Path(task_log.name).read_text().strip())
    ros_log = Path(log.name).read_text()
    if "process has died" in ros_log or "TRIPPED" in ros_log or ros_log.count("process has finished cleanly") < 2:
        raise SystemExit(f"定位节点异常、触发保护或未正常退出，检查 {log.name}")
    samples = np.loadtxt(str(trace) + ".pose.csv", skiprows=1, delimiter=",", ndmin=2)
    if not samples.size or samples.shape[1] != 9 or not np.isfinite(samples).all():
        raise SystemExit("定位记录为空、字段缺失或包含非有限值")
    if result.returncode == 0 and not np.allclose(np.diff(samples[:, 0]), .020, atol=1e-6):
        raise SystemExit("定位记录与策略推理的 50 Hz 时序不一致")
    err = samples[:, 5:9] - samples[:, 1:5]
    err[:, :3] *= 1000.
    err[:, 3] = np.degrees(np.arctan2(np.sin(err[:, 3]), np.cos(err[:, 3])))
    print("策略输入绝对误差 P95 和最大值，依次为 X/Y/Z (mm) 和偏航 (°)")
    stats = np.percentile(np.abs(err), [95, 100], axis=0)
    print(stats.round(3))
    if course == "stones":
        # 单独检查传感器时间的原始输出，避免只在 50 Hz 推理时刻采样而漏掉帧间误差。
        raw = np.loadtxt(str(trace) + ".odom.csv", skiprows=1, delimiter=",", ndmin=2)
        truth = np.loadtxt(trace, usecols=(1, 3), delimiter=",", ndmin=2)
        raw = raw[(raw[:, 0] >= 0.) & (raw[:, 0] <= samples[-1, 0])]
        if (len(raw) < 2 or not np.isfinite(raw).all() or np.any(np.diff(raw[:, 0]) <= 0.)
                or np.max(np.diff(np.r_[0., raw[:, 0], samples[-1, 0]])) > .020001):
            raise SystemExit("雷达里程计无效、时间戳逆序或间隔超过 20 ms")
        y = np.interp(raw[:, 0], truth[:, 0], truth[:, 1] - origin[1], left=samples[0, 2])
        p95, peak = np.percentile(np.abs(raw[:, 2] - y) * 1000., [95, 100])
        print(f"原始里程计 {len(raw)} 帧，横向 P95 {p95:.4f} mm，峰值 {peak:.4f} mm")
        if max(p95, stats[0, 1]) > 5.:
            raise SystemExit("梅花桩原始里程计或策略输入的横向误差 P95 超过 5 mm")
    raise SystemExit(result.returncode)
rclpy.init()
node = rclpy.create_node("dog_w1_sensor_replay")
clock = node.create_publisher(Clock, "/clock", 10)
imu_pub = node.create_publisher(Imu, "/livox/imu", 100)
cloud_pub = node.create_publisher(PointCloud2, "/livox/lidar", 10)
motion = np.load(folder / "motion.npy")
out = (folder / "odom.csv").open("w")
diag = (folder / "diagnostics.log").open("w")
def record(msg):
    stamp = msg.header.stamp
    pos, rot = msg.pose.pose.position, msg.pose.pose.orientation
    index = round(((stamp.sec - 10) * 1000000000 + stamp.nanosec) / 5000000)
    print(index, i, pos.x, pos.y, pos.z, rot.x, rot.y, rot.z, rot.w, sep=",", file=out, flush=True)
node.create_subscription(Odometry, f"/dog_w1/{course}_odom", record, qos_profile_sensor_data)
node.create_subscription(String, f"/dog_w1/{course}_diagnostics", lambda m: print(m.data, file=diag, flush=True), 10)
time.sleep(1.)
for i, row in enumerate(motion):
    tick = Clock()
    tick.clock.sec, tick.clock.nanosec = divmod(10000000000 + i * 5000000, 1000000000)
    clock.publish(tick)
    time.sleep(.002)
    msg = Imu()
    msg.header.stamp = tick.clock
    msg.header.frame_id = "livox_frame"
    msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = row[7:10]
    msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = row[10:]
    imu_pub.publish(msg)
    if i % 10 == 0:
        start = tick.clock
    if i % 10 == 9:
        cloud = PointCloud2()
        cloud.header.stamp, cloud.header.frame_id = start, "livox_frame"
        cloud.fields = [PointField(name=k, offset=j*4, datatype=7 if j<3 else 6, count=1)
                        for j, k in enumerate(("x", "y", "z", "offset_time"))]
        cloud.data = (folder / f"{i}.bin").read_bytes()
        cloud.height, cloud.width, cloud.point_step, cloud.row_step = 1, len(cloud.data)//16, 16, len(cloud.data)
        cloud_pub.publish(cloud)
    for _ in range(3):
        rclpy.spin_once(node, timeout_sec=0.)
    time.sleep(.007)
out.close()
diag.close()
node.destroy_node()
rclpy.shutdown()
