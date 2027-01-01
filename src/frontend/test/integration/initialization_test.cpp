/**
 * @file initialization_test.cpp
 * @brief 验证重力一致的启动、持续建图和暖重置行为。
 */
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>

#include "zlio/odometry.hpp"
#include "zlio/state.hpp"

namespace zlio {
namespace {
/// 构造三个正交平面的定时扫描，可选单精度坐标及孤立回波。
Scan roomScan(Time begin, Time end, bool float_coordinates = false, bool isolated_return = false) {
    Scan scan;
    for (int first = -20; first <= 20; ++first)
        for (int second = -20; second <= 20; ++second) {
            const double u = float_coordinates ? static_cast<float>(.1 * first) : .1 * first;
            const double v = float_coordinates ? static_cast<float>(.1 * second) : .1 * second;
            scan.push_back({Vec3(4, u, v), 0, 0});
            scan.push_back({Vec3(u, 4, v), 0, 0});
            scan.push_back({Vec3(u, v, -2), 0, 0});
        }
    for (std::size_t index = 0; index < scan.size(); ++index)
        scan[index].time =
            begin + (end - begin) * static_cast<Time>(index + 1) / static_cast<Time>(scan.size());
    if (isolated_return)
        scan.push_back({Vec3(4.5, 0, 0), end, 0});
    return scan;
}

class StationaryMapping : public ::testing::TestWithParam<std::tuple<bool, bool>> {};

/// 连续静止观测在完成初始化后保持有限后验及有效雷达更新。
TEST_P(StationaryMapping, RepeatedGeometryKeepsFinitePosteriorsAfterInitialization) {
    const auto [float_coordinates, isolated_return] = GetParam();
    const Config config = loadConfig(ZLIO_TEST_CONFIG);
    Odometry odometry(config);
    constexpr Time kStartTime = 1000000000LL;
    constexpr Time kImuPeriod = 10000000LL;
    constexpr Time kScanPeriod = 100000000LL;
    std::vector<FrameResult> outputs;
    for (int step = 1; step <= 350; ++step) {
        Imu imu;
        imu.time = kStartTime + step * kImuPeriod;
        imu.acceleration.z() = config.gravity;
        odometry.addImu(imu);
        if (step % 10 == 0) {
            odometry.addScan(
                roomScan(imu.time - kScanPeriod, imu.time, float_coordinates, isolated_return));
            const auto batch = odometry.processAvailable();
            outputs.insert(outputs.end(), batch.begin(), batch.end());
        }
    }
    const auto tail = odometry.processAvailable(true);
    outputs.insert(outputs.end(), tail.begin(), tail.end());
    ASSERT_TRUE(odometry.initialized()) << odometry.initializationStatus().reason;
    ASSERT_GE(outputs.size(), 10U);
    for (const auto& frame : outputs) {
        EXPECT_TRUE(frame.lidar_updated);
        EXPECT_GT(frame.matches, 0U);
        EXPECT_LT(frame.estimate.state.velocity.norm(), .02);
        EXPECT_LT(frame.estimate.state.pose.position.norm(), .001);
        EXPECT_TRUE(numericallyPositiveCovariance(frame.estimate.covariance));
    }
}

/// 为坐标精度与孤立回波组合生成明确的用例名称。
std::string stationaryScenarioName(
    const ::testing::TestParamInfo<StationaryMapping::ParamType>& info) {
    const auto [float_coordinates, isolated_return] = info.param;
    return std::string(float_coordinates ? "FloatCoordinates" : "DoubleCoordinates") +
           (isolated_return ? "WithIsolatedReturn" : "WithoutIsolatedReturn");
}

INSTANTIATE_TEST_SUITE_P(CoordinatesAndSupport, StationaryMapping,
                         ::testing::Combine(::testing::Bool(), ::testing::Bool()),
                         stationaryScenarioName);

/// 起台静止时能从测量均值恢复陀螺零偏，不把恒定加计偏差积分成速度。
TEST(OdometryInitialization, StationaryStartUsesMeasuredBias) {
    auto config = loadConfig(ZLIO_TEST_CONFIG);
    config.initialization.stationary_start = true;
    Odometry odometry(config);
    const Vec3 bias(0.001, -0.002, 0.001);
    for (int step = 1; step <= 350 && !odometry.initialized(); ++step) {
        Imu imu;
        imu.time = nanoseconds(1 + .01 * step);
        imu.acceleration.z() = config.gravity + 0.02;
        imu.angular_velocity = bias;
        odometry.addImu(imu);
        if (step % 10 == 0) {
            auto scan = roomScan(imu.time - nanoseconds(.1), imu.time);
            for (std::size_t i = 0; i < scan.size(); ++i)
                scan[i].position *= 1.0 + 0.001 * std::sin(1.37 * i + step);
            odometry.addScan(std::move(scan));
            odometry.processAvailable();
        }
    }
    ASSERT_TRUE(odometry.initialized()) << odometry.initializationStatus().reason;
    const auto state = odometry.estimate().state;
    EXPECT_LT(state.velocity.norm(), 1e-7);
    EXPECT_LT((state.gyro_bias - bias).norm(), 1e-7);
    EXPECT_NEAR(state.accel_bias.z(), 0.02, 1e-7);
    EXPECT_TRUE(numericallyPositiveCovariance(odometry.estimate().covariance));
}

/// 完成启动后执行暖重置，验证新局部地图、偏置保留及待处理数据清空。
TEST(OdometryInitialization, SupportedRoomHandsOffOnceAndWarmResetStartsNewLocalMap) {
    Config config;
    config.association_threads = 1;
    config.initialization.optimization.thread_count = 1;
    Odometry odometry(config);
    std::vector<FrameResult> outputs;
    for (int step = 1; step <= 500; ++step) {
        Imu imu;
        imu.time = nanoseconds(1 + .01 * step);
        imu.acceleration.z() = config.gravity;
        odometry.addImu(imu);
        if (step % 10 == 0) {
            odometry.addScan(roomScan(imu.time - nanoseconds(.1), imu.time));
            const auto batch = odometry.processAvailable();
            outputs.insert(outputs.end(), batch.begin(), batch.end());
        }
        if (outputs.size() >= 3)
            break;
    }
    ASSERT_TRUE(odometry.initialized()) << odometry.initializationStatus().reason;
    ASSERT_GE(outputs.size(), 3U);
    EXPECT_LT(odometry.estimate().state.velocity.norm(), 1e-5);
    EXPECT_TRUE(numericallyPositiveCovariance(odometry.estimate().covariance));
    for (std::size_t index = 1; index < outputs.size(); ++index)
        EXPECT_GT(outputs[index].estimate.state.time, outputs[index - 1].estimate.state.time);
    const auto bias = odometry.estimate().state.accel_bias;
    const auto speed = odometry.estimate().state.velocity.norm();
    ASSERT_TRUE(odometry.resetWarm());
    EXPECT_LT(odometry.estimate().state.pose.position.norm(), 1e-12);
    EXPECT_NEAR(odometry.estimate().state.velocity.norm(), speed, 1e-12);
    EXPECT_LT((odometry.estimate().state.accel_bias - bias).norm(), 1e-12);
    EXPECT_TRUE(odometry.initialized());
    EXPECT_TRUE(odometry.processAvailable(true).empty());
}

/// 有限预算把积压窗口分散到多次调用，且不丢失或重复观测端点。
TEST(OdometryInitialization, BoundedCatchUpSplitsBacklogWithoutLosingObservationEnds) {
    Config config;
    config.association_threads = 1;
    config.initialization.optimization.thread_count = 1;
    Odometry odometry(config);
    constexpr Time kStart = 1000000000LL, kImuPeriod = 10000000LL, kScanPeriod = 100000000LL;
    Time time = kStart;
    for (int step = 1; step <= 400 && !odometry.initialized(); ++step) {
        time = kStart + step * kImuPeriod;
        Imu imu;
        imu.time = time;
        imu.acceleration.z() = config.gravity;
        odometry.addImu(imu);
        if (step % 10 == 0) {
            odometry.addScan(roomScan(time - kScanPeriod, time));
            odometry.processAvailable();
        }
    }
    ASSERT_TRUE(odometry.initialized()) << odometry.initializationStatus().reason;
    odometry.processAvailable(true);
    ASSERT_TRUE(odometry.processAvailable(true).empty());
    // 只接收不处理，制造需要追赶的积压。
    for (int step = 1; step <= 120; ++step) {
        time += kImuPeriod;
        Imu imu;
        imu.time = time;
        imu.acceleration.z() = config.gravity;
        odometry.addImu(imu);
        if (step % 10 == 0)
            odometry.addScan(roomScan(time - kScanPeriod, time));
    }
    std::vector<Time> ends;
    for (int call = 0; call < 500; ++call) {
        const auto batch = odometry.processAvailable(false, 1);
        ASSERT_LE(batch.size(), 1U);
        if (batch.empty())
            break;
        ends.push_back(batch.front().estimate.state.time);
    }
    ASSERT_GE(ends.size(), 4U);
    EXPECT_EQ(std::adjacent_find(ends.begin(), ends.end()), ends.end());
}

/// 以物理状态直接定义新局部坐标系，供数值差分独立计算误差图表变换。
State stateInResetFrame(State state) {
    const Mat3 rotation = state.pose.rotation.toRotationMatrix();
    const Vec3 heading = rotation.col(0);
    const Eigen::Quaterniond new_from_old(
        Eigen::AngleAxisd(-std::atan2(heading.y(), heading.x()), Vec3::UnitZ()));
    state.pose.rotation = (new_from_old * state.pose.rotation).normalized();
    state.pose.position.setZero();
    state.velocity = new_from_old * state.velocity;
    return state;
}

/// 运动中重置保留机体系速度，并将完整协方差按数值差分得到的 Jacobian 搬到新图表。
TEST(OdometryInitialization, MovingWarmResetPreservesVelocityAndTransformsCovariance) {
    Config config;
    config.association_threads = 1;
    config.initialization.optimization.thread_count = 1;
    Odometry odometry(config);
    const Time motion_begin = nanoseconds(4.5);
    const Vec3 acceleration(.4, -.2, .1);
    const Vec3 angular_velocity(.05, -.04, .3);
    for (int step = 1; step <= 550; ++step) {
        Imu imu;
        imu.time = nanoseconds(1) + step * nanoseconds(.01);
        const double duration = std::max(0., seconds(imu.time - motion_begin));
        const auto rotation = expRotation(duration * angular_velocity);
        imu.acceleration = duration > 0
                               ? rotation.conjugate() * (acceleration + Vec3(0, 0, config.gravity))
                               : Vec3(0, 0, config.gravity);
        imu.angular_velocity = duration > 0 ? angular_velocity : Vec3::Zero();
        odometry.addImu(imu);
        if (step % 10 == 0) {
            auto scan = roomScan(imu.time - nanoseconds(.1), imu.time);
            for (auto& point : scan) {
                const double elapsed = std::max(0., seconds(point.time - motion_begin));
                point.position = expRotation(elapsed * angular_velocity).conjugate() *
                                 (point.position - .5 * elapsed * elapsed * acceleration);
            }
            odometry.addScan(std::move(scan));
            odometry.processAvailable();
        }
    }
    ASSERT_TRUE(odometry.initialized()) << odometry.initializationStatus().reason;
    const Estimate previous = odometry.estimate();
    ASSERT_GT(previous.state.velocity.norm(), .5);
    const State expected = stateInResetFrame(previous.state);
    Mat15 jacobian;
    constexpr double kStep = 1e-6;
    for (int column = 0; column < 15; ++column) {
        const Vec15 delta = kStep * Vec15::Unit(column);
        jacobian.col(column) =
            (difference(stateInResetFrame(retract(previous.state, delta)), expected) -
             difference(stateInResetFrame(retract(previous.state, -delta)), expected)) /
            (2 * kStep);
    }
    Mat15 expected_covariance = jacobian * previous.covariance * jacobian.transpose();
    const double gauge_variance = config.initialization.registration.initial_state_variance;
    expected_covariance.topLeftCorner<3, 3>().diagonal().array() += gauge_variance;
    expected_covariance(5, 5) += gauge_variance;
    ASSERT_TRUE(odometry.resetWarm());
    const Estimate reset = odometry.estimate();
    EXPECT_LT(difference(reset.state, expected).norm(), 1e-12);
    EXPECT_EQ(reset.state.time, previous.state.time);
    EXPECT_LT((reset.state.pose.rotation.conjugate() * reset.state.velocity -
               previous.state.pose.rotation.conjugate() * previous.state.velocity)
                  .norm(),
              1e-12);
    EXPECT_LT((reset.covariance - expected_covariance).norm(), 1e-7 * expected_covariance.norm());
    EXPECT_TRUE(numericallyPositiveCovariance(reset.covariance));
}

/// 雷达长时间中断后，暖重置明确拒绝失去历史支撑的旧后验且不改变状态。
TEST(OdometryInitialization, ExpiredHistoryDeclinesWarmResetWithoutMutation) {
    Config config;
    config.association_threads = 1;
    config.initialization.optimization.thread_count = 1;
    Odometry odometry(config);
    Imu imu;
    imu.acceleration.z() = config.gravity;
    for (int step = 1; step <= 350; ++step) {
        imu.time = nanoseconds(1) + step * nanoseconds(.01);
        odometry.addImu(imu);
        if (step % 10 == 0) {
            odometry.addScan(roomScan(imu.time - nanoseconds(.1), imu.time));
            odometry.processAvailable();
        }
    }
    ASSERT_TRUE(odometry.initialized()) << odometry.initializationStatus().reason;
    const Estimate previous = odometry.estimate();
    bool expired = false;
    for (int step = 0; step < 3100; ++step) {
        imu.time += nanoseconds(.01);
        try {
            odometry.addImu(imu);
        } catch (const std::runtime_error&) {
            expired = true;
            break;
        }
    }
    ASSERT_TRUE(expired);
    for (int attempt = 0; attempt < 2; ++attempt) {
        EXPECT_FALSE(odometry.resetWarm());
        EXPECT_EQ(odometry.estimate().state.time, previous.state.time);
        EXPECT_EQ(difference(odometry.estimate().state, previous.state).norm(), 0);
        EXPECT_EQ((odometry.estimate().covariance - previous.covariance).norm(), 0);
    }
}

/// 倒装 IMU + 20 Hz 瞬时快照 + 远距非对称墙角/台阶场景下，粗配准与初始化不得出现系统性漂移或虚假零偏。
TEST(OdometryInitialization, InvertedImuInstantaneousAsymmetricCornerRoomStaysUnbiased) {
    Config config = loadConfig(ZLIO_TEST_CONFIG);
    config.association_threads = 1;
    config.initialization.optimization.thread_count = 1;
    config.body_from_lidar.position = Vec3(0, 0, 0.03);
    config.body_from_lidar.rotation = Eigen::Quaterniond::Identity();

    auto asymmetricCornerScan = [](Time stamp) {
        Scan scan;
        // 近侧两堵垂直墙（模拟场地拐角）+ 地面 + 远处台阶/斜坡边角（5~10m 处非共面特征）
        for (int a = -15; a <= 45; ++a) {
            for (int b = -8; b <= 12; ++b) {
                const double u = 0.2 * a;
                const double v = 0.15 * b;
                scan.push_back({Vec3(-1.2, u, v), stamp, 0});
                scan.push_back({Vec3(u, -1.2, v), stamp, 0});
            }
        }
        for (int x = -6; x <= 45; ++x)
            for (int y = -6; y <= 45; ++y)
                scan.push_back({Vec3(0.2 * x, 0.2 * y, 0.8), stamp, 0});
        // 远处墙面与 0.4m 高台阶折角：旧无量纲 A·p=-1 在 6~10m 处会把 30cm+ 折角误判为有效平面
        for (int k = 0; k <= 30; ++k) {
            const double y = -1.0 + 0.25 * k;
            scan.push_back({Vec3(8.0, y, 0.4), stamp, 0});
            scan.push_back({Vec3(8.0, y, 0.8), stamp, 0});
            scan.push_back({Vec3(8.4, y, 0.4), stamp, 0});
            scan.push_back({Vec3(8.8, y, 0.0), stamp, 0});
        }
        return scan;
    };

    Odometry odometry(config);
    constexpr Time kStart = 1000000000LL;
    constexpr Time kImuPeriod = 5000000LL;   // 200 Hz
    constexpr Time kScanPeriod = 50000000LL; // 20 Hz 瞬时快照
    std::vector<FrameResult> outputs;
    for (int step = 1; step <= 450; ++step) {
        Imu imu;
        imu.time = kStart + step * kImuPeriod;
        imu.acceleration = Vec3(0, 0, -config.gravity);  // 倒装 IMU
        odometry.addImu(imu);
        if (step % 10 == 0) {
            odometry.addScan(asymmetricCornerScan(imu.time));
            const auto batch = odometry.processAvailable();
            outputs.insert(outputs.end(), batch.begin(), batch.end());
        }
    }
    ASSERT_TRUE(odometry.initialized()) << odometry.initializationStatus().reason;
    ASSERT_GE(outputs.size(), 10U);
    for (std::size_t i = 0; i < outputs.size(); ++i) {
        const auto& frame = outputs[i];
        EXPECT_TRUE(frame.lidar_updated);
        EXPECT_GT(frame.matches, 0U);
        EXPECT_LT(frame.estimate.state.pose.position.norm(), 0.02);
        EXPECT_LT(frame.estimate.state.velocity.norm(), 0.05);
        EXPECT_LT(frame.estimate.state.gyro_bias.norm(), 0.005);
        EXPECT_LT(frame.estimate.state.accel_bias.norm(), 0.1);
        if (i > 0) {
            EXPECT_EQ(frame.estimate.state.time - outputs[i - 1].estimate.state.time, kScanPeriod);
        }
    }
}

/// 运动暖重置后经历短时无激光间隔再恢复扫描时，重建局部地图与共享平面似然必须保持正定并连续跟踪。
TEST(OdometryInitialization, MovingWarmResetWithScanGapContinuesTracking) {
    Config config = loadConfig(ZLIO_TEST_CONFIG);
    Odometry odometry(config);
    odometry.setOutputResolution(0.20);

    std::vector<Vec3> room_points;
    for (int i = -20; i <= 20; ++i) {
        for (int j = -20; j <= 20; ++j) {
            const double u = 0.1 * i, v = 0.1 * j;
            room_points.emplace_back(4.0, u, v);
            room_points.emplace_back(u, 4.0, v);
            room_points.emplace_back(u, v, -2.0);
        }
    }
    const Mat3 R_bl = config.body_from_lidar.rotation.toRotationMatrix();
    const Vec3 t_bl = config.body_from_lidar.position;

    auto motionAt = [](double sec) -> std::pair<double, double> {
        const double elapsed = std::max(0.0, sec - 4.5);
        return {0.2 * elapsed * elapsed, 0.2 * elapsed};
    };
    auto movingScan = [&](Time end) {
        Scan scan;
        scan.reserve(room_points.size());
        const std::size_t count = room_points.size();
        const Time begin = end - 100000000LL;
        for (std::size_t idx = 0; idx < count; ++idx) {
            const Time offset = static_cast<Time>((idx + 1) * 100000000ULL / count);
            const auto [px, yaw] = motionAt((begin + offset) * 1e-9);
            const double c = std::cos(yaw), s = std::sin(yaw);
            const Vec3& pt = room_points[idx];
            const Vec3 body(c * (pt.x() - px) + s * pt.y(),
                            -s * (pt.x() - px) + c * pt.y(), pt.z());
            const Vec3 lidar = R_bl.transpose() * (body - t_bl);
            scan.push_back({Vec3(static_cast<float>(lidar.x()),
                                 static_cast<float>(lidar.y()),
                                 static_cast<float>(lidar.z())),
                            begin + offset, 0});
        }
        return scan;
    };

    int step = 0;
    auto feed = [&](int samples, bool lidar) {
        std::vector<FrameResult> frames;
        for (int k = 0; k < samples; ++k) {
            ++step;
            const Time ts = 1000000000LL + step * 10000000LL;
            const auto [px, yaw] = motionAt(ts * 1e-9);
            (void)px;
            const bool moving = ts > 4500000000LL;
            Imu imu;
            imu.time = ts;
            imu.acceleration = Vec3(moving ? 0.4 * std::cos(yaw) : 0.0,
                                    moving ? -0.4 * std::sin(yaw) : 0.0,
                                    config.gravity);
            imu.angular_velocity = Vec3(0.0, 0.0, moving ? 0.2 : 0.0);
            odometry.addImu(imu);
            if (lidar && step % 10 == 0)
                odometry.addScan(movingScan(ts));
            auto batch = odometry.processAvailable();
            frames.insert(frames.end(), batch.begin(), batch.end());
        }
        return frames;
    };

    feed(550, true);
    feed(1, false);
    ASSERT_TRUE(odometry.initialized()) << odometry.initializationStatus().reason;
    for (int epoch = 1; epoch <= 2; ++epoch) {
        ASSERT_TRUE(odometry.resetWarm());
        feed(20, false);
        const auto frames = feed(60, true);
        EXPECT_TRUE(std::any_of(frames.begin(), frames.end(), [](const FrameResult& f) {
            return f.lidar_updated && f.matches > 0;
        }));
    }
}

/// 单拍剧烈未抗混叠刚体接触冲击（如坡道折角 350 m/s^2 脉冲）不应引发点面拒收、零偏污染或速度发散。
TEST(OdometryTracking, RecoversFromSingleTickContactShockWithoutDivergence) {
    Config config;
    config.association_threads = 1;
    config.initialization.optimization.thread_count = 1;
    config.initialization.minimum_directional_support = 0.0;
    config.window.minimum_interval = 0.03;
    config.window.maximum_interval = 0.12;
    Odometry odometry(config);

    // 200 Hz IMU + 20 Hz 瞬时快照点云（与 Gazebo 仿真一致）；[3.5s, 4.0s] 匀加速至 0.8 m/s，之后匀速巡航
    constexpr double kDt = 0.005;
    constexpr double kAccelX = 1.6;
    constexpr double kAccelDuration = 0.5;
    constexpr double kVelocityX = kAccelX * kAccelDuration;
    const Time t0 = nanoseconds(1.0);
    const Time motion_start = nanoseconds(3.5);
    const int shock_step = 742;  // t = 4.710s，处于匀速巡航中（帧间第 2 个 IMU 样本）

    auto kinematicsAt = [&](Time t) -> std::tuple<Vec3, Vec3, Vec3> {
        const double elapsed = seconds(t - motion_start);
        if (elapsed <= 0.0)
            return {Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
        if (elapsed < kAccelDuration) {
            return {Vec3(0.5 * kAccelX * elapsed * elapsed, 0.0, 0.0),
                    Vec3(kAccelX * elapsed, 0.0, 0.0), Vec3(kAccelX, 0.0, 0.0)};
        }
        const double cruise = elapsed - kAccelDuration;
        const double accel_dist = 0.5 * kAccelX * kAccelDuration * kAccelDuration;
        return {Vec3(accel_dist + kVelocityX * cruise, 0.0, 0.0), Vec3(kVelocityX, 0.0, 0.0),
                Vec3::Zero()};
    };

    Vec3 pre_shock_bias = Vec3::Zero();
    bool captured_pre_shock = false;
    double max_pos_err_after_recovery = 0.0;
    double max_vel_err_after_recovery = 0.0;
    double max_bias_delta = 0.0;
    int post_shock_frames = 0;

    for (int step = 1; step <= 1000; ++step) {
        const Time ts = t0 + step * nanoseconds(kDt);
        const auto [pos_imu, vel_imu, acc_imu] = kinematicsAt(ts);
        (void)pos_imu;
        (void)vel_imu;
        Imu imu;
        imu.time = ts;
        imu.acceleration = acc_imu + Vec3(0.0, 0.0, config.gravity);
        if (step == shock_step) {
            // 单拍 ~350 m/s^2 未抗混叠刚体冲击，梯形积分会注入 ~1.75 m/s 虚假速度跳变
            imu.acceleration += Vec3(-300.0, 150.0, -100.0);
            imu.angular_velocity = Vec3(0.15, -0.35, 0.05);
        }
        odometry.addImu(imu);

        if (step % 10 == 0) {
            auto scan = roomScan(ts, ts);
            const auto [pos, vel, acc] = kinematicsAt(ts);
            (void)vel;
            (void)acc;
            for (auto& point : scan) {
                point.position -= pos;
                point.time = ts;
            }
            odometry.addScan(std::move(scan));
            const auto results = odometry.processAvailable();
            for (const auto& frame : results) {
                if (step < shock_step) {
                    pre_shock_bias = frame.estimate.state.accel_bias;
                    captured_pre_shock = true;
                } else if (step > shock_step) {
                    ++post_shock_frames;
                    EXPECT_TRUE(frame.lidar_updated);
                    EXPECT_GT(frame.matches, 100u);
                    max_bias_delta = std::max(
                        max_bias_delta,
                        (frame.estimate.state.accel_bias - pre_shock_bias).norm());
                    if (step >= shock_step + 30) {
                        const auto [true_p, true_v, true_a] =
                            kinematicsAt(frame.estimate.state.time);
                        (void)true_a;
                        max_pos_err_after_recovery = std::max(
                            max_pos_err_after_recovery,
                            (frame.estimate.state.pose.position - true_p).norm());
                        max_vel_err_after_recovery = std::max(
                            max_vel_err_after_recovery,
                            (frame.estimate.state.velocity - true_v).norm());
                    }
                }
            }
        }
    }

    ASSERT_TRUE(odometry.initialized()) << odometry.initializationStatus().reason;
    ASSERT_TRUE(captured_pre_shock);
    ASSERT_GT(post_shock_frames, 15);
    EXPECT_LT(max_pos_err_after_recovery, 0.05);
    EXPECT_LT(max_vel_err_after_recovery, 0.08);
    EXPECT_LT(max_bias_delta, 0.05);
}

/// 倒装传感器带微小非对称倾角启动时，重力对齐须锁定首帧 +X 朝世界 +X，不得在 180° 奇异点随机甩偏航向。
TEST(OdometryInitialization, InvertedMountWithSmallTiltKeepsForwardHeadingAlignedToWorldX) {
    for (const bool stationary_start : {false, true}) {
        auto config = loadConfig(ZLIO_TEST_CONFIG);
        config.initialization.stationary_start = stationary_start;
        config.association_threads = 1;
        config.initialization.optimization.thread_count = 1;
        Odometry odometry(config);

        // 模拟倒装（roll≈180°）叠加 ~0.8° 横滚与 ~0.4° 俯仰：
        // 旧实现 FromTwoVectors(gravity, -UnitZ) 在此会引入约 50° 的随机水平偏航。
        const Vec3 accel_inverted =
            Vec3(0.07, -0.14, -config.gravity).normalized() * config.gravity;
        for (int step = 1; step <= 350 && !odometry.initialized(); ++step) {
            Imu imu;
            imu.time = nanoseconds(1 + 0.01 * step);
            imu.acceleration = accel_inverted;
            odometry.addImu(imu);
            if (step % 10 == 0) {
                odometry.addScan(roomScan(imu.time - nanoseconds(0.1), imu.time));
                odometry.processAvailable();
            }
        }

        ASSERT_TRUE(odometry.initialized())
            << "stationary_start=" << stationary_start << ": "
            << odometry.initializationStatus().reason;
        const Mat3 world_from_imu = odometry.estimate().state.pose.rotation.toRotationMatrix();
        const Vec3 forward_in_world = world_from_imu.col(0);
        const Vec3 up_imu_in_world = world_from_imu.col(2);
        const double heading_rad = std::atan2(forward_in_world.y(), forward_in_world.x());
        EXPECT_NEAR(heading_rad, 0.0, 0.02) << "stationary_start=" << stationary_start;
        EXPECT_GT(forward_in_world.x(), 0.99) << "stationary_start=" << stationary_start;
        EXPECT_LT(up_imu_in_world.z(), -0.99) << "stationary_start=" << stationary_start;
    }
}
}  // namespace
}  // namespace zlio
