/**
 * @file stones_test.cpp
 * @brief 验证 dog_w1 固定六桩倒装外参/杆臂补偿、看门狗门禁、4-DOF 重力保持对齐及防 180° 翻转启动逻辑。
 */
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "backend/body.hpp"
#include "backend/math.hpp"
#include "backend/scan_context.hpp"
#include "backend/search.hpp"
#include "backend/stones_alignment.hpp"
#include "backend/stones_output.hpp"
#include "backend/target_cache.hpp"
#include "localization_fixture.hpp"
#include "scene.hpp"

namespace backend {
namespace {

constexpr std::int64_t kMs = 1000000LL;
constexpr std::int64_t kSec = 1000000000LL;

/// 构造 dog_w1 标称倒装 Mid-360 + 内部 IMU 外参。
BodyTransform dogW1BodyTransform() {
    BodyTransform tf;
    tf.configure(Eigen::Vector3d(-0.161, 0.02329, -0.24412), Eigen::Vector3d(180.0, 0.0, 0.0));
    return tf;
}

StonesOutputConfig defaultStonesConfig() {
    StonesOutputConfig cfg;
    cfg.enabled = true;
    cfg.max_rate_hz = 100.0;
    cfg.watchdog.latch_on_fault = true;
    cfg.watchdog.lidar_timeout_sec = 0.35;
    cfg.watchdog.prior_registration_timeout_sec = 1.2;
    cfg.watchdog.max_consecutive_bad_lidar_frames = 3;
    cfg.watchdog.min_frontend_matches = 20;
    cfg.watchdog.max_step_translation_m = 0.06;
    cfg.watchdog.max_step_rotation_deg = 5.0;
    cfg.watchdog.check_clock_age = true;
    cfg.watchdog.max_stamp_age_sec = 0.08;
    cfg.watchdog.max_stamp_future_sec = 0.015;
    cfg.watchdog.max_frozen_sec = 0.10;
    return cfg;
}

StonesEvaluationInput makeHealthyInput(const BodyTransform& tf, const Eigen::Matrix4d& T_stones_body,
                                       std::int64_t stamp_ns, std::int64_t steady_ns,
                                       std::int64_t prior_accepted_steady_ns) {
    StonesEvaluationInput in;
    in.status = LocalizationStatus::Normal;
    in.pose_trusted = true;
    in.epoch = 0;
    in.stamp_ns = stamp_ns;
    in.ros_now_ns = stamp_ns + 5 * kMs;
    in.steady_now_ns = steady_ns;
    in.T_map_sensor = tf.sensorPoseFromBodyPose(T_stones_body);
    in.pose_covariance_map_sensor = fallbackFrontendPoseCovariance();
    in.pose_covariance_valid = true;
    in.prior_stats.last_accepted_steady = Timestamp::fromNanoseconds(prior_accepted_steady_ns);
    in.prior_stats.accepted_count = 1;
    return in;
}

// ==================== 1. 外参与杆臂运动学测试 ====================

/// 倒装 Mid-360 + 内部 IMU 偏移在静止站立与趴地高度下准确还原 base 位姿（对齐 lida.md §4 示例）。
TEST(StonesKinematics, UpsideDownMid360ExtrinsicsRecoverExactStandingAndCrouchedBasePose) {
    const BodyTransform tf = dogW1BodyTransform();

    // 站立：base=(0,0,0.446), 水平正向 -> IMU=(+0.161, -0.02329, 0.69012), roll=180°
    Eigen::Matrix4d T_map_imu = Eigen::Matrix4d::Identity();
    T_map_imu.block<3, 3>(0, 0) = rpyDegreesToRotation(180.0, 0.0, 0.0);
    T_map_imu.block<3, 1>(0, 3) = Eigen::Vector3d(0.161, -0.02329, 0.69012);

    StonesBodyState state;
    ASSERT_TRUE(composeStonesBodyState(Eigen::Matrix4d::Identity(), tf, T_map_imu,
                                       Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                                       fallbackFrontendPoseCovariance(), true,
                                       PoseCovariance6d::Identity() * 1e-4, true, &state));
    EXPECT_LT((state.position - Eigen::Vector3d(0.0, 0.0, 0.446)).norm(), 1e-12);
    EXPECT_LT((state.orientation.toRotationMatrix() - Eigen::Matrix3d::Identity()).norm(), 1e-12);
    EXPECT_TRUE(state.within_corridor);
    EXPECT_TRUE(state.within_start_box);

    // 趴地：base=(0,0,0.300) -> IMU z=0.54412
    T_map_imu(2, 3) = 0.54412;
    ASSERT_TRUE(composeStonesBodyState(Eigen::Matrix4d::Identity(), tf, T_map_imu,
                                       Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                                       fallbackFrontendPoseCovariance(), true,
                                       PoseCovariance6d::Identity() * 1e-4, true, &state));
    EXPECT_LT((state.position - Eigen::Vector3d(0.0, 0.0, 0.300)).norm(), 1e-12);
    EXPECT_TRUE(state.within_corridor);
    EXPECT_TRUE(state.within_start_box);
}

/// 绕 base 原点原地纯偏航/俯仰/横滚转动时，杆臂补偿后的 base 线速度应严格归零（lida.md §5 & §8.4）。
TEST(StonesKinematics, InPlaceRotationAboutBaseProducesZeroCompensatedBaseLinearVelocity) {
    const BodyTransform tf = dogW1BodyTransform();
    const Eigen::Vector3d r_base_to_imu = -tf.offset();  // (+0.161, -0.02329, +0.24412)
    const Eigen::Matrix3d R_bi = tf.bodyFromSensorRotation();

    for (const Eigen::Vector3d& omega_body :
         {Eigen::Vector3d(0.0, 0.0, 1.5), Eigen::Vector3d(0.0, 1.2, 0.0),
          Eigen::Vector3d(-0.9, 0.7, 1.3)}) {
        // 刚体原地旋转时，IMU 原点在 base 系下的线速度为 omega_B x r_{B->I}
        const Eigen::Vector3d v_imu_in_body = omega_body.cross(r_base_to_imu);
        const Eigen::Vector3d v_imu_in_imu = R_bi.transpose() * v_imu_in_body;
        const Eigen::Vector3d omega_imu = R_bi.transpose() * omega_body;

        Eigen::Vector3d v_base = Eigen::Vector3d::Zero();
        Eigen::Vector3d w_base = Eigen::Vector3d::Zero();
        tf.bodyTwistFromSensorTwist(v_imu_in_imu, omega_imu, &v_base, &w_base);
        EXPECT_LT(v_base.norm(), 1e-12);
        EXPECT_LT((w_base - omega_body).norm(), 1e-12);
    }
}

/// 非对称任意三维外参旋转下的位姿逆运算与速度换算验证（排查任何转置方向错误）。
TEST(StonesKinematics, AsymmetricExtrinsicRotationPoseAndTwistAreSelfConsistent) {
    BodyTransform tf;
    tf.configure(Eigen::Vector3d(-0.18, 0.05, -0.22), Eigen::Vector3d(175.0, -7.0, 90.0));

    Eigen::Matrix4d T_w_b = yawGuess(degreesToRadians(35.0), Eigen::Vector3d(1.2, -0.1, 0.45));
    const Eigen::Matrix4d T_w_i = tf.sensorPoseFromBodyPose(T_w_b);
    const Eigen::Matrix4d T_w_b_recovered = tf.bodyPoseFromSensorPose(T_w_i);
    EXPECT_LT((T_w_b_recovered - T_w_b).norm(), 1e-12);

    const Eigen::Vector3d v_body_true(0.26, -0.04, 0.02);
    const Eigen::Vector3d w_body_true(0.15, -0.25, 0.40);
    const Eigen::Vector3d v_imu_in_body = v_body_true + w_body_true.cross(-tf.offset());
    const Eigen::Vector3d v_imu = tf.bodyFromSensorRotation().transpose() * v_imu_in_body;
    const Eigen::Vector3d w_imu = tf.bodyFromSensorRotation().transpose() * w_body_true;

    Eigen::Vector3d v_body_est, w_body_est;
    tf.bodyTwistFromSensorTwist(v_imu, w_imu, &v_body_est, &w_body_est);
    EXPECT_LT((v_body_est - v_body_true).norm(), 1e-12);
    EXPECT_LT((w_body_est - w_body_true).norm(), 1e-12);
}

/// 机头左转 90° 后沿机头直行：场地系 +Y 增大，输出 twist.linear 应为机体系 +X（lida.md §8.3）。
TEST(StonesKinematics, Yaw90ForwardMotionReportsBodyFramePositiveXVelocityAndMapOffset) {
    const BodyTransform tf = dogW1BodyTransform();
    const Eigen::Matrix4d T_stones_map = makeTransform4Dof(0.10, -0.05, 0.02, degreesToRadians(30.0));
    const Eigen::Matrix4d T_stones_body = yawGuess(degreesToRadians(90.0), Eigen::Vector3d(0.5, 0.1, 0.45));
    const Eigen::Matrix4d T_map_body = T_stones_map.inverse() * T_stones_body;
    const Eigen::Matrix4d T_map_imu = tf.sensorPoseFromBodyPose(T_map_body);

    // 机体系前向 0.26 m/s，无旋转 -> IMU 倒装(roll=180°)下 +x_I = +x_B
    const Eigen::Vector3d v_imu(0.26, 0.0, 0.0);
    StonesBodyState state;
    ASSERT_TRUE(composeStonesBodyState(T_stones_map, tf, T_map_imu, v_imu, Eigen::Vector3d::Zero(),
                                       fallbackFrontendPoseCovariance(), true,
                                       PoseCovariance6d::Identity() * 1e-4, true, &state));
    EXPECT_LT((state.position - Eigen::Vector3d(0.5, 0.1, 0.45)).norm(), 1e-12);
    EXPECT_NEAR(yawFromRotation(state.orientation.toRotationMatrix()), degreesToRadians(90.0), 1e-12);
    EXPECT_LT((state.linear_body - Eigen::Vector3d(0.26, 0.0, 0.0)).norm(), 1e-12);
    // 控制器按 R_S_B * v_B 旋转到场地系后应严格指向 +Y
    const Eigen::Vector3d v_stones = state.orientation.toRotationMatrix() * state.linear_body;
    EXPECT_LT((v_stones - Eigen::Vector3d(0.0, 0.26, 0.0)).norm(), 1e-12);
    // 协方差对称正定
    EXPECT_LT((state.pose_covariance - state.pose_covariance.transpose()).norm(), 1e-12);
    EXPECT_LT((state.twist_covariance - state.twist_covariance.transpose()).norm(), 1e-12);
    EXPECT_GT(state.twist_covariance.eigenvalues().real().minCoeff(), 0.0);
}

// ==================== 2. 安全看门狗测试 ====================

/// 100 Hz 限频在 200 Hz 带微抖动 IMU 下稳定降频，且不吞掉步间跳变帧。
TEST(StonesWatchdogTest, RateLimitsTo100HzAndAllowsObsDegradedBeforeSuspect) {
    const BodyTransform tf = dogW1BodyTransform();
    StonesWatchdog wd;
    wd.configure(defaultStonesConfig(), tf, /*prior_map_enabled=*/true);

    const Eigen::Matrix4d pose = yawGuess(0.0, Eigen::Vector3d(0.0, 0.0, 0.446));
    StonesEvaluationDecision dec;

    // INITIALIZING 不发布且不锁存
    auto init_in = makeHealthyInput(tf, pose, 1 * kSec, 1 * kSec, 1 * kSec);
    init_in.status = LocalizationStatus::Initializing;
    init_in.pose_trusted = false;
    wd.evaluatePrediction(init_in, &dec);
    EXPECT_FALSE(dec.should_publish);
    EXPECT_FALSE(wd.faultLatched());

    // 200 Hz 输入（含 4.8ms/5.2ms 交替抖动）持续 0.2s -> 应发布 ~20 帧（100 Hz）
    int published = 0;
    std::int64_t t = 2 * kSec;
    wd.observeFrontendFrame(true, 100, t);
    for (int i = 0; i < 40; ++i) {
        const std::int64_t dt = (i % 2 == 0) ? 4800000LL : 5200000LL;
        t += dt;
        if (i % 20 == 0) {
            wd.observeFrontendFrame(true, 120, t);
        }
        auto in = makeHealthyInput(tf, pose, t, t, t);
        // 模拟瞬时 ObsDegraded（1-2 次冲突未达 SUSPECT）：应继续放行不误停
        if (i == 10 || i == 11) {
            in.status = LocalizationStatus::ObsDegraded;
        }
        wd.evaluatePrediction(in, &dec);
        EXPECT_FALSE(wd.faultLatched());
        if (dec.should_publish) {
            ++published;
        }
    }
    EXPECT_GE(published, 18);
    EXPECT_LE(published, 22);
}

/// 连续 1-2 帧腿部遮挡（lidar_updated=false 或 matches 不足）容忍不误停，第 3 帧立即锁存。
TEST(StonesWatchdogTest, ToleratesTwoOccludedFramesAndLatchesOnThird) {
    const BodyTransform tf = dogW1BodyTransform();
    StonesWatchdog wd;
    wd.configure(defaultStonesConfig(), tf, true);

    const Eigen::Matrix4d pose = yawGuess(0.0, Eigen::Vector3d(0.0, 0.0, 0.446));
    StonesEvaluationDecision dec;
    wd.observeFrontendFrame(true, 80, 1 * kSec);
    wd.evaluatePrediction(makeHealthyInput(tf, pose, 1 * kSec, 1 * kSec, 1 * kSec), &dec);
    ASSERT_TRUE(dec.should_publish);

    // 2 帧瞬时遮挡后恢复 -> 不锁存
    EXPECT_FALSE(wd.observeFrontendFrame(false, 5, 1 * kSec + 100 * kMs));
    EXPECT_FALSE(wd.observeFrontendFrame(true, 10, 1 * kSec + 200 * kMs));
    EXPECT_FALSE(wd.faultLatched());
    EXPECT_FALSE(wd.observeFrontendFrame(true, 90, 1 * kSec + 300 * kMs));
    EXPECT_FALSE(wd.faultLatched());

    // 连续 3 帧退化 -> 第 3 帧立即触发并锁存
    EXPECT_FALSE(wd.observeFrontendFrame(false, 0, 1 * kSec + 400 * kMs));
    EXPECT_FALSE(wd.observeFrontendFrame(true, 12, 1 * kSec + 500 * kMs));
    EXPECT_TRUE(wd.observeFrontendFrame(false, 0, 1 * kSec + 600 * kMs));
    EXPECT_TRUE(wd.faultLatched());

    // 即使后续恢复健康输入，未调用 reset 前仍严禁发布
    wd.observeFrontendFrame(true, 200, 1 * kSec + 700 * kMs);
    wd.evaluatePrediction(makeHealthyInput(tf, pose, 1 * kSec + 700 * kMs, 1 * kSec + 700 * kMs,
                                           1 * kSec + 700 * kMs),
                          &dec);
    EXPECT_FALSE(dec.should_publish);
    EXPECT_TRUE(dec.fault_latched);

    // 显式 reset 后恢复发布
    EXPECT_FALSE(wd.reset().empty());
    EXPECT_FALSE(wd.faultLatched());
    wd.observeFrontendFrame(true, 200, 2 * kSec);
    wd.evaluatePrediction(makeHealthyInput(tf, pose, 2 * kSec, 2 * kSec, 2 * kSec), &dec);
    EXPECT_TRUE(dec.should_publish);
}

/// 单步平移跳变 (>0.06 m) 与单步姿态跳变 (>5°) 必须在发布前拦截并锁存。
TEST(StonesWatchdogTest, InterceptsSingleStepTranslationAndRotationJumpsBeforePublishing) {
    const BodyTransform tf = dogW1BodyTransform();
    StonesWatchdog wd;
    wd.configure(defaultStonesConfig(), tf, true);

    const Eigen::Matrix4d p0 = yawGuess(0.0, Eigen::Vector3d(0.0, 0.0, 0.446));
    StonesEvaluationDecision dec;
    wd.observeFrontendFrame(true, 100, 1 * kSec);
    wd.evaluatePrediction(makeHealthyInput(tf, p0, 1 * kSec, 1 * kSec, 1 * kSec), &dec);
    ASSERT_TRUE(dec.should_publish);

    // 0.055 m 在阈值内 -> 放行
    const Eigen::Matrix4d p_ok = yawGuess(0.0, Eigen::Vector3d(0.055, 0.0, 0.446));
    wd.evaluatePrediction(makeHealthyInput(tf, p_ok, 1 * kSec + 20 * kMs, 1 * kSec + 20 * kMs, 1 * kSec),
                          &dec);
    ASSERT_TRUE(dec.should_publish);

    // 再跳 +0.065 m -> 立即拦截且锁存
    const Eigen::Matrix4d p_jump = yawGuess(0.0, Eigen::Vector3d(0.120, 0.0, 0.446));
    wd.evaluatePrediction(makeHealthyInput(tf, p_jump, 1 * kSec + 40 * kMs, 1 * kSec + 40 * kMs, 1 * kSec),
                          &dec);
    EXPECT_FALSE(dec.should_publish);
    EXPECT_TRUE(dec.newly_tripped);
    EXPECT_TRUE(wd.faultLatched());

    // 显式 reset 后测试姿态跳变 > 5°
    wd.reset();
    wd.observeFrontendFrame(true, 100, 2 * kSec);
    wd.evaluatePrediction(makeHealthyInput(tf, p0, 2 * kSec, 2 * kSec, 2 * kSec), &dec);
    ASSERT_TRUE(dec.should_publish);

    const Eigen::Matrix4d p_rot_jump = yawGuess(degreesToRadians(5.5), Eigen::Vector3d(0.0, 0.0, 0.446));
    wd.evaluatePrediction(makeHealthyInput(tf, p_rot_jump, 2 * kSec + 20 * kMs, 2 * kSec + 20 * kMs, 2 * kSec),
                          &dec);
    EXPECT_FALSE(dec.should_publish);
    EXPECT_TRUE(dec.newly_tripped);
    EXPECT_TRUE(wd.faultLatched());
}

/// LiDAR 断流 (>0.35 s)、先验配准超时 (>1.2 s)、时间戳倒退/超龄/冻结、SUSPECT/LOST 及非预期换代均立即锁存。
TEST(StonesWatchdogTest, TripsAndLatchesOnTimeoutsTimestampsStatusAndEpochChange) {
    const BodyTransform tf = dogW1BodyTransform();
    const Eigen::Matrix4d p0 = yawGuess(0.0, Eigen::Vector3d(0.0, 0.0, 0.446));
    StonesEvaluationDecision dec;

    // A. LiDAR 断流 > 0.35 s（通过 checkTimeouts 即使 IMU 也停发同样能锁存）
    {
        StonesWatchdog wd;
        wd.configure(defaultStonesConfig(), tf, true);
        wd.observeFrontendFrame(true, 100, 1 * kSec);
        wd.evaluatePrediction(makeHealthyInput(tf, p0, 1 * kSec, 1 * kSec, 1 * kSec), &dec);
        ASSERT_TRUE(dec.should_publish);
        PriorRegistrationStats stats;
        stats.last_accepted_steady = Timestamp::fromNanoseconds(1 * kSec);
        EXPECT_FALSE(wd.checkTimeouts(1 * kSec + 300 * kMs, LocalizationStatus::Normal, stats));
        EXPECT_TRUE(wd.checkTimeouts(1 * kSec + 360 * kMs, LocalizationStatus::Normal, stats));
        EXPECT_TRUE(wd.faultLatched());
    }

    // B. 先验地图配准超时 > 1.2 s（LiDAR 正常但先验一直未配准成功）
    {
        StonesWatchdog wd;
        wd.configure(defaultStonesConfig(), tf, true);
        wd.observeFrontendFrame(true, 100, 1 * kSec);
        wd.evaluatePrediction(makeHealthyInput(tf, p0, 1 * kSec, 1 * kSec, 1 * kSec), &dec);
        ASSERT_TRUE(dec.should_publish);
        wd.observeFrontendFrame(true, 100, 2 * kSec + 250 * kMs);
        wd.evaluatePrediction(
            makeHealthyInput(tf, p0, 2 * kSec + 250 * kMs, 2 * kSec + 250 * kMs, 1 * kSec), &dec);
        EXPECT_FALSE(dec.should_publish);
        EXPECT_TRUE(dec.newly_tripped);
        EXPECT_NE(wd.faultReason().find("prior scan-to-map timeout"), std::string::npos);
    }

    // C. 时间戳倒退与超龄 (>80 ms) 与超前 (<-15 ms) 与冻结 (>100 ms)
    {
        StonesWatchdog wd;
        wd.configure(defaultStonesConfig(), tf, true);
        wd.observeFrontendFrame(true, 100, 1 * kSec);
        wd.evaluatePrediction(makeHealthyInput(tf, p0, 1 * kSec, 1 * kSec, 1 * kSec), &dec);
        ASSERT_TRUE(dec.should_publish);
        // 倒退
        wd.evaluatePrediction(makeHealthyInput(tf, p0, 1 * kSec - 1 * kMs, 1 * kSec + 10 * kMs, 1 * kSec),
                              &dec);
        EXPECT_FALSE(dec.should_publish);
        EXPECT_TRUE(wd.faultLatched());
        // 超龄 90 ms
        wd.reset();
        wd.observeFrontendFrame(true, 100, 2 * kSec);
        auto stale = makeHealthyInput(tf, p0, 2 * kSec, 2 * kSec, 2 * kSec);
        stale.ros_now_ns = 2 * kSec + 90 * kMs;
        wd.evaluatePrediction(stale, &dec);
        EXPECT_FALSE(dec.should_publish);
        EXPECT_TRUE(wd.faultLatched());
        // 超前 20 ms
        wd.reset();
        wd.observeFrontendFrame(true, 100, 3 * kSec);
        auto future = makeHealthyInput(tf, p0, 3 * kSec, 3 * kSec, 3 * kSec);
        future.ros_now_ns = 3 * kSec - 20 * kMs;
        wd.evaluatePrediction(future, &dec);
        EXPECT_FALSE(dec.should_publish);
        EXPECT_TRUE(wd.faultLatched());
        // 冻结 > 100 ms（重复旧时间戳不重发，超 100 ms 后锁存）
        wd.reset();
        wd.observeFrontendFrame(true, 100, 4 * kSec);
        wd.evaluatePrediction(makeHealthyInput(tf, p0, 4 * kSec, 4 * kSec, 4 * kSec), &dec);
        ASSERT_TRUE(dec.should_publish);
        wd.evaluatePrediction(makeHealthyInput(tf, p0, 4 * kSec, 4 * kSec + 40 * kMs, 4 * kSec), &dec);
        EXPECT_FALSE(dec.should_publish);
        EXPECT_FALSE(wd.faultLatched());
        wd.evaluatePrediction(makeHealthyInput(tf, p0, 4 * kSec, 4 * kSec + 120 * kMs, 4 * kSec), &dec);
        EXPECT_FALSE(dec.should_publish);
        EXPECT_TRUE(wd.faultLatched());
    }

    // D. SUSPECT/LOST 及非预期中途换代 epoch
    {
        StonesWatchdog wd;
        wd.configure(defaultStonesConfig(), tf, true);
        wd.observeFrontendFrame(true, 100, 1 * kSec);
        wd.evaluatePrediction(makeHealthyInput(tf, p0, 1 * kSec, 1 * kSec, 1 * kSec), &dec);
        ASSERT_TRUE(dec.should_publish);
        auto ep = makeHealthyInput(tf, p0, 1 * kSec + 20 * kMs, 1 * kSec + 20 * kMs, 1 * kSec);
        ep.epoch = 1;
        wd.evaluatePrediction(ep, &dec);
        EXPECT_FALSE(dec.should_publish);
        EXPECT_TRUE(wd.faultLatched());

        wd.reset();
        wd.observeFrontendFrame(true, 100, 2 * kSec);
        wd.evaluatePrediction(makeHealthyInput(tf, p0, 2 * kSec, 2 * kSec, 2 * kSec), &dec);
        ASSERT_TRUE(dec.should_publish);
        auto suspect = makeHealthyInput(tf, p0, 2 * kSec + 20 * kMs, 2 * kSec + 20 * kMs, 2 * kSec);
        suspect.status = LocalizationStatus::Suspect;
        suspect.pose_trusted = false;
        wd.evaluatePrediction(suspect, &dec);
        EXPECT_FALSE(dec.should_publish);
        EXPECT_TRUE(wd.faultLatched());
    }
}

/// 初始对齐允许较大平移，跟踪只按独立配准帧检查，同时拦截残差异常。
TEST(StonesWatchdogTest, LatchesPoorPriorQualityWithoutRecountingPredictions) {
    const BodyTransform tf = dogW1BodyTransform();
    const auto pose = yawGuess(0.0, Eigen::Vector3d(0.0, 0.0, 0.446));
    auto cfg = defaultStonesConfig();
    cfg.watchdog.max_prior_correction_m = 0.025;
    cfg.watchdog.max_prior_rmse_m = 0.010;
    for (int fault = 0; fault < 4; ++fault) {
        StonesWatchdog wd;
        wd.configure(cfg, tf, true);
        StonesEvaluationDecision dec;
        auto pending = makeHealthyInput(tf, pose, kSec - kMs, kSec - kMs, kSec - kMs);
        pending.prior_stats.tracking_corrections_m = {0.001, 0.002, -1.0};
        wd.evaluatePrediction(pending, &dec);
        EXPECT_FALSE(dec.should_publish);
        EXPECT_FALSE(wd.faultLatched());
        pending.prior_stats.tracking_corrections_m = {0.001, 0.002, 0.030};
        wd.evaluatePrediction(pending, &dec);
        EXPECT_FALSE(dec.should_publish);
        EXPECT_FALSE(wd.faultLatched());
        for (int i = 0; i < 6; ++i) {
            const auto t = kSec + i * 10 * kMs;
            auto in = makeHealthyInput(tf, pose, t, t, kSec);
            in.prior_stats.last_delta_translation = i ? 0.014 : 0.103;
            if (i)
                in.prior_stats.tracking_corrections_m = {0.014, 0.008, 0.015};
            wd.evaluatePrediction(in, &dec);
            ASSERT_TRUE(dec.should_publish);
        }
        const auto end = kSec + 60 * kMs;
        auto bad = makeHealthyInput(tf, pose, end, end, end);
        if (fault == 0)
            bad.prior_stats.tracking_corrections_m = {0.026, 0.0, 0.0};
        if (fault == 1)
            bad.prior_stats.tracking_corrections_m = {0.013, 0.014, 0.015};
        if (fault == 2)
            bad.prior_stats.last_rmse = 0.011;
        if (fault == 3)
            bad.prior_stats.last_rmse = std::numeric_limits<double>::quiet_NaN();
        wd.evaluatePrediction(bad, &dec);
        EXPECT_FALSE(dec.should_publish);
        EXPECT_TRUE(wd.faultLatched());
    }
}

/// 初始化阶段耗时超过 lidar_timeout_sec 且伴随未武装期退化帧，首次进入 NORMAL 时不得误触发锁存。
TEST(StonesWatchdogTest, StartupDelayAndPreArmingBadLidarDoNotSpuriouslyTrip) {
    const BodyTransform tf = dogW1BodyTransform();
    StonesWatchdog wd;
    wd.configure(defaultStonesConfig(), tf, /*prior_map_enabled=*/true);

    const Eigen::Matrix4d p0 = yawGuess(0.0, Eigen::Vector3d(0.0, 0.0, 0.446));
    StonesEvaluationDecision dec;

    // 初始化等待期间收到早期的健康帧、退化帧及启动期前置换代的短暂 LOST：必须阻断发布且不得提前误锁存
    EXPECT_FALSE(wd.observeFrontendFrame(true, 120, 1 * kSec));
    EXPECT_FALSE(wd.observeFrontendFrame(false, 0, 1 * kSec + 100 * kMs));
    EXPECT_FALSE(wd.observeFrontendFrame(false, 0, 1 * kSec + 200 * kMs));
    auto pre_arm_lost = makeHealthyInput(tf, p0, 1 * kSec + 250 * kMs, 1 * kSec + 250 * kMs, 0);
    pre_arm_lost.status = LocalizationStatus::Lost;
    pre_arm_lost.pose_trusted = false;
    wd.evaluatePrediction(pre_arm_lost, &dec);
    EXPECT_FALSE(dec.should_publish);
    EXPECT_FALSE(wd.faultLatched());

    auto first_normal = makeHealthyInput(tf, p0, 2 * kSec, 2 * kSec, 2 * kSec);
    wd.evaluatePrediction(first_normal, &dec);
    EXPECT_TRUE(dec.should_publish);
    EXPECT_FALSE(wd.faultLatched());

    // 武装时已清零 pre-arming 坏帧计数，随后单帧瞬时遮挡不得提前触发 3 帧锁存
    EXPECT_FALSE(wd.observeFrontendFrame(false, 0, 2 * kSec + 50 * kMs));
    EXPECT_FALSE(wd.faultLatched());

    // 武装后静默超过 0.35 s 必须准确锁存
    PriorRegistrationStats stats;
    stats.last_accepted_steady = Timestamp::fromNanoseconds(2 * kSec);
    EXPECT_FALSE(wd.checkTimeouts(2 * kSec + 300 * kMs, LocalizationStatus::Normal, stats));
    EXPECT_TRUE(wd.checkTimeouts(2 * kSec + 360 * kMs, LocalizationStatus::Normal, stats));
    EXPECT_TRUE(wd.faultLatched());
    EXPECT_NE(wd.faultReason().find("lidar stream timeout"), std::string::npos);
}

/// 连续两帧亚阈值跳变跨越 100 Hz 限频间隔累加超过阈值时，必须在发布前拦截并锁存。
TEST(StonesWatchdogTest, InterceptsSplitStepJumpAcrossRateLimitedFrame) {
    const BodyTransform tf = dogW1BodyTransform();
    StonesWatchdog wd;
    wd.configure(defaultStonesConfig(), tf, /*prior_map_enabled=*/true);

    const Eigen::Matrix4d p0 = yawGuess(0.0, Eigen::Vector3d(0.0, 0.0, 0.446));
    StonesEvaluationDecision dec;
    wd.observeFrontendFrame(true, 100, 1 * kSec);
    wd.evaluatePrediction(makeHealthyInput(tf, p0, 1 * kSec, 1 * kSec, 1 * kSec), &dec);
    ASSERT_TRUE(dec.should_publish);

    // +5 ms 处平移 +0.045 m（单步 <= 0.06 m，被 100 Hz 限频抑制未发出）
    const Eigen::Matrix4d p_mid = yawGuess(0.0, Eigen::Vector3d(0.045, 0.0, 0.446));
    wd.evaluatePrediction(makeHealthyInput(tf, p_mid, 1 * kSec + 5 * kMs, 1 * kSec + 5 * kMs, 1 * kSec),
                          &dec);
    EXPECT_FALSE(dec.should_publish);
    EXPECT_EQ(dec.reason, "rate_limited");
    EXPECT_FALSE(wd.faultLatched());

    // +10 ms 处再平移 +0.045 m（相对上一接收帧 0.045 m，相对上一对外发布帧 0.090 m > 0.06 m）
    const Eigen::Matrix4d p_leak = yawGuess(0.0, Eigen::Vector3d(0.090, 0.0, 0.446));
    wd.evaluatePrediction(
        makeHealthyInput(tf, p_leak, 1 * kSec + 10 * kMs, 1 * kSec + 10 * kMs, 1 * kSec), &dec);
    EXPECT_FALSE(dec.should_publish);
    EXPECT_TRUE(dec.newly_tripped);
    EXPECT_TRUE(wd.faultLatched());
    EXPECT_NE(wd.faultReason().find("published single-step pose jump"), std::string::npos);

    // 显式 reset 后同样拦截跨限频旋转跳变（+3.5° + +3.5° = 7.0° > 5.0°）
    wd.reset();
    wd.observeFrontendFrame(true, 100, 2 * kSec);
    wd.evaluatePrediction(makeHealthyInput(tf, p0, 2 * kSec, 2 * kSec, 2 * kSec), &dec);
    ASSERT_TRUE(dec.should_publish);

    const Eigen::Matrix4d r_mid = yawGuess(degreesToRadians(3.5), Eigen::Vector3d(0.0, 0.0, 0.446));
    wd.evaluatePrediction(makeHealthyInput(tf, r_mid, 2 * kSec + 5 * kMs, 2 * kSec + 5 * kMs, 2 * kSec),
                          &dec);
    EXPECT_FALSE(dec.should_publish);
    EXPECT_FALSE(wd.faultLatched());

    const Eigen::Matrix4d r_leak = yawGuess(degreesToRadians(7.0), Eigen::Vector3d(0.0, 0.0, 0.446));
    wd.evaluatePrediction(
        makeHealthyInput(tf, r_leak, 2 * kSec + 10 * kMs, 2 * kSec + 10 * kMs, 2 * kSec), &dec);
    EXPECT_FALSE(dec.should_publish);
    EXPECT_TRUE(dec.newly_tripped);
    EXPECT_TRUE(wd.faultLatched());
}

// ==================== 3. 4-DOF 重力保持对齐测试 ====================

/// 两点起/终台对齐即使存在 Z 测量噪声，也必须严格保持重力竖直（R*ez == ez）。
TEST(StonesAlignment4Dof, TwoPointAlignmentStrictlyPreservesGravityVertical) {
    const double true_yaw = degreesToRadians(-127.5);
    const Eigen::Matrix4d T_true = makeTransform4Dof(1.35, -2.40, -0.18, true_yaw);
    const Eigen::Matrix4d T_inv = T_true.inverse();

    Eigen::Vector3d start_map = (T_inv * Eigen::Vector4d(0.0, 0.0, 0.20, 1.0)).head<3>();
    Eigen::Vector3d end_map = (T_inv * Eigen::Vector4d(2.70, 0.0, 0.20, 1.0)).head<3>();
    // 注入 Z 噪声明确测试重力保持（不应产生 pitch/roll）
    start_map.z() += 0.004;
    end_map.z() -= 0.006;

    const Alignment4DofResult res = alignTwoPoints4Dof(start_map, end_map, 0.20);
    const Eigen::Matrix3d R = res.T_stones_map.block<3, 3>(0, 0);
    EXPECT_LT((R * Eigen::Vector3d::UnitZ() - Eigen::Vector3d::UnitZ()).norm(), 1e-14);
    EXPECT_NEAR(res.yaw_rad, true_yaw, 1e-12);
    EXPECT_NEAR(res.axis_distance_error_m, 0.0, 1e-12);
    EXPECT_NEAR(res.z_tilt_m, -0.010, 1e-12);

    const Eigen::Vector3d mapped_start = (res.T_stones_map * start_map.homogeneous()).head<3>();
    const Eigen::Vector3d mapped_end = (res.T_stones_map * end_map.homogeneous()).head<3>();
    EXPECT_NEAR(mapped_start.x(), 0.0, 1e-12);
    EXPECT_NEAR(mapped_start.y(), 0.0, 1e-12);
    EXPECT_NEAR(mapped_end.x(), 2.70, 1e-12);
    EXPECT_NEAR(mapped_end.y(), 0.0, 1e-12);
}

/// 8 地标 4-DOF Kabsch 最小二乘在全象限精确还原真值并保持零滚转/俯仰。
TEST(StonesAlignment4Dof, MultiLandmarkKabschRecoversExact4DofAcrossAllQuadrants) {
    const auto nominal = nominalSixStonesLandmarks();
    ASSERT_EQ(nominal.size(), 8U);

    for (const double yaw_deg : {0.0, 37.25, -143.7, 179.5}) {
        const Eigen::Matrix4d T_true =
            makeTransform4Dof(-0.85, 1.72, 0.31, degreesToRadians(yaw_deg));
        const Eigen::Matrix4d T_inv = T_true.inverse();

        std::vector<LandmarkPair> pairs = nominal;
        for (auto& pair : pairs) {
            pair.map_point = (T_inv * pair.stones_point.homogeneous()).head<3>();
        }
        const Alignment4DofResult res = alignLandmarks4Dof(pairs);
        EXPECT_LT((res.T_stones_map - T_true).norm(), 1e-11);
        EXPECT_LT(
            (res.T_stones_map.block<3, 3>(0, 0) * Eigen::Vector3d::UnitZ() - Eigen::Vector3d::UnitZ())
                .norm(),
            1e-14);
        EXPECT_LT(res.rmse, 1e-12);
        EXPECT_LT(res.max_error, 1e-12);
    }

    // 非法退化输入拒绝
    EXPECT_THROW(alignLandmarks4Dof({nominal.front()}), std::invalid_argument);
    EXPECT_THROW(
        alignTwoPoints4Dof(Eigen::Vector3d(1, 2, 0.2), Eigen::Vector3d(1, 2, 0.3)),
        std::invalid_argument);
}

// ==================== 4. 起台防 180° 翻转与双高度启动测试 ====================

/// 关闭 allow_yaw_sweep_fallback 时，180° 反向摆放绝不发生错误 180° 翻转匹配；
/// 放开 use_z 并配置 z_offsets 后，趴地/站立双高度均可收敛。
TEST(StonesStartupHint, Disables180DegreeFlipAndSupportsDualHeightZOffsets) {
    const Cloud::Ptr world = testing::roomCloud();
    KeyframeMap prior_map;
    ScanContextDescriptor descriptor;
    ScanContextDescriptorConfig sc_cfg;
    sc_cfg.enabled = true;
    sc_cfg.augment_count = 1;
    sc_cfg.downsample = 0.2;
    descriptor.configure(sc_cfg);

    // 构造位于 (0,0,0) 的先验关键帧
    prior_map.add(testing::sceneFrame(*world, 1.0, Eigen::Matrix4d::Identity(),
                                      Eigen::Matrix4d::Identity()));
    rebuildMapDescriptors(descriptor, prior_map.snapshot());

    RelocalizationTargetCache cache(8, 32U * 1024U * 1024U);
    RelocalizationConfig reloc_cfg;
    reloc_cfg.relocalization_parallel_workers = 1;
    reloc_cfg.relocalization_yaw_sweep_count = 6;
    reloc_cfg.point_to_plane_config.max_iterations = 16;

    const std::vector<Eigen::Vector3d> positions = prior_map.positions();

    // 场景 1：真实位姿被旋转了 180°，启动提示给定 yaw=0、关闭 360° 回退扫描且设置 35° 航向门限 -> 必须严格拒绝
    {
        const Eigen::Matrix4d true_flipped = yawGuess(kPi, Eigen::Vector3d::Zero());
        const FrontendFrame runtime_frame =
            testing::sceneFrame(*world, 2.0, true_flipped, Eigen::Matrix4d::Identity());
        Keyframe runtime_kf;
        runtime_kf.index = 0;
        runtime_kf.odom_pose = Eigen::Matrix4d::Identity();
        runtime_kf.cloud = CloudBlock(runtime_frame.cloud_local);

        RelocalizationPositionPrior prior;
        prior.source = "startup_hint";
        prior.use_z = false;
        prior.map_point = Eigen::Vector3d::Zero();
        prior.yaw_seed_rad = 0.0;
        prior.allow_yaw_sweep_fallback = false;
        prior.search_radius = 1.0;
        prior.max_z_error = 0.40;
        prior.max_yaw_error_rad = degreesToRadians(35.0);
        prior.R_sensor_body = Eigen::Matrix3d::Identity();
        prior.z_offsets = {0.0, -0.15, 0.15, 0.25};
        prior.max_candidates = 4;

        RelocalizationRequest req{runtime_kf, reloc_cfg, positions};
        req.position_prior = &prior;
        req.T_map_runtime_pred = Eigen::Matrix4d::Identity();
        const RelocalizationResult res = runRelocalization(prior_map, descriptor, cache, req);
        EXPECT_FALSE(res.success);
    }

    // 场景 1b：真实位姿偏航 +45°（在 ICP 收敛盆内）+ 倒装 Mid-360，超过 35° 航向门限时必须被拒绝
    {
        const BodyTransform tf = dogW1BodyTransform();
        const Eigen::Matrix4d true_body = yawGuess(degreesToRadians(45.0), Eigen::Vector3d(0.0, 0.0, 0.45));
        const Eigen::Matrix4d true_sensor = tf.sensorPoseFromBodyPose(true_body);
        const Eigen::Matrix4d hint_body = yawGuess(0.0, Eigen::Vector3d(0.0, 0.0, 0.45));
        const Eigen::Matrix4d hint_sensor = tf.sensorPoseFromBodyPose(hint_body);

        const FrontendFrame runtime_frame =
            testing::sceneFrame(*world, 2.5, true_sensor, Eigen::Matrix4d::Identity());
        Keyframe runtime_kf;
        runtime_kf.index = 0;
        runtime_kf.odom_pose = Eigen::Matrix4d::Identity();
        runtime_kf.cloud = CloudBlock(runtime_frame.cloud_local);

        RelocalizationPositionPrior prior;
        prior.source = "startup_hint";
        prior.use_z = false;
        prior.map_point = hint_sensor.block<3, 1>(0, 3);
        prior.R_yawless_sensor = hint_sensor.block<3, 3>(0, 0);
        prior.yaw_seed_rad = 0.0;
        prior.allow_yaw_sweep_fallback = false;
        prior.search_radius = 1.0;
        prior.max_z_error = 0.40;
        prior.max_yaw_error_rad = degreesToRadians(35.0);
        prior.R_sensor_body = tf.bodyFromSensorRotation().transpose();
        prior.z_offsets = {0.0, -0.15, 0.15, 0.25};
        prior.max_candidates = 4;

        RelocalizationRequest req{runtime_kf, reloc_cfg, positions};
        req.position_prior = &prior;
        req.T_map_runtime_pred = hint_sensor;
        const RelocalizationResult res = runRelocalization(prior_map, descriptor, cache, req);
        EXPECT_FALSE(res.success);
    }

    // 场景 2：真实位姿在 Z 方向低 0.15 m（模拟趴地 vs 站立提示高度），use_z=false + z_offsets 精确收敛
    {
        const Eigen::Matrix4d true_crouched =
            yawGuess(degreesToRadians(2.0), Eigen::Vector3d(0.03, -0.02, -0.15));
        const FrontendFrame runtime_frame =
            testing::sceneFrame(*world, 3.0, true_crouched, Eigen::Matrix4d::Identity());
        Keyframe runtime_kf;
        runtime_kf.index = 0;
        runtime_kf.odom_pose = Eigen::Matrix4d::Identity();
        runtime_kf.cloud = CloudBlock(runtime_frame.cloud_local);

        RelocalizationPositionPrior prior;
        prior.source = "startup_hint";
        prior.use_z = false;
        prior.map_point = Eigen::Vector3d::Zero();
        prior.yaw_seed_rad = 0.0;
        prior.allow_yaw_sweep_fallback = false;
        prior.search_radius = 1.0;
        prior.max_z_error = 0.40;
        prior.max_yaw_error_rad = degreesToRadians(35.0);
        prior.R_sensor_body = Eigen::Matrix3d::Identity();
        prior.z_offsets = {0.0, -0.15, 0.15, 0.25};
        prior.max_candidates = 4;

        RelocalizationRequest req{runtime_kf, reloc_cfg, positions};
        req.position_prior = &prior;
        req.T_map_runtime_pred = Eigen::Matrix4d::Identity();
        const RelocalizationResult res = runRelocalization(prior_map, descriptor, cache, req);
        ASSERT_TRUE(res.success);
        const Eigen::Vector3d recovered_pos = res.T_map_odom.block<3, 1>(0, 3);
        EXPECT_NEAR(recovered_pos.x(), 0.03, 0.03);
        EXPECT_NEAR(recovered_pos.y(), -0.02, 0.03);
        EXPECT_NEAR(recovered_pos.z(), -0.15, 0.03);
    }
}

class StonesLocalizationFlow : public testing::LocalizationFlow {
protected:
    void configureDogW1StartupHint() {
        const BodyTransform tf = dogW1BodyTransform();
        config.uwb.T_sensor_body = tf.bodyPoseFromSensorPose(Eigen::Matrix4d::Identity());
        const Eigen::Matrix4d hint_body = yawGuess(0.0, Eigen::Vector3d(0.0, 0.0, 0.45));
        config.startup_hint.T_map_sensor = tf.sensorPoseFromBodyPose(hint_body);
        config.startup_hint.force_until_matched = true;
        config.startup_hint.allow_yaw_sweep_fallback = false;
        config.startup_hint.use_z = false;
        config.startup_hint.max_z_error = 0.45;
        config.startup_hint.max_yaw_error_rad = degreesToRadians(35.0);
        config.startup_hint.z_offsets = {0.0, -0.15, 0.15, 0.25};
        config.recovery.automatic_when_suspect = false;
        config.recovery.automatic_when_lost = false;
        config.recovery.suspect_search_radius = 1.0;
        config.recovery.source.min_frames = 1;
        config.recovery.source.max_frames = 1;
        config.tracking.source.min_frames = 1;
        config.tracking.source.max_frames = 1;
    }
};

/// 即使有可信起台初值，也必须等待配置规定的最少有效源帧。
TEST_F(StonesLocalizationFlow, StartupHintWaitsForConfiguredSourceWindow) {
    configureDogW1StartupHint();
    config.recovery.source.min_frames = 3;
    config.recovery.source.max_frames = 3;
    start(/*with_prior=*/true);
    const Eigen::Matrix4d sensor = *config.startup_hint.T_map_sensor;
    for (int i = 0; i < 3; ++i) {
        ASSERT_TRUE(ingest(frame(10.0 + 0.04 * i, sensor, sensor, 0)));
        maintain();
        EXPECT_EQ(controller->status(), i < 2 ? LocalizationStatus::Initializing
                                              : LocalizationStatus::Normal);
    }
}

/// 首次参考帧允许消除起台偏差，后续同等大小的修正必须报告冲突。
TEST_F(StonesLocalizationFlow, FirstCorrectionLimitAppliesOnlyOnce) {
    configureDogW1StartupHint();
    config.tracking.first_translation_correction = 0.065;
    config.tracking.max_translation_correction = 0.020;
    config.tracking.correction_period = 0.0;
    start(/*with_prior=*/true);
    const Eigen::Matrix4d sensor = *config.startup_hint.T_map_sensor;
    ASSERT_TRUE(ingest(frame(10.0, sensor, sensor)));
    maintain();
    ASSERT_EQ(controller->status(), LocalizationStatus::Normal);
    const auto before = controller->priorStats();
    Eigen::Matrix4d odom = sensor;
    for (int i = 1; i <= 2; ++i) {
        odom(1, 3) += 0.040;
        ASSERT_TRUE(ingest(frame(10.0 + i, sensor, odom)));
        maintain();
        EXPECT_EQ(controller->priorStats().accepted_count, before.accepted_count + 1);
        EXPECT_EQ(controller->priorStats().conflict_count, before.conflict_count + i - 1);
    }
}

/// 趴地抬头带明显横滚/俯仰倾角且倒装 Mid-360 时，startup_hint 复用重力对齐倾角并零冲突收敛。
TEST_F(StonesLocalizationFlow, StartupHintPreservesTiltedCrouchRollPitchWithInvertedMid360) {
    configureDogW1StartupHint();
    start(/*with_prior=*/true);

    const BodyTransform tf = dogW1BodyTransform();
    Eigen::Matrix4d true_body = Eigen::Matrix4d::Identity();
    true_body.block<3, 3>(0, 0) = rpyDegreesToRotation(2.0, 12.0, -3.0);
    true_body.block<3, 1>(0, 3) = Eigen::Vector3d(0.02, -0.01, 0.32);
    const Eigen::Matrix4d true_sensor = tf.sensorPoseFromBodyPose(true_body);

    // 模拟 ZLIO 重力对齐里程计：水平姿态与真实传感器一致，但航向存在 +25° 任意零点偏差
    Eigen::Matrix4d odom_sensor = Eigen::Matrix4d::Identity();
    odom_sensor.block<3, 3>(0, 0) =
        yawGuess(degreesToRadians(25.0), Eigen::Vector3d::Zero()).block<3, 3>(0, 0) *
        true_sensor.block<3, 3>(0, 0);

    const FrontendFrame f0 = frame(10.0, true_sensor, odom_sensor, 0);
    ASSERT_TRUE(ingest(f0));
    maintain();
    ASSERT_EQ(controller->status(), LocalizationStatus::Normal);

    const LocalizationProjection proj = output(f0);
    ASSERT_TRUE(proj.valid);
    const Eigen::Matrix4d est_body = tf.bodyPoseFromSensorPose(proj.T_map_sensor);
    EXPECT_LT((est_body.block<3, 1>(0, 3) - true_body.block<3, 1>(0, 3)).norm(), 0.02);
    EXPECT_LT(radiansToDegrees(rotationAngleFromMatrix(true_body.inverse() * est_body)), 1.0);

    // 随后多帧持续先验跟踪不得产生冲突
    for (int i = 1; i <= 3; ++i) {
        const FrontendFrame fi = frame(10.0 + 0.5 * i, true_sensor, odom_sensor, 0);
        ASSERT_TRUE(ingest(fi));
        maintain();
        EXPECT_EQ(controller->status(), LocalizationStatus::Normal);
    }
    EXPECT_EQ(controller->priorStats().conflict_count, 0U);
}

/// NORMAL 状态下调用 reinitializeToStartup() 必须强制切回 INITIALIZING 并经先验重验后再恢复；
/// 且后端在 epoch >= 1 启动或完成前端重置后仍可正常通过 startup_hint 收敛。
TEST_F(StonesLocalizationFlow, ReinitializeFromNormalAndNonZeroEpochStartupHintBothConverge) {
    configureDogW1StartupHint();
    reset.available = true;
    start(/*with_prior=*/true);

    // 1) 模拟后端启动时与前端代次不一致触发前置协调重置 -> active_epoch 变为 1，此时仍处于 INITIALIZING
    controller->notifyFrontendDiscontinuity(0);
    reply(FrontendResetOutcome::Completed);
    ASSERT_EQ(controller->activeEpoch(), 1U);
    ASSERT_EQ(controller->status(), LocalizationStatus::Initializing);

    const BodyTransform tf = dogW1BodyTransform();
    const Eigen::Matrix4d true_body = yawGuess(0.0, Eigen::Vector3d(0.0, 0.0, 0.70));
    const Eigen::Matrix4d true_sensor = tf.sensorPoseFromBodyPose(true_body);
    Eigen::Matrix4d odom_sensor = Eigen::Matrix4d::Identity();
    odom_sensor.block<3, 3>(0, 0) = true_sensor.block<3, 3>(0, 0);

    const FrontendFrame f1 = frame(20.0, true_sensor, odom_sensor, /*epoch=*/1);
    ASSERT_TRUE(ingest(f1));
    maintain();
    ASSERT_EQ(controller->status(), LocalizationStatus::Normal);
    const std::uint64_t accepted_before = controller->priorStats().accepted_count;
    ASSERT_GE(accepted_before, 1U);

    // 2) 在 NORMAL 状态显式执行操作员复位 -> 立即切回 INITIALIZING 并清空运行轨迹，必须重新配准验证
    ASSERT_TRUE(controller->reinitializeToStartup());
    EXPECT_EQ(controller->status(), LocalizationStatus::Initializing);
    EXPECT_TRUE(trajectory.empty());

    const FrontendFrame f2 = frame(21.0, true_sensor, odom_sensor, /*epoch=*/1);
    ASSERT_TRUE(ingest(f2));
    maintain();
    ASSERT_EQ(controller->status(), LocalizationStatus::Normal);
    EXPECT_GT(controller->priorStats().accepted_count, accepted_before);

    const LocalizationProjection proj = output(f2);
    ASSERT_TRUE(proj.valid);
    const Eigen::Matrix4d est_body = tf.bodyPoseFromSensorPose(proj.T_map_sensor);
    EXPECT_LT((est_body.block<3, 1>(0, 3) - true_body.block<3, 1>(0, 3)).norm(), 0.02);

    // 3) 再次从 NORMAL 复位并在未收敛前并发前端断流/换代（epoch 1 -> 2）：
    //    因旧可信位姿缓存已清空，换代后不得滞留 LOST，必须维持 INITIALIZING 并通过 startup_hint 重新收敛。
    ASSERT_TRUE(controller->reinitializeToStartup());
    ASSERT_EQ(controller->status(), LocalizationStatus::Initializing);
    clock.advance(5.0);
    controller->notifyFrontendDiscontinuity(1);
    reply(FrontendResetOutcome::Completed, /*generation=*/2);
    ASSERT_EQ(controller->activeEpoch(), 2U);
    ASSERT_EQ(controller->status(), LocalizationStatus::Initializing);

    const FrontendFrame f3 = frame(22.0, true_sensor, odom_sensor, /*epoch=*/2);
    ASSERT_TRUE(ingest(f3));
    maintain();
    ASSERT_EQ(controller->status(), LocalizationStatus::Normal);
    const LocalizationProjection proj3 = output(f3);
    ASSERT_TRUE(proj3.valid);
    const Eigen::Matrix4d est_body3 = tf.bodyPoseFromSensorPose(proj3.T_map_sensor);
    EXPECT_LT((est_body3.block<3, 1>(0, 3) - true_body.block<3, 1>(0, 3)).norm(), 0.02);
}

/// reset() 后诊断快照必须立即清空过期的起台包络、位姿、速度与先验配准龄期，防止误导联调操作员。
TEST(StonesWatchdogTest, ResetClearsStaleDiagnosticsSnapshot) {
    const BodyTransform tf = dogW1BodyTransform();
    StonesWatchdog wd;
    wd.configure(defaultStonesConfig(), tf, /*prior_map_enabled=*/true);

    const Eigen::Matrix4d p0 = yawGuess(0.0, Eigen::Vector3d(0.05, -0.02, 0.446));
    StonesEvaluationDecision dec;
    wd.observeFrontendFrame(true, 120, 1 * kSec);
    wd.evaluatePrediction(makeHealthyInput(tf, p0, 1 * kSec, 1 * kSec, 1 * kSec), &dec);
    ASSERT_TRUE(dec.should_publish);

    const StonesDiagnosticsSnapshot before = wd.diagnostics(1 * kSec + 50 * kMs);
    ASSERT_TRUE(before.stones_active);
    ASSERT_TRUE(before.within_start_box);
    ASSERT_GT(before.prior_reg_age_ms, 0.0);
    ASSERT_GT(before.lidar_age_ms, 0.0);
    ASSERT_GT(before.last_position.norm(), 0.1);

    wd.reset(LocalizationStatus::Initializing);
    const StonesDiagnosticsSnapshot after = wd.diagnostics(2 * kSec);
    EXPECT_EQ(after.backend_status, LocalizationStatus::Initializing);
    EXPECT_FALSE(after.stones_active);
    EXPECT_FALSE(after.fault_latched);
    EXPECT_FALSE(after.within_corridor);
    EXPECT_FALSE(after.within_start_box);
    EXPECT_LT(after.lidar_age_ms, 0.0);
    EXPECT_LT(after.prior_reg_age_ms, 0.0);
    EXPECT_EQ(after.last_frontend_matches, 0U);
    EXPECT_FALSE(after.last_lidar_updated);
    EXPECT_LT(after.last_position.norm(), 1e-12);
    EXPECT_LT(after.last_rpy_deg.norm(), 1e-12);
    EXPECT_LT(after.last_linear_body.norm(), 1e-12);
}

/// 前端处于 Failed/Interrupted 时，reinitializeToStartup 必须拒绝并保留 LOST；
/// 协调重置事务编号必须在 Rejected/Completed/Indeterminate 之间精确区分。
TEST_F(StonesLocalizationFlow, ReinitializeRefusesFailedFrontendAndTracksResetTransactions) {
    configureDogW1StartupHint();
    reset.available = true;
    start(/*with_prior=*/true);

    // 1) 前端普通失败 -> LOST 且 frontendActive() 为 false；reinitializeToStartup 必须拒绝
    controller->notifyFrontendFailure(0);
    ASSERT_EQ(controller->status(), LocalizationStatus::Lost);
    ASSERT_FALSE(controller->frontendActive());
    EXPECT_FALSE(controller->reinitializeToStartup());
    EXPECT_EQ(controller->status(), LocalizationStatus::Lost);
    EXPECT_FALSE(controller->frontendActive());

    // 2) 人工协调重置返回 REJECTED：pendingResetTransactionId 归零，不推进 boundary 事务号
    ASSERT_TRUE(controller->requestCoordinatedReset(/*assume_stationary=*/true));
    const std::uint64_t rejected_tx = controller->pendingResetTransactionId();
    ASSERT_NE(rejected_tx, 0U);
    reply(FrontendResetOutcome::Rejected, /*generation=*/1);
    EXPECT_EQ(controller->pendingResetTransactionId(), 0U);
    EXPECT_EQ(controller->lastBoundaryTransactionId(), 0U);
    EXPECT_FALSE(controller->frontendActive());

    // 3) 冷却期满后再次重置返回 INDETERMINATE：Failed 前端不得误标为 Active 或 Completed
    clock.advance(11.0);
    ASSERT_TRUE(controller->requestCoordinatedReset(/*assume_stationary=*/true));
    const std::uint64_t indet_tx = controller->pendingResetTransactionId();
    ASSERT_NE(indet_tx, 0U);
    ASSERT_NE(indet_tx, rejected_tx);
    reply(FrontendResetOutcome::Indeterminate, /*generation=*/2);
    EXPECT_EQ(controller->lastBoundaryTransactionId(), indet_tx);
    EXPECT_FALSE(controller->lastBoundaryCompleted());
    EXPECT_FALSE(controller->frontendActive());
    EXPECT_FALSE(controller->reinitializeToStartup());

    // 4) 再次重置返回 COMPLETED：前端恢复 Active，boundary 事务号匹配且允许 reinitializeToStartup
    clock.advance(11.0);
    ASSERT_TRUE(controller->requestCoordinatedReset(/*assume_stationary=*/true));
    const std::uint64_t ok_tx = controller->pendingResetTransactionId();
    ASSERT_NE(ok_tx, 0U);
    reply(FrontendResetOutcome::Completed, /*generation=*/3);
    EXPECT_EQ(controller->lastBoundaryTransactionId(), ok_tx);
    EXPECT_TRUE(controller->lastBoundaryCompleted());
    EXPECT_TRUE(controller->frontendActive());
    EXPECT_TRUE(controller->reinitializeToStartup());
    EXPECT_EQ(controller->status(), LocalizationStatus::Initializing);
}

}  // namespace
}  // namespace backend
