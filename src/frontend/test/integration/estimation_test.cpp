// 使用解析运动及线性高斯后验检验传播、更新和独立预测器的组合。
#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "zlio/filter.hpp"
#include "zlio/odometry.hpp"
#include "zlio/prediction.hpp"
#include "zlio/state.hpp"

namespace zlio {
namespace {
/// 构造与重力平衡的静止惯性采样。
Imu stationaryImu(Time time) {
    Imu imu;
    imu.time = time;
    imu.acceleration.z() = 9.81;
    return imu;
}

TEST(InertialPropagation, StationarySpecificForceBalancesGravity) {
    Estimate estimate;
    estimate.state.time = nanoseconds(1);
    estimate.covariance *= .01;
    const auto segment = propagateInertial(estimate, stationaryImu(nanoseconds(1)),
                                           stationaryImu(nanoseconds(1.01)), Vec3(0, 0, -9.81), {});
    EXPECT_EQ(estimate.state.time, nanoseconds(1.01));
    EXPECT_LT(estimate.state.pose.position.norm(), 1e-12);
    EXPECT_LT(estimate.state.velocity.norm(), 1e-12);
    EXPECT_LT(segment.at(nanoseconds(1.005)).position.norm(), 1e-12);
    EXPECT_TRUE(numericallyPositiveCovariance(estimate.covariance));
    EXPECT_LT((estimate.covariance - estimate.covariance.transpose()).norm(), 1e-12);
}

TEST(InertialTrajectory, ConstantAccelerationMatchesAnalyticPositionAndVelocity) {
    State state;
    state.time = nanoseconds(1);
    state.velocity.x() = 2;
    Imu left = stationaryImu(state.time);
    left.acceleration.x() = 3;
    Imu right = left;
    right.time = nanoseconds(1.2);
    const ImuSegment segment(state, left, right, Vec3(0, 0, -9.81));
    EXPECT_NEAR(segment.end().pose.position.x(), 2 * .2 + .5 * 3 * .2 * .2, 1e-12);
    EXPECT_NEAR(segment.end().velocity.x(), 2 + 3 * .2, 1e-12);
    EXPECT_NEAR(segment.at(nanoseconds(1.1)).position.x(), .215, 1e-12);
    EXPECT_THROW(segment.at(state.time - 1), std::exception);
    EXPECT_THROW(segment.at(right.time + 1), std::exception);
}

TEST(ErrorStateFilter, RepeatedLinearizationDoesNotCountPriorMultipleTimes) {
    ErrorStateFilter filter;
    filter.reset({}, Mat15::Identity());
    // x ~ N(0,1)，一次 x=2、方差 1/4 的观测给出均值 1.6、方差 .2。
    const auto result = filter.update(
        [](const State& state, const Mat15&) {
            Linearization observation;
            observation.information(0, 0) = 4;
            observation.gradient[0] = 4 * (state.pose.position.x() - 2);
            observation.count = 1;
            return observation;
        },
        8, 1e-10);
    EXPECT_TRUE(result.accepted);
    EXPECT_NEAR(filter.state().pose.position.x(), 1.6, 1e-10);
    EXPECT_NEAR(filter.covariance()(0, 0), .2, 1e-10);
    // SD 图表会耦合平移与姿态；未观测的姿态方差仍保持先验。
    EXPECT_NEAR(filter.covariance()(5, 5), 1, 1e-10);
}

TEST(ErrorStateFilter, EmptyObservationPreservesPrior) {
    ErrorStateFilter filter;
    State state;
    state.pose.position = Vec3(1, 2, 3);
    filter.reset(state, Mat15::Identity());
    const auto result = filter.update([](const State&, const Mat15&) { return Linearization{}; });
    EXPECT_FALSE(result.accepted);
    EXPECT_LT((filter.state().pose.position - state.pose.position).norm(), 1e-12);
    EXPECT_LT((filter.covariance() - Mat15::Identity()).norm(), 1e-12);
}

TEST(OutputPredictor, DelayedPosteriorRepropagatesWithoutChangingCallerEstimate) {
    OutputPredictor predictor(Vec3(0, 0, -9.81), {});
    for (int index = 0; index <= 4; ++index)
        EXPECT_FALSE(predictor.addImu(stationaryImu(nanoseconds(1 + .01 * index))));
    Estimate posterior;
    posterior.state.time = nanoseconds(1.02);
    posterior.state.velocity.x() = 2;
    ASSERT_TRUE(predictor.correct(posterior));
    EXPECT_FALSE(predictor.correct(posterior));
    const auto predicted = predictor.addImu(stationaryImu(nanoseconds(1.05)));
    ASSERT_TRUE(predicted);
    EXPECT_EQ(predicted->state.time, nanoseconds(1.05));
    EXPECT_NEAR(predicted->state.pose.position.x(), .06, 1e-10);
    EXPECT_DOUBLE_EQ(posterior.state.pose.position.x(), 0);
    predictor.reset(posterior);
    EXPECT_TRUE(predictor.initialized());
}

/// 重置预检拒绝已经过期的后验，同时允许保留历史中的精确端点。
TEST(OutputPredictor, ResetEligibilityTracksRetainedHistory) {
    OutputPredictor predictor(Vec3(0, 0, -9.81), {}, {.03, 65536});
    EXPECT_FALSE(predictor.canReset(nanoseconds(1)));
    predictor.addImu(stationaryImu(nanoseconds(1)));
    Estimate posterior;
    posterior.state.time = nanoseconds(1);
    ASSERT_TRUE(predictor.correct(posterior));
    for (int step = 1; step <= 5; ++step)
        predictor.addImu(stationaryImu(nanoseconds(1) + step * nanoseconds(.01)));
    EXPECT_FALSE(predictor.canReset(posterior.state.time));
    EXPECT_TRUE(predictor.canReset(nanoseconds(1.02)));
    EXPECT_FALSE(predictor.canReset(nanoseconds(1.05) + 1));
}

/// 预测器不能把真实断流解释成一个跨越多秒的测量区间。
TEST(OutputPredictor, RejectsMissingMeasurementsBeforePropagation) {
    OutputPredictor predictor(Vec3(0, 0, -9.81), {});
    predictor.addImu(stationaryImu(nanoseconds(1)));
    Estimate posterior;
    posterior.state.time = nanoseconds(1);
    posterior.state.velocity.x() = 2;
    ASSERT_TRUE(predictor.correct(posterior));
    EXPECT_THROW(predictor.addImu(stationaryImu(nanoseconds(11))), InputDiscontinuity);
    const auto valid = predictor.addImu(stationaryImu(nanoseconds(1.01)));
    ASSERT_TRUE(valid);
    EXPECT_NEAR(valid->state.pose.position.x(), .02, 1e-12);
}

/// 重复及被拒绝的回退采样不产生预测输出，也不改变后续均值和协方差。
TEST(OutputPredictor, DuplicateAndRewoundSamplesDoNotAlterAcceptedPredictions) {
    OutputPredictor predictor(Vec3(0, 0, -9.81), {});
    OutputPredictor reference(Vec3(0, 0, -9.81), {});
    const auto first = stationaryImu(nanoseconds(1));
    predictor.addImu(first);
    reference.addImu(first);
    Estimate posterior;
    posterior.state.time = first.time;
    posterior.state.velocity = Vec3(2, -1, .5);
    ASSERT_TRUE(predictor.correct(posterior));
    ASSERT_TRUE(reference.correct(posterior));
    for (int step = 1; step <= 3; ++step) {
        const auto next = stationaryImu(first.time + step * nanoseconds(.01));
        auto duplicate = stationaryImu(next.time - nanoseconds(.01));
        duplicate.acceleration = Vec3(100, -50, 200);
        duplicate.angular_velocity = Vec3(1, 2, 3);
        EXPECT_FALSE(predictor.addImu(duplicate));
        EXPECT_THROW(predictor.addImu(stationaryImu(duplicate.time - 1)), InputDiscontinuity);
        auto invalid = duplicate;
        invalid.acceleration.x() = std::numeric_limits<double>::quiet_NaN();
        EXPECT_THROW(predictor.addImu(invalid), std::invalid_argument);
        const auto actual = predictor.addImu(next);
        const auto expected = reference.addImu(next);
        ASSERT_TRUE(actual);
        ASSERT_TRUE(expected);
        EXPECT_EQ(actual->state.time, expected->state.time);
        EXPECT_LT(difference(actual->state, expected->state).norm(), 1e-12);
        EXPECT_LT((actual->covariance - expected->covariance).norm(), 1e-12);
    }
}

/// 里程计入口与预测入口使用相同的重复、回退和无效测量分类。
TEST(OdometryInput, DuplicateSamplesDoNotAdvanceInitialization) {
    Odometry odometry(Config{});
    const auto first = stationaryImu(nanoseconds(1));
    odometry.addImu(first);
    const auto status = odometry.initializationStatus();
    EXPECT_NO_THROW(odometry.addImu(first));
    EXPECT_FALSE(odometry.initialized());
    EXPECT_EQ(odometry.initializationStatus().state, status.state);
    EXPECT_EQ(odometry.initializationStatus().reason, status.reason);
    EXPECT_THROW(odometry.addImu(stationaryImu(first.time - 1)), InputDiscontinuity);
    auto invalid = first;
    invalid.angular_velocity.z() = std::numeric_limits<double>::infinity();
    EXPECT_THROW(odometry.addImu(invalid), std::invalid_argument);
    EXPECT_NO_THROW(odometry.addImu(stationaryImu(first.time + nanoseconds(.01))));
}

/// 机械冲击引发的大幅比力/角速度跳变只放大白噪声过程方差且保持虚拟切段拆分不变性，不直接污染零偏先验。
TEST(InertialPropagation, ShockJumpInflatesVelocityCovarianceWithoutDirectBiasInjection) {
    const Vec3 gravity(0, 0, -9.81);
    const ImuNoise noise;
    const Time t0 = nanoseconds(1.000);
    const Time t1 = nanoseconds(1.005);
    const Time tm = nanoseconds(1.002);

    Imu smooth_left = stationaryImu(t0);
    Imu smooth_right = stationaryImu(t1);
    smooth_right.acceleration.x() = 20.0;  // 正常驱动与坡道过渡加减速 (<25 m/s^2)，不应触发冲击放大

    Estimate nominal_est;
    nominal_est.state.time = t0;
    nominal_est.covariance = 1e-4 * Mat15::Identity();
    Estimate smooth_est = nominal_est;
    propagateInertial(smooth_est, smooth_left, smooth_right, gravity, noise);
    const Mat15 expected_smooth_transition =
        Mat15::Identity() +
        .005 * dynamicsJacobian(nominal_est.state, interpolateImu(smooth_left, smooth_right, t0 + (t1 - t0) / 2),
                                gravity);
    const auto gain = noiseJacobian(nominal_est.state);
    const auto base_vars = (.005 * noise.varianceRates(.005)).eval();
    Mat15 expected_smooth = expected_smooth_transition * nominal_est.covariance *
                                expected_smooth_transition.transpose() +
                            gain * base_vars.asDiagonal() * gain.transpose();
    expected_smooth = .5 * (expected_smooth + expected_smooth.transpose()).eval();
    EXPECT_LT((smooth_est.covariance - expected_smooth).norm(), 1e-12);

    Imu shock_left = stationaryImu(t0);
    Imu shock_right = stationaryImu(t1);
    shock_right.acceleration = Vec3(-160.0, 120.0, -80.0);
    shock_right.angular_velocity = Vec3(0.0, -1.5, 0.0);

    Estimate single = nominal_est;
    propagateInertial(single, shock_left, shock_right, gravity, noise);
    EXPECT_TRUE(numericallyPositiveCovariance(single.covariance));
    // 速度与姿态方差显著放大以覆盖梯形离散化误差；加速度偏置自身方差保持名义随机游走尺度
    EXPECT_GT(single.covariance(6, 6), 0.25);
    EXPECT_GT(single.covariance(7, 7), 0.15);
    EXPECT_GT(single.covariance(4, 4), smooth_est.covariance(4, 4) + 1e-5);
    EXPECT_NEAR(single.covariance(12, 12), smooth_est.covariance(12, 12), 1e-4);

    // 将同一原始冲击区间切分为两段虚拟插值区间，总方差注入保持一致
    Estimate split = nominal_est;
    const Imu mid = interpolateImu(shock_left, shock_right, tm);
    propagateInertial(split, shock_left, mid, gravity, noise);
    propagateInertial(split, mid, shock_right, gravity, noise);
    EXPECT_TRUE(numericallyPositiveCovariance(split.covariance));
    EXPECT_NEAR(split.covariance(6, 6), single.covariance(6, 6), 2e-2 * single.covariance(6, 6));
    EXPECT_NEAR(split.covariance(7, 7), single.covariance(7, 7), 2e-2 * single.covariance(7, 7));
}
}  // namespace
}  // namespace zlio
