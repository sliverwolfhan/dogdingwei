// 配置验收与初始化边界独立于具体 YAML 排版。
#include "zlio/config.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <functional>
#include <limits>

#include "zlio/initialization.hpp"
#include "zlio/odometry.hpp"

namespace zlio {
namespace {
TEST(Configuration, RepositoryConfigurationIsValidAndExtrinsicIsNormalized) {
    const Config config = loadConfig(ZLIO_TEST_CONFIG);
    EXPECT_NO_THROW(validateConfig(config));
    EXPECT_NEAR(config.body_from_lidar.rotation.norm(), 1, 1e-12);
    Config scaled = config;
    // 仅允许修正小幅标定舍入误差；明显错误的旋转应被拒绝。
    scaled.body_from_lidar.rotation.coeffs() *= 1.001;
    const Config normalized = normalizeConfig(scaled);
    EXPECT_NEAR(normalized.body_from_lidar.rotation.norm(), 1, 1e-12);
    EXPECT_LT((normalized.body_from_lidar.rotation.toRotationMatrix() -
               config.body_from_lidar.rotation.toRotationMatrix())
                  .norm(),
              1e-12);
}

TEST(Configuration, StonesKeepsSensorCalibrationAndOverridesEstimation) {
    const Config base = loadConfig(ZLIO_TEST_CONFIG);
    const Config stones = loadConfig(
        (std::filesystem::path(ZLIO_TEST_CONFIG).parent_path() / "lio_stones.yaml").string());
    EXPECT_EQ(stones.body_from_lidar.position, base.body_from_lidar.position);
    EXPECT_EQ(stones.initial_accel_bias, base.initial_accel_bias);
    EXPECT_EQ(stones.map.voxel_size, base.map.voxel_size);
    EXPECT_EQ(stones.initialization.window_frames, 24U);
    EXPECT_DOUBLE_EQ(stones.window.minimum_interval, .040);
    EXPECT_DOUBLE_EQ(base.window.minimum_interval, .030);
    EXPECT_DOUBLE_EQ(stones.map.range_sigma, .020);
    EXPECT_DOUBLE_EQ(stones.initialization.registration.voxel_size, .10);
    EXPECT_DOUBLE_EQ(stones.initialization.optimization.imu_weight, .01);
    EXPECT_FALSE(base.initialization.stationary_start);
    EXPECT_TRUE(stones.initialization.stationary_start);
    EXPECT_DOUBLE_EQ(stones.noise.gyro_sample_variance, .000004);
    EXPECT_DOUBLE_EQ(stones.noise.accel_sample_variance, .0016);
    EXPECT_DOUBLE_EQ(base.sampling.output_resolution, .04);
    EXPECT_DOUBLE_EQ(stones.sampling.output_resolution, .04);
}

TEST(Configuration, MappingKeepsSensorCalibrationAndOverridesOutputResolution) {
    const Config base = loadConfig(ZLIO_TEST_CONFIG);
    const Config mapping = loadConfig(
        (std::filesystem::path(ZLIO_TEST_CONFIG).parent_path() / "lio_mapping.yaml").string());
    EXPECT_EQ(mapping.body_from_lidar.position, base.body_from_lidar.position);
    EXPECT_EQ(mapping.map.voxel_size, base.map.voxel_size);
    EXPECT_DOUBLE_EQ(mapping.sampling.output_resolution, .03);
    EXPECT_DOUBLE_EQ(mapping.sampling.initial_size, base.sampling.initial_size);
}

using InvalidConfig = std::function<void(Config&)>;
class ConfigurationDomain : public ::testing::TestWithParam<InvalidConfig> {};
TEST_P(ConfigurationDomain, RejectsInvalidPhysicalOrResourceDomain) {
    Config config;
    GetParam()(config);
    EXPECT_THROW(validateConfig(config), std::invalid_argument);
}
INSTANTIATE_TEST_SUITE_P(
    InvalidInputs, ConfigurationDomain,
    ::testing::Values(
        InvalidConfig([](Config& c) { c.gravity = std::numeric_limits<double>::quiet_NaN(); }),
        InvalidConfig([](Config& c) { c.maximum_range = c.minimum_range; }),
        InvalidConfig([](Config& c) { c.map.voxel_size = 0; }),
        InvalidConfig([](Config& c) { c.map.maximum_roots = 0; }),
        InvalidConfig([](Config& c) { c.association_threads = 0; }),
        InvalidConfig([](Config& c) { c.window.minimum_interval = c.window.maximum_interval + 1; }),
        InvalidConfig([](Config& c) { c.noise.gyro_sample_variance = -1; }),
        InvalidConfig([](Config& c) { c.body_from_lidar.rotation.coeffs().setZero(); }),
        InvalidConfig([](Config& c) { c.sampling.output_resolution = -1; }),
        InvalidConfig([](Config& c) { c.sampling.output_resolution = 1e-5; }),
        InvalidConfig([](Config& c) {
            c.crop_box.enabled = true;
            c.crop_box.min = Vec3(0.5, -0.3, -0.1);
            c.crop_box.max = Vec3(0.2, 0.3, 0.4);
        }),
        InvalidConfig([](Config& c) {
            c.crop_box.enabled = true;
            c.crop_box.min = Vec3(std::numeric_limits<double>::quiet_NaN(), 0, 0);
            c.crop_box.max = Vec3(1, 1, 1);
        })));

TEST(Configuration, RepositoryConfigEnablesDogW1CropBoxAndCloseRangeSampling) {
    const Config config = loadConfig(ZLIO_TEST_CONFIG);
    EXPECT_TRUE(config.crop_box.enabled);
    EXPECT_LT(config.crop_box.min.x(), config.crop_box.max.x());
    EXPECT_LE(config.minimum_range, 0.30);
    EXPECT_LE(config.sampling.initial_size, 0.05);
}

TEST(InitializationBoundary, ConfiguredPriorRetainsBlockUnitsAndAnisotropy) {
    InitialUncertainty uncertainty;
    for (std::size_t block = 0; block < uncertainty.variance.size(); ++block)
        uncertainty.variance[block] = Vec3(1, 2, 3) * static_cast<double>(block + 1);
    const Mat15 covariance = initialCovariance(uncertainty);
    for (int axis = 0; axis < 15; ++axis)
        EXPECT_DOUBLE_EQ(covariance(axis, axis), (axis / 3 + 1) * (axis % 3 + 1));
    EXPECT_DOUBLE_EQ((covariance - covariance.diagonal().asDiagonal().toDenseMatrix()).norm(), 0);
}

TEST(InitializationBoundary, EmptySessionCannotPublishOrWarmResetAnEstimate) {
    Odometry odometry({});
    EXPECT_FALSE(odometry.initialized());
    EXPECT_FALSE(odometry.resetWarm());
    EXPECT_TRUE(odometry.processAvailable(true).empty());
    EXPECT_EQ(odometry.initializationStatus().state, InitializationState::Collecting);
    EXPECT_THROW(odometry.setOutputResolution(-1), std::invalid_argument);
    EXPECT_FALSE(odometry.initialized());
}
}  // namespace
}  // namespace zlio
