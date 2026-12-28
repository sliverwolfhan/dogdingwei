// 两种真实描述子共享候选资格、近期排除和持久化合同，不要求算法评分相同。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>

#include "backend/gprobe.hpp"
#include "backend/math.hpp"
#include "backend/scan_context.hpp"
#include "scene.hpp"
#include "temporary_directory.hpp"

namespace backend {
namespace {
/// 为 Scan Context 与 G-PROBE 提供相同点云和候选索引场景。
class PlaceRetrieval : public ::testing::TestWithParam<bool> {
protected:
    Cloud::Ptr cloud = testing::roomCloud();
    std::unique_ptr<PlaceDescriptor> descriptor;

    /// 按测试参数构造描述子，并建立四个已知位置的关键帧。
    void SetUp() override {
        if (GetParam()) {
            auto value = std::make_unique<GProbeDescriptor>();
            GProbeDescriptorConfig config;
            config.query_fov_deg = 360;
            config.query_fov_center_deg = 0;
            config.exclude_recent = 2;
            value->configure(config);
            descriptor = std::move(value);
        } else {
            auto value = std::make_unique<ScanContextDescriptor>();
            ScanContextDescriptorConfig config;
            config.exclude_recent = 2;
            config.augment_count = 1;
            value->configure(config);
            descriptor = std::move(value);
        }
        for (int index = 0; index < 4; ++index)
            descriptor->addKeyframe(*cloud, Eigen::Vector3d(index * 10, 0, 0));
    }
};

/// 检查显式候选范围、返回数量上限及不同描述子的航向结果。
TEST_P(PlaceRetrieval, LocalizationHonorsExplicitEligibilityAndResultBudget) {
    const auto hits = descriptor->queryLocalizationCandidates(*cloud, {1}, 1);
    ASSERT_EQ(hits.size(), 1U);
    EXPECT_EQ(hits[0].index, 1);
    EXPECT_TRUE(std::isfinite(hits[0].descriptor_distance));
    EXPECT_TRUE(std::isfinite(hits[0].descriptor_score));
    EXPECT_LE(descriptor->queryLocalizationCandidates(*cloud, {}, 2).size(), 2U);
    EXPECT_TRUE(descriptor->queryLocalizationCandidates(*cloud, {-1, 999}, 2).empty());
    EXPECT_TRUE(descriptor->queryLocalizationCandidates(Cloud{}, {}, 2).empty());
    if (GetParam()) {
        EXPECT_FALSE(hits[0].yaw_seed_rad);
    } else {
        ASSERT_TRUE(hits[0].yaw_seed_rad);
        EXPECT_NEAR(*hits[0].yaw_seed_rad, 0, 1e-8);
    }
}

/// 回环检索应排除当前帧、近期帧和无效索引，即使它们出现在候选白名单中。
TEST_P(PlaceRetrieval, LoopEligibilityNeverReintroducesRecentOrCurrentFrames) {
    const auto hits = descriptor->detectLatestCandidatesWithin({0, 2, 3, -1, 999});
    ASSERT_EQ(hits.size(), 1U);
    EXPECT_EQ(hits[0].index, 0);
    EXPECT_TRUE(descriptor->detectLatestCandidatesWithin({}).empty());
    EXPECT_TRUE(descriptor->detectLatestCandidatesWithin({2, 3}).empty());
    const auto global = descriptor->detectLatestCandidates();
    ASSERT_FALSE(global.empty());
    for (const auto& hit : global) {
        EXPECT_GE(hit.index, 0);
        EXPECT_LT(hit.index, 2);
    }
}

/// 保存并重载描述子后保持检索结果，清空原索引不影响已加载副本。
TEST_P(PlaceRetrieval, SavedIndexPreservesRetrievalAndIndependentEmptyCopy) {
    testing::TemporaryDirectory temporary;
    const auto expected = descriptor->queryLocalizationCandidates(*cloud, {1}, 1);
    ASSERT_EQ(expected.size(), 1U);
    ASSERT_TRUE(descriptor->save(temporary.path().string()));
    auto loaded = descriptor->createEmpty();
    EXPECT_TRUE(loaded->empty());
    EXPECT_EQ(loaded->enabled(), descriptor->enabled());
    ASSERT_TRUE(loaded->load(temporary.path().string()));
    EXPECT_EQ(loaded->size(), descriptor->size());
    const auto actual = loaded->queryLocalizationCandidates(*cloud, {1}, 1);
    ASSERT_EQ(actual.size(), expected.size());
    EXPECT_EQ(actual[0].index, expected[0].index);
    EXPECT_NEAR(actual[0].descriptor_score, expected[0].descriptor_score, 1e-6);
    descriptor->clear();
    EXPECT_TRUE(descriptor->empty());
    EXPECT_FALSE(loaded->empty());
    EXPECT_FALSE(loaded->queryLocalizationCandidates(*cloud, {1}, 1).empty());
}

/// 拒绝无效索引和非有限位置更新，原描述子索引仍可检索。
TEST_P(PlaceRetrieval, InvalidPositionUpdatePreservesRetrievableIndex) {
    EXPECT_THROW(descriptor->updateKeyframePosition(999, Eigen::Vector3d::Zero()),
                 std::out_of_range);
    EXPECT_THROW(descriptor->updateKeyframePosition(
                     0, Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN())),
                 std::invalid_argument);
    descriptor->updateKeyframePosition(0, Eigen::Vector3d(100, 2, 0));
    const auto hits = descriptor->queryLocalizationCandidates(*cloud, {0}, 1);
    ASSERT_EQ(hits.size(), 1U);
    EXPECT_EQ(hits[0].index, 0);
}
INSTANTIATE_TEST_SUITE_P(ScanContextAndGProbe, PlaceRetrieval, ::testing::Bool());

/// 高度偏移不足导致点低于零面时不得产生负相似度（距离 > 1）；配置合理 lidar_height 后高台点云精确召回。
TEST(ScanContextPositivity, ClampsNonPositiveBinsAndMatchesElevatedClouds) {
    Cloud elevated_scene;
    for (int i = -10; i <= 10; ++i) {
        const float u = 0.5f * static_cast<float>(i);
        // 模拟高台俯视（传感器高出地面 1.7m）：地面在 z=-1.7，北墙顶在 z=-0.9，东墙顶在 z=-0.5
        for (float r = 1.0f; r <= 5.0f; r += 0.5f) {
            PointType floor_pt;
            floor_pt.x = u;
            floor_pt.y = r;
            floor_pt.z = -1.70f;
            elevated_scene.push_back(floor_pt);
        }
        PointType north_wall;
        north_wall.x = u;
        north_wall.y = 5.0f;
        north_wall.z = -0.90f;
        elevated_scene.push_back(north_wall);

        PointType east_wall;
        east_wall.x = 5.0f;
        east_wall.y = u;
        east_wall.z = -0.50f;
        elevated_scene.push_back(east_wall);
    }

    // 1. 即使 lidar_height 过小（0.35m）也不得出现负内积导致 distance > 1.0
    ScanContextDescriptor small_height;
    ScanContextDescriptorConfig bad_cfg;
    bad_cfg.max_radius = 12.0;
    bad_cfg.downsample = 0.2;
    bad_cfg.lidar_height = 0.35;
    bad_cfg.augment_count = 1;
    small_height.configure(bad_cfg);
    small_height.addKeyframe(elevated_scene);
    const auto clamped_hits = small_height.queryLocalizationCandidates(elevated_scene, {0}, 1);
    ASSERT_EQ(clamped_hits.size(), 1U);
    EXPECT_LE(clamped_hits[0].descriptor_distance, 1.0 + 1e-6);
    EXPECT_GE(clamped_hits[0].descriptor_distance, -1e-6);

    // 2. 配置 lidar_height = 2.0 后，全部高台俯视点均保持正高度并精确对齐航向
    ScanContextDescriptor high_sensor;
    ScanContextDescriptorConfig sim_cfg;
    sim_cfg.max_radius = 12.0;
    sim_cfg.downsample = 0.2;
    sim_cfg.lidar_height = 2.0;
    sim_cfg.augment_count = 1;
    high_sensor.configure(sim_cfg);
    high_sensor.addKeyframe(elevated_scene);
    const auto matched_hits = high_sensor.queryLocalizationCandidates(elevated_scene, {0}, 1);
    ASSERT_EQ(matched_hits.size(), 1U);
    EXPECT_LT(matched_hits[0].descriptor_distance, 1e-5);
    ASSERT_TRUE(matched_hits[0].yaw_seed_rad.has_value());
    EXPECT_NEAR(*matched_hits[0].yaw_seed_rad, 0.0, 1e-6);
}

/// 复现 dog_w1 趴地/站立/高站立 [0.45, 0.70, 0.95] m 场景：lidar_height=0.70 在 0.95 m 处将地面与
/// 0.20 m 桩顶全部截断归零；改为 2.0 m 后三层高度均保持正高度并精确召回对应层与航向。
TEST(ScanContextPositivity, MultiHeightSixStonesAvoidsGroundAndStoneClampingAtLidarHeight2) {
    auto makeLeveledFieldCloud = [](float sensor_z, double yaw_rad) {
        Cloud cloud;
        const float c = static_cast<float>(std::cos(yaw_rad));
        const float s = static_cast<float>(std::sin(yaw_rad));
        auto addWorld = [&](float wx, float wy, float wz) {
            PointType pt;
            pt.x = c * wx + s * wy;
            pt.y = -s * wx + c * wy;
            pt.z = wz - sensor_z;
            cloud.push_back(pt);
        };
        // 地面 z=0 与六桩/起终台顶面 z=0.20（无高墙时全靠地面和桩面提供非零特征）
        for (int ix = -4; ix <= 14; ++ix) {
            for (int iy = -6; iy <= 6; ++iy) {
                addWorld(0.25f * static_cast<float>(ix), 0.25f * static_cast<float>(iy), 0.0f);
            }
        }
        const float stones[][2] = {{0.8f, 0.2f},  {1.1f, -0.2f}, {1.4f, 0.2f},
                                   {1.7f, -0.2f}, {2.0f, 0.2f},  {2.3f, -0.2f}};
        for (const auto& st : stones) {
            for (float dx : {-0.08f, 0.0f, 0.08f}) {
                for (float dy : {-0.08f, 0.0f, 0.08f}) {
                    addWorld(st[0] + dx, st[1] + dy, 0.20f);
                }
            }
        }
        return cloud;
    };

    const std::vector<float> heights = {0.45f, 0.70f, 0.95f};

    // 1. lidar_height=0.70 时，高站立 (0.95 m) 下地面 (-0.95) 与桩顶 (-0.75) 均 <= -0.70，
    //    描述子全部归零导致相似度归零（distance == 1.0）。
    {
        ScanContextDescriptor clamped;
        ScanContextDescriptorConfig cfg;
        cfg.num_rings = 30;
        cfg.num_sectors = 90;
        cfg.max_radius = 15.0;
        cfg.downsample = 0.08;
        cfg.lidar_height = 0.70;
        cfg.augment_count = 1;
        clamped.configure(cfg);
        const Cloud high_cloud = makeLeveledFieldCloud(0.95f, 0.0);
        clamped.addKeyframe(high_cloud);
        const auto hits = clamped.queryLocalizationCandidates(high_cloud, {0}, 1);
        ASSERT_EQ(hits.size(), 1U);
        EXPECT_NEAR(hits[0].descriptor_distance, 1.0, 1e-6);
    }

    // 2. lidar_height=2.0 时，[0.45, 0.70, 0.95] m 三层均严格非零：同高与跨高（趴地↔高站立）
    //    检索均保持低描述子距离并精确恢复旋转航向。
    {
        ScanContextDescriptor descriptor;
        ScanContextDescriptorConfig cfg;
        cfg.num_rings = 30;
        cfg.num_sectors = 90;
        cfg.max_radius = 15.0;
        cfg.downsample = 0.08;
        cfg.lidar_height = 2.0;
        cfg.augment_count = 1;
        descriptor.configure(cfg);
        for (float h : heights) {
            descriptor.addKeyframe(makeLeveledFieldCloud(h, 0.0));
        }
        const double query_yaw = degreesToRadians(36.0);  // 正好为 9 个扇区（4°/sector）
        for (int idx = 0; idx < static_cast<int>(heights.size()); ++idx) {
            const Cloud rotated = makeLeveledFieldCloud(heights[idx], query_yaw);
            const auto same_height = descriptor.queryLocalizationCandidates(rotated, {idx}, 1);
            ASSERT_EQ(same_height.size(), 1U);
            EXPECT_LT(same_height[0].descriptor_distance, 0.05);
            ASSERT_TRUE(same_height[0].yaw_seed_rad.has_value());
            EXPECT_NEAR(*same_height[0].yaw_seed_rad, query_yaw, degreesToRadians(4.5));

            const auto cross_height = descriptor.queryLocalizationCandidates(rotated, {}, 3);
            ASSERT_EQ(cross_height.size(), heights.size());
            for (const auto& hit : cross_height) {
                EXPECT_LT(hit.descriptor_distance, 0.05);
                ASSERT_TRUE(hit.yaw_seed_rad.has_value());
                EXPECT_NEAR(*hit.yaw_seed_rad, query_yaw, degreesToRadians(4.5));
            }
        }
    }
}
}  // namespace
}  // namespace backend
