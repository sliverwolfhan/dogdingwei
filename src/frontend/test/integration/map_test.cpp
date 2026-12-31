/**
 * @file map_test.cpp
 * @brief 用解析平面场景验证支撑几何、点与平面不确定性以及地图缓存。
 */
#include "zlio/map.hpp"

#include <gtest/gtest.h>

#include <cmath>

#include "covariance.hpp"
#include "likelihood.hpp"
#include "moments.hpp"
#include "zlio/observation.hpp"
#include "zlio/state.hpp"

namespace zlio {
namespace {
/// 构造具有各向同性独立噪声的均匀水平平面。
std::vector<MapPoint> horizontalPlane() {
    std::vector<MapPoint> points;
    for (int x = 1; x <= 8; ++x)
        for (int y = 1; y <= 8; ++y)
            points.push_back({Vec3(.05 * x, .05 * y, .2), Mat3::Identity() * 1e-5, {}});
    return points;
}

/// 射线径向方差与切向角度噪声遵循各自物理尺度。
TEST(PointUncertainty, RayNoiseHasRadialAndTangentialPhysicalScales) {
    const RayMeasurementCovariance noise(.02, .05);
    const Mat3 covariance = noise(Vec3(10, 0, 0));
    EXPECT_NEAR(covariance(0, 0), .02 * .02, 1e-12);
    const double tangent_sigma = 10 * std::sin(.05 * std::acos(-1.) / 180);
    EXPECT_NEAR(covariance(1, 1), tangent_sigma * tangent_sigma, 1e-12);
    EXPECT_NEAR(covariance(2, 2), covariance(1, 1), 1e-12);
}

/// 点边缘协方差仅计入一次共享位姿噪声，复制后保留有效所有权。
TEST(PointUncertainty, SharedPoseNoiseIsAddedOnceToMarginal) {
    const Vec3 point(1, 2, 3);
    const Mat6 pose_covariance = Mat6::Identity() * .03;
    MapPoint mapped{point, Mat3::Identity() * .01, MapPoseCovariance(pose_covariance)};
    const auto J = pointPoseJacobian(point);
    const Mat3 expected = mapped.independent_covariance + J * pose_covariance * J.transpose();
    EXPECT_LT((mapped.marginalCovariance() - expected).norm(), 1e-12);
    auto copy = mapped;
    mapped.shared_pose_covariance.reset();
    EXPECT_LT((copy.marginalCovariance() - expected).norm(), 1e-12);
}

/// 平面谱判据区分面状、线状与体状支撑。
TEST(PlaneGeometry, RejectsLineAndVolumetricSupport) {
    EXPECT_TRUE(planarSpectrum(Vec3(.0001, .1, .2), .01, .2, .1));
    EXPECT_FALSE(planarSpectrum(Vec3(.0001, .0002, .2), .01, .2, .1));
    EXPECT_FALSE(planarSpectrum(Vec3(.1, .15, .2), .01, .2, .1));
}

/// 重复及共线支撑在两种噪声统计路径下均不能定义平面法向。
TEST(PlaneStatistics, RepeatedAndCollinearSupportsCannotDefineANormal) {
    // 非零局部中心使重复坐标的二阶矩存在消减误差，不只检查恰好为零的散布。
    const Vec3 center(3.989, -2.02329, -1.85588);
    const Vec3 origin(3.96875, -2.03125, -1.84375);
    const Mat3 rotation = Eigen::AngleAxisd(.7, Vec3(1, 2, 3).normalized()).toRotationMatrix();
    constexpr int kRepetitions = 20;
    constexpr int kHalfLineSize = 3;
    constexpr double kPointVariance = 1e-5;
    for (double spread : {0., 1e-9, .01}) {
        SCOPED_TRACE(spread);
        plane::MomentStatistics moments;
        for (int repeat = 0; repeat < kRepetitions; ++repeat)
            for (int index = -kHalfLineSize; index <= kHalfLineSize; ++index) {
                const MapPoint point{center + rotation * Vec3(spread * index, 0, 0),
                                     Mat3::Identity() * kPointVariance,
                                     {}};
                moments.add(point, origin);
            }
        EXPECT_FALSE(moments.fit(origin).valid);
        const Mat3 sensor_sum =
            Mat3::Identity() * (kRepetitions * (2 * kHalfLineSize + 1)) * kPointVariance;
        EXPECT_FALSE(moments.fit(origin, .01, &sensor_sum).valid);
    }
}

/// 不同尺度的旋转平面保留解析法向、中心与点面预测方差。
TEST(PlaneStatistics, ResolvedPlanarSupportPreservesAnalyticPredictionVariance) {
    const Vec3 center(.25, -.5, 2);
    const Mat3 rotation = Eigen::AngleAxisd(.7, Vec3(1, 2, 3).normalized()).toRotationMatrix();
    constexpr double kPointVariance = 1e-6;
    // 5×5 对称格的两条切向散布均为 2*spacing²，解析预测方差不依赖平面朝向。
    for (double spacing : {1e-5, .001, .1}) {
        SCOPED_TRACE(spacing);
        plane::MomentStatistics moments;
        for (int x = -2; x <= 2; ++x)
            for (int y = -2; y <= 2; ++y)
                moments.add(MapPoint{center + rotation * Vec3(spacing * x, spacing * y, 0),
                                     Mat3::Identity() * kPointVariance,
                                     {}},
                            center);
        const auto fitted = moments.fit(center);
        ASSERT_TRUE(fitted.valid);
        EXPECT_NEAR(std::abs(fitted.normal.dot(rotation.col(2))), 1, 1e-12);
        EXPECT_LT((fitted.center - center).norm(), 1e-12);
        Vec3 jacobian;
        const Vec3 query = center + rotation * Vec3(3 * spacing, spacing, 0);
        const double expected = kPointVariance / 25 * (1 + (3 * 3 + 1) / 2.);
        EXPECT_NEAR(fitted.variance(query, jacobian), expected, expected * 1e-8);
    }
}

/// 地图匹配恢复平面几何，缓存不得跨清空操作或不同地图实例复用。
TEST(VoxelMap, MatchesPlaneAndInvalidatesCacheAcrossClearAndOtherMaps) {
    VoxelMap map;
    VoxelMap::QueryCache cache;
    EXPECT_FALSE(map.match(Vec3(.2, .2, .21), Mat3::Identity() * .001, &cache));
    map.insert(horizontalPlane());
    const auto match = map.match(Vec3(.2, .2, .21), Mat3::Identity() * .001, &cache);
    ASSERT_TRUE(match);
    EXPECT_NEAR(std::abs(match->normal.z()), 1, 1e-10);
    EXPECT_NEAR(std::abs(match->residual), .01, 1e-10);
    const auto moved = map.match(Vec3(.2, .2, .22), Mat3::Identity() * .001, &cache);
    ASSERT_TRUE(moved);
    EXPECT_NEAR(std::abs(moved->residual), .02, 1e-10);
    VoxelMap other;
    EXPECT_FALSE(other.match(Vec3(.2, .2, .21), Mat3::Zero(), &cache));
    map.clear();
    EXPECT_EQ(map.size(), 0U);
    EXPECT_FALSE(map.match(Vec3(.2, .2, .21), Mat3::Identity() * .001, &cache));
    map.insert(horizontalPlane());
    EXPECT_TRUE(map.match(Vec3(.2, .2, .21), Mat3::Identity() * .001, &cache));
}

/// 偏心且近共线支持在拟合平面协方差时不得输出负定矩阵，确保共享平面似然正定且真正负定协方差仍被拒绝。
TEST(PlaneStatistics, OffCenterNearDegenerateSupportNeverYieldsIndefiniteNoise) {
    const Vec3 origin(0., 0., 0.);
    const Vec3 mean(0.24, -0.22, 0.21);
    const Mat3 rotation = Eigen::AngleAxisd(0.6, Vec3(1, -2, 3).normalized()).toRotationMatrix();
    const Mat3 large_cov = Mat3::Identity() * 0.05;
    for (double width : {1e-7, 1e-6, 1e-5, 1e-4, 1e-2}) {
        SCOPED_TRACE(width);
        plane::MomentStatistics moments;
        for (int i = -3; i <= 3; ++i) {
            const double y = (i % 2 == 0 ? 1. : -1.) * width;
            const MapPoint pt{mean + rotation * Vec3(0.04 * i, y, 0.), large_cov, {}};
            moments.add(pt, origin);
        }
        const auto fitted = moments.fit(origin);
        if (fitted.valid) {
            const Mat3 cov = expandPlaneNoise(fitted.noise);
            Eigen::SelfAdjointEigenSolver<Mat3> eig(cov);
            ASSERT_EQ(eig.info(), Eigen::Success);
            const double tol =
                128 * std::numeric_limits<double>::epsilon() * std::max(eig.eigenvalues()[2], 1e-30);
            EXPECT_GE(eig.eigenvalues()[0], -tol);
            const Mat3 S = Vec3(0.1, 40., 16000.).asDiagonal();
            EXPECT_NO_THROW((MappedPlaneFactor(S, Vec3::Zero(), cov)));
        }
    }
    // 真正负定的平面协方差仍必须触发共享平面似然异常，不能静默掩盖。
    Mat3 indefinite = Mat3::Identity() * 1e-3;
    indefinite(0, 0) = -1e-2;
    const Mat3 S = Vec3(1000., 100., 10.).asDiagonal();
    EXPECT_THROW((MappedPlaneFactor(S, Vec3::Zero(), indefinite)), std::runtime_error);
}

/// 细长一维条带支撑（切向特征值比 < 1%）不得被当作二维平面拟合。
TEST(PlaneStatistics, RejectsOneDimensionalStripSupport) {
    const Vec3 origin(0., 0., 0.);
    plane::MomentStatistics moments;
    for (int i = -5; i <= 5; ++i)
        for (int j : {-1, 1})
            moments.add(MapPoint{Vec3(0.03 * i, 0.001 * j, 0.2), Mat3::Identity() * 1e-5, {}},
                        origin);
    EXPECT_FALSE(moments.fit(origin).valid);
}

/// 定向平面仅接受正面有效入射角关联，拒绝薄墙背面误匹配和极端掠射角，并过滤超小角线性化法向方差。
TEST(VoxelMap, RejectsBackFaceGrazingAndHighTiltPlanes) {
    // 1. 正常正面定向水平面（由 +Z 侧观测）
    std::vector<MapPoint> front_plane;
    for (int x = 1; x <= 8; ++x)
        for (int y = 1; y <= 8; ++y)
            front_plane.push_back(
                {Vec3(.05 * x, .05 * y, .2), Mat3::Identity() * 1e-5, {}, Vec3::UnitZ()});
    VoxelMap map;
    map.insert(front_plane);

    const Vec3 query(.2, .2, .205);
    const Mat3 qcov = Mat3::Identity() * 1e-3;
    const Vec3 front_sensor(.2, .2, 1.2);     // +Z 正面垂直入射
    const Vec3 back_sensor(.2, .2, -0.8);     // -Z 薄墙背面
    const Vec3 grazing_sensor(5.2, .2, .25);  // 与平面夹角 < 1° 极端掠射

    const auto front_match = map.match(query, qcov, nullptr, &front_sensor);
    ASSERT_TRUE(front_match);
    EXPECT_GT(front_match->normal.z(), 0.99);
    EXPECT_FALSE(map.match(query, qcov, nullptr, &back_sensor));
    EXPECT_FALSE(map.match(query, qcov, nullptr, &grazing_sensor));

    // 2. 法向倾角方差超出小角线性化上限（> 0.02 rad^2）的窄条高噪支撑必须被地图拒绝。
    std::vector<MapPoint> high_tilt;
    for (int x = 0; x < 4; ++x)
        for (int y = 0; y < 4; ++y)
            high_tilt.push_back(
                {Vec3(.2 + .005 * x, .2 + .005 * y, .2), Mat3::Identity() * 0.05, {}});
    VoxelMap noisy_map;
    noisy_map.insert(high_tilt);
    EXPECT_FALSE(noisy_map.match(Vec3(.21, .21, .205), Mat3::Identity() * 0.05));

    // 3. 一个体素内两层相差 6 cm 的同向水平面，中间不存在可匹配的台面。
    auto mixed = front_plane;
    for (auto point : front_plane) {
        point.point.z() += .06;
        mixed.push_back(point);
    }
    VoxelMap layered;
    layered.insert(mixed);
    EXPECT_FALSE(layered.match(Vec3(.2, .2, .23), qcov, nullptr, &front_sensor));
}

/// 斜入射激光观测的法向信息权重不得因切向角方差远小于径向测距方差而超越正入射权重。
TEST(PlaneLinearizer, ObliqueIncidenceDoesNotExceedHeadOnInformation) {
    VoxelMap map;
    std::vector<MapPoint> wall;
    for (int y = -4; y <= 4; ++y)
        for (int z = -4; z <= 4; ++z)
            wall.push_back({Vec3(2.0, 0.05 * y, 0.05 * z),
                            Mat3::Identity() * 1e-6,
                            {},
                            -Vec3::UnitX()});
    map.insert(wall);

    const RayMeasurementCovariance noise(.02, .05);
    PlaneLinearizer linearizer(1);
    const Mat15 prior_cov = Mat15::Identity() * 1e-2;

    // 正入射：传感器在 (0, 0, 0)，打到 (2, 0, 0)，距离 r = 2m
    State head_on;
    head_on.pose.position = Vec3(0., 0., 0.);
    const Vec3 head_on_pt(2.0, 0., 0.);
    const std::vector<Observation> head_on_obs{{head_on_pt, noise(head_on_pt), 0, 1}};
    linearizer.beginUpdate(1);
    const auto lin_head = linearizer.linearize(head_on_obs, map, head_on, prior_cov);
    ASSERT_EQ(lin_head.count, 1u);

    // 斜入射：传感器在 (1.5, -1.9365, 0)，打到 (2, 0, 0)，距离仍为 r = 2m，cos(theta) = 0.25
    State oblique;
    oblique.pose.position = Vec3(1.5, -std::sqrt(4.0 - 0.25), 0.);
    const Vec3 oblique_pt = Vec3(2.0, 0., 0.) - oblique.pose.position;
    const std::vector<Observation> oblique_obs{{oblique_pt, noise(oblique_pt), 0, 2}};
    linearizer.beginUpdate(1);
    const auto lin_oblique = linearizer.linearize(oblique_obs, map, oblique, prior_cov);
    ASSERT_EQ(lin_oblique.count, 1u);

    EXPECT_LE(lin_oblique.information(0, 0), lin_head.information(0, 0) * 1.01);
}

/// 同体素内正反点数均衡的薄墙初始建图与先正面（Active/Frozen）后背面的顺序观测均应分离双面且各自精确匹配。
TEST(VoxelMap, ThinWallSeparatesBothFacesAcrossBalancedBootstrapAndSequentialActiveOrFrozen) {
    auto makeFace = [](double y, const Vec3& view, int grid) {
        std::vector<MapPoint> pts;
        pts.reserve(static_cast<std::size_t>(grid * grid));
        for (int ix = 0; ix < grid; ++ix)
            for (int iz = 0; iz < grid; ++iz)
                pts.push_back({Vec3(0.05 + 0.04 * ix, y, 0.05 + 0.04 * iz),
                               Mat3::Identity() * 1e-6,
                               {},
                               view});
        return pts;
    };

    const Mat3 qcov = Mat3::Identity() * 1e-4;
    const Vec3 query_neg(0.20, 0.22, 0.20);
    const Vec3 query_pos(0.20, 0.27, 0.20);
    const Vec3 sensor_neg(0.20, -1.0, 0.20);
    const Vec3 sensor_pos(0.20, 1.5, 0.20);

    // 1. 正反点数完全均衡的初始批入图（view_sum_ == 0）：必须分离两面，不得退化为无定向平均面。
    {
        auto mixed = makeFace(0.22, -Vec3::UnitY(), 5);
        auto back = makeFace(0.27, Vec3::UnitY(), 5);
        mixed.insert(mixed.end(), back.begin(), back.end());
        VoxelMap map;
        map.insert(mixed);

        const auto m_neg = map.match(query_neg, qcov, nullptr, &sensor_neg);
        const auto m_pos = map.match(query_pos, qcov, nullptr, &sensor_pos);
        ASSERT_TRUE(m_neg);
        ASSERT_TRUE(m_pos);
        EXPECT_LT(m_neg->normal.y(), -0.99);
        EXPECT_GT(m_pos->normal.y(), 0.99);
        EXPECT_NEAR(m_neg->residual, 0.0, 1e-3);
        EXPECT_NEAR(m_pos->residual, 0.0, 1e-3);
        // 背面点不得与正面传感器匹配
        EXPECT_FALSE(map.match(query_pos, Mat3::Identity() * 1e-6, nullptr, &sensor_neg));
        EXPECT_FALSE(map.match(query_neg, Mat3::Identity() * 1e-6, nullptr, &sensor_pos));
    }

    // 2. 顺序建图：先在正面形成 Active 叶节点，随后绕到背面继续入图；两面均应准确存在。
    {
        VoxelMap map;
        map.insert(makeFace(0.22, -Vec3::UnitY(), 5));
        map.insert(makeFace(0.27, Vec3::UnitY(), 5));

        const auto m_neg = map.match(query_neg, qcov, nullptr, &sensor_neg);
        const auto m_pos = map.match(query_pos, qcov, nullptr, &sensor_pos);
        ASSERT_TRUE(m_neg);
        ASSERT_TRUE(m_pos);
        EXPECT_LT(m_neg->normal.y(), -0.99);
        EXPECT_GT(m_pos->normal.y(), 0.99);
        EXPECT_NEAR(m_neg->residual, 0.0, 1e-3);
        EXPECT_NEAR(m_pos->residual, 0.0, 1e-3);
    }

    // 3. 顺序建图：正面超过 1000 点进入 Frozen 叶节点后，绕到背面入图仍应成功建立背面平面且保留冻结正面。
    {
        VoxelMap map;
        auto front = makeFace(0.22, -Vec3::UnitY(), 5);  // 25 pts
        std::vector<MapPoint> dense_front;
        dense_front.reserve(1050);
        for (int repeat = 0; repeat < 42; ++repeat)
            dense_front.insert(dense_front.end(), front.begin(), front.end());
        map.insert(dense_front);  // >1000 -> Frozen
        map.insert(makeFace(0.27, Vec3::UnitY(), 5));

        const auto m_neg = map.match(query_neg, qcov, nullptr, &sensor_neg);
        const auto m_pos = map.match(query_pos, qcov, nullptr, &sensor_pos);
        ASSERT_TRUE(m_neg);
        ASSERT_TRUE(m_pos);
        EXPECT_LT(m_neg->normal.y(), -0.99);
        EXPECT_GT(m_pos->normal.y(), 0.99);
        EXPECT_NEAR(m_neg->residual, 0.0, 1e-3);
        EXPECT_NEAR(m_pos->residual, 0.0, 1e-3);
    }
}
}  // namespace
}  // namespace zlio
