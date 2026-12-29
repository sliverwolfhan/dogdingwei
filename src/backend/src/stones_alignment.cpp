/**
 * @file stones_alignment.cpp
 * @brief 实现严格保持重力竖直的 4-DOF（SE(2)+Z）起台/多地标对齐求解。
 */
#include "backend/stones_alignment.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "backend/math.hpp"

namespace backend {

/// 构造仅含偏航旋转与三维平移的 4-DOF 齐次变换，确保 Z 轴严格不变。
Eigen::Matrix4d makeTransform4Dof(const double tx, const double ty, const double tz,
                                  const double yaw_rad) {
    if (!std::isfinite(tx) || !std::isfinite(ty) || !std::isfinite(tz) || !std::isfinite(yaw_rad)) {
        throw std::invalid_argument("4-DOF transform parameters must be finite");
    }
    return yawGuess(yaw_rad, Eigen::Vector3d(tx, ty, tz));
}

/// 返回 lida.md §3 规定的固定六桩布局 8 个顶面中心坐标（单位 m）。
std::vector<LandmarkPair> nominalSixStonesLandmarks() {
    return {
        {"start_platform", Eigen::Vector3d::Zero(), Eigen::Vector3d(0.00, 0.00, 0.20)},
        {"stone_1_left", Eigen::Vector3d::Zero(), Eigen::Vector3d(0.60, 0.20, 0.20)},
        {"stone_2_right", Eigen::Vector3d::Zero(), Eigen::Vector3d(0.90, -0.20, 0.20)},
        {"stone_3_left", Eigen::Vector3d::Zero(), Eigen::Vector3d(1.20, 0.20, 0.20)},
        {"stone_4_right", Eigen::Vector3d::Zero(), Eigen::Vector3d(1.50, -0.20, 0.20)},
        {"stone_5_left", Eigen::Vector3d::Zero(), Eigen::Vector3d(1.80, 0.20, 0.20)},
        {"stone_6_right", Eigen::Vector3d::Zero(), Eigen::Vector3d(2.10, -0.20, 0.20)},
        {"end_platform", Eigen::Vector3d::Zero(), Eigen::Vector3d(2.70, 0.00, 0.20)},
    };
}

/// 由起台中心与终台中心计算 4-DOF 重力保持对齐变换，并汇报水平基线与 Z 倾角残差。
Alignment4DofResult alignTwoPoints4Dof(const Eigen::Vector3d& start_top_map,
                                       const Eigen::Vector3d& end_top_map,
                                       const double platform_top_z,
                                       const std::optional<double> ground_z_map,
                                       const double expected_distance_m) {
    if (!start_top_map.allFinite() || !end_top_map.allFinite() || !std::isfinite(platform_top_z) ||
        (ground_z_map.has_value() && !std::isfinite(*ground_z_map))) {
        throw std::invalid_argument("two-point alignment inputs must be finite");
    }
    const Eigen::Vector2d delta_xy = end_top_map.head<2>() - start_top_map.head<2>();
    const double horizontal_dist = delta_xy.norm();
    if (horizontal_dist < 1.0e-6) {
        throw std::invalid_argument(
            "start and end platform centers are horizontally coincident; cannot determine yaw");
    }

    // 原始地图中起台指向终台的水平方位角为 psi，则将地图转至 stones_start (+X 对齐终台) 的偏航为 -psi。
    const double psi = std::atan2(delta_xy.y(), delta_xy.x());
    const double yaw_rad = normalizeAngle(-psi);
    const Eigen::Matrix3d R_sm =
        yawGuess(yaw_rad, Eigen::Vector3d::Zero()).block<3, 3>(0, 0);

    const Eigen::Vector3d start_rot = R_sm * start_top_map;
    const double tx = -start_rot.x();
    const double ty = -start_rot.y();
    // 优先采用显式实测地面 Z；否则使用起台顶面参考高度（或起/终台均值）确保地面投影 Z=0。
    const double tz = ground_z_map.has_value()
                          ? (-*ground_z_map)
                          : (platform_top_z - 0.5 * (start_top_map.z() + end_top_map.z()));

    Alignment4DofResult result;
    result.tx = tx;
    result.ty = ty;
    result.tz = tz;
    result.yaw_rad = yaw_rad;
    result.yaw_deg = radiansToDegrees(yaw_rad);
    result.T_stones_map = makeTransform4Dof(tx, ty, tz, yaw_rad);
    result.axis_distance_error_m = horizontal_dist - expected_distance_m;
    result.z_tilt_m = end_top_map.z() - start_top_map.z();

    const Eigen::Vector3d start_mapped =
        R_sm * start_top_map + Eigen::Vector3d(tx, ty, tz);
    const Eigen::Vector3d end_mapped =
        R_sm * end_top_map + Eigen::Vector3d(tx, ty, tz);
    const Eigen::Vector3d res_start = start_mapped - Eigen::Vector3d(0.0, 0.0, platform_top_z);
    const Eigen::Vector3d res_end =
        end_mapped - Eigen::Vector3d(expected_distance_m, 0.0, platform_top_z);
    result.residuals = {res_start, res_end};

    const double sum_sq = res_start.squaredNorm() + res_end.squaredNorm();
    const double xy_sq = res_start.head<2>().squaredNorm() + res_end.head<2>().squaredNorm();
    const double z_sq = res_start.z() * res_start.z() + res_end.z() * res_end.z();
    result.rmse = std::sqrt(sum_sq / 2.0);
    result.xy_rmse = std::sqrt(xy_sq / 2.0);
    result.z_rmse = std::sqrt(z_sq / 2.0);
    result.max_error = std::max(res_start.norm(), res_end.norm());
    return result;
}

/// 闭式求解 4-DOF（SE(2)+Z）最小二乘对齐变换 T_stones_map。
Alignment4DofResult alignLandmarks4Dof(const std::vector<LandmarkPair>& pairs) {
    if (pairs.size() < 2U) {
        throw std::invalid_argument("4-DOF landmark alignment requires at least 2 point pairs");
    }

    Eigen::Vector3d mean_p = Eigen::Vector3d::Zero();
    Eigen::Vector3d mean_q = Eigen::Vector3d::Zero();
    for (const auto& pair : pairs) {
        if (!pair.map_point.allFinite() || !pair.stones_point.allFinite()) {
            throw std::invalid_argument("landmark coordinates must be finite");
        }
        mean_p += pair.map_point;
        mean_q += pair.stones_point;
    }
    const double inv_n = 1.0 / static_cast<double>(pairs.size());
    mean_p *= inv_n;
    mean_q *= inv_n;

    double cross_cos = 0.0;
    double cross_sin = 0.0;
    double spread_p = 0.0;
    double spread_q = 0.0;
    for (const auto& pair : pairs) {
        const Eigen::Vector2d dp = pair.map_point.head<2>() - mean_p.head<2>();
        const Eigen::Vector2d dq = pair.stones_point.head<2>() - mean_q.head<2>();
        spread_p += dp.squaredNorm();
        spread_q += dq.squaredNorm();
        cross_cos += dp.x() * dq.x() + dp.y() * dq.y();
        cross_sin += dp.x() * dq.y() - dp.y() * dq.x();
    }
    if (spread_p < 1.0e-10 || spread_q < 1.0e-10 || std::hypot(cross_cos, cross_sin) < 1.0e-10) {
        throw std::invalid_argument(
            "degenerate horizontal landmark geometry; cannot solve unique yaw");
    }

    const double yaw_rad = normalizeAngle(std::atan2(cross_sin, cross_cos));
    const Eigen::Matrix3d R_sm =
        yawGuess(yaw_rad, Eigen::Vector3d::Zero()).block<3, 3>(0, 0);
    const Eigen::Vector3d t = mean_q - R_sm * mean_p;

    Alignment4DofResult result;
    result.tx = t.x();
    result.ty = t.y();
    result.tz = t.z();
    result.yaw_rad = yaw_rad;
    result.yaw_deg = radiansToDegrees(yaw_rad);
    result.T_stones_map = makeTransform4Dof(t.x(), t.y(), t.z(), yaw_rad);
    result.residuals.reserve(pairs.size());

    double sum_sq = 0.0;
    double xy_sq = 0.0;
    double z_sq = 0.0;
    double max_err = 0.0;
    for (const auto& pair : pairs) {
        const Eigen::Vector3d mapped = R_sm * pair.map_point + t;
        const Eigen::Vector3d res = mapped - pair.stones_point;
        result.residuals.push_back(res);
        sum_sq += res.squaredNorm();
        xy_sq += res.head<2>().squaredNorm();
        z_sq += res.z() * res.z();
        max_err = std::max(max_err, res.norm());
    }
    result.rmse = std::sqrt(sum_sq * inv_n);
    result.xy_rmse = std::sqrt(xy_sq * inv_n);
    result.z_rmse = std::sqrt(z_sq * inv_n);
    result.max_error = max_err;
    return result;
}

}  // namespace backend
