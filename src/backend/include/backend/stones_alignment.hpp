/**
 * @file stones_alignment.hpp
 * @brief 定义保持重力竖直的 4-DOF（SE(2)+Z）场地对齐求解器与六桩标称地标。
 */
#pragma once

#include <Eigen/Dense>
#include <optional>
#include <string>
#include <vector>

namespace backend {

/// 地图系到 stones_start 系的点对地标对应。
struct LandmarkPair {
    std::string name;
    Eigen::Vector3d map_point = Eigen::Vector3d::Zero();
    Eigen::Vector3d stones_point = Eigen::Vector3d::Zero();
};

/// 4-DOF（tx, ty, tz, yaw）重力保持对齐结果及残差诊断。
struct Alignment4DofResult {
    /// 从原始地图系到 stones_start 系的刚体变换 T_stones_map（roll=0, pitch=0）。
    Eigen::Matrix4d T_stones_map = Eigen::Matrix4d::Identity();
    double tx = 0.0;
    double ty = 0.0;
    double tz = 0.0;
    double yaw_rad = 0.0;
    double yaw_deg = 0.0;
    double rmse = 0.0;
    double xy_rmse = 0.0;
    double z_rmse = 0.0;
    double max_error = 0.0;
    double axis_distance_error_m = 0.0;
    double z_tilt_m = 0.0;
    std::vector<Eigen::Vector3d> residuals;
};

/// 构造严格保持重力竖直（roll=0, pitch=0）的 4-DOF 齐次变换。
Eigen::Matrix4d makeTransform4Dof(double tx, double ty, double tz, double yaw_rad);

/// 返回 lida.md §3 定义的固定六桩场地 8 处标称顶面中心（起台、1-6 号桩、终台），单位 m。
std::vector<LandmarkPair> nominalSixStonesLandmarks();

/// 由原始地图中起台顶面中心与终台顶面中心构造 4-DOF 重力保持对齐变换。
/// 起台映射至 (0, 0, platform_top_z)，+X 水平指向终台，+Z 保持原图重力竖直方向。
/// 若提供 ground_z_map，则以该地面 Z 为 z=0 基准；否则用起/终台顶面均值减 platform_top_z。
Alignment4DofResult alignTwoPoints4Dof(const Eigen::Vector3d& start_top_map,
                                       const Eigen::Vector3d& end_top_map,
                                       double platform_top_z = 0.20,
                                       std::optional<double> ground_z_map = std::nullopt,
                                       double expected_distance_m = 3.10);

/// 使用闭式 4-DOF（SE(2)+Z）Kabsch 最小二乘对多组地标点对求最优 T_stones_map。
/// 要求至少 2 组不重合水平点对，输出保证 R*e_z == e_z（零横滚、零俯仰）。
Alignment4DofResult alignLandmarks4Dof(const std::vector<LandmarkPair>& pairs);

}  // namespace backend
