/**
 * @file body.hpp
 * @brief 定义传感器与车体固定外参及双向位姿转换。
 */
#pragma once

#include <Eigen/Dense>

#include "backend/covariance.hpp"

namespace backend {

class BodyTransform {
public:
    /// 设置车体系偏移，并由度数欧拉角预计算传感器到车体旋转。
    void configure(const Eigen::Vector3d& offset, const Eigen::Vector3d& rpy_degrees);

    /// 将父坐标系中的传感器位姿转换为车体位姿。
    Eigen::Matrix4d bodyPoseFromSensorPose(const Eigen::Matrix4d& T_parent_sensor) const;
    /// 将父坐标系中的车体位姿转换为传感器位姿。
    Eigen::Matrix4d sensorPoseFromBodyPose(const Eigen::Matrix4d& T_parent_body) const;

    /// 将传感器系表达的传感器原点线速度与角速度转换为车体系表达的车体原点速度（含杆臂补偿）。
    void bodyTwistFromSensorTwist(const Eigen::Vector3d& linear_sensor,
                                  const Eigen::Vector3d& angular_sensor,
                                  Eigen::Vector3d* linear_body,
                                  Eigen::Vector3d* angular_body) const;

    /// 将传感器系 6x6 速度协方差 [v_I, w_I] 经杆臂与外参旋转传播到车体系 [v_B, w_B]。
    PoseCovariance6d bodyTwistCovarianceFromSensorTwistCovariance(
        const PoseCovariance6d& sensor_twist_covariance) const;

    /// 返回传感器原点到车体原点的车体系偏移（r_{I->B}^{(B)} = -r_{B->I}^{(B)}）。
    const Eigen::Vector3d& offset() const { return offset_; }

    /// 返回将向量从传感器系旋转到车体系的旋转矩阵 R_{B,I}。
    const Eigen::Matrix3d& bodyFromSensorRotation() const { return sensor_to_body_rotation_; }

private:
    Eigen::Vector3d offset_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d sensor_to_body_rotation_ = Eigen::Matrix3d::Identity();
};

}  // namespace backend
