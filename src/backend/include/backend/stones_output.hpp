/**
 * @file stones_output.hpp
 * @brief 定义 dog_w1 固定六桩原生里程计位姿/速度合成、安全看门狗与诊断数据结构。
 */
#pragma once

#include <Eigen/Dense>
#include <array>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>

#include "backend/body.hpp"
#include "backend/covariance.hpp"
#include "backend/localization_state.hpp"
#include "backend/time.hpp"

namespace backend {

/// 后端先验地图配准的最新统计快照，供看门狗与诊断直读。
struct PriorRegistrationStats {
    Timestamp last_accepted_steady;
    Timestamp last_attempt_steady;
    std::uint64_t accepted_count = 0;
    std::uint64_t conflict_count = 0;
    std::uint64_t relocalization_count = 0;
    double last_rmse = 0.0;
    double last_correspondence_ratio = 0.0;
    double last_delta_translation = 0.0;
    double last_delta_rotation_rad = 0.0;
    double last_nis = 0.0;
    // 只记录已提交的跟踪修正，排除初始对齐及重定位。
    std::array<double, 3> tracking_corrections_m{};
};

/// 六桩安全看门狗的全部可调门限（均通过 YAML 覆盖）。
struct StonesWatchdogConfig {
    bool latch_on_fault = true;
    double lidar_timeout_sec = 0.35;
    double prior_registration_timeout_sec = 1.2;
    int max_consecutive_bad_lidar_frames = 3;
    std::uint32_t min_frontend_matches = 20;
    double max_step_translation_m = 0.06;
    double max_step_rotation_deg = 5.0;
    bool check_clock_age = true;
    double max_stamp_age_sec = 0.015;
    double max_stamp_future_sec = 0.002;
    double max_frozen_sec = 0.10;
    double max_prior_correction_m = 0.0;
    double max_prior_rmse_m = 0.0;
};

/// dog_w1 六桩原生里程计与诊断输出配置。
struct StonesOutputConfig {
    bool enabled = false;
    std::string odom_topic = "/dog_w1/stones_odom";
    std::string diagnostics_topic = "/dog_w1/stones_diagnostics";
    std::string reset_service = "/dog_w1/stones_reset";
    std::string frame_id = "stones_start";
    std::string child_frame_id = "base";
    double max_rate_hz = 200.0;
    Eigen::Matrix4d T_stones_map = Eigen::Matrix4d::Identity();
    StonesWatchdogConfig watchdog;
};

/// 合成后的机身 `base` 在 `stones_start` 下的位姿、机体系速度与协方差。
struct StonesBodyState {
    Eigen::Matrix4d T_stones_body = Eigen::Matrix4d::Identity();
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d linear_body = Eigen::Vector3d::Zero();
    Eigen::Vector3d angular_body = Eigen::Vector3d::Zero();
    PoseCovariance6d pose_covariance = PoseCovariance6d::Zero();
    PoseCovariance6d twist_covariance = PoseCovariance6d::Zero();
    bool within_corridor = false;
    bool within_start_box = false;
};

/// 单次高频预测送入看门狗的完整输入。
struct StonesEvaluationInput {
    LocalizationStatus status = LocalizationStatus::Initializing;
    bool pose_trusted = false;
    std::uint64_t epoch = 0;
    std::int64_t stamp_ns = 0;
    std::int64_t ros_now_ns = 0;
    std::int64_t steady_now_ns = 0;
    Eigen::Matrix4d T_map_sensor = Eigen::Matrix4d::Identity();
    Eigen::Vector3d linear_sensor = Eigen::Vector3d::Zero();
    Eigen::Vector3d angular_sensor = Eigen::Vector3d::Zero();
    PoseCovariance6d pose_covariance_map_sensor = PoseCovariance6d::Zero();
    bool pose_covariance_valid = false;
    PoseCovariance6d twist_covariance_sensor = PoseCovariance6d::Zero();
    bool twist_covariance_valid = false;
    PriorRegistrationStats prior_stats{};
};

/// 看门狗对单次预测的裁决结果。
struct StonesEvaluationDecision {
    bool should_publish = false;
    bool newly_tripped = false;
    bool fault_latched = false;
    std::string reason;
    StonesBodyState body_state;
};

/// 供诊断话题导出的看门狗与运行质量快照。
struct StonesDiagnosticsSnapshot {
    LocalizationStatus backend_status = LocalizationStatus::Initializing;
    bool stones_active = false;
    bool fault_latched = false;
    std::string fault_reason;
    std::uint64_t fault_count = 0;
    std::uint64_t published_count = 0;
    std::uint64_t epoch = 0;
    std::int64_t last_stamp_ns = 0;
    std::int64_t last_ros_now_ns = 0;
    double last_age_ms = 0.0;
    double output_hz = 0.0;
    double max_gap_ms = 0.0;
    double lidar_age_ms = -1.0;
    bool last_lidar_updated = false;
    std::uint32_t last_frontend_matches = 0;
    int bad_lidar_streak = 0;
    double prior_reg_age_ms = -1.0;
    PriorRegistrationStats prior_stats{};
    Eigen::Vector3d last_position = Eigen::Vector3d::Zero();
    Eigen::Vector3d last_rpy_deg = Eigen::Vector3d::Zero();
    Eigen::Vector3d last_linear_body = Eigen::Vector3d::Zero();
    bool within_corridor = false;
    bool within_start_box = false;
};

/// 将 map 系传感器位姿、传感器系速度与协方差合成为 stones_start 下的机身 base 状态。
/// 若输入包含非有限值或退化旋转，返回 false。
bool composeStonesBodyState(const Eigen::Matrix4d& T_stones_map, const BodyTransform& body_transform,
                            const Eigen::Matrix4d& T_map_sensor,
                            const Eigen::Vector3d& linear_sensor,
                            const Eigen::Vector3d& angular_sensor,
                            const PoseCovariance6d& pose_covariance_map_sensor,
                            bool pose_covariance_valid,
                            const PoseCovariance6d& twist_covariance_sensor,
                            bool twist_covariance_valid, StonesBodyState* out);

/// 评估给定机身位姿是否满足 lida.md §6 全程走廊与起台首次推进范围（仅用于诊断，不阻断测试）。
void evaluateStonesEnvelope(const Eigen::Vector3d& position,
                            const Eigen::Quaterniond& orientation, bool* within_corridor,
                            bool* within_start_box);

/// 六桩里程计发布前的确定性安全看门狗与 200 Hz 限频器（纯 C++，便于全覆盖单测）。
class StonesWatchdog {
public:
    /// 加载看门狗与外参配置，并设置是否启用先验地图超时监控。
    void configure(const StonesOutputConfig& config, const BodyTransform& body_transform,
                   bool prior_map_enabled);

    /// 记录一帧同步前端观测（来自 ZLIO FrontendFrame），检查连续退化/未更新。
    /// 返回是否在此刻新触发了故障锁存。
    bool observeFrontendFrame(bool lidar_updated, std::uint32_t matches, std::int64_t steady_now_ns,
                              bool has_frontend_quality = true);

    /// 在 10 Hz 维护周期检查传感器断流与先验配准超时（即使 IMU 完全断流也能及时锁存）。
    /// 返回是否新触发了故障锁存。
    bool checkTimeouts(std::int64_t steady_now_ns, LocalizationStatus status,
                       const PriorRegistrationStats& prior_stats);

    /// 对高频预测执行全套安全校验与限频，裁决是否允许发布 /dog_w1/stones_odom。
    void evaluatePrediction(const StonesEvaluationInput& input, StonesEvaluationDecision* decision);

    /// 显式解除故障锁存并清空跳变/超时基准，需由操作员调用重置服务或重启触发。
    std::string reset(LocalizationStatus current_status = LocalizationStatus::Initializing);

    /// 返回当前看门狗与运行质量诊断快照。
    StonesDiagnosticsSnapshot diagnostics(std::int64_t steady_now_ns) const;

    /// 查询当前是否处于故障锁存状态。
    bool faultLatched() const { return fault_latched_; }

    /// 查询当前锁存故障原因。
    const std::string& faultReason() const { return fault_reason_; }

private:
    bool tripFault(const std::string& reason);
    bool checkTimeoutConditions(std::int64_t steady_now_ns,
                                const PriorRegistrationStats& prior_stats,
                                std::string* reason) const;
    void recordPublishTiming(std::int64_t steady_now_ns);

    StonesOutputConfig config_;
    BodyTransform body_transform_;
    bool prior_map_enabled_ = false;

    bool armed_ = false;
    std::uint64_t armed_epoch_ = 0;
    std::int64_t armed_steady_ns_ = 0;

    bool fault_latched_ = false;
    std::string fault_reason_;
    std::uint64_t fault_count_ = 0;

    bool has_lidar_frame_ = false;
    std::int64_t last_valid_lidar_steady_ns_ = 0;
    bool last_lidar_updated_ = false;
    std::uint32_t last_frontend_matches_ = 0;
    int bad_lidar_streak_ = 0;

    bool has_last_pose_ = false;
    Eigen::Matrix4d last_accepted_pose_ = Eigen::Matrix4d::Identity();
    std::int64_t last_accepted_stamp_ns_ = 0;
    std::int64_t stamp_unchanged_since_steady_ns_ = 0;

    bool has_last_published_ = false;
    Eigen::Matrix4d last_published_pose_ = Eigen::Matrix4d::Identity();
    std::int64_t last_published_stamp_ns_ = 0;
    std::int64_t last_published_steady_ns_ = 0;
    std::uint64_t published_count_ = 0;
    std::deque<std::int64_t> recent_publish_steady_ns_;
    double max_gap_ms_ = 0.0;

    LocalizationStatus last_status_ = LocalizationStatus::Initializing;
    PriorRegistrationStats last_prior_stats_{};
    std::int64_t last_ros_now_ns_ = 0;
    double last_age_ms_ = 0.0;
    Eigen::Vector3d last_position_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d last_rpy_deg_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d last_linear_body_ = Eigen::Vector3d::Zero();
    bool last_within_corridor_ = false;
    bool last_within_start_box_ = false;
};

}  // namespace backend
