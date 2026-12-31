/**
 * @file stones_output.cpp
 * @brief 实现 dog_w1 六桩机身位姿/速度/协方差合成与确定性安全看门狗。
 */
#include "backend/stones_output.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "backend/math.hpp"

namespace backend {
namespace {

constexpr double kNsToSec = 1.0e-9;
constexpr double kNsToMs = 1.0e-6;
constexpr std::size_t kMaxRateWindowSamples = 120;

}  // namespace

/// 按 lida.md §6 判定机身是否落在走廊与首次推进起台盒内（仅做诊断标记）。
void evaluateStonesEnvelope(const Eigen::Vector3d& position,
                            const Eigen::Quaterniond& orientation, bool* within_corridor,
                            bool* within_start_box) {
    const bool corridor = std::abs(position.y()) <= 0.25 && position.z() >= 0.28 &&
                          position.z() <= 0.75;
    const Eigen::Vector3d forward = orientation.toRotationMatrix() * Eigen::Vector3d::UnitX();
    const bool start_box = corridor && std::abs(position.x()) <= 0.08 &&
                           std::abs(position.y()) <= 0.09 && forward.x() >= 0.90 &&
                           std::abs(forward.y()) <= 0.18;
    if (within_corridor != nullptr) {
        *within_corridor = corridor;
    }
    if (within_start_box != nullptr) {
        *within_start_box = start_box;
    }
}

/// 合成 stones_start 下 base 位姿、机体系三轴线/角速度及传播后的位姿/速度协方差。
bool composeStonesBodyState(const Eigen::Matrix4d& T_stones_map, const BodyTransform& body_transform,
                            const Eigen::Matrix4d& T_map_sensor,
                            const Eigen::Vector3d& linear_sensor,
                            const Eigen::Vector3d& angular_sensor,
                            const PoseCovariance6d& pose_covariance_map_sensor,
                            const bool pose_covariance_valid,
                            const PoseCovariance6d& twist_covariance_sensor,
                            const bool twist_covariance_valid, StonesBodyState* out) {
    if (out == nullptr || !T_stones_map.allFinite() || !T_map_sensor.allFinite() ||
        !linear_sensor.allFinite() || !angular_sensor.allFinite()) {
        return false;
    }

    const Eigen::Matrix4d T_map_body = body_transform.bodyPoseFromSensorPose(T_map_sensor);
    const Eigen::Matrix4d T_stones_body = T_stones_map * T_map_body;
    if (!T_stones_body.allFinite()) {
        return false;
    }

    const Eigen::Matrix3d R_stones_body = T_stones_body.block<3, 3>(0, 0);
    Eigen::Quaterniond q_stones_body(R_stones_body);
    if (!q_stones_body.coeffs().allFinite() || q_stones_body.norm() < 1.0e-6) {
        return false;
    }
    q_stones_body.normalize();

    Eigen::Vector3d linear_body = Eigen::Vector3d::Zero();
    Eigen::Vector3d angular_body = Eigen::Vector3d::Zero();
    body_transform.bodyTwistFromSensorTwist(linear_sensor, angular_sensor, &linear_body,
                                            &angular_body);
    if (!linear_body.allFinite() || !angular_body.allFinite()) {
        return false;
    }

    // 位姿协方差：先从 map 系传感器原点按杆臂传播到 map 系机身原点，再旋转至 stones_start。
    PoseCovariance6d cov_map_sensor = pose_covariance_valid ? pose_covariance_map_sensor
                                                            : fallbackFrontendPoseCovariance();
    if (!cov_map_sensor.allFinite()) {
        cov_map_sensor = fallbackFrontendPoseCovariance();
    }
    const Eigen::Vector3d lever_map =
        T_map_body.block<3, 1>(0, 3) - T_map_sensor.block<3, 1>(0, 3);
    const PoseCovariance6d cov_map_body = propagateLeverArmCovariance(cov_map_sensor, lever_map);
    const Eigen::Matrix3d R_stones_map = T_stones_map.block<3, 3>(0, 0);
    PoseCovariance6d cov_stones_body = rotatePoseCovariance(cov_map_body, R_stones_map);
    cov_stones_body = 0.5 * (cov_stones_body + cov_stones_body.transpose());

    PoseCovariance6d cov_twist_body = PoseCovariance6d::Zero();
    if (twist_covariance_valid && twist_covariance_sensor.allFinite()) {
        cov_twist_body =
            body_transform.bodyTwistCovarianceFromSensorTwistCovariance(twist_covariance_sensor);
    } else {
        cov_twist_body.diagonal().head<3>().setConstant(0.02 * 0.02);
        cov_twist_body.diagonal().tail<3>().setConstant(0.05 * 0.05);
    }

    out->T_stones_body = T_stones_body;
    out->position = T_stones_body.block<3, 1>(0, 3);
    out->orientation = q_stones_body;
    out->linear_body = linear_body;
    out->angular_body = angular_body;
    out->pose_covariance = cov_stones_body;
    out->twist_covariance = cov_twist_body;
    evaluateStonesEnvelope(out->position, out->orientation, &out->within_corridor,
                           &out->within_start_box);
    return true;
}

/// 初始化看门狗配置并清空所有运行状态。
void StonesWatchdog::configure(const StonesOutputConfig& config,
                               const BodyTransform& body_transform, const bool prior_map_enabled) {
    config_ = config;
    body_transform_ = body_transform;
    prior_map_enabled_ = prior_map_enabled;
    reset();
    fault_count_ = 0;
}

/// 触发故障并在启用锁存时保持停发直至显式重置。
bool StonesWatchdog::tripFault(const std::string& reason) {
    if (fault_latched_) {
        return false;
    }
    fault_reason_ = reason;
    ++fault_count_;
    if (config_.watchdog.latch_on_fault) {
        fault_latched_ = true;
    }
    return true;
}

/// 记录同步 LiDAR 帧健康度，容忍 1~2 帧瞬时遮挡，连续超限时立即锁存。
bool StonesWatchdog::observeFrontendFrame(const bool lidar_updated, const std::uint32_t matches,
                                          const std::int64_t steady_now_ns,
                                          const bool has_frontend_quality) {
    last_lidar_updated_ = lidar_updated;
    last_frontend_matches_ = matches;

    const bool quality_ok =
        !has_frontend_quality ||
        (lidar_updated && (config_.watchdog.min_frontend_matches == 0U ||
                           matches >= config_.watchdog.min_frontend_matches));
    if (quality_ok) {
        has_lidar_frame_ = true;
        last_valid_lidar_steady_ns_ = steady_now_ns;
        bad_lidar_streak_ = 0;
        return false;
    }

    ++bad_lidar_streak_;
    if (!armed_) {
        // 初始化阶段允许等待首帧有效点云，不提前误锁存。
        return false;
    }
    const int limit = config_.watchdog.max_consecutive_bad_lidar_frames;
    if (limit > 0 && bad_lidar_streak_ >= limit) {
        std::ostringstream oss;
        oss << "frontend lidar degraded for " << bad_lidar_streak_
            << " consecutive frames (lidar_updated=" << (lidar_updated ? "true" : "false")
            << ", matches=" << matches << " < " << config_.watchdog.min_frontend_matches << ")";
        return tripFault(oss.str());
    }
    return false;
}

/// 校验 LiDAR 断流超时与先验地图配准超时。
bool StonesWatchdog::checkTimeoutConditions(const std::int64_t steady_now_ns,
                                            const PriorRegistrationStats& prior_stats,
                                            std::string* reason) const {
    if (!armed_) {
        return false;
    }
    if (config_.watchdog.lidar_timeout_sec > 0.0) {
        const std::int64_t ref_lidar_ns =
            has_lidar_frame_ ? std::max(armed_steady_ns_, last_valid_lidar_steady_ns_)
                             : armed_steady_ns_;
        const double lidar_silence_sec = static_cast<double>(steady_now_ns - ref_lidar_ns) * kNsToSec;
        if (lidar_silence_sec > config_.watchdog.lidar_timeout_sec) {
            if (reason != nullptr) {
                std::ostringstream oss;
                oss << "lidar stream timeout (" << lidar_silence_sec << " s > "
                    << config_.watchdog.lidar_timeout_sec << " s)";
                *reason = oss.str();
            }
            return true;
        }
    }

    if (prior_map_enabled_ && !prior_stats.last_accepted_steady.isZero()) {
        const auto& corrections = prior_stats.tracking_corrections_m;
        const double limit = config_.watchdog.max_prior_correction_m;
        const double rmse_limit = config_.watchdog.max_prior_rmse_m;
        // 在后端提交时滚动窗口，避免高频 IMU 预测重复计数同一帧。
        const bool unstable = limit > 0.0 &&
            (!std::isfinite(corrections[0]) || corrections[0] > limit ||
             *std::min_element(corrections.begin(), corrections.end()) > 0.5 * limit);
        const bool poor_fit = rmse_limit > 0.0 &&
            (!std::isfinite(prior_stats.last_rmse) || prior_stats.last_rmse > rmse_limit);
        if (unstable || poor_fit) {
            if (reason != nullptr) {
                std::ostringstream oss;
                oss << "prior scan-to-map quality fault (rmse=" << prior_stats.last_rmse
                    << " m, recent corrections=" << corrections[0] << ", " << corrections[1]
                    << ", " << corrections[2] << " m)";
                *reason = oss.str();
            }
            return true;
        }
    }

    if (prior_map_enabled_ && config_.watchdog.prior_registration_timeout_sec > 0.0) {
        const std::int64_t prior_ref_ns = prior_stats.last_accepted_steady.isZero()
                                              ? armed_steady_ns_
                                              : std::max(armed_steady_ns_,
                                                         prior_stats.last_accepted_steady.nanoseconds());
        const double prior_silence_sec = static_cast<double>(steady_now_ns - prior_ref_ns) * kNsToSec;
        if (prior_silence_sec > config_.watchdog.prior_registration_timeout_sec) {
            if (reason != nullptr) {
                std::ostringstream oss;
                oss << "prior scan-to-map timeout (" << prior_silence_sec << " s > "
                    << config_.watchdog.prior_registration_timeout_sec << " s)";
                *reason = oss.str();
            }
            return true;
        }
    }
    return false;
}

/// 在维护周期检查状态机异常及断流/先验配准超时。
bool StonesWatchdog::checkTimeouts(const std::int64_t steady_now_ns,
                                   const LocalizationStatus status,
                                   const PriorRegistrationStats& prior_stats) {
    last_status_ = status;
    last_prior_stats_ = prior_stats;
    if (fault_latched_) {
        return false;
    }
    if (status == LocalizationStatus::Suspect || status == LocalizationStatus::Lost) {
        if (armed_) {
            return tripFault(std::string("backend localization entered ") +
                             LocalizationStateMachine::statusName(status));
        }
        return false;
    }
    std::string timeout_reason;
    if (checkTimeoutConditions(steady_now_ns, prior_stats, &timeout_reason)) {
        return tripFault(timeout_reason);
    }
    return false;
}

/// 记录发布单调时间以统计有效输出频率与最大间隔。
void StonesWatchdog::recordPublishTiming(const std::int64_t steady_now_ns) {
    if (has_last_published_ && steady_now_ns > last_published_steady_ns_) {
        const double gap_ms =
            static_cast<double>(steady_now_ns - last_published_steady_ns_) * kNsToMs;
        max_gap_ms_ = std::max(max_gap_ms_, gap_ms);
    }
    has_last_published_ = true;
    last_published_steady_ns_ = steady_now_ns;
    ++published_count_;
    recent_publish_steady_ns_.push_back(steady_now_ns);
    while (recent_publish_steady_ns_.size() > kMaxRateWindowSamples) {
        recent_publish_steady_ns_.pop_front();
    }
}

/// 执行全部安全门禁检查、步间跳变检测与限频裁决。
void StonesWatchdog::evaluatePrediction(const StonesEvaluationInput& input,
                                        StonesEvaluationDecision* decision) {
    if (decision == nullptr) {
        return;
    }
    *decision = StonesEvaluationDecision{};
    last_status_ = input.status;
    last_prior_stats_ = input.prior_stats;
    last_ros_now_ns_ = input.ros_now_ns;

    if (fault_latched_) {
        decision->fault_latched = true;
        decision->reason = fault_reason_;
        return;
    }

    // 1. 定位状态门禁：Initializing 及未武装前的任何非可信状态（如启动期前置换代）仅阻断发布、
    //    不提前误锁存；已武装后一旦进入 Suspect/Lost 立即停发并锁存。
    if (input.status == LocalizationStatus::Initializing) {
        decision->reason = "initializing";
        return;
    }
    if (!input.pose_trusted || input.status == LocalizationStatus::Suspect ||
        input.status == LocalizationStatus::Lost) {
        if (!armed_) {
            decision->reason = std::string("unarmed_status_untrusted: ") +
                               LocalizationStateMachine::statusName(input.status);
            return;
        }
        decision->newly_tripped =
            tripFault(std::string("backend status untrusted: ") +
                      LocalizationStateMachine::statusName(input.status));
        decision->fault_latched = fault_latched_;
        decision->reason = fault_reason_;
        return;
    }

    // 2. 首次进入可信状态时武装看门狗；已武装后若发生非预期 epoch 切换（中途重置），立即拦截锁存。
    if (!armed_) {
        const double limit = config_.watchdog.max_prior_correction_m;
        if (prior_map_enabled_ && limit > 0.0) {
            const auto& recent = input.prior_stats.tracking_corrections_m;
            if (input.prior_stats.last_accepted_steady.isZero() ||
                !std::all_of(recent.begin(), recent.end(), [limit](double distance) {
                    return distance >= 0.0 && distance <= 0.5 * limit;
                })) {
                decision->reason = "waiting for three stable prior corrections";
                return;
            }
        }
        armed_ = true;
        armed_epoch_ = input.epoch;
        armed_steady_ns_ = input.steady_now_ns;
        bad_lidar_streak_ = 0;
        if (!has_lidar_frame_) {
            last_valid_lidar_steady_ns_ = input.steady_now_ns;
        }
    } else if (input.epoch != armed_epoch_) {
        std::ostringstream oss;
        oss << "unexpected mid-run frontend epoch change (" << armed_epoch_ << " -> " << input.epoch
            << ")";
        decision->newly_tripped = tripFault(oss.str());
        decision->fault_latched = fault_latched_;
        decision->reason = fault_reason_;
        return;
    }

    // 3. 时间戳合法性、单调性、冻结与数据年龄检查。
    if (input.stamp_ns <= 0) {
        decision->newly_tripped = tripFault("invalid non-positive estimation timestamp");
        decision->fault_latched = fault_latched_;
        decision->reason = fault_reason_;
        return;
    }
    if (input.ros_now_ns > 0) {
        last_age_ms_ = static_cast<double>(input.ros_now_ns - input.stamp_ns) * kNsToMs;
    }
    if (config_.watchdog.check_clock_age && input.ros_now_ns > 0) {
        const double age_sec = static_cast<double>(input.ros_now_ns - input.stamp_ns) * kNsToSec;
        if (age_sec > config_.watchdog.max_stamp_age_sec) {
            std::ostringstream oss;
            oss << "estimation timestamp too old (age=" << age_sec * 1000.0 << " ms > "
                << config_.watchdog.max_stamp_age_sec * 1000.0 << " ms)";
            decision->newly_tripped = tripFault(oss.str());
            decision->fault_latched = fault_latched_;
            decision->reason = fault_reason_;
            return;
        }
        if (age_sec < -config_.watchdog.max_stamp_future_sec) {
            std::ostringstream oss;
            oss << "estimation timestamp ahead of ROS clock (age=" << age_sec * 1000.0 << " ms < -"
                << config_.watchdog.max_stamp_future_sec * 1000.0 << " ms)";
            decision->newly_tripped = tripFault(oss.str());
            decision->fault_latched = fault_latched_;
            decision->reason = fault_reason_;
            return;
        }
    }

    if (has_last_pose_) {
        if (input.stamp_ns < last_accepted_stamp_ns_) {
            std::ostringstream oss;
            oss << "timestamp rollback (" << input.stamp_ns << " < " << last_accepted_stamp_ns_
                << ")";
            decision->newly_tripped = tripFault(oss.str());
            decision->fault_latched = fault_latched_;
            decision->reason = fault_reason_;
            return;
        }
        if (input.stamp_ns == last_accepted_stamp_ns_) {
            const double frozen_sec =
                static_cast<double>(input.steady_now_ns - stamp_unchanged_since_steady_ns_) *
                kNsToSec;
            if (config_.watchdog.max_frozen_sec > 0.0 &&
                frozen_sec > config_.watchdog.max_frozen_sec) {
                std::ostringstream oss;
                oss << "estimation timestamp frozen for " << frozen_sec * 1000.0 << " ms";
                decision->newly_tripped = tripFault(oss.str());
                decision->fault_latched = fault_latched_;
                decision->reason = fault_reason_;
                return;
            }
            // 不重发同一时间戳的旧位姿。
            decision->reason = "duplicate_timestamp_suppressed";
            return;
        }
    }

    // 4. LiDAR 断流与先验配准超时检查。
    std::string timeout_reason;
    if (checkTimeoutConditions(input.steady_now_ns, input.prior_stats, &timeout_reason)) {
        decision->newly_tripped = tripFault(timeout_reason);
        decision->fault_latched = fault_latched_;
        decision->reason = fault_reason_;
        return;
    }

    // 5. 合成 stones_start 下 base 位姿、速度与协方差并检查有限性。
    StonesBodyState state;
    if (!composeStonesBodyState(config_.T_stones_map, body_transform_, input.T_map_sensor,
                                input.linear_sensor, input.angular_sensor,
                                input.pose_covariance_map_sensor, input.pose_covariance_valid,
                                input.twist_covariance_sensor, input.twist_covariance_valid,
                                &state)) {
        decision->newly_tripped = tripFault("non-finite pose/velocity or degenerate quaternion");
        decision->fault_latched = fault_latched_;
        decision->reason = fault_reason_;
        return;
    }

    // 6. 单步位置与姿态跳变检测（在限频之前对每帧执行，防止跳过跳变帧）。
    if (has_last_pose_) {
        const Eigen::Vector3d dp = state.position - last_accepted_pose_.block<3, 1>(0, 3);
        const double step_trans = dp.norm();
        const Eigen::Matrix4d delta_pose = last_accepted_pose_.inverse() * state.T_stones_body;
        const double step_rot_deg = radiansToDegrees(rotationAngleFromMatrix(delta_pose));
        if ((config_.watchdog.max_step_translation_m > 0.0 &&
             step_trans > config_.watchdog.max_step_translation_m) ||
            (config_.watchdog.max_step_rotation_deg > 0.0 &&
             step_rot_deg > config_.watchdog.max_step_rotation_deg)) {
            std::ostringstream oss;
            oss << "single-step pose jump detected (dt=" << step_trans << " m [limit "
                << config_.watchdog.max_step_translation_m << " m], dr=" << step_rot_deg
                << " deg [limit " << config_.watchdog.max_step_rotation_deg << " deg])";
            decision->newly_tripped = tripFault(oss.str());
            decision->fault_latched = fault_latched_;
            decision->reason = fault_reason_;
            return;
        }
    }

    // 通过全部安全校验，更新基准与诊断状态。
    has_last_pose_ = true;
    last_accepted_pose_ = state.T_stones_body;
    last_accepted_stamp_ns_ = input.stamp_ns;
    stamp_unchanged_since_steady_ns_ = input.steady_now_ns;
    last_position_ = state.position;
    const Eigen::Vector3d rpy_rad = rpyFromRotation(state.orientation.toRotationMatrix());
    last_rpy_deg_ = Eigen::Vector3d(radiansToDegrees(rpy_rad.x()), radiansToDegrees(rpy_rad.y()),
                                    radiansToDegrees(rpy_rad.z()));
    last_linear_body_ = state.linear_body;
    last_within_corridor_ = state.within_corridor;
    last_within_start_box_ = state.within_start_box;

    // 7. 限频门控（默认 200 Hz，留出 10% 抖动容差）。
    if (config_.max_rate_hz > 0.0 && has_last_published_) {
        const double min_interval_sec = 1.0 / config_.max_rate_hz;
        const double jitter_tolerance_sec = std::min(0.0015, 0.10 * min_interval_sec);
        const double elapsed_stamp_sec =
            static_cast<double>(input.stamp_ns - last_published_stamp_ns_) * kNsToSec;
        if (elapsed_stamp_sec < min_interval_sec - jitter_tolerance_sec) {
            decision->should_publish = false;
            decision->reason = "rate_limited";
            decision->body_state = state;
            return;
        }
    }

    // 8. 对外发布步进复核：防止连续多帧亚阈值跳变跨越限频间隔叠加泄漏至控制器。
    if (has_last_published_) {
        const double pub_trans =
            (state.position - last_published_pose_.block<3, 1>(0, 3)).norm();
        const Eigen::Matrix4d pub_delta = last_published_pose_.inverse() * state.T_stones_body;
        const double pub_rot_deg = radiansToDegrees(rotationAngleFromMatrix(pub_delta));
        if ((config_.watchdog.max_step_translation_m > 0.0 &&
             pub_trans > config_.watchdog.max_step_translation_m) ||
            (config_.watchdog.max_step_rotation_deg > 0.0 &&
             pub_rot_deg > config_.watchdog.max_step_rotation_deg)) {
            std::ostringstream oss;
            oss << "published single-step pose jump detected (dt=" << pub_trans << " m [limit "
                << config_.watchdog.max_step_translation_m << " m], dr=" << pub_rot_deg
                << " deg [limit " << config_.watchdog.max_step_rotation_deg << " deg])";
            decision->newly_tripped = tripFault(oss.str());
            decision->fault_latched = fault_latched_;
            decision->reason = fault_reason_;
            return;
        }
    }

    last_published_pose_ = state.T_stones_body;
    last_published_stamp_ns_ = input.stamp_ns;
    recordPublishTiming(input.steady_now_ns);
    decision->should_publish = true;
    decision->reason = "ok";
    decision->body_state = state;
}

/// 解除锁存并清空所有步间/断流状态与过期诊断缓存，恢复至等待下次可信帧武装。
std::string StonesWatchdog::reset(const LocalizationStatus current_status) {
    const std::string previous = fault_reason_;
    last_status_ = current_status;
    armed_ = false;
    armed_epoch_ = 0;
    armed_steady_ns_ = 0;
    fault_latched_ = false;
    fault_reason_.clear();
    has_lidar_frame_ = false;
    last_valid_lidar_steady_ns_ = 0;
    last_lidar_updated_ = false;
    last_frontend_matches_ = 0;
    bad_lidar_streak_ = 0;
    has_last_pose_ = false;
    last_accepted_pose_ = Eigen::Matrix4d::Identity();
    last_accepted_stamp_ns_ = 0;
    stamp_unchanged_since_steady_ns_ = 0;
    has_last_published_ = false;
    last_published_pose_ = Eigen::Matrix4d::Identity();
    last_published_stamp_ns_ = 0;
    last_published_steady_ns_ = 0;
    recent_publish_steady_ns_.clear();
    max_gap_ms_ = 0.0;
    last_prior_stats_ = PriorRegistrationStats{};
    last_ros_now_ns_ = 0;
    last_age_ms_ = 0.0;
    last_position_.setZero();
    last_rpy_deg_.setZero();
    last_linear_body_.setZero();
    last_within_corridor_ = false;
    last_within_start_box_ = false;
    return previous;
}

/// 汇总当前看门狗状态、输出频率与延迟供 JSON 诊断输出。
StonesDiagnosticsSnapshot StonesWatchdog::diagnostics(const std::int64_t steady_now_ns) const {
    StonesDiagnosticsSnapshot snap;
    snap.backend_status = last_status_;
    snap.stones_active = armed_ && !fault_latched_ &&
                         LocalizationStateMachine::poseTrusted(last_status_) &&
                         has_last_published_;
    snap.fault_latched = fault_latched_;
    snap.fault_reason = fault_reason_;
    snap.fault_count = fault_count_;
    snap.published_count = published_count_;
    snap.epoch = armed_epoch_;
    snap.last_stamp_ns = last_accepted_stamp_ns_;
    snap.last_ros_now_ns = last_ros_now_ns_;
    snap.last_age_ms = last_age_ms_;
    snap.max_gap_ms = max_gap_ms_;
    if (recent_publish_steady_ns_.size() >= 2U) {
        const double span_sec =
            static_cast<double>(recent_publish_steady_ns_.back() -
                                recent_publish_steady_ns_.front()) *
            kNsToSec;
        if (span_sec > 1.0e-6) {
            snap.output_hz =
                static_cast<double>(recent_publish_steady_ns_.size() - 1U) / span_sec;
        }
    }
    if (has_lidar_frame_) {
        snap.lidar_age_ms =
            static_cast<double>(steady_now_ns - last_valid_lidar_steady_ns_) * kNsToMs;
    }
    snap.last_lidar_updated = last_lidar_updated_;
    snap.last_frontend_matches = last_frontend_matches_;
    snap.bad_lidar_streak = bad_lidar_streak_;
    if (!last_prior_stats_.last_accepted_steady.isZero()) {
        snap.prior_reg_age_ms =
            static_cast<double>(steady_now_ns - last_prior_stats_.last_accepted_steady.nanoseconds()) *
            kNsToMs;
    }
    snap.prior_stats = last_prior_stats_;
    snap.last_position = last_position_;
    snap.last_rpy_deg = last_rpy_deg_;
    snap.last_linear_body = last_linear_body_;
    snap.within_corridor = last_within_corridor_;
    snap.within_start_box = last_within_start_box_;
    return snap;
}

}  // namespace backend
