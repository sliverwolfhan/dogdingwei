/**
 * @file publisher_stones.cpp
 * @brief 实现 /dog_w1/stones_odom 原生里程计、看门狗联动与 JSON 诊断发布。
 */
#include <chrono>
#include <iomanip>
#include <sstream>

#include "apps/publisher.hpp"
#include "apps/ros.hpp"
#include "backend/covariance.hpp"
#include "backend/localization.hpp"

namespace backend::ros {
namespace {

std::int64_t steadyNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void writeJsonEscaped(std::ostream& out, const std::string& text) {
    out << '"';
    for (const char ch : text) {
        switch (ch) {
            case '"':
                out << "\\\"";
                break;
            case '\\':
                out << "\\\\";
                break;
            case '\n':
                out << "\\n";
                break;
            case '\r':
                out << "\\r";
                break;
            case '\t':
                out << "\\t";
                break;
            default:
                out << ch;
                break;
        }
    }
    out << '"';
}

double finiteOrZero(const double value) {
    return std::isfinite(value) ? value : 0.0;
}

}  // namespace

/// 回报前端同步帧质量，连续退化超限时立即锁存并发送诊断。
void Publisher::observeFrontendFrame(const bool lidar_updated, const std::uint32_t matches,
                                     const std::int64_t steady_now_ns,
                                     const bool has_frontend_quality) {
    if (!parameters_.stones.enabled) {
        return;
    }
    bool tripped = false;
    StonesDiagnosticsSnapshot snapshot;
    {
        std::lock_guard<std::mutex> lock(stones_mutex_);
        tripped = stones_watchdog_.observeFrontendFrame(lidar_updated, matches, steady_now_ns,
                                                        has_frontend_quality);
        if (tripped) {
            snapshot = stones_watchdog_.diagnostics(steady_now_ns);
        }
    }
    if (tripped) {
        RCLCPP_ERROR(node_.get_logger(),
                     "[stones_watchdog] TRIPPED & LATCHED: %s (stopped publishing %s)",
                     snapshot.fault_reason.c_str(), parameters_.stones.odom_topic.c_str());
        publishStonesDiagnostics(snapshot);
    }
}

/// 维护周期检查 LiDAR/先验配准超时与状态异常，并按周期发布 JSON 诊断。
void Publisher::maintainStones(const std::int64_t steady_now_ns) {
    if (!parameters_.stones.enabled || controller_ == nullptr) {
        return;
    }
    const LocalizationStatus status = controller_->status();
    const PriorRegistrationStats prior_stats = controller_->priorStats();
    bool tripped = false;
    StonesDiagnosticsSnapshot snapshot;
    {
        std::lock_guard<std::mutex> lock(stones_mutex_);
        tripped = stones_watchdog_.checkTimeouts(steady_now_ns, status, prior_stats);
        snapshot = stones_watchdog_.diagnostics(steady_now_ns);
    }
    if (tripped) {
        RCLCPP_ERROR(node_.get_logger(),
                     "[stones_watchdog] TRIPPED & LATCHED: %s (stopped publishing %s)",
                     snapshot.fault_reason.c_str(), parameters_.stones.odom_topic.c_str());
    }
    publishStonesDiagnostics(snapshot);
}

/// 显式解除六桩看门狗故障锁存并立即发布更新后的诊断快照（与高频发布串行化，防止旧预测竞态重武装）。
std::string Publisher::resetStonesWatchdog() {
    if (!parameters_.stones.enabled) {
        return {};
    }
    std::lock_guard<std::mutex> publication_lock(publication_mutex_);
    const std::int64_t now_ns = steadyNowNs();
    const LocalizationStatus current_status =
        controller_ != nullptr ? controller_->status() : LocalizationStatus::Initializing;
    std::string previous_fault;
    StonesDiagnosticsSnapshot snapshot;
    {
        std::lock_guard<std::mutex> lock(stones_mutex_);
        previous_fault = stones_watchdog_.reset(current_status);
        snapshot = stones_watchdog_.diagnostics(now_ns);
    }
    publishStonesDiagnostics(snapshot);
    return previous_fault;
}

/// 执行看门狗裁决并在全部门禁通过时以 SensorDataQoS(keep_last=1) 发布 /dog_w1/stones_odom。
void Publisher::publishStonesOutput(const nav_msgs::msg::Odometry& odom,
                                    const LocalizationProjection& projection) {
    if (!parameters_.stones.enabled || !stones_odom_pub_ || controller_ == nullptr) {
        return;
    }

    StonesEvaluationInput input;
    input.status = projection.status;
    input.pose_trusted = projection.pose_trusted;
    input.epoch = projection.epoch;
    input.stamp_ns = rclcpp::Time(odom.header.stamp).nanoseconds();
    input.ros_now_ns = node_.now().nanoseconds();
    input.steady_now_ns = steadyNowNs();
    input.T_map_sensor = projection.T_map_sensor;
    input.linear_sensor = vectorFromRos(odom.twist.twist.linear);
    input.angular_sensor = vectorFromRos(odom.twist.twist.angular);
    input.pose_covariance_map_sensor = projection.pose_covariance;
    input.pose_covariance_valid = projection.pose_covariance_valid;
    input.twist_covariance_sensor = poseCovarianceFromRos(odom.twist.covariance);
    input.twist_covariance_valid =
        input.twist_covariance_sensor.allFinite() &&
        input.twist_covariance_sensor.cwiseAbs().maxCoeff() > 1.0e-15;
    input.prior_stats = controller_->priorStats();

    StonesEvaluationDecision decision;
    StonesDiagnosticsSnapshot fault_snapshot;
    {
        std::lock_guard<std::mutex> lock(stones_mutex_);
        stones_watchdog_.evaluatePrediction(input, &decision);
        if (decision.newly_tripped) {
            fault_snapshot = stones_watchdog_.diagnostics(input.steady_now_ns);
        }
    }

    if (decision.newly_tripped) {
        RCLCPP_ERROR(node_.get_logger(),
                     "[stones_watchdog] TRIPPED & LATCHED: %s (stopped publishing %s)",
                     decision.reason.c_str(), parameters_.stones.odom_topic.c_str());
        publishStonesDiagnostics(fault_snapshot);
        return;
    }

    if (!decision.should_publish) {
        return;
    }

    nav_msgs::msg::Odometry out;
    out.header.stamp = odom.header.stamp;
    out.header.frame_id = parameters_.stones.frame_id;
    out.child_frame_id = parameters_.stones.child_frame_id;

    const auto& s = decision.body_state;
    out.pose.pose.position.x = s.position.x();
    out.pose.pose.position.y = s.position.y();
    out.pose.pose.position.z = s.position.z();
    out.pose.pose.orientation.x = s.orientation.x();
    out.pose.pose.orientation.y = s.orientation.y();
    out.pose.pose.orientation.z = s.orientation.z();
    out.pose.pose.orientation.w = s.orientation.w();
    writePoseCovariance(s.pose_covariance, &out.pose.covariance);

    out.twist.twist.linear.x = s.linear_body.x();
    out.twist.twist.linear.y = s.linear_body.y();
    out.twist.twist.linear.z = s.linear_body.z();
    out.twist.twist.angular.x = s.angular_body.x();
    out.twist.twist.angular.y = s.angular_body.y();
    out.twist.twist.angular.z = s.angular_body.z();
    writePoseCovariance(s.twist_covariance, &out.twist.covariance);

    stones_odom_pub_->publish(out);
}

/// 编码并发布 JSON 格式的六桩定位健康诊断（不阻塞高频控制回调）。
void Publisher::publishStonesDiagnostics(const StonesDiagnosticsSnapshot& snap) {
    if (!stones_diag_pub_) {
        return;
    }
    std::ostringstream json;
    json << std::fixed << std::setprecision(4);
    json << "{"
         << "\"backend_status\":\"" << LocalizationStateMachine::statusName(snap.backend_status)
         << "\","
         << "\"stones_active\":" << (snap.stones_active ? "true" : "false") << ","
         << "\"fault_latched\":" << (snap.fault_latched ? "true" : "false") << ","
         << "\"fault_reason\":";
    writeJsonEscaped(json, snap.fault_reason);
    json << ",\"fault_count\":" << snap.fault_count
         << ",\"published_count\":" << snap.published_count
         << ",\"epoch\":" << snap.epoch
         << ",\"stamp_ns\":" << snap.last_stamp_ns
         << ",\"ros_now_ns\":" << snap.last_ros_now_ns
         << ",\"age_ms\":" << finiteOrZero(snap.last_age_ms)
         << ",\"output_hz\":" << finiteOrZero(snap.output_hz)
         << ",\"max_gap_ms\":" << finiteOrZero(snap.max_gap_ms)
         << ",\"lidar_age_ms\":" << finiteOrZero(snap.lidar_age_ms)
         << ",\"lidar_updated\":" << (snap.last_lidar_updated ? "true" : "false")
         << ",\"frontend_matches\":" << snap.last_frontend_matches
         << ",\"bad_lidar_streak\":" << snap.bad_lidar_streak
         << ",\"prior_reg_age_ms\":" << finiteOrZero(snap.prior_reg_age_ms)
         << ",\"prior_reg_rmse\":" << finiteOrZero(snap.prior_stats.last_rmse)
         << ",\"prior_reg_corr_ratio\":" << finiteOrZero(snap.prior_stats.last_correspondence_ratio)
         << ",\"prior_reg_accepted_count\":" << snap.prior_stats.accepted_count
         << ",\"prior_reg_conflict_count\":" << snap.prior_stats.conflict_count
         << ",\"relocalization_events\":" << snap.prior_stats.relocalization_count
         << ",\"base_pose_stones\":[" << finiteOrZero(snap.last_position.x()) << ","
         << finiteOrZero(snap.last_position.y()) << "," << finiteOrZero(snap.last_position.z())
         << "," << finiteOrZero(snap.last_rpy_deg.x()) << ","
         << finiteOrZero(snap.last_rpy_deg.y()) << "," << finiteOrZero(snap.last_rpy_deg.z())
         << "]"
         << ",\"base_vel_body\":[" << finiteOrZero(snap.last_linear_body.x()) << ","
         << finiteOrZero(snap.last_linear_body.y()) << ","
         << finiteOrZero(snap.last_linear_body.z()) << "]"
         << ",\"within_stones_corridor\":" << (snap.within_corridor ? "true" : "false")
         << ",\"within_start_box\":" << (snap.within_start_box ? "true" : "false") << "}";

    std_msgs::msg::String msg;
    msg.data = json.str();
    stones_diag_pub_->publish(msg);
}

}  // namespace backend::ros
