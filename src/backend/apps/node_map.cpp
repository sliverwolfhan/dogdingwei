/**
 * @file node_map.cpp
 * @brief 加载不可变先验地图并通过地图包接口保存运行轨迹。
 */

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>

#include "apps/node.hpp"
#include "backend/directory.hpp"
#include "backend/map_bundle.hpp"
#include "build.hpp"

namespace backend::ros {
namespace {

/// 构造包含源 PCD 大小、体素尺度、合成网格与描述子几何配置的缓存签名。
std::string buildSourceBundleMeta(std::uintmax_t src_pcd_size, double voxel,
                                  const PriorBundleParameters& bundle,
                                  const DescriptorParameters& descriptor) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6);
    oss << "v2|pcd=" << src_pcd_size << "|voxel=" << voxel << "|step=" << bundle.step
        << "|fov=" << bundle.fov_down_deg << "," << bundle.fov_up_deg
        << "|dist=" << bundle.min_distance << "," << bundle.max_distance
        << "|occ=" << (bundle.occlusion ? 1 : 0) << "|z=";
    for (std::size_t i = 0; i < bundle.sensor_heights.size(); ++i) {
        if (i != 0)
            oss << ",";
        oss << bundle.sensor_heights[i];
    }
    oss << "|desc=" << descriptor.type;
    const auto& sc = descriptor.scan_context;
    oss << "|sc=" << (sc.enabled ? 1 : 0) << "," << (sc.level_with_odom_roll_pitch ? 1 : 0) << ","
        << sc.num_rings << "," << sc.num_sectors << "," << sc.max_radius << "," << sc.downsample
        << "," << sc.lidar_height << "," << sc.min_bin_points << "," << sc.augment_count << ","
        << sc.lateral_shift << "," << sc.search_ratio;
    const auto& gp = descriptor.gprobe;
    oss << "|gp=" << (gp.enabled ? 1 : 0) << "," << (gp.level_with_odom_roll_pitch ? 1 : 0) << ","
        << gp.num_rings << "," << gp.num_sectors << "," << gp.max_range << "," << gp.voxel_size
        << "," << gp.sigma_t;
    return oss.str();
}

}  // namespace

/// 加载并核对先验关键帧与地点描述子（支持直接输入单个 PCD 文件或已有地图包）。
bool LocalizationNode::loadPriorMap(const std::string& directory) {
    if (directory.empty()) {
        RCLCPP_ERROR(get_logger(), "prior map directory/file is empty");
        return false;
    }

    std::filesystem::path target_path(directory);
    std::filesystem::path bundle_dir;

    if (std::filesystem::is_directory(target_path) &&
        std::filesystem::exists(target_path / "keyframes.txt")) {
        bundle_dir = target_path;
    } else {
        std::filesystem::path pcd_file;
        if (target_path.extension() == ".pcd" && std::filesystem::exists(target_path)) {
            pcd_file = target_path;
            bundle_dir = target_path.parent_path() / (target_path.stem().string() + "_bundle");
        } else if (std::filesystem::exists(target_path / "map.pcd")) {
            pcd_file = target_path / "map.pcd";
            bundle_dir = target_path / "map_bundle";
        }

        if (!pcd_file.empty()) {
            const double voxel = parameters_.maps.prior_voxel > 0.0
                ? parameters_.maps.prior_voxel
                : (parameters_.maps.runtime_voxel > 0.0 ? parameters_.maps.runtime_voxel : 0.15);
            std::error_code ec_src;
            const auto src_pcd_size = std::filesystem::file_size(pcd_file, ec_src);
            const std::string expected_meta = buildSourceBundleMeta(
                !ec_src ? src_pcd_size : 0U, voxel, parameters_.maps.prior_bundle,
                parameters_.descriptor);
            const std::filesystem::path meta_file = bundle_dir / "source_pcd.meta";
            const std::filesystem::path desc_file =
                bundle_dir / (parameters_.descriptor.type == "gprobe"
                                  ? std::string(GProbeDescriptor::fileName())
                                  : std::string("sc_descriptors.bin"));

            bool need_build = true;
            if (std::filesystem::exists(bundle_dir / "keyframes.txt") &&
                (!descriptor_->enabled() || std::filesystem::exists(desc_file))) {
                std::error_code ec1, ec2, ec3, ec4;
                auto pcd_time = std::filesystem::last_write_time(pcd_file, ec1);
                auto bundle_time = std::filesystem::last_write_time(bundle_dir / "keyframes.txt", ec2);
                auto kf_size = std::filesystem::file_size(bundle_dir / "keyframes.txt", ec3);
                bool files_valid = (!ec3 && kf_size > 0);
                if (descriptor_->enabled()) {
                    auto desc_size = std::filesystem::file_size(desc_file, ec4);
                    if (ec4 || desc_size == 0) {
                        files_valid = false;
                    }
                }
                if (std::filesystem::exists(bundle_dir / "map.pcd")) {
                    std::error_code ec_map;
                    auto map_size = std::filesystem::file_size(bundle_dir / "map.pcd", ec_map);
                    if (ec_map || map_size == 0) {
                        files_valid = false;
                    }
                }
                if (files_valid) {
                    if (!std::filesystem::exists(meta_file)) {
                        files_valid = false;
                    } else {
                        std::ifstream mfin(meta_file);
                        std::string recorded_meta;
                        std::getline(mfin, recorded_meta);
                        if (recorded_meta != expected_meta) {
                            files_valid = false;
                        }
                    }
                }
                if (!ec1 && !ec2 && bundle_time >= pcd_time && files_valid) {
                    need_build = false;
                    RCLCPP_INFO_STREAM(get_logger(),
                        "using cached map bundle at '" << bundle_dir.string()
                        << "' for PCD '" << pcd_file.string() << "'");
                }
            }

            if (need_build) {
                backend::tools::build::BundleGridOptions grid_options;
                grid_options.bundle_step = parameters_.maps.prior_bundle.step;
                grid_options.sensor_z_levels = parameters_.maps.prior_bundle.sensor_heights;
                grid_options.fov_down_deg = parameters_.maps.prior_bundle.fov_down_deg;
                grid_options.fov_up_deg = parameters_.maps.prior_bundle.fov_up_deg;
                grid_options.min_distance = parameters_.maps.prior_bundle.min_distance;
                grid_options.max_distance = parameters_.maps.prior_bundle.max_distance;
                grid_options.occlusion = parameters_.maps.prior_bundle.occlusion;

                RCLCPP_INFO_STREAM(get_logger(),
                    "auto-generating map bundle at '" << bundle_dir.string()
                    << "' from PCD '" << pcd_file.string() << "' (voxel=" << voxel
                    << "m, fov=[" << grid_options.fov_down_deg << "," << grid_options.fov_up_deg
                    << "]deg, z_levels=" << grid_options.sensor_z_levels.size() << ")...");
                std::string err;
                if (!backend::tools::build::buildBundleFromPcd(
                        pcd_file.string(), bundle_dir.string(),
                        parameters_.descriptor.scan_context,
                        parameters_.descriptor.gprobe,
                        voxel, grid_options, &err)) {
                    RCLCPP_ERROR_STREAM(get_logger(), "failed to auto-generate map bundle: " << err);
                    return false;
                }
                std::ofstream mfout(meta_file, std::ios::trunc);
                if (mfout.is_open()) {
                    mfout << expected_meta << "\n";
                }
                RCLCPP_INFO_STREAM(get_logger(),
                    "successfully generated map bundle at '" << bundle_dir.string() << "'");
            }
        } else {
            bundle_dir = target_path;
        }
    }

    const std::string load_dir = bundle_dir.string();
    if (!prior_map_.load(load_dir, parameters_.runtime.storage.cloud_cache_bytes) ||
        prior_map_.empty()) {
        RCLCPP_ERROR_STREAM(get_logger(), "failed to load prior keyframes from " << load_dir);
        return false;
    }

    if (!descriptor_->enabled()) {
        RCLCPP_WARN(get_logger(),
                    "place descriptor is disabled; prior tracking remains available "
                    "but arbitrary-point recovery requires fresh UWB");
        return true;
    }
    if (!descriptor_->load(load_dir)) {
        RCLCPP_ERROR_STREAM(get_logger(), "failed to load " << descriptor_->name()
                                                            << " descriptors from " << load_dir);
        return false;
    }
    const std::vector<Keyframe> keyframes = prior_map_.snapshot();
    if (descriptor_->size() != keyframes.size()) {
        RCLCPP_ERROR_STREAM(get_logger(), "prior descriptor/keyframe count mismatch: "
                                              << descriptor_->size() << " vs " << keyframes.size());
        return false;
    }
    for (const Keyframe& keyframe : keyframes) {
        descriptor_->updateKeyframePosition(keyframe.index,
                                            keyframe.optimized_pose.block<3, 1>(0, 3));
    }
    RCLCPP_INFO_STREAM(get_logger(), "loaded immutable prior: keyframes=" << keyframes.size()
                                                                          << ", descriptor="
                                                                          << descriptor_->name());
    return true;
}

/// 按统一地图包接口或单个 PCD 文件保存当前轨迹快照。
bool LocalizationNode::saveTrajectoryMap(const std::string& directory) {
    if (directory.empty() || parameters_.runtime.prior_map_enabled)
        return false;
    std::filesystem::path target_path(directory);
    if (target_path.extension() == ".pcd" || target_path.filename() == "pcd") {
        std::filesystem::path pcd_file =
            target_path.extension() == ".pcd" ? target_path : target_path / "map.pcd";
        std::error_code ec;
        std::filesystem::create_directories(pcd_file.parent_path(), ec);
        const auto frames = trajectory_.snapshot();
        if (frames.empty()) {
            RCLCPP_WARN(get_logger(), "no keyframes to save to %s", pcd_file.c_str());
            return false;
        }
        RCLCPP_INFO(get_logger(), "saving single global PCD map to %s (voxel: %.2fm)",
                    pcd_file.c_str(), parameters_.maps.runtime_voxel);
        bool success = saveMapCloud(pcd_file.string(), frames, parameters_.maps.runtime_voxel);
        if (success) {
            RCLCPP_INFO(get_logger(), "successfully saved single PCD map: %s", pcd_file.c_str());
            std::filesystem::path bundle_dir =
                pcd_file.parent_path() / (pcd_file.stem().string() + "_bundle");
            std::error_code ec_b;
            if (std::filesystem::exists(bundle_dir, ec_b)) {
                std::filesystem::remove_all(bundle_dir, ec_b);
            }
        } else {
            RCLCPP_ERROR(get_logger(), "failed to save single PCD map: %s", pcd_file.c_str());
        }
        return success;
    }
    return saveMapBundle(directory, trajectory_, *descriptor_,
                         {parameters_.maps.save_global_pcd, parameters_.maps.runtime_voxel});
}
}  // namespace backend::ros
