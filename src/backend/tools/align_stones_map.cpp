/**
 * @file align_stones_map.cpp
 * @brief 将原始建图地图包或单 PCD 按 4-DOF（SE(2)+Z，严格保持重力竖直）对齐至 dog_w1 梅花桩或沟壑起台坐标系。
 */
#include <pcl/io/pcd_io.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "arguments.hpp"
#include "backend/directory.hpp"
#include "backend/geometry.hpp"
#include "backend/keyframe_map.hpp"
#include "backend/map_bundle.hpp"
#include "backend/math.hpp"
#include "backend/stones_alignment.hpp"
#include "bundle.hpp"

namespace {
namespace fs = std::filesystem;

struct AlignCliOptions {
    std::string input_path;
    std::string output_path;

    // 模式 1：起台与终台顶面中心两点对齐
    Eigen::Vector3d start_top = Eigen::Vector3d::Zero();
    Eigen::Vector3d end_top = Eigen::Vector3d::Zero();
    bool has_start_top = false;
    bool has_end_top = false;
    double platform_top_z = 0.20;
    double ground_z = 0.0;
    bool has_ground_z = false;
    double expected_distance = 2.70;

    // 模式 2：多地标 CSV 4-DOF 最小二乘对齐
    std::string correspondences_csv;

    // 模式 3：显式 4-DOF 参数
    double tx = 0.0;
    double ty = 0.0;
    double tz = 0.0;
    double yaw_deg = 0.0;
    bool has_tx = false;
    bool has_ty = false;
    bool has_tz = false;
    bool has_yaw = false;

    bool help = false;
};

void printUsage() {
    std::cout
        << "Usage (4-DOF gravity-preserving SE(2)+Z alignment to dog_w1 course start frame):\n\n"
        << "  1) Two-point start/end platform center mode:\n"
        << "     align_stones_map [--in <bundle_or_pcd> --out <bundle_or_pcd>] \\\n"
        << "       --start-top sx sy sz --end-top ex ey ez \\\n"
        << "       [--platform-top-z 0.20] [--ground-z gz] [--expected-distance 2.70]\n\n"
        << "     沟壑使用 --platform-top-z 0.36 --expected-distance 1.16，结果对应 gap_start。\n\n"
        << "  2) Multi-landmark 4-DOF least-squares CSV mode (recommended for <0.18 deg axis accuracy):\n"
        << "     align_stones_map [--in <bundle_or_pcd> --out <bundle_or_pcd>] \\\n"
        << "       --correspondences <landmarks.csv>\n"
        << "     CSV rows (header/comment '#' skipped):\n"
        << "       - 7 cols: name,map_x,map_y,map_z,stones_x,stones_y,stones_z\n"
        << "       - 4 cols: name,map_x,map_y,map_z  (auto-looks up lida.md §3 nominal stones_start coords:\n"
        << "         start_platform, stone_1_left..stone_6_right, end_platform)\n\n"
        << "  3) Explicit 4-DOF transform mode:\n"
        << "     align_stones_map --in <bundle_or_pcd> --out <bundle_or_pcd> \\\n"
        << "       --tx <m> --ty <m> --tz <m> --yaw-deg <deg>\n\n"
        << "Notes:\n"
        << "  - Strictly preserves gravity vertical (roll=0, pitch=0, R*e_z == e_z).\n"
        << "  - Omit --in/--out in modes 1 & 2 to run solve-only and print YAML snippet for\n"
        << "    output.stones.map_to_stones runtime offset.\n";
}

std::string trim(const std::string& text) {
    const auto begin = text.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos) {
        return {};
    }
    const auto end = text.find_last_not_of(" \t\r\n");
    return text.substr(begin, end - begin + 1);
}

std::vector<std::string> splitCsvLine(const std::string& line) {
    std::vector<std::string> parts;
    std::stringstream ss(line);
    std::string item;
    while (std::getline(ss, item, ',')) {
        parts.push_back(trim(item));
    }
    return parts;
}

std::vector<backend::LandmarkPair> loadCorrespondencesCsv(const std::string& path) {
    std::ifstream fin(path);
    if (!fin.is_open()) {
        throw std::runtime_error("Cannot open correspondences CSV: " + path);
    }

    std::unordered_map<std::string, Eigen::Vector3d> nominal_lookup;
    for (const auto& lm : backend::nominalSixStonesLandmarks()) {
        nominal_lookup[lm.name] = lm.stones_point;
    }

    std::vector<backend::LandmarkPair> pairs;
    std::string line;
    int line_no = 0;
    while (std::getline(fin, line)) {
        ++line_no;
        const std::string cleaned = trim(line);
        if (cleaned.empty() || cleaned.front() == '#') {
            continue;
        }
        const auto cols = splitCsvLine(cleaned);
        if (pairs.empty() && !cols.empty() && (cols[0] == "name" || cols[0] == "landmark")) {
            continue;  // 跳过表头（允许表头前存在注释行或空行）
        }
        if (cols.size() != 4U && cols.size() != 7U) {
            throw std::invalid_argument("CSV line " + std::to_string(line_no) +
                                        " must have 4 or 7 columns");
        }
        backend::LandmarkPair pair;
        pair.name = cols[0];
        pair.map_point = Eigen::Vector3d(std::stod(cols[1]), std::stod(cols[2]),
                                         std::stod(cols[3]));
        if (cols.size() == 7U) {
            pair.stones_point = Eigen::Vector3d(std::stod(cols[4]), std::stod(cols[5]),
                                                std::stod(cols[6]));
        } else {
            const auto it = nominal_lookup.find(pair.name);
            if (it == nominal_lookup.end()) {
                throw std::invalid_argument(
                    "Unknown nominal landmark '" + pair.name + "' at CSV line " +
                    std::to_string(line_no) +
                    "; provide 7 columns or use lida.md §3 names (start_platform, "
                    "stone_1_left..stone_6_right, end_platform)");
            }
            pair.stones_point = it->second;
        }
        pairs.push_back(std::move(pair));
    }
    return pairs;
}

bool parseArgs(int argc, char** argv, AlignCliOptions& args) {
    backend::tools::cli::Arguments options;
    options.value({"--in"}, args.input_path);
    options.value({"--out"}, args.output_path);
    options.sequence({"--start-top"},
                     {&args.start_top.x(), &args.start_top.y(), &args.start_top.z()},
                     {&args.has_start_top});
    options.sequence({"--end-top"}, {&args.end_top.x(), &args.end_top.y(), &args.end_top.z()},
                     {&args.has_end_top});
    options.value({"--platform-top-z"}, args.platform_top_z);
    options.value({"--ground-z"}, args.ground_z, {&args.has_ground_z});
    options.value({"--expected-distance"}, args.expected_distance);
    options.value({"--correspondences"}, args.correspondences_csv);
    options.value({"--tx"}, args.tx, {&args.has_tx});
    options.value({"--ty"}, args.ty, {&args.has_ty});
    options.value({"--tz"}, args.tz, {&args.has_tz});
    options.value({"--yaw-deg"}, args.yaw_deg, {&args.has_yaw});

    if (!options.parse(argc, argv, args.help)) {
        return false;
    }
    if (args.help) {
        return true;
    }

    const bool two_point_any = args.has_start_top || args.has_end_top;
    const bool two_point_full = args.has_start_top && args.has_end_top;
    const bool csv_mode = !args.correspondences_csv.empty();
    const bool explicit_any = args.has_tx || args.has_ty || args.has_tz || args.has_yaw;

    const int mode_count =
        static_cast<int>(two_point_any) + static_cast<int>(csv_mode) + static_cast<int>(explicit_any);
    if (mode_count != 1) {
        std::cerr << "Select exactly one mode: (--start-top + --end-top), --correspondences, or "
                     "(--tx/--ty/--tz/--yaw-deg)\n";
        return false;
    }
    if (two_point_any && !two_point_full) {
        std::cerr << "Two-point mode requires both --start-top and --end-top\n";
        return false;
    }
    if (args.input_path.empty() != args.output_path.empty()) {
        std::cerr << "--in and --out must either both be provided or both be omitted (solve-only)\n";
        return false;
    }
    if (explicit_any && args.input_path.empty()) {
        std::cerr << "Explicit 4-DOF mode requires --in and --out\n";
        return false;
    }
    return true;
}

bool hasSuffix(const std::string& value, const std::string& suffix) {
    return value.size() >= suffix.size() &&
           value.compare(value.size() - suffix.size(), suffix.size(), suffix) == 0;
}

bool ensureDirectory(const fs::path& path) {
    std::error_code ec;
    if (fs::exists(path, ec)) {
        return fs::is_directory(path, ec);
    }
    return fs::create_directories(path, ec);
}

bool copyPassthroughFiles(const fs::path& input_dir, const fs::path& output_dir) {
    std::error_code ec;
    for (fs::recursive_directory_iterator it(input_dir, ec), end; it != end; it.increment(ec)) {
        if (ec) {
            return false;
        }
        const fs::path rel = fs::relative(it->path(), input_dir, ec);
        if (ec || rel.empty()) {
            continue;
        }
        const fs::path out_path = output_dir / rel;
        if (it->is_directory()) {
            if (rel == "clouds") {
                it.disable_recursion_pending();
                continue;
            }
            if (!ensureDirectory(out_path)) {
                return false;
            }
            continue;
        }
        const std::string filename = rel.filename().string();
        if (filename == "keyframes.txt" || hasSuffix(filename, "_descriptors.bin") ||
            filename == "map.pcd" || rel.parent_path() == "clouds") {
            continue;
        }
        if (!ensureDirectory(out_path.parent_path())) {
            return false;
        }
        fs::copy_file(it->path(), out_path, fs::copy_options::overwrite_existing, ec);
        if (ec) {
            return false;
        }
    }
    return true;
}

void transformSinglePcd(const fs::path& in_pcd, const fs::path& out_pcd,
                        const Eigen::Matrix4d& T_stones_map) {
    pcl::PCDReader reader;
    pcl::PCLPointCloud2 header;
    if (reader.readHeader(in_pcd.string(), header) != 0) {
        throw std::runtime_error("Failed to read PCD header: " + in_pcd.string());
    }
    const bool has_intensity = std::any_of(
        header.fields.begin(), header.fields.end(),
        [](const auto& f) { return f.name == "intensity"; });

    backend::Cloud input_cloud;
    if (has_intensity) {
        if (pcl::io::loadPCDFile<backend::PointType>(in_pcd.string(), input_cloud) != 0 ||
            input_cloud.empty()) {
            throw std::runtime_error("Failed to load PCD: " + in_pcd.string());
        }
    } else {
        pcl::PointCloud<pcl::PointXYZ> xyz;
        if (pcl::io::loadPCDFile<pcl::PointXYZ>(in_pcd.string(), xyz) != 0 || xyz.empty()) {
            throw std::runtime_error("Failed to load XYZ PCD: " + in_pcd.string());
        }
        input_cloud.reserve(xyz.size());
        for (const auto& p : xyz.points) {
            backend::PointType q;
            q.x = p.x;
            q.y = p.y;
            q.z = p.z;
            q.intensity = 0.0f;
            input_cloud.push_back(q);
        }
        input_cloud.width = static_cast<std::uint32_t>(input_cloud.size());
        input_cloud.height = 1;
        input_cloud.is_dense = xyz.is_dense;
    }

    if (out_pcd.has_parent_path()) {
        std::error_code ec;
        fs::create_directories(out_pcd.parent_path(), ec);
    }
    const backend::Cloud::Ptr transformed = backend::transformCloud(input_cloud, T_stones_map);
    if (pcl::io::savePCDFileBinary(out_pcd.string(), *transformed) != 0) {
        throw std::runtime_error("Failed to write aligned PCD: " + out_pcd.string());
    }
}

void transformBundleDirectory(const std::string& input_dir, const std::string& output_dir,
                              const Eigen::Matrix4d& T_stones_map) {
    backend::tools::validateOutputLocation(input_dir, output_dir);
    const auto configs = backend::tools::loadDescriptorConfigs(input_dir);
    backend::KeyframeMap manager;
    if (!manager.load(input_dir)) {
        throw std::runtime_error("Failed to load keyframe map bundle: " + input_dir);
    }
    std::vector<backend::Keyframe> keyframes = manager.snapshot();
    for (auto& kf : keyframes) {
        kf.odom_pose = T_stones_map * kf.odom_pose;
        kf.optimized_pose = T_stones_map * kf.optimized_pose;
    }

    backend::DirectoryTransaction tx(output_dir);
    std::string err;
    if (!tx.prepare(&err)) {
        throw std::runtime_error("Failed to prepare output directory: " + err);
    }
    const std::string staged = tx.stagingPath().string();
    if (!copyPassthroughFiles(input_dir, staged)) {
        throw std::runtime_error("Failed to copy auxiliary files from input bundle");
    }
    backend::tools::writeStagedBundle(staged, keyframes, configs);

    const fs::path in_map_pcd = fs::path(input_dir) / "map.pcd";
    if (fs::exists(in_map_pcd)) {
        transformSinglePcd(in_map_pcd, fs::path(staged) / "map.pcd", T_stones_map);
    }
    if (!tx.commit(&err)) {
        throw std::runtime_error("Failed to commit output map bundle: " + err);
    }
}

void printSummary(const backend::Alignment4DofResult& result,
                  const std::vector<backend::LandmarkPair>& pairs) {
    const Eigen::Vector3d gravity_check =
        result.T_stones_map.block<3, 3>(0, 0) * Eigen::Vector3d::UnitZ() - Eigen::Vector3d::UnitZ();
    std::cout << std::fixed << std::setprecision(6);
    std::cout << "=== 4-DOF Gravity-Preserving Alignment (map -> course start frame) ===\n";
    std::cout << "  tx      : " << result.tx << " m\n";
    std::cout << "  ty      : " << result.ty << " m\n";
    std::cout << "  tz      : " << result.tz << " m\n";
    std::cout << "  yaw_deg : " << result.yaw_deg << " deg\n";
    std::cout << "  gravity : |R*e_z - e_z| = " << gravity_check.norm()
              << " (strictly roll=0, pitch=0)\n";
    if (!result.residuals.empty()) {
        std::cout << "  RMSE    : " << result.rmse << " m (xy=" << result.xy_rmse
                  << " m, z=" << result.z_rmse << " m), max=" << result.max_error << " m\n";
        if (std::abs(result.axis_distance_error_m) > 1.0e-9) {
            std::cout << "  baseline: distance error vs nominal = "
                      << result.axis_distance_error_m << " m\n";
        }
        if (std::abs(result.z_tilt_m) > 1.0e-9) {
            std::cout << "  z_tilt  : end_z - start_z = " << result.z_tilt_m << " m\n";
        }
        for (std::size_t i = 0; i < result.residuals.size(); ++i) {
            const std::string label =
                i < pairs.size() ? pairs[i].name : ("point_" + std::to_string(i));
            const auto& r = result.residuals[i];
            std::cout << "    [" << label << "] residual (dx,dy,dz) = (" << r.x() << ", " << r.y()
                      << ", " << r.z() << ") m, |e|=" << r.norm() << " m\n";
        }
        if (result.max_error > 0.015) {
            std::cout << "  [WARN] max landmark residual exceeds 1.5 cm; verify physical stone "
                         "layout or picked coordinates.\n";
        }
    }
    std::cout << "\nRuntime YAML snippet (backend.yaml or backend_gap.yaml -> output.stones.map_to_stones):\n"
              << "      map_to_stones:\n"
              << "        x: " << result.tx << " # map 到起台坐标系的 X 平移微调，单位 m\n"
              << "        y: " << result.ty << " # map 到起台坐标系的 Y 平移微调，单位 m\n"
              << "        z: " << result.tz << " # map 到起台坐标系的 Z 平移微调，单位 m\n"
              << "        yaw_deg: " << result.yaw_deg
              << " # map 到起台坐标系的偏航角微调，单位 deg\n";
}

}  // namespace

int main(int argc, char** argv) {
    try {
        AlignCliOptions args;
        if (!parseArgs(argc, argv, args)) {
            printUsage();
            return 1;
        }
        if (args.help) {
            printUsage();
            return 0;
        }

        backend::Alignment4DofResult result;
        std::vector<backend::LandmarkPair> pairs;
        if (args.has_start_top && args.has_end_top) {
            result = backend::alignTwoPoints4Dof(
                args.start_top, args.end_top, args.platform_top_z,
                args.has_ground_z ? std::optional<double>(args.ground_z) : std::nullopt,
                args.expected_distance);
            pairs = {
                {"start_platform", args.start_top, Eigen::Vector3d(0.0, 0.0, args.platform_top_z)},
                {"end_platform", args.end_top,
                 Eigen::Vector3d(args.expected_distance, 0.0, args.platform_top_z)},
            };
        } else if (!args.correspondences_csv.empty()) {
            pairs = loadCorrespondencesCsv(args.correspondences_csv);
            result = backend::alignLandmarks4Dof(pairs);
        } else {
            result.tx = args.tx;
            result.ty = args.ty;
            result.tz = args.tz;
            result.yaw_deg = args.yaw_deg;
            result.yaw_rad = backend::degreesToRadians(args.yaw_deg);
            result.T_stones_map =
                backend::makeTransform4Dof(args.tx, args.ty, args.tz, result.yaw_rad);
        }

        printSummary(result, pairs);

        if (!args.input_path.empty()) {
            const fs::path in_path(args.input_path);
            const fs::path out_path(args.output_path);
            if (fs::is_regular_file(in_path) && in_path.extension() == ".pcd") {
                transformSinglePcd(in_path, out_path, result.T_stones_map);
                std::cout << "\nAligned single PCD written to: " << out_path << "\n";
            } else if (fs::is_directory(in_path)) {
                transformBundleDirectory(args.input_path, args.output_path, result.T_stones_map);
                std::cout << "\nAligned map bundle written to: " << out_path << "\n";
            } else {
                throw std::runtime_error("Input path must be a map bundle directory or .pcd file: " +
                                         args.input_path);
            }
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "align_stones_map failed: " << error.what() << "\n";
        return 1;
    }
}
