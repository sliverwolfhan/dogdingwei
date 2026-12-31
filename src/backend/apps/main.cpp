/**
 * @file main.cpp
 * @brief 装配后端 ROS 执行器并管理进程退出。
 */
#include <csignal>

#include "apps/logger.hpp"
#include "apps/node.hpp"
#include "backend/logger.hpp"

/// 初始化 ROS、日志器和并发执行器，并在退出时释放进程资源。
int main(int argc, char** argv) {
    int exit_code = 0;
    std::unique_ptr<backend::ros::RosLogger> ros_logger;
    try {
        // 先停止执行器并等待回调退出，再释放节点、关闭 ROS 上下文。
        // 信号处理函数仅置位，避免在回调仍持有发布器时异步销毁通信资源。
        static volatile std::sig_atomic_t stopping = 0;
        const auto request_stop = [](int) { stopping = 1; };
        std::signal(SIGINT, request_stop);
        std::signal(SIGTERM, request_stop);
        rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
        ros_logger = std::make_unique<backend::ros::RosLogger>(rclcpp::get_logger("backend"));
        backend::setDefaultLogger(ros_logger.get());
        rclcpp::NodeOptions options;
        options.automatically_declare_parameters_from_overrides(true);
        auto node = std::make_shared<backend::ros::LocalizationNode>(options);
        // 三个执行线程并行处理同步输入、高频输出和扫描匹配维护；
        // 控制器互斥锁与前端 epoch 约束状态提交。
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
        auto stop_timer = node->create_wall_timer(std::chrono::milliseconds(20), [&executor] {
            if (stopping)
                executor.cancel();
        });
        executor.add_node(node);
        executor.spin();
        executor.remove_node(node);
        node->finish();
        exit_code = node->failed() ? 1 : 0;
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("backend"), "backend failed: %s", error.what());
        exit_code = 1;
    }

    backend::setDefaultLogger(nullptr);
    if (rclcpp::ok())
        rclcpp::shutdown();
    return exit_code;
}
