# 安装 dog_w1 六桩定位统一启动入口与独立 Livox Mid-360 驱动配置。
cmake_minimum_required(VERSION 3.16)
project(bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
    FILES_MATCHING PATTERN "*.launch.py" PATTERN "__pycache__" EXCLUDE)
install(FILES ../config/livox_driver.yaml ../config/mid360_net.json
    DESTINATION share/${PROJECT_NAME}/config)
install(FILES ../../LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
    add_subdirectory(test)
endif()

ament_package()
