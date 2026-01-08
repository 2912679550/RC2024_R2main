cmake_minimum_required(VERSION 3.5)
project(comlib_pkg)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED) # 用于生成msg文件

set(dependencies
    rclcpp
    std_msgs
)

# 生成msg文件
rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/UpperPc2Stm.msg"
    "msg/UpperStm2Pc.msg"
    "msg/Chassis2Pc.msg"
    "msg/Pc2Chassis.msg"
    "msg/Mid3602Pc.msg"
    "msg/BallNum.msg"
)
ament_export_dependencies(rosidl_default_runtime)

include_directories(
    include
)

set(SOURCES
    src/SerialPort.cpp
)

add_executable(comControl src/com_main.cpp ${SOURCES})
rosidl_target_interfaces(comControl ${PROJECT_NAME} "rosidl_typesupport_cpp")
ament_target_dependencies(comControl ${dependencies} ) 

# 安装可执行文件
install(TARGETS
comControl
DESTINATION lib/${PROJECT_NAME}
)

# 安装launch文件
install(DIRECTORY 
    launch/
    DESTINATION share/${PROJECT_NAME}/
)

ament_package()
