cmake_minimum_required(VERSION 3.8)
project(yolov5_openvino)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_BUILD_TYPE Debug)
# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)


# 生成msg文件
find_package(rosidl_default_generators REQUIRED) # 用于生成msg文件
find_package(comlib_pkg REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/Ballpos.msg"
    "msg/ChooseCam.msg"
    "msg/FarCamControl.msg"
    "msg/Img.msg"
    "msg/JudgeGetball.msg"
    "msg/Yoloimg.msg"
    "msg/CamACount.msg"
    "msg/CamAUse.msg"
    "msg/GranState.msg"
    "msg/YoloimgD435i.msg"
    "msg/Granarystate.msg"
    "msg/MCTSAsk.msg"
    "msg/D435iStart.msg"
    # "msg/BallTrack.msg"
    DEPENDENCIES sensor_msgs
)

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    # the following line skips the linter which checks for copyrights
    # comment the line when a copyright and license is added to all source files
    set(ament_cmake_copyright_FOUND TRUE)
    # the following line skips cpplint (only works in a git repo)
    # comment the line when this package is in a git repo and when
    # a copyright and license is added to all source files
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
endif()

# 添加头文件
include_directories(
    include
    ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp #包含生成的消息头文件的目录。
    ${OpenCV_INCLUDE_DIRS}
    ${OpenVINO_INCLUDE_DIRS}
    src/D435i
    src/Kinect
    src/OpenVino
    src/PCLFunction
    src/Track
    src
    ${PCL_INCLUDE_DIRS}
    "/opt/intel/openvino_2023.3.0/runtime/include"
    ${comlib_pkg_INCLUDE_DIRS}
    ${realsense2_INCLUDE_DIRS}
)

# 设置源文件组
set(CAMERA_SOURCE
    src/Kinect/kinect.cpp
    src/D435i/D435i.cpp)

set(PCLUSR_SOURCE
    src/PCLFunction/pcl_function.cpp)

set(TRACK_SOURCE
    src/Track/BytekalmanFilter.cpp
    src/Track/BYTETracker.cpp
    src/Track/lapjv.cpp
    src/Track/STrack.cpp
    src/Track/utils.cpp)

# 设置依赖库代号
set(dependencies
    rclcpp
    std_msgs
    Opencv
    k4a::k4a
    realsense2
    PCL)


ament_package()
