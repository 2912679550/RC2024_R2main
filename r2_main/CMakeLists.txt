cmake_minimum_required(VERSION 3.5)
project(r2_main)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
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
find_package(OpenCV REQUIRED)
find_package(Boost REQUIRED)
find_package(rosidl_cmake REQUIRED) 
find_package(Boost REQUIRED COMPONENTS iostreams)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(comlib_pkg REQUIRED)   # 用于使用comlib_pkg的msg
find_package(yolov5_openvino REQUIRED)   # 用于使用yolov5的msg
find_package(visualization_msgs REQUIRED)   # 用于使用绘图的msg
# find_package(tf2_ros REQUIRED)   # 用于使用tf变换


set(dependencies
    rclcpp
    std_msgs
    OpenCV
    Boost
    comlib_pkg
    yolov5_openvino
    visualization_msgs
)

# ========== 设置文件路径 ==========
include_directories(
    include
    include/r2_uppers/unitree
    ${OpenCV_INCLUDE_DIRS}
    ${Boost_INCLUDE_DIRS}
)

# 生成msg文件
rosidl_generate_interfaces(${PROJECT_NAME}
    # "msg/MiniCam.msg"
    "msg/MotorMsg.msg"
    "msg/MotorMsgBack.msg"
    # "msg/MCTSAsk.msg"
    "msg/CamBUse.msg"
    "msg/CamBCount.msg"
    # DEPENDENCIES builtin_interfaces
)
ament_export_dependencies(rosidl_default_runtime)

# detect 32/64 bits
set(BITNESS 32)
if(CMAKE_SIZEOF_VOID_P EQUAL 8)
    set(BITNESS 64)
endif()

# ========== 设置文件路径代号 ==========
set(UPPER_PATH "src/r2_uppers")
set(PUBLIC_FUN_PATH "src/public_function")
set(MINI_CAM_PATH "src/mini_camera")
set(MY_LIB_PATH "/home/vulcan/Robocon/R2_robot/HUST_R3_ROS2/src/r2_main/lib")

IF(CMAKE_SYSTEM_NAME MATCHES "Linux")
    IF(BITNESS EQUAL 64)
        set(EXTRA_LIBS ${MY_LIB_PATH}/libunitreeMotorSDK_Linux64.so) # A1
        # set(EXTRA_LIBS libUnitreeMotorSDK_M80106_Linux64.so) # Go
    ELSEIF(BITNESS EQUAL 32)
        set(EXTRA_LIBS libUnitree_motor_SDK_Linux32.so)
    ENDIF()
ELSEIF(CMAKE_SYSTEM_NAME MATCHES "Windows")
    set(EXTRA_LIBS libUnitree_motor_SDK_Win64.dll)
    ENDIF()  

set(BTCPP_LIBS ${MY_LIB_PATH}/libbehaviortree_cpp.so) # BehaviorTree.CPP

# ========== 设置源文件组代号 ==========
set(UPPER_SOURCE
    ${UPPER_PATH}/motorNode/A1motor.cpp
    ${UPPER_PATH}/Filter.cpp
    ${UPPER_PATH}/upper.cpp
)
set(PUBLIC_FUN_SOURCE
    ${PUBLIC_FUN_PATH}/public.cpp
    ${PUBLIC_FUN_PATH}/Timer.cpp
)

# ========== 设置可执行文件 ==========

# rosidl_get_typesupport_target(cpp_typesupport_library ${PROJECT_NAME} "rosidl_typesupport_cpp")

# upper_main
add_executable(upper_main
    ${UPPER_SOURCE} 
    src/r2_uppers/upper_main.cpp
    ${PUBLIC_FUN_SOURCE}
)
# target_link_libraries(upper_main ${BTCPP_LIBS} )
# target_link_libraries(upper_main ${BTCPP_LIBS} )
rosidl_target_interfaces(upper_main ${PROJECT_NAME} "rosidl_typesupport_cpp")
ament_target_dependencies(upper_main 
    ${dependencies}
) 

# r2_upper_main
add_executable(main 
    ${UPPER_SOURCE} 
    ${PUBLIC_FUN_SOURCE}
    src/r2_uppers/main.cpp
)
# target_link_libraries(main ${BTCPP_LIBS} )
rosidl_target_interfaces(main ${PROJECT_NAME} "rosidl_typesupport_cpp")
ament_target_dependencies(main 
    ${dependencies}
) 

# motors
add_executable( motors
    ${UPPER_SOURCE}
    ${PUBLIC_FUN_SOURCE}
    src/r2_uppers/motorNode/a1MotorsConnect.cpp
)
target_link_libraries(motors ${EXTRA_LIBS} )
rosidl_target_interfaces(motors ${PROJECT_NAME} "rosidl_typesupport_cpp")
ament_target_dependencies(motors ${dependencies} ) 

# mini_cam
add_executable(mini_cam
    ${MINI_CAM_PATH}/mini_camera.cpp
    ${MINI_CAM_PATH}/miniMain.cpp
    ${PUBLIC_FUN_SOURCE}
)
target_link_libraries(mini_cam )
rosidl_target_interfaces(mini_cam ${PROJECT_NAME} "rosidl_typesupport_cpp")
ament_target_dependencies(mini_cam ${dependencies})

# chassis_ctrl
add_executable(chassis_ctrl
    ${PUBLIC_FUN_SOURCE}
    src/r2_chassis/chassis_main.cpp
    src/r2_chassis/chassisCtrl.cpp
    src/r2_chassis/chassisMathFunc.cpp
)
# target_link_libraries(chassis_ctrl ${BTCPP_LIBS} )
rosidl_target_interfaces(chassis_ctrl ${PROJECT_NAME} "rosidl_typesupport_cpp")
ament_target_dependencies(chassis_ctrl ${dependencies} )

# Visual UI
add_executable(visualUI 
    src/visual_plant/visualUI.cpp
    src/visual_plant/cv_plant.cpp
    ${PUBLIC_FUN_SOURCE}
)
target_link_libraries(visualUI )
rosidl_target_interfaces(visualUI ${PROJECT_NAME} "rosidl_typesupport_cpp")
ament_target_dependencies(visualUI  ${dependencies})

# BTC main
add_executable(btc_main
    src/r2_main/btc_main.cpp
    src/r2_main/btc_ctrl.cpp
    src/r2_main/btc_ctrl_BTC.cpp
    ${PUBLIC_FUN_SOURCE}    
    src/r2_chassis/chassisCtrl.cpp
    src/r2_chassis/chassisMathFunc.cpp
    ${UPPER_SOURCE} 
)
target_link_libraries(btc_main ${BTCPP_LIBS} )
rosidl_target_interfaces(btc_main ${PROJECT_NAME} "rosidl_typesupport_cpp")
ament_target_dependencies(btc_main ${dependencies})

# 安装可执行文件
install(TARGETS
    upper_main
    main
    motors
    mini_cam
    chassis_ctrl
    btc_main
    visualUI
    DESTINATION lib/${PROJECT_NAME}
)



# 安装launch文件
install(DIRECTORY 
launch/
DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY scripts/
  DESTINATION lib/${PROJECT_NAME}/
)




ament_package()
